"""Motor parameters, live monitoring and explicitly offline trajectory playback."""
from datetime import datetime
from dataclasses import replace
import json
import math
from pathlib import Path
import time

from PySide6.QtCore import Qt, QTimer, QSignalBlocker, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QDoubleSpinBox, QFileDialog,
    QFormLayout, QHBoxLayout, QHeaderView, QLabel, QProgressBar, QPushButton,
    QScrollArea, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)
from motor_motion import MotionPlan, MotionSettings, confirmed_command, load_limits
from motor_widgets import MotionPlot

MEASUREMENTS = ("position_deg", "velocity_rad_s", "torque_nm")
# A single DM4310 position step is about 0.022° for the deployed ±12.5 rad range.
MOTION_DETECTION_DEG = 0.03
TARGET_TOLERANCE_DEG = 0.15
DISPLAY_INTERVAL_SEC = 0.5
CAN_STATES = {
    "ONLINE": "在线", "OFFLINE": "离线", "INTERFACE_DOWN": "接口断开",
    "WARNING": "反馈过期", "RECOVERING": "恢复中", "WAITING": "等待反馈",
    "STARTING": "初始化",
}
FIRMWARE_STATES = {
    "enabled": "已使能", "disabled": "已失能", "fault": "故障",
    "ambiguous": "状态位与地址重叠", "unavailable": "无固件反馈",
}
STOP_REASONS = {
    'predicted_torque_limit':'预计力矩超过预算',
    'position_tracking_error':'位置跟踪误差超过限制',
    'predicted_torque_or_tracking_error':'预计力矩或位置误差超过限制（旧后台）',
    'gui_heartbeat_timeout':'控制界面心跳超时',
    'selected_feedback_timeout':'所选电机反馈超时',
    'selected_feedback_limit':'旧后台反馈超限，未提供具体触发项；需查日志',
    'selected_position_limit':'反馈角度超出机械限位',
    'selected_velocity_limit':'实际速度超过限制',
    'selected_effort_limit':'反馈力矩超过预算',
    'selected_temperature_limit':'电机温度达到限制',
    'target_not_reached':'终点未到位',
    'standing_not_ready_for_walk':'站立尚未到位，未进入步行',
    'continuous_torque_budget_exceeded':'持续负载超过额定力矩时间预算',
    'standing_reached':'18 关节站姿到位',
    'leg_motion_not_observed':'三轴实际运动幅度不足',
    'firmware_not_enabled':'电机反馈未保持使能',
    'enable_confirmation_failed':'未收到有效使能确认',
    'operator_stop':'操作员请求停止',
    'emergency_stop':'软件急停',
    'estop_or_source_lost':'软件急停锁定或急停状态超时',
    'control_scheduling_gap':'控制周期超时',
    'unselected_motor_not_disabled_or_stale':'其他电机未确认失能或反馈过期',
}


def stop_description(session):
    result=session.get('result') or {}
    reason=session.get('reason',result.get('reason','未知'))
    text=STOP_REASONS.get(reason,reason)
    data=result.get('diagnostics') or {}
    if reason=='target_not_reached' and isinstance(data.get('joints'),dict):
        text+='（误差限制 ±'+str(data.get('position_tolerance_deg'))+'°）'
        for name,row in data['joints'].items():
            text+=f"\n{name}：目标 {row['target_deg']:.3f}°，实际 {row['actual_deg']:.3f}°，误差 {row['error_deg']:+.3f}°"
        return text
    if reason=='leg_motion_not_observed' and isinstance(data.get('observed_excursion_deg'),dict):
        for name,observed in data['observed_excursion_deg'].items():
            text+=f"\n{name}：实际 {observed:.3f}°，要求至少 {data['required_excursion_deg'][name]:.3f}°"
        return text
    if reason=='predicted_torque_limit' and all(finite(data.get(k)) for k in ('predicted_effort_nm','effort_limit_nm')):
        text+=f"：预计 {data['predicted_effort_nm']:+.3f} N·m，预算 ±{data['effort_limit_nm']:g} N·m"
    elif reason=='position_tracking_error' and all(finite(data.get(k)) for k in ('tracking_error_deg','tracking_limit_deg')):
        text+=f"：误差 {data['tracking_error_deg']:+.2f}°，限制 ±{data['tracking_limit_deg']:g}°"
    elif reason=='selected_velocity_limit' and all(finite(data.get(k)) for k in ('velocity_rad_s','velocity_limit_rad_s')):
        text+=f"：{data['velocity_rad_s']:+.3f} rad/s（{math.degrees(data['velocity_rad_s']):+.2f}°/s），限制 ±{data['velocity_limit_rad_s']:g} rad/s（±{math.degrees(data['velocity_limit_rad_s']):.2f}°/s）"
    elif reason=='selected_position_limit' and all(finite(data.get(k)) for k in ('position_deg','position_min_deg','position_max_deg')):
        text+=f"：{data['position_deg']:+.2f}°，范围 {data['position_min_deg']:g}°～{data['position_max_deg']:g}°"
    elif reason=='selected_effort_limit' and all(finite(data.get(k)) for k in ('feedback_effort_nm','effort_limit_nm')):
        text+=f"：反馈 {data['feedback_effort_nm']:+.3f} N·m，预算 ±{data['effort_limit_nm']:g} N·m"
    elif reason=='selected_temperature_limit' and all(finite(data.get(k)) for k in ('mos_temp_c','coil_temp_c','temperature_limit_c')):
        text+=f"：MOS {data['mos_temp_c']:g}℃、线圈 {data['coil_temp_c']:g}℃，触发阈值 {data['temperature_limit_c']:g}℃"
    return text


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def valid_firmware(firmware):
    return (isinstance(firmware, dict) and firmware.get("state") in FIRMWARE_STATES
            and firmware.get("last_request") in (None, "enable", "disable"))


def read_motor_snapshot(output, expected_names):
    report = json.loads(output)
    if (not isinstance(report, dict) or report.get("source") != "socketcan"
            or not isinstance(report.get("errors"), dict) or not isinstance(report.get("joints"), list)):
        raise ValueError("反馈来源或错误字段不正确。")
    motors = {}
    for motor in report["joints"]:
        name = motor["joint"]
        if name in motors or motor["position_frame"] != "motor":
            raise ValueError("关节重复或坐标系不正确。")
        enabled = motor["driver_output_enabled"]
        values = [motor[field] for field in MEASUREMENTS]
        if enabled is not None and type(enabled) is not bool:
            raise ValueError("驱动输出字段不正确。")
        if not (all(finite(value) for value in values)
                if enabled is not None else all(value is None for value in values)):
            raise ValueError("位置、速度或力矩缺失或无效。")
        can = motor["can_health"]
        if can is not None:
            age = can["feedback_age_ms"]
            if (can["status"] not in CAN_STATES or type(can["interface_ready"]) is not bool
                    or (age is not None and (not finite(age) or age < 0))):
                raise ValueError("CAN 状态字段不正确。")
        if type(motor["feedback_fresh"]) is not bool or (
                motor["feedback_fresh"] and (
                    not can or not can["interface_ready"] or can["status"] != "ONLINE"
                    or can["feedback_age_ms"] is None or can["feedback_age_ms"] > 100)):
            raise ValueError("CAN 反馈时效字段不正确。")
        if motor.get("firmware") is not None and not valid_firmware(motor["firmware"]):
            raise ValueError("固件使能字段不正确。")
        motors[name] = motor
    if set(motors) != set(expected_names):
        raise ValueError("实机关节列表与本地模型不一致。")
    return motors, report["errors"]


def plain_label(text=""):
    label = QLabel(text)
    label.setTextFormat(Qt.TextFormat.PlainText)
    label.setWordWrap(True)
    return label


class MotorPanel(QWidget):
    request = Signal(str, object)
    log_message = Signal(str)
    demo_changed = Signal(bool)

    def __init__(self, names, settings_path=None):
        super().__init__()
        self.names = list(names)
        self.limits = load_limits()
        self.settings_path = Path(settings_path) if settings_path else None
        self.parameters = {n: MotionSettings.defaults(n) for n in names}
        self.motors = {}
        self.read_only = True
        self.remote_idle = self.remote_connected = self.demo_mode = False
        self.controls_busy = False
        self.estop_latched = True
        self.estop_known = False
        self.active_plan = None
        self.hardware_running = False
        self.hardware_capabilities = None
        self.hardware_session = {}
        self.hardware_plan = None
        self.prepared = None
        self.prepared_until = 0.
        self.run_started = self.last_snapshot = 0.
        self.plot_origin = time.monotonic()
        self.last_render = float('-inf')
        self.rendered_state = None
        self.snapshot_errors = {}
        self.last_displayed_failure = None
        self.loading = True
        self.build_ui()
        self.load_parameters()
        self.loading = False
        self.load_selection()
        self.timer = QTimer(self, interval=40)
        self.timer.timeout.connect(self.tick)
        self.timer.start()

    @staticmethod
    def spin(low, high, value, decimals=2, suffix=''):
        w = QDoubleSpinBox()
        w.setRange(low, high)
        w.setDecimals(decimals)
        w.setValue(value)
        w.setSuffix(suffix)
        w.setMinimumWidth(120)
        w.setKeyboardTracking(False)
        return w

    def build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0,8,0,0)
        layout.setSpacing(10)
        bar = QHBoxLayout()
        self.source = QComboBox()
        self.source.addItems(['实机反馈 / 离线编辑','离线演示 · 无硬件'])
        self.source.setMinimumWidth(210)
        self.source.currentIndexChanged.connect(self.set_source)
        bar.addWidget(self.source)
        self.status = plain_label('Nano 未连接 · 可以编辑参数、预览轨迹')
        bar.addWidget(self.status,1)
        self.refresh = QPushButton('刷新反馈')
        self.refresh.clicked.connect(lambda: self.request.emit('motor_snapshot',None))
        bar.addWidget(self.refresh)
        layout.addLayout(bar)
        self.scope = plain_label('电机坐标角度 · 前进端 LR / RR · 机械限位来自已确认的行程')
        self.scope.setStyleSheet('padding:9px;background:#eaf1f9;color:#244667;border-radius:6px')
        layout.addWidget(self.scope)
        body = QSplitter(Qt.Orientation.Horizontal)
        monitor = QWidget()
        left = QVBoxLayout(monitor)
        left.setContentsMargins(0,0,0,0)
        heading = QHBoxLayout()
        title = QLabel('18 电机实时监视')
        title.setStyleSheet('font-size:17px;font-weight:650;color:#17304a')
        heading.addWidget(title)
        heading.addStretch()
        gain_note = QLabel('Kp / Kd：控制端确认值')
        gain_note.setToolTip('电机普通反馈帧不包含 Kp/Kd；未收到控制端确认时显示 —')
        heading.addWidget(gain_note)
        left.addLayout(heading)
        self.table = QTableWidget(len(self.names),10)
        self.table.setHorizontalHeaderLabels(['关节','CAN','位置 °','目标 °','Kp','Kd','速度','力矩','状态','帧龄'])
        for column,text in ((6,'速度：rad/s'),(7,'反馈力矩：N·m'),(9,'原始反馈帧龄：ms')):
            self.table.horizontalHeaderItem(column).setToolTip(text)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(20)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(0,QHeaderView.ResizeMode.ResizeToContents)
        header.setMinimumSectionSize(48)
        for row,name in enumerate(self.names):
            for column in range(10):
                item = QTableWidgetItem(name if column==0 else '—')
                if column:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.table.setItem(row,column,item)
        self.table.cellClicked.connect(self.select_table_row)
        left.addWidget(self.table,3)
        self.telemetry = plain_label('当前角 — · 目标角 — · 下发 Kp — / Kd —')
        self.telemetry.setStyleSheet('padding:10px;background:#edf5fb;color:#173e60;font-size:14px;font-weight:600')
        left.addWidget(self.telemetry)
        legend = plain_label('角度轨迹 · 紫色虚线：本地参考 · 蓝色实线：收到的位置 / 明确标记的演示位置')
        legend.setStyleSheet('color:#64748b;font-size:11px')
        left.addWidget(legend)
        self.plot = MotionPlot()
        left.addWidget(self.plot,1)
        body.addWidget(monitor)
        scroll = QScrollArea()
        self.parameter_scroll = scroll
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(340)
        card = QWidget()
        right = QVBoxLayout(card)
        right.setContentsMargins(14,12,14,12)
        right.setSpacing(9)
        title = QLabel('单电机运动参数')
        title.setStyleSheet('font-size:17px;font-weight:650;color:#17304a')
        right.addWidget(title)
        form = QFormLayout()
        form.setSpacing(8)
        self.joint = QComboBox()
        self.joint.addItems(self.names)
        self.joint.currentIndexChanged.connect(self.load_selection)
        form.addRow('关节',self.joint)
        self.limit_label = plain_label()
        form.addRow('机械限位',self.limit_label)
        self.selected_status = plain_label('等待反馈')
        form.addRow('当前状态',self.selected_status)
        self.mode = QComboBox()
        self.mode.addItems(['绝对目标角','相对当前位置移动'])
        form.addRow('角度模式',self.mode)
        self.start_angle = self.spin(-720,720,0,suffix=' °')
        self.start_label = QLabel('预览起点（假设）')
        form.addRow(self.start_label,self.start_angle)
        self.target = self.spin(-50,50,10,suffix=' °')
        self.target_label = QLabel('目标角')
        form.addRow(self.target_label,self.target)
        self.delta = self.spin(-100,100,10,suffix=' °')
        self.delta_label = QLabel('相对位移')
        form.addRow(self.delta_label,self.delta)
        self.duration = self.spin(.5,180,3,suffix=' s')
        self.speed_limit = self.spin(.1,30,20,suffix=' °/s')
        self.kp = self.spin(0,500,2)
        self.kd = self.spin(0,5,.1,decimals=3)
        self.kp.setToolTip('准备使用的位置增益，单位 N·m/rad；不是电机回读值')
        self.kd.setToolTip('准备使用的速度增益，单位 N·m·s/rad；不是电机回读值')
        for text,w in [('运动时长',self.duration),('预览限速',self.speed_limit),('准备使用 Kp',self.kp),('准备使用 Kd',self.kd)]:
            form.addRow(text,w)
        self.reference_gains = QPushButton('填入旧版参考增益')
        self.reference_gains.setToolTip('按旧版发送函数限幅后的参数填写；保留当前目标角，不使能、不发送运动命令。')
        self.reference_gains.clicked.connect(self.set_reference_gains)
        form.addRow('增益参考',self.reference_gains)
        right.addLayout(form)
        row = QHBoxLayout()
        self.zero_button = QPushButton('目标设为 0°')
        self.zero_button.clicked.connect(self.set_zero_target)
        self.stand_button = QPushButton('填入站姿角')
        self.stand_button.clicked.connect(self.set_stand_target)
        row.addWidget(self.zero_button)
        row.addWidget(self.stand_button)
        right.addLayout(row)
        self.auto_duration = QPushButton('按预览限速计算时长')
        self.auto_duration.clicked.connect(self.fit_duration)
        right.addWidget(self.auto_duration)
        self.plan_status = plain_label()
        self.plan_status.setMinimumHeight(2*self.plan_status.fontMetrics().lineSpacing())
        right.addWidget(self.plan_status)
        self.execution_hint = plain_label('连接 Nano → 明确复位急停 → 预检 → 执行')
        self.execution_hint.setMinimumHeight(2*self.execution_hint.fontMetrics().lineSpacing())
        right.addWidget(self.execution_hint)
        actions = QHBoxLayout()
        self.preview_button = QPushButton('预览轨迹')
        self.preview_button.clicked.connect(self.preview_motion)
        self.jog_button = QPushButton('执行实机（待联调）')
        self.jog_button.clicked.connect(self.execute_motion)
        self.jog_button.setStyleSheet('QPushButton:enabled{background:#216ab0;color:white;padding:9px;border-radius:5px}')
        actions.addWidget(self.preview_button)
        actions.addWidget(self.jog_button)
        right.addLayout(actions)
        self.progress = QProgressBar()
        self.progress.setRange(0,1000)
        right.addWidget(self.progress)
        self.action_result = plain_label('参数仅保存在本机；Nano 未连接。')
        right.addWidget(self.action_result)
        self.estop_button = QPushButton('急停 / 全部失能')
        self.estop_button.setMinimumHeight(42)
        self.estop_button.setMinimumWidth(180)
        self.estop_button.setStyleSheet('QPushButton{background:#ae3543;color:white;font-size:15px;font-weight:650;border-radius:6px;min-height:38px}QPushButton:disabled{background:#d5b9be}')
        self.estop_button.clicked.connect(self.stop_motion)
        self.estop_button.setShortcut('Escape')
        self.estop_button.setToolTip('Esc：软件急停 / 全部失能；离线演示中仅停止本机演示')
        bar.addWidget(self.estop_button)
        self.reset_button = QPushButton('明确复位急停')
        self.reset_button.setToolTip('只解除软件急停锁定，不使能电机，不恢复或启动动作。随后必须预检并明确点击执行。')
        self.reset_button.clicked.connect(self.reset_estop)
        bar.insertWidget(bar.count()-1,self.reset_button)
        self.estop_status = plain_label('实机急停状态未知 · 未连接')
        right.addWidget(self.estop_status)
        tools = QHBoxLayout()
        self.export_button = QPushButton('导出参数')
        self.export_button.clicked.connect(self.export_parameters)
        self.import_button = QPushButton('导入参数')
        self.import_button.clicked.connect(self.import_parameters)
        tools.addWidget(self.export_button)
        tools.addWidget(self.import_button)
        right.addLayout(tools)
        self.backend_note = plain_label('机械限位约束目标角。未接入运动后台时，仅支持本机预览和离线演示。')
        note = self.backend_note
        note.setStyleSheet('color:#64748b;font-size:11px')
        right.addWidget(note)
        right.addStretch()
        scroll.setWidget(card)
        body.addWidget(scroll)
        body.setSizes([870,360])
        body.setStretchFactor(0,3)
        body.setStretchFactor(1,1)
        layout.addWidget(body,1)
        for w in (self.start_angle,self.target,self.delta,self.duration,self.speed_limit,self.kp,self.kd):
            w.valueChanged.connect(self.parameters_changed)
        self.mode.currentIndexChanged.connect(self.parameters_changed)

    def current_settings(self):
        return MotionSettings('absolute' if self.mode.currentIndex()==0 else 'relative',self.target.value(),self.delta.value(),
            self.start_angle.value(),self.duration.value(),self.kp.value(),self.kd.value(),self.speed_limit.value())

    def current_position(self):
        motor = self.motors.get(self.joint.currentText(),{})
        if (self.demo_mode or time.monotonic()-self.last_snapshot<=2.) and motor.get('feedback_fresh') and finite(motor.get('position_deg')):
            return motor['position_deg']
        return None

    def make_plan(self,enforce_speed=True):
        if self.hardware_running and self.hardware_plan:
            return self.hardware_plan
        settings=self.current_settings();position=self.current_position()
        if self.remote_connected and not self.demo_mode and position is None:
            raise ValueError('等待所选电机的新鲜反馈，暂不能预检或执行。')
        if not self.demo_mode and self.hardware_capabilities:
            caps=self.hardware_capabilities
            if settings.kp<=0 or settings.kp>caps['max_kp'] or settings.kd>caps['max_kd']:
                raise ValueError(f"后台预算：0<Kp≤{caps['max_kp']:g}，Kd≤{caps['max_kd']:g}")
            settings=replace(settings,speed_limit_deg_s=min(settings.speed_limit_deg_s,math.degrees(caps['max_velocity_rad_s'])))
            if position is not None:
                lo,hi=self.limits[self.joint.currentText()];tolerance=caps['position_tolerance_deg']
                if lo-tolerance<=position<=hi+tolerance:
                    position=min(hi,max(lo,position));settings=replace(settings,preview_start_deg=position)
        return MotionPlan.create(self.joint.currentText(),settings,self.limits,position,enforce_speed)

    def settings_signature(self):
        values=self.current_settings().to_dict();values.pop('preview_start_deg')
        return json.dumps({'joint':self.joint.currentText(),**values},sort_keys=True)

    def load_selection(self,*_):
        self.loading = True
        name = self.joint.currentText()
        if not name:
            self.loading = False
            return
        s = self.parameters[name]
        lo,hi = self.limits[name]
        self.start_angle.setRange(lo,hi)
        self.target.setRange(lo,hi)
        self.delta.setRange(lo-hi,hi-lo)
        self.mode.setCurrentIndex(0 if s.mode=='absolute' else 1)
        for w,v in ((self.target,s.target_deg),(self.delta,s.delta_deg),(self.start_angle,s.preview_start_deg),
                    (self.duration,s.duration_sec),(self.kp,s.kp),(self.kd,s.kd),(self.speed_limit,s.speed_limit_deg_s)):
            w.setValue(v)
        self.table.selectRow(self.names.index(name))
        self.limit_label.setText(f'{lo:g}° ～ {hi:g}°')
        self.loading = False
        self.plot.preview = []
        self.plot.trace.clear()
        self.plot.update()
        self.plot_origin = time.monotonic()
        self.progress.setValue(0)
        self.update_controls(self.remote_idle)
        self.fill_table()

    def parameters_changed(self,*_):
        if self.loading:
            return
        self.parameters[self.joint.currentText()] = self.current_settings()
        self.prepared=None
        self.save_parameters()
        self.progress.setValue(0)
        self.plot.preview = []
        self.plot.update()
        self.update_controls(self.remote_idle)

    def update_controls(self,remote_idle,busy=None):
        self.remote_idle = remote_idle
        if busy is not None:
            self.controls_busy = busy
        busy = self.controls_busy
        editing = self.active_plan is None and not self.hardware_running
        for w in (self.joint,self.mode,self.target,self.delta,self.duration,self.speed_limit,self.kp,self.kd,
                  self.auto_duration,self.zero_button,self.stand_button,self.import_button,self.reference_gains):
            w.setEnabled(editing and not busy)
        self.table.setEnabled(True)
        position = self.current_position()
        self.had_position = position is not None
        self.start_angle.setEnabled(editing and position is None and not self.remote_connected)
        with QSignalBlocker(self.start_angle):
            if position is not None:
                self.start_angle.setRange(-720,720)
                self.start_angle.setValue(position)
            elif not self.remote_connected:
                self.start_angle.setRange(*self.limits[self.joint.currentText()])
        self.start_label.setText('当前起点（反馈）' if self.remote_connected or position is not None else '预览起点（假设）')
        self.target.setVisible(self.mode.currentIndex()==0)
        self.target_label.setVisible(self.mode.currentIndex()==0)
        self.delta.setVisible(self.mode.currentIndex()==1)
        self.delta_label.setVisible(self.mode.currentIndex()==1)
        self.refresh.setEnabled(remote_idle and not self.demo_mode)
        self.preview_button.setEnabled(editing and not busy)
        self.preview_button.setText('预检 / 预览' if self.hardware_capabilities and not self.demo_mode else '预览轨迹')
        valid = True
        try:
            plan = self.make_plan()
            self.plan_status.setText(f'{plan.start_deg:.2f}° → {plan.target_deg:.2f}°\n五次平滑过渡 · 峰值 {plan.peak_speed_deg_s:.2f} °/s')
            plan_color = QColor('#246846')
        except ValueError as error:
            valid = False
            self.plan_status.setText(str(error))
            plan_color = QColor('#ad4538')
        # A palette change repaints just this label. Dynamic Qt stylesheets
        # repolish the card/layout and caused flashing at the telemetry cadence.
        palette = self.plan_status.palette()
        role = self.plan_status.foregroundRole()
        if palette.color(role) != plan_color:
            palette.setColor(role, plan_color)
            self.plan_status.setPalette(palette)
        prepared=bool(self.prepared and time.monotonic()<self.prepared_until and self.prepared.get('signature')==self.settings_signature())
        real_ready=self.remote_idle and self.remote_connected and self.hardware_capabilities and self.hardware_session.get('ready') and prepared and self.estop_known
        self.jog_button.setEnabled(bool(editing and not busy and valid and not self.estop_latched and (self.demo_mode or real_ready)))
        self.jog_button.setText('运行离线演示' if self.demo_mode else '执行单电机' if self.hardware_capabilities else '执行实机（待联调）')
        self.estop_button.setEnabled(self.demo_mode or self.remote_connected)
        self.reset_button.setEnabled((self.demo_mode and self.estop_latched) or self.remote_connected and not self.hardware_running)
        self.selected_status.setText('实机运行中' if self.hardware_running else '演示运行' if self.active_plan else '演示就绪' if self.demo_mode else '实机反馈可用' if self.hardware_capabilities and position is not None else '反馈可用 · 只读' if position is not None else '等待实机反馈')
        if self.hardware_running or self.active_plan:
            hint = '运行中；可随时点击顶部“急停 / 全部失能”。'
        elif self.demo_mode:
            hint = '先明确复位演示急停。' if self.estop_latched else '离线演示就绪，无硬件动作。'
        elif not self.remote_connected:
            hint = '未连接 Nano；当前只能本地编辑和预览。'
        elif not self.hardware_capabilities:
            hint = '未接入单电机后台；当前仅支持只读反馈。'
        elif not self.estop_known:
            hint = '软件急停状态未确认；等待后台反馈。'
        elif self.estop_latched:
            hint = '软件急停已锁定：先点击顶部“明确复位急停”，再点击预检。'
        elif not valid:
            hint = '当前参数或反馈不满足预检条件，原因见上方。'
        elif not self.hardware_session.get('ready'):
            hint = '等待 18 台电机新鲜失能反馈，暂不能执行。'
        elif not prepared:
            hint = '急停已复位：点击“预检 / 预览”；预检通过后才能执行。'
        else:
            hint = '后台预检已通过：点击“执行单电机”；修改参数后需重新预检。'
        self.execution_hint.setText(hint)
        self.jog_button.setToolTip(hint)

    def set_zero_target(self):
        if self.active_plan is None and not self.hardware_running:
            self.mode.setCurrentIndex(0)
            self.target.setValue(0.)

    def set_reference_gains(self):
        if self.active_plan or self.hardware_running or self.controls_busy:
            return
        settings=MotionSettings.defaults(self.joint.currentText())
        caps=self.hardware_capabilities
        if caps and (settings.kp>caps['max_kp'] or settings.kd>caps['max_kd']):
            self.action_result.setText(f"Nano 当前预算仍为 Kp≤{caps['max_kp']:g} / Kd≤{caps['max_kd']:g}，需先同步后台和配置。")
            return
        self.kp.setValue(settings.kp)
        self.kd.setValue(settings.kd)
        self.prepared=None
        self.action_result.setText(f'已填写旧版参考 Kp {settings.kp:g} / Kd {settings.kd:g}；请重新预检。\n仅编辑参数，尚未下发。')
        self.update_controls(self.remote_idle)

    def select_table_row(self,row,column):
        if self.active_plan is None and not self.hardware_running:
            self.joint.setCurrentIndex(row)
        elif self.active_plan is not None:
            self.table.selectRow(self.names.index(self.active_plan.joint))

    def set_stand_target(self):
        if self.active_plan is None and not self.hardware_running:
            self.mode.setCurrentIndex(0)
            self.target.setValue({'coxa':0.,'femur':-35.,'tibia':110.}[self.joint.currentText().split('_')[1]])

    def fit_duration(self):
        try:
            plan = self.make_plan(False)
            self.duration.setValue(min(180.,math.ceil(plan.minimum_duration_sec*100)/100))
        except ValueError as error:
            self.action_result.setText(str(error))

    def preview_motion(self):
        try:
            plan = self.make_plan()
            self.plot_origin = time.monotonic()
            self.plot.preview = [(i*plan.duration_sec/100,plan.sample(i*plan.duration_sec/100)[0]) for i in range(101)]
            self.plot.trace.clear()
            position = self.current_position()
            if position is not None:
                self.plot.trace.append((0.,position))
            self.plot.update()
            self.action_result.setText(f'仅本地预览 · 目标 {plan.target_deg:.2f}°\n准备 Kp {plan.kp:g} / Kd {plan.kd:g}，尚未下发')
            if not self.demo_mode and self.hardware_capabilities and self.remote_connected:
                self.prepared=None
                if not self.estop_known:
                    self.action_result.setText('仅本地预览，未提交后台预检：软件急停状态尚未确认。')
                elif self.estop_latched:
                    self.action_result.setText('仅本地预览，未提交后台预检：软件急停已锁定。\n先点击顶部“明确复位急停”，然后重新预检。')
                elif not self.hardware_session.get('ready'):
                    self.action_result.setText('仅本地预览，未提交后台预检：等待全部电机失能确认。')
                else:
                    self.request.emit('motor_session_prepare',{'joint':plan.joint,'settings':self.current_settings().to_dict()})
                self.update_controls(self.remote_idle)
        except ValueError as error:
            self.action_result.setText(str(error))

    def set_source(self,index):
        if self.active_plan:
            self.finish_demo('切换数据源，演示已停止')
        self.demo_mode = index==1
        self.prepared=None
        self.hardware_capabilities=None
        self.hardware_running=False
        self.motors = {}
        self.plot.trace.clear()
        self.plot.preview = []
        self.plot.update()
        self.estop_latched = True
        self.estop_known = self.demo_mode
        if self.demo_mode:
            self.motors = {n:{'position_deg':0.,'velocity_rad_s':0.,'torque_nm':None,'feedback_fresh':True,'driver_output_enabled':False} for n in self.names}
            self.last_snapshot = time.monotonic()
            self.status.setText('离线演示 · 所有数据由本机生成，不连接 Nano')
            self.scope.setText('离线演示 / 无硬件 · 起点为全零水平伸直 · 前进端 LR / RR')
            self.scope.setStyleSheet('padding:9px;background:#fff1cf;color:#80571d;border-radius:6px')
            self.estop_status.setText('演示急停已锁定 · 先明确复位，再运行')
        else:
            self.estop_status.setText('实机急停状态未知 · 连接后查询')
            self.scope.setText('电机坐标角度 · 前进端 LR / RR · 无实机连接时可编辑和预览')
            self.scope.setStyleSheet('padding:9px;background:#eaf1f9;color:#244667;border-radius:6px')
            self.status.setText('Nano 未连接 · 参数保留在本机')
        self.action_result.setText('切换数据源已清除旧反馈，不会恢复上一次动作。')
        self.fill_table()
        self.update_controls(self.remote_idle)
        self.demo_changed.emit(self.demo_mode)

    def start_demo(self):
        if not self.demo_mode or self.estop_latched or self.active_plan:
            return
        try:
            plan = self.make_plan()
        except ValueError as error:
            self.action_result.setText(str(error))
            return
        self.preview_motion()
        self.active_plan = plan
        self.run_started = time.monotonic()
        self.motors[plan.joint]['driver_output_enabled'] = True
        self.action_result.setText('离线演示运行中 · 无硬件动作')
        self.log_message.emit(f'离线演示 {plan.joint}：{plan.start_deg:g}° → {plan.target_deg:g}°，Kp={plan.kp:g} Kd={plan.kd:g}')
        self.update_controls(self.remote_idle)

    def execute_motion(self):
        if self.demo_mode:
            self.start_demo()
        elif self.jog_button.isEnabled() and self.prepared:
            # The display is deliberately slower than the live status/heartbeat.
            # Revalidate the latest data at the click, never just the last paint.
            try:
                self.make_plan()
                if (not self.estop_known or self.estop_latched or not self.hardware_session.get('ready')
                        or time.monotonic()>=self.prepared_until
                        or self.prepared.get('signature')!=self.settings_signature()):
                    raise ValueError('反馈或预检状态已改变，请重新预检。')
            except ValueError as error:
                self.prepared=None
                self.action_result.setText(str(error))
                self.update_controls(self.remote_idle)
                return
            token=self.prepared['prepared_id'];self.prepared=None
            self.request.emit('motor_session_start',{'prepared_id':token})

    def show_session_result(self,operation,output):
        result=json.loads(output)
        if operation=='motor_session_prepare':
            plan=result['plan']
            if plan.get('joint')!=self.joint.currentText() or plan.get('position_frame')!='motor':
                raise ValueError('预检回执关节或坐标不匹配')
            expected=self.make_plan()
            if abs(plan['target_deg']-expected.target_deg)>.25 or plan['kp']!=expected.kp or plan['kd']!=expected.kd:
                raise ValueError('预检回执与当前参数不一致')
            self.prepared={'prepared_id':result['prepared_id'],'signature':self.settings_signature()}
            self.prepared_until=time.monotonic()+min(20.,result['expires_in_sec'])
            self.action_result.setText(f"后台预检通过 · {plan['start_deg']:.2f}° → {plan['target_deg']:.2f}°\n等待明确点击执行，20 秒内有效")
        else:
            self.hardware_running=True
            plan=result['plan']
            self.hardware_plan=MotionPlan(**{k:plan[k] for k in MotionPlan.__dataclass_fields__})
            self.hardware_session={'run_id':result['run_id'],'active':True}
            self.run_started=time.monotonic();self.plot_origin=self.run_started
            self.plot.trace.clear();self.plot.update();self.progress.setValue(0)
            self.action_result.setText('单电机会话已接受，等待固件使能确认。')
        self.update_controls(self.remote_idle)

    def finish_demo(self,reason):
        if self.active_plan:
            self.motors[self.active_plan.joint].update(driver_output_enabled=False,velocity_rad_s=0.)
        self.active_plan = None
        self.action_result.setText(reason+' · 仅离线演示')
        self.log_message.emit(reason+' · 离线演示，无硬件')
        self.fill_table()
        self.update_controls(self.remote_idle)

    def stop_motion(self):
        if self.demo_mode:
            self.estop_latched = self.estop_known = True
            self.finish_demo('已停止，演示急停锁定')
            self.estop_status.setText('演示急停已锁定 · 复位不会恢复动作')
        else:
            self.estop_known = False
            self.estop_status.setText('正在请求软件急停 · 尚未确认电机失能')
            self.request.emit('software_estop_stop',None)

    def reset_estop(self):
        if self.demo_mode:
            self.estop_latched = False
            self.estop_known = True
            self.estop_status.setText('演示急停已复位 · 等待明确运行')
            self.update_controls(self.remote_idle)
        else:
            self.request.emit('software_estop_reset',None)

    def show_estop(self,output,error=''):
        if self.demo_mode:
            return
        if error:
            self.estop_known = False
            self.estop_status.setText('软件急停未确认 · '+str(error)[:160])
            return
        state = json.loads(output)
        if state.get('mode')!='software_only' or type(state.get('estop')) is not bool:
            raise ValueError('急停状态回执无效')
        self.estop_known = True
        self.estop_latched = state['estop']
        if self.estop_latched:
            self.prepared = None
        self.estop_status.setText(('软件急停已锁定' if self.estop_latched else '软件急停已复位 · 不自动恢复动作')+'\n电机失能状态须另看固件反馈')
        self.update_controls(self.remote_idle)

    def show_snapshot(self,output,force=True):
        if self.demo_mode:
            return
        report = json.loads(output)
        motors,errors = read_motor_snapshot(output,self.names)
        self.motors = motors
        self.snapshot_errors = errors
        self.read_only = report.get('read_only') is True
        caps=report.get('motion_capabilities')
        if caps and caps.get('backend')=='single_motor_v1' and caps.get('version')==1:
            self.hardware_capabilities=caps
            self.hardware_session=report.get('session',{})
            self.hardware_running=self.hardware_session.get('active') is True
            if self.hardware_session.get('mode') in ('single_leg','whole_body'):
                self.prepared=None;self.hardware_plan=None
            if self.hardware_running and self.hardware_session.get('plan') and self.hardware_session.get('mode') not in ('single_leg','whole_body'):
                plan=self.hardware_session['plan']
                self.hardware_plan=MotionPlan(**{k:plan[k] for k in MotionPlan.__dataclass_fields__})
            self.estop_known=self.hardware_session.get('estop_fresh') is True
            self.estop_latched=self.hardware_session.get('estop') is not False
        self.last_snapshot = time.monotonic()
        state = (bool(self.hardware_capabilities),self.hardware_running,self.estop_known,self.estop_latched,
                 self.hardware_session.get('phase'),self.hardware_session.get('ready'),self.hardware_session.get('disable_confirmed'))
        if force or state!=self.rendered_state or self.last_snapshot-self.last_render>=DISPLAY_INTERVAL_SEC:
            self.rendered_state = state
            self.render_snapshot()
            return True
        return False

    def render_snapshot(self):
        self.last_render = time.monotonic()
        caps = self.hardware_capabilities
        if caps:
            actual_limit=caps.get('actual_velocity_limit_rad_s')
            protection=f"实际超速保护 ±{math.degrees(actual_limit):.2f}°/s" if finite(actual_limit) else '实际超速阈值未报告（旧后台）'
            self.backend_note.setText(f"数据显示 2 次/秒 · Kp≤{caps['max_kp']:g} / Kd≤{caps['max_kd']:g}\n参考速度≤{math.degrees(caps['max_velocity_rad_s']):.2f}°/s，{protection}\n力矩预算 ±{caps['max_effort_nm']:g} N·m。")
        live = sum(m['feedback_fresh'] for m in self.motors.values())
        self.status.setText(f"{'单电机实机后台' if caps else '实机只读'} · {live}/{len(self.names)} 关节反馈新鲜 · 显示 2 次/秒 · {datetime.now():%H:%M:%S}"+(' · '+' / '.join(map(str,self.snapshot_errors.values()))[:120] if self.snapshot_errors else ''))
        if self.hardware_capabilities:
            s=self.hardware_session
            if self.hardware_running:
                phases={'priming':'零增益准备','enabling':'等待使能确认','ramping':'增益平滑接入','moving':'运动中','settling':'终点到位检查','holding':'整机站立保持','stopping':'失能确认中'}
                self.action_result.setText(phases.get(s.get('phase'),s.get('phase',''))+' · '+str((s.get('leg','').upper()+' 单腿') if s.get('mode')=='single_leg' else s.get('joint') or '全部电机'))
                if s.get('duration_sec'):
                    self.progress.setValue(min(1000,round(s['elapsed_sec']/s['duration_sec']*1000)))
            elif s.get('result') and not self.prepared:
                result=s['result'];passed=result.get('passed') is True and s.get('disable_confirmed') is True
                self.action_result.setText(('到位并确认全部失能' if passed else '会话已停止：'+stop_description(s))+'\n'+('18 台失能已确认' if s.get('disable_confirmed') else '失能尚未确认'))
                failure=(s.get('run_id'),s.get('reason'))
                if not passed and failure[0] and failure!=self.last_displayed_failure:
                    self.last_displayed_failure=failure
                    self.parameter_scroll.ensureWidgetVisible(self.action_result,0,16)
            self.estop_status.setText(('软件急停锁定' if self.estop_latched else '软件急停已复位 · 不自动运动')+'\n'+('18 台失能已确认' if s.get('disable_confirmed') else '电机失能状态未确认 / 会话运行中'))
        position = self.current_position()
        if position is not None:
            if self.hardware_capabilities and self.hardware_running:
                self.plot.trace.append((self.hardware_session.get('elapsed_sec',0.),position))
                self.plot.update()
            elif not self.plot.preview and (not caps or not self.hardware_session.get('run_id')):
                self.plot.trace.append((time.monotonic()-self.plot_origin,position))
                self.plot.update()
        self.fill_table()
        self.update_controls(self.remote_idle)

    def fill_table(self):
        age = time.monotonic()-self.last_snapshot
        for row,name in enumerate(self.names):
            motor = self.motors.get(name,{})
            fresh = motor.get('feedback_fresh') and (self.demo_mode or age<=2.)
            can = motor.get('can_health') or {}
            command = confirmed_command(motor,age) if fresh and not self.demo_mode else None
            if self.demo_mode and motor:
                active = self.active_plan and self.active_plan.joint==name
                command = {'target_deg':self.active_plan.target_deg,'kp':self.active_plan.kp,'kd':self.active_plan.kd} if active else None
            def value(key):
                return f'{motor[key]:.3f}' if fresh and finite(motor.get(key)) else '—'
            enabled = motor.get('driver_output_enabled')
            status = ('演示运行' if enabled else '演示空闲') if self.demo_mode and motor else FIRMWARE_STATES.get((motor.get('firmware') or {}).get('state'),'—') if fresh else '—'
            command_values = (f"{command['target_deg']:.2f}",f"{command['kp']:g}",f"{command['kd']:g}") if command else ('—','—','—')
            cells = ('演示' if self.demo_mode and motor else CAN_STATES.get(can.get('status'),'—') if fresh else '过期' if motor else '—',value('position_deg'),*command_values,value('velocity_rad_s'),value('torque_nm'),status,
                     '—' if self.demo_mode or not can else f"{can['feedback_age_ms']:.1f}" if can.get('feedback_age_ms') is not None else '—')
            for column,text in enumerate(cells,1):
                self.table.item(row,column).setText(text)
            active = self.active_plan is not None and self.active_plan.joint==name or self.hardware_running and self.hardware_session.get('joint')==name
            for column in range(10):
                self.table.item(row,column).setData(Qt.ItemDataRole.BackgroundRole,QColor('#e1effb') if active else None)
            self.table.item(row,1).setForeground(QColor('#9b6c24' if self.demo_mode else '#20704b' if fresh else '#ac4d21'))
        row = self.names.index(self.joint.currentText())
        self.telemetry.setText(f"{'演示角' if self.demo_mode else '当前角'} {self.table.item(row,2).text()}° · 目标 {self.table.item(row,3).text()}° · {'演示下发' if self.demo_mode else '下发'} Kp {self.table.item(row,4).text()} / Kd {self.table.item(row,5).text()}")

    def tick(self):
        repaint = time.monotonic()-self.last_render>=DISPLAY_INTERVAL_SEC
        if self.demo_mode and self.active_plan:
            elapsed = time.monotonic()-self.run_started
            plan = self.active_plan
            position,velocity = plan.sample(elapsed)
            self.motors[plan.joint].update(position_deg=position,velocity_rad_s=math.radians(velocity))
            self.plot.trace.append((min(elapsed,plan.duration_sec),position))
            self.plot.update()
            self.progress.setValue(min(1000,round(elapsed/plan.duration_sec*1000)))
            if elapsed>=plan.duration_sec:
                self.finish_demo(f'演示结束，终点 {plan.target_deg:.2f}°')
            repaint = True
        if self.prepared and time.monotonic()>self.prepared_until:
            self.prepared=None
            self.action_result.setText('后台预检已过期，请重新预检。')
            self.update_controls(self.remote_idle)
        stale = not self.demo_mode and time.monotonic()-self.last_snapshot>2. and self.had_position
        if repaint or stale:
            if self.remote_connected and self.motors:
                self.render_snapshot()
            else:
                self.last_render = time.monotonic()
                if (self.current_position() is not None) != self.had_position:
                    self.update_controls(self.remote_idle)
                self.fill_table()

    def invalidate_preview(self):
        self.plot.preview = []
        self.plot.update()

    def clear_feedback(self,message):
        if self.demo_mode:
            return
        self.motors = {}
        self.prepared=None;self.hardware_running=False;self.hardware_capabilities=None;self.hardware_session={};self.hardware_plan=None
        self.last_snapshot = 0.
        self.rendered_state = None
        self.last_render = float('-inf')
        self.estop_known = False
        self.status.setText(message)
        self.fill_table()
        self.update_controls(False)

    def parameter_document(self):
        return {'schema_version':1,'position_frame':'motor','forward_end':'LR_RR','parameters':{n:p.to_dict() for n,p in self.parameters.items()}}

    def apply_parameter_document(self,document):
        if not isinstance(document,dict) or document.get('schema_version')!=1 or document.get('position_frame')!='motor' or document.get('forward_end')!='LR_RR' or not isinstance(document.get('parameters'),dict) or set(document['parameters'])!=set(self.names):
            raise ValueError('参数文件坐标或关节列表不匹配')
        parameters = {n:MotionSettings.from_dict(v) for n,v in document['parameters'].items()}
        for name,settings in parameters.items():
            MotionPlan.create(name,settings,self.limits,enforce_speed=False)
        self.parameters = parameters

    def save_parameters(self):
        if not self.settings_path:
            return
        try:
            self.settings_path.parent.mkdir(parents=True,exist_ok=True)
            temporary = self.settings_path.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.parameter_document(),ensure_ascii=False,indent=2),encoding='utf-8')
            temporary.replace(self.settings_path)
        except OSError as error:
            self.action_result.setText('本机参数保存失败：'+str(error))

    def load_parameters(self):
        if self.settings_path and self.settings_path.is_file():
            try:
                self.apply_parameter_document(json.loads(self.settings_path.read_text(encoding='utf-8')))
            except (OSError,ValueError,TypeError,KeyError) as error:
                self.action_result.setText('参数文件未加载，保留默认值：'+str(error))

    def export_parameters(self):
        path,_ = QFileDialog.getSaveFileName(self,'导出本机运动参数','motor-parameters.json','JSON (*.json)')
        if path:
            try:
                Path(path).write_text(json.dumps(self.parameter_document(),ensure_ascii=False,indent=2),encoding='utf-8')
                self.action_result.setText('参数已导出；没有发送运动命令。')
            except OSError as error:
                self.action_result.setText(str(error))

    def import_parameters(self):
        if self.active_plan:
            return
        path,_ = QFileDialog.getOpenFileName(self,'导入本机运动参数','','JSON (*.json)')
        if path:
            try:
                self.apply_parameter_document(json.loads(Path(path).read_text(encoding='utf-8')))
                self.load_selection()
                self.save_parameters()
                self.action_result.setText('参数已导入；等待明确预览或运行。')
            except (OSError,ValueError,TypeError,KeyError) as error:
                self.action_result.setText('参数未导入：'+str(error))
