"""Desktop console for Jetson motor tests and ROS dry-run."""

import argparse
import json
import math
from datetime import datetime
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

from PySide6.QtCore import QObject, QThread, QTimer, Qt, Signal, Slot
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QFormLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QLineEdit, QMainWindow, QPlainTextEdit, QPushButton,
    QSplitter, QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget,
)

from jetson_ssh import JetsonClient, MOTOR_OPERATIONS, ESTOP_OPERATIONS, SESSION_OPERATIONS
from motor_panel import MotorPanel
from leg_panel import LegPanel
from body_panel import BodyPanel


ROOT = Path(__file__).resolve().parents[2]
POLL_MS = 4000
MOTOR_IDLE_POLL_MS = 500
MOTOR_ACTIVE_POLL_MS = 100  # The active session has a 500 ms safety lease.
SNAPSHOT_OPERATIONS = frozenset(("motor_snapshot", "snapshot"))
CONTROLLERS = ("joint_state_broadcaster", "motor_command_controller")
JOINT_FIELDS = ("position_rad", "velocity_rad_s", "effort_nm")
CONTAINER_STATES = {
    "missing": "未启动", "created": "已创建", "running": "运行中",
    "paused": "已暂停", "restarting": "正在重启", "removing": "正在移除",
    "exited": "已退出", "dead": "异常退出",
}
OPERATION_NAMES = {
    "body_session_preview":"整机参考预览", "body_session_prepare":"整机实机预检", "body_session_start":"执行整机动作",
    "leg_session_preview": "单腿参考 IK 预览", "leg_session_prepare": "单腿实机 IK 预检",
    "leg_session_start": "执行单腿轨迹",
    "connect": "连接", "disconnect": "断开", "start": "启动 dry-run",
    "stop": "停止 dry-run", "snapshot": "读取状态", "logs": "查看容器日志",
    "motor_snapshot": "读取实机反馈", "motor_preview": "只读点动预检",
    "motor_jog": "执行单电机点动", "motor_enable": "使能电机", "motor_disable": "失能电机",
    "software_estop_stop": "软件急停 / 全部失能", "software_estop_reset": "明确复位软件急停",
    "software_estop_status": "查询软件急停",
    "motor_session_prepare": "单电机只读预检", "motor_session_start": "执行单电机轨迹",
}


def joint_names():
    description = ROOT / "ros2_ws/src/hexapod_description/urdf/hexapod.ros2_control.xacro"
    joints = ET.parse(description).findall(".//{http://www.ros.org/wiki/xacro}hexapod_control_joint")
    names = [joint.attrib["name"] for joint in joints]
    if len(names) != 18 or len(set(names)) != 18:
        raise RuntimeError("机器人描述未定义 18 个唯一关节。")
    return names


def read_snapshot(raw, expected_names):
    snapshot = json.loads(raw)
    if not isinstance(snapshot, dict) or snapshot.get("backend") != "dry_run":
        raise ValueError("远程数据源与 dry-run 界面不符。")
    state = snapshot.get("container_state")
    ready = snapshot.get("ready")
    controllers = snapshot.get("controllers")
    joints = snapshot.get("joints")
    error = snapshot.get("error")
    if (not isinstance(state, str) or not isinstance(ready, bool)
            or not isinstance(controllers, dict) or not isinstance(joints, list)
            or (error is not None and not isinstance(error, str))):
        raise ValueError("远程状态字段不完整。")
    if state not in CONTAINER_STATES:
        raise ValueError(f"未识别的容器状态 {state}")
    positions = {}
    if ready and not error:
        if state != "running" or any(controllers.get(name) != "active" for name in CONTROLLERS):
            raise ValueError("远程就绪状态与控制器状态不一致。")
        for joint in joints:
            if not isinstance(joint, dict):
                raise ValueError("关节数据格式不完整。")
            name = joint.get("name")
            values = [joint.get(field) for field in JOINT_FIELDS]
            if (not isinstance(name, str) or name in positions or
                    any(type(value) not in (float, int) or not math.isfinite(value) for value in values)):
                raise ValueError("关节数据缺失、重复或包含无效数值。")
            positions[name] = values
        if set(positions) != set(expected_names):
            raise ValueError("远程关节名与项目描述不一致。")
    return state, controllers, positions, error


class SshWorker(QObject):
    result = Signal(str, str, str, bool)

    def __init__(self, client_factory=JetsonClient):
        super().__init__()
        self.client = client_factory()

    @Slot(str, object)
    def execute(self, operation, settings):
        try:
            if operation == "connect":
                self.client.connect(*settings)
                output = ""
            elif operation == "disconnect":
                self.client.close()
                output = ""
            else:
                output = self.client.run(operation) if settings is None else self.client.run(operation, settings)
        except Exception as error:
            self.result.emit(operation, "", str(error) or type(error).__name__, self.client.connected)
        else:
            self.result.emit(operation, output, "", self.client.connected)


class Desktop(QMainWindow):
    request = Signal(str, object)
    priority_request = Signal(str, object)

    def __init__(self, worker=None, log_directory=None, priority_worker=None):
        super().__init__()
        self.names = joint_names()
        self.connected = False
        self.pending = None
        self.deferred_request = None
        self.container_state = None
        self.snapshot_error = None
        self.motor_error = None
        self.closing = False
        self.estop_pending = None
        self.stop_revision = 0
        self.regular_estop_revision = 0
        self.stop_again = False
        now = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        log_directory = log_directory or ROOT / "logs/deployment/desktop"
        log_directory.mkdir(parents=True, exist_ok=True)
        self.log_path = log_directory / f"session_{now}.log"
        self.parameter_path = log_directory / "motor-parameters.json"
        self.build_ui()

        self.thread = QThread(self)
        self.worker = worker or SshWorker()
        self.worker.moveToThread(self.thread)
        self.request.connect(self.worker.execute)
        self.worker.result.connect(self.finished_request)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.finished.connect(self.close)
        self.thread.start()
        # Urgent stop opens a separate SSH channel and never queues behind snapshots.
        # The transport is shared; no second login or retained password is needed.
        self.priority_thread = QThread(self)
        self.priority_worker = priority_worker or SshWorker(client_factory=lambda: self.worker.client)
        self.priority_worker.moveToThread(self.priority_thread)
        self.priority_request.connect(self.priority_worker.execute)
        self.priority_worker.result.connect(self.finished_estop)
        self.priority_thread.finished.connect(self.priority_worker.deleteLater)
        self.priority_thread.finished.connect(self.close)
        self.priority_thread.start()
        self.poll = QTimer(self, interval=POLL_MS, singleShot=True)
        self.poll.timeout.connect(self.refresh_active_tab)
        self.tabs.currentChanged.connect(self.tab_changed)
        self.motor_panel.demo_changed.connect(self.demo_changed)
        self.motor_panel.log_message.connect(self.append_log)
        self.append_log("界面已启动")
        self.update_buttons()

    def build_ui(self):
        self.setWindowTitle("六足机器人 · 电机调试与参数预览 · 足端坐标 v2")
        available = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1440, available.width() - 24), min(940, available.height() - 32))
        self.setMinimumSize(1000, 680)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(20, 16, 20, 14)
        layout.setSpacing(12)
        self.setCentralWidget(content)

        title = QLabel("六足机器人控制台")
        title.setStyleSheet("font-size: 24px; font-weight: 650; color: #17304a")
        layout.addWidget(title)
        connection = QHBoxLayout()
        self.host = QLineEdit("192.168.31.85")
        self.username = QLineEdit("robot")
        self.password = QLineEdit()
        self.password.setEchoMode(QLineEdit.EchoMode.Password)
        self.password.setPlaceholderText("密码或使用本机 SSH 密钥")
        self.password.returnPressed.connect(self.connect_clicked)
        for label, field, stretch in (("主机", self.host, 2), ("用户", self.username, 1),
                                      ("密码", self.password, 2)):
            connection.addWidget(QLabel(label))
            connection.addWidget(field, stretch)
        self.connect_button = QPushButton("连接")
        self.connect_button.clicked.connect(self.connect_clicked)
        self.disconnect_button = QPushButton("断开")
        self.disconnect_button.clicked.connect(lambda: self.dispatch("disconnect"))
        connection.addWidget(self.connect_button)
        connection.addWidget(self.disconnect_button)
        self.connection_status = QLabel("SSH 未连接")
        self.connection_status.setMinimumWidth(72)
        connection.addWidget(self.connection_status)
        layout.addLayout(connection)

        self.tabs = QTabWidget()
        self.motor_panel = MotorPanel(self.names, settings_path=self.parameter_path)
        self.motor_panel.request.connect(self.dispatch)
        self.tabs.addTab(self.motor_panel, "电机调试 / 离线预览")
        self.dryrun_panel = QWidget()
        dryrun_layout = QVBoxLayout(self.dryrun_panel)
        dryrun_layout.setContentsMargins(8, 10, 8, 0)
        dryrun_layout.setSpacing(10)
        self.tabs.addTab(self.dryrun_panel, "ROS Dry-run")
        self.leg_panel = LegPanel(self.names)
        self.leg_panel.request.connect(self.dispatch)
        self.tabs.addTab(self.leg_panel, "单腿 IK 联动")
        self.body_panel=BodyPanel(self.names)
        self.body_panel.request.connect(self.dispatch)
        self.tabs.addTab(self.body_panel,"整机站立 / 行走")
        layout.addWidget(self.tabs, 1)

        scope = QLabel("DRY-RUN · ROS 关节命令回显")
        scope.setStyleSheet("padding: 8px; background: #dceaf7; color: #163b63; border-radius: 4px")
        dryrun_layout.addWidget(scope)
        operations = QHBoxLayout()
        self.buttons = {}
        for operation, label in (("start", "启动 dry-run"), ("stop", "停止 dry-run"),
                                 ("snapshot", "刷新状态"), ("logs", "查看容器日志")):
            button = QPushButton(label)
            button.clicked.connect(lambda _checked=False, op=operation: self.dispatch(op))
            operations.addWidget(button)
            self.buttons[operation] = button
        operations.addStretch()
        dryrun_layout.addLayout(operations)

        self.status = QLabel("未连接")
        self.status.setTextFormat(Qt.TextFormat.PlainText)
        self.status.setWordWrap(True)
        self.status.setStyleSheet("padding: 7px; font-weight: 600; background: #eef2f6")
        dryrun_layout.addWidget(self.status)

        split = QSplitter()
        table_box = QGroupBox("18 关节 · 回显快照")
        table_layout = QVBoxLayout(table_box)
        self.table = QTableWidget(18, 4)
        self.table.setHorizontalHeaderLabels(["关节", "位置 (rad)", "速度 (rad/s)", "力矩 (N·m)"])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(20)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        for row, name in enumerate(self.names):
            self.table.setItem(row, 0, QTableWidgetItem(name))
            for column in range(1, 4):
                self.table.setItem(row, column, QTableWidgetItem("—"))
        table_layout.addWidget(self.table)
        split.addWidget(table_box)

        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(8, 0, 0, 0)
        controller_box = QGroupBox("控制器状态")
        controller_form = QFormLayout(controller_box)
        self.controller_labels = {}
        for name in CONTROLLERS:
            label = QLabel("—")
            label.setTextFormat(Qt.TextFormat.PlainText)
            controller_form.addRow(name, label)
            self.controller_labels[name] = label
        side_layout.addWidget(controller_box)
        log_box = QGroupBox("会话与容器日志")
        log_layout = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        log_layout.addWidget(self.log)
        side_layout.addWidget(log_box, 1)
        split.addWidget(side)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        dryrun_layout.addWidget(split, 1)
        log_label = QLabel(f"本机会话日志  {self.log_path}")
        log_label.setWordWrap(True)
        layout.addWidget(log_label)

    def append_log(self, message):
        entry = f"[{datetime.now().astimezone().isoformat(timespec='seconds')}] {message}"
        self.log.appendPlainText(entry)
        try:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(entry + "\n")
        except OSError as error:
            self.log.appendPlainText(f"本机会话日志写入失败  {error}")

    def set_rows(self, positions=None, controllers=None):
        positions = positions or {}
        controllers = controllers or {}
        for row, name in enumerate(self.names):
            values = positions.get(name)
            for index in range(3):
                self.table.item(row, index + 1).setText(f"{values[index]:.4f}" if values else "—")
        for name, label in self.controller_labels.items():
            label.setText(str(controllers.get(name, "—")))

    def update_buttons(self, refresh_display=True):
        # Background reads must not toggle every control twice per poll. An
        # explicit click during a read is retained until that read completes.
        idle = (self.pending is None or self.pending in SNAPSHOT_OPERATIONS) and (
            not self.closing and self.deferred_request is None)
        self.connect_button.setEnabled(idle and not self.connected and not self.motor_panel.demo_mode)
        self.disconnect_button.setEnabled(idle and self.connected)
        for field in (self.host, self.username, self.password):
            field.setEnabled(idle and not self.connected)
        remote_idle = idle and self.connected
        self.connection_status.setText("SSH 已连接" if self.connected else "SSH 未连接")
        if self.motor_panel.demo_mode:
            self.connection_status.setText("离线演示 · 不连接硬件")
        self.motor_panel.remote_connected = self.connected
        self.motor_panel.source.setEnabled(idle and not self.connected)
        motor_busy = self.pending in SESSION_OPERATIONS or self.deferred_request is not None
        if refresh_display:
            self.motor_panel.update_controls(remote_idle, busy=motor_busy)
            self.leg_panel.update_controls(self.connected, remote_idle, busy=motor_busy)
            self.body_panel.update_controls(self.connected, remote_idle, busy=motor_busy)
        self.tabs.setTabEnabled(1,not self.motor_panel.hardware_running)
        if self.estop_pending or not idle:
            self.motor_panel.reset_button.setEnabled(False)
            self.leg_panel.reset.setEnabled(False)
            self.body_panel.reset.setEnabled(False)
        self.buttons["snapshot"].setEnabled(remote_idle)
        self.buttons["start"].setEnabled(remote_idle and self.container_state == "missing")
        has_container = self.container_state not in (None, "missing")
        for operation in ("stop", "logs"):
            self.buttons[operation].setEnabled(remote_idle and has_container)

    def refresh_active_tab(self):
        if self.connected and not self.motor_panel.demo_mode:
            operation = "motor_snapshot" if self.tabs.currentWidget() in (self.motor_panel,self.leg_panel,self.body_panel) else "snapshot"
            self.dispatch(operation)

    def tab_changed(self, _index):
        self.motor_panel.invalidate_preview()
        self.leg_panel.prepared=None
        self.body_panel.prepared=None
        self.refresh_active_tab()

    def demo_changed(self, enabled):
        if enabled:
            self.poll.stop()
            self.tabs.setCurrentWidget(self.motor_panel)
        self.update_buttons()

    def dispatch_estop(self, operation):
        if self.motor_panel.demo_mode or not self.connected:
            self.motor_panel.show_estop("", "未连接实机急停服务")
            return
        if operation != "software_estop_stop":
            if self.defer_during_snapshot(operation, None):
                return
            if self.pending is not None or self.estop_pending is not None:
                self.motor_panel.estop_status.setText("等待当前请求结束后再查询或复位；急停仍可优先请求。")
                return
            self.pending = operation
            self.regular_estop_revision = self.stop_revision
            self.poll.stop()
            self.update_buttons()
            self.request.emit(operation, None)
            return
        if self.estop_pending is not None:
            self.motor_panel.estop_status.setText("正在等待急停服务回执；尚未确认电机失能。")
            return
        self.leg_panel.prepared=None
        self.body_panel.prepared=None
        self.leg_panel.estop_known=False
        self.stop_revision += 1
        self.deferred_request = None
        self.estop_pending = operation
        self.append_log(OPERATION_NAMES[operation])
        self.update_buttons()
        self.priority_request.emit(operation, None)

    @Slot(str, str, str, bool)
    def finished_estop(self, operation, output, error, connected):
        self.estop_pending = None
        if not connected:
            self.connected = False
            self.motor_panel.clear_feedback("SSH 未连接；急停和电机状态未知。")
        try:
            self.motor_panel.show_estop(output, error)
        except (ValueError, TypeError, KeyError) as exc:
            error = str(exc)
            self.motor_panel.show_estop("", error)
        self.append_log(f"{OPERATION_NAMES[operation]}：" + (error or self.motor_panel.estop_status.text()))
        self.update_buttons()
        if self.closing:
            self.priority_thread.quit()
            if self.pending is None and self.thread.isRunning():
                self.dispatch("disconnect")
        elif self.stop_again:
            self.stop_again = False
            self.dispatch_estop("software_estop_stop")

    def connect_clicked(self):
        if self.motor_panel.demo_mode:
            self.motor_panel.action_result.setText("先切回实机反馈模式，再连接 Nano。")
            return
        host = self.host.text().strip()
        username = self.username.text().strip()
        if (not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]*", host)
                or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", username)):
            self.status.setText("请输入有效的 SSH 主机地址和用户名。")
            self.motor_panel.status.setText(self.status.text())
            return
        password = self.password.text()
        self.password.clear()
        self.dispatch("connect", (host, username, password))

    def session_panel(self, operation):
        return self.body_panel if operation.startswith("body_") else self.leg_panel if operation.startswith("leg_") else self.motor_panel

    def dispatch(self, operation, settings=None):
        if operation in ESTOP_OPERATIONS:
            self.dispatch_estop(operation)
            return
        if operation in MOTOR_OPERATIONS and operation != "motor_snapshot":
            self.motor_panel.action_result.setText("旧点动入口已停用；大角度运动后端待 Nano 重连后联调。")
            return
        if self.pending is not None:
            self.defer_during_snapshot(operation, settings)
            return
        self.poll.stop()
        self.pending = operation
        if operation in SESSION_OPERATIONS:
            panel=self.session_panel(operation)
            self.append_log(OPERATION_NAMES[operation])
            panel.action_result.setText("正在"+OPERATION_NAMES[operation]+"…")
        elif operation not in SNAPSHOT_OPERATIONS:
            self.append_log(OPERATION_NAMES[operation])
            self.status.setText(f"正在{OPERATION_NAMES[operation]}…")
            if operation in ("connect", "disconnect", "start", "stop"):
                self.set_rows()
        # Background reads retain the last telemetry/status until fresh data arrives.
        self.update_buttons(refresh_display=operation not in SNAPSHOT_OPERATIONS)
        self.request.emit(operation, settings)

    def defer_during_snapshot(self, operation, settings):
        if self.pending not in SNAPSHOT_OPERATIONS or operation in SNAPSHOT_OPERATIONS:
            return False
        if self.deferred_request is None and not self.closing:
            self.deferred_request = (operation, settings, self.session_panel(operation).settings_signature(), self.stop_revision)
            self.update_buttons()
        return True

    def dispatch_deferred(self):
        queued, self.deferred_request = self.deferred_request, None
        if queued is None:
            return
        operation, settings, signature, revision = queued
        self.update_buttons()
        if self.closing or not self.connected:
            return
        if revision != self.stop_revision or self.estop_pending is not None:
            return
        if operation in SESSION_OPERATIONS:
            panel=self.session_panel(operation)
            if signature != panel.settings_signature():
                panel.action_result.setText("参数已改变，请重新预检。")
                return
            if operation in ("motor_session_start","leg_session_start","body_session_start") and (
                    not panel.estop_known or panel.estop_latched
                    or not (panel.hardware_session if panel is self.motor_panel else panel.session).get("ready")
                    or panel.current_position() is None):
                panel.action_result.setText("反馈或会话状态已改变，请重新预检。")
                return
        self.dispatch(operation, settings)

    @Slot(str, str, str, bool)
    def finished_request(self, operation, output, error, connected):
        self.pending = None
        self.connected = connected
        if self.closing:
            self.deferred_request = None
            if operation == "disconnect":
                self.thread.quit()
            elif self.estop_pending is None:
                self.dispatch("disconnect")
            return

        if operation != "disconnect" and not connected and not error:
            error = "SSH 会话已断开，请重新连接。"
        if not connected:
            self.motor_panel.clear_feedback("SSH 未连接。")
            self.leg_panel.clear_feedback("SSH 未连接。")
            self.body_panel.clear_feedback("SSH 未连接。")
        if operation in SESSION_OPERATIONS:
            panel=self.session_panel(operation)
            try:
                if error:raise ValueError(error)
                panel.show_session_result(operation,output)
            except (ValueError,TypeError,KeyError) as exc:
                panel.prepared=None
                panel.action_result.setText("会话请求未完成："+str(exc))
                self.append_log("会话请求失败："+str(exc))
            self.update_buttons()
            self.refresh_active_tab()
            return
        if operation in ESTOP_OPERATIONS:
            if self.regular_estop_revision == self.stop_revision:
                try:
                    self.motor_panel.show_estop(output, error)
                except (ValueError, TypeError, KeyError) as exc:
                    error = str(exc)
                    self.motor_panel.show_estop("", error)
                self.append_log(f"{OPERATION_NAMES[operation]}：" + (error or self.motor_panel.estop_status.text()))
            elif operation == "software_estop_reset":
                # A newer stop wins even if an older reset finishes out of order.
                if self.estop_pending is None:
                    self.dispatch_estop("software_estop_stop")
                else:
                    self.stop_again = True
            self.update_buttons()
            if self.connected:
                self.refresh_active_tab()
            return
        if operation in MOTOR_OPERATIONS:
            self.finish_motor_request(operation, output, error)
            return
        if operation == "snapshot" and not error:
            try:
                self.show_snapshot(output)
            except (ValueError, TypeError, OverflowError) as exc:
                error = f"状态读取失败  {exc}"
        if error:
            if operation != "snapshot" or error != self.snapshot_error:
                self.append_log(f"{OPERATION_NAMES[operation]}失败  {error}")
            self.snapshot_error = error
            self.container_state = None
            self.set_rows()
            brief = " ".join(error.split())[:180]
            self.status.setText(f"{'状态不可用' if connected else 'SSH 未连接'}  ·  {brief}")
            if operation == "connect":
                self.motor_panel.status.setText(self.status.text())
        elif operation == "disconnect":
            self.container_state = None
            self.snapshot_error = None
            self.set_rows()
            self.status.setText("已断开 SSH")
            self.append_log("SSH 已断开")
        elif operation in ("connect", "start", "stop", "logs"):
            self.append_log(output or f"{OPERATION_NAMES[operation]}完成")
            if operation == "connect":
                self.dispatch_estop("software_estop_status")
            self.refresh_active_tab()
            return

        self.update_buttons()
        self.dispatch_deferred()
        if connected:
            if self.pending is None:
                self.poll.start()

    def finish_motor_request(self, operation, output, error):
        rendered = False
        if not error:
            try:
                if operation == "motor_snapshot":
                    rendered = self.motor_panel.show_snapshot(output, force=False)
                    self.leg_panel.show_snapshot(output, force=rendered)
                    self.body_panel.show_snapshot(output, force=rendered)
                else:
                    raise ValueError("旧运动入口未启用")
            except (KeyError, ValueError, TypeError, OverflowError) as exc:
                error = f"返回数据无效  {exc}"
        if error:
            brief = " ".join(error.split())[:180]
            if operation != "motor_snapshot" or error != self.motor_error:
                self.append_log(f"{OPERATION_NAMES[operation]}失败  {error}")
            if operation == "motor_snapshot":
                self.motor_panel.clear_feedback(f"反馈不可用  ·  {brief}")
                self.leg_panel.clear_feedback(f"反馈不可用 · {brief}")
                self.body_panel.clear_feedback(f"反馈不可用 · {brief}")
            else:
                self.motor_panel.action_result.setText(f"{OPERATION_NAMES[operation]}未确认  ·  {brief}")
        if operation == "motor_snapshot":
            self.motor_error = error
        if operation in ("motor_jog", "motor_enable", "motor_disable") and self.connected:
            self.refresh_active_tab()
            return
        self.update_buttons(refresh_display=rendered or bool(error) or self.deferred_request is not None)
        self.dispatch_deferred()
        if self.connected:
            if self.pending is None:
                self.poll.start(self.motor_poll_interval())

    def motor_poll_interval(self):
        if self.motor_panel.hardware_capabilities:
            return MOTOR_ACTIVE_POLL_MS if self.motor_panel.hardware_running else MOTOR_IDLE_POLL_MS
        return 1000 if self.motor_panel.read_only else POLL_MS

    def show_snapshot(self, output):
        state, controllers, positions, error = read_snapshot(output, self.names)
        if state != self.container_state:
            self.append_log(f"容器{CONTAINER_STATES[state]}")
        self.container_state = state
        self.set_rows(positions, controllers)
        detail = " ".join(error.split())[:180] if error else (
            "已读取 18 关节" if positions else "等待 dry-run 数据"
        )
        self.status.setText(
            f"SSH 已连接  ·  容器{CONTAINER_STATES[state]}  ·  {detail}"
            f"  ·  {datetime.now().astimezone().strftime('%H:%M:%S')}"
        )
        if error and error != self.snapshot_error:
            self.append_log(f"状态异常  {error}")
        if not error and self.snapshot_error:
            self.append_log("状态查询恢复")
        self.snapshot_error = error

    def closeEvent(self, event):
        if not self.thread.isRunning() and not self.priority_thread.isRunning():
            event.accept()
            return
        event.ignore()
        self.closing = True
        self.poll.stop()
        if self.motor_panel.active_plan or self.motor_panel.hardware_running or self.leg_panel.session.get('active') or self.body_panel.session.get('active'):
            self.motor_panel.stop_motion()
        self.motor_panel.timer.stop()
        self.leg_panel.timer.stop()
        self.update_buttons()
        if self.estop_pending is None:
            self.priority_thread.quit()
        if self.pending is None and self.estop_pending is None and self.thread.isRunning():
            self.dispatch("disconnect")
        else:
            self.status.setText("正在关闭，等待当前 SSH 请求结束。")


def configure_app(app):
    app.setStyle("Fusion")
    app.setStyleSheet("""
        QMainWindow { background: #f3f6fa; }
        QTabWidget::pane { background: white; border: 1px solid #d8e2ed; }
        QTableWidget { background: white; alternate-background-color: #f4f7fb;
            gridline-color: #dbe3ed; selection-background-color: #d9eafa;
            selection-color: #153f65; }
        QHeaderView::section { background: #edf2f8; color: #29425e; border: none;
            border-bottom: 1px solid #d8e2ed; padding: 3px; }
        QScrollArea { border: 1px solid #d8e2ed; background: white; }
        QPushButton { min-height: 23px; padding-left: 7px; padding-right: 7px; }
        QProgressBar { border: 1px solid #ccd8e6; border-radius: 3px; text-align: center; }
        QProgressBar::chunk { background: #438bc4; }
    """)


def main():
    parser = argparse.ArgumentParser(description="六足机器人电机调试界面")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="离线演示，不连接 Nano")
    mode.add_argument("--single-leg", action="store_true", help="直接打开单腿 IK 与实时足端坐标页")
    mode.add_argument("--whole-body",action="store_true",help="直接打开整机站立 / 行走控制页")
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    configure_app(app)
    window = Desktop()
    if args.demo:
        window.motor_panel.source.setCurrentIndex(1)
    elif args.single_leg:
        window.tabs.setCurrentWidget(window.leg_panel)
    elif args.whole_body:
        window.tabs.setCurrentWidget(window.body_panel)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
