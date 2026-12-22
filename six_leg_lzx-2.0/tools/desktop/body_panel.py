"""Explicit whole-body preview, standing and finite wave-gait session controls."""
import json
import time
from PySide6.QtCore import Signal,QSignalBlocker
from PySide6.QtWidgets import QWidget,QVBoxLayout,QHBoxLayout,QFormLayout,QComboBox,QDoubleSpinBox,QSpinBox,QPushButton,QProgressBar,QTableWidget,QTableWidgetItem,QHeaderView
from motor_panel import plain_label,stop_description,read_motor_snapshot
from whole_body_motion import JOINTS,GAIN_SETS,DIRECTIONS,body_settings


class BodyPanel(QWidget):
    request=Signal(str,object)
    def __init__(self,names):
        super().__init__();self.names=names;self.session={};self.caps={};self.motors={};self.connected=False;self.idle=False;self.busy=False
        self.estop_known=False;self.estop_latched=True;self.last_snapshot=0.;self.last_render=0.;self.prepared=None;self.prepared_until=0.
        layout=QVBoxLayout(self)
        row=QHBoxLayout();self.status=plain_label('整机控制 · 等待连接');row.addWidget(self.status,1)
        self.reset=QPushButton('明确复位急停');self.reset.clicked.connect(lambda:self.request.emit('software_estop_reset',None));row.addWidget(self.reset)
        self.stop=QPushButton('急停 / 全部失能');self.stop.setStyleSheet('background:#ae3543;color:white;padding:10px')
        self.stop.clicked.connect(lambda:self.request.emit('software_estop_stop',None));row.addWidget(self.stop);layout.addLayout(row)
        layout.addWidget(plain_label('站立与行走使用独立的整机参数；18 轴同步，站立到位后持续保持。先在支撑防跌落条件下验收；软件急停会使全部电机失能。'))
        form=QFormLayout();self.operation=QComboBox();self.operation.addItems(['整机站立','站立后短程波形步行'])
        self.source=QComboBox();self.source.addItems(['全零参考（仅预览，不动作）','当前实机反馈（预检 / 执行）'])
        self.gains=QComboBox()
        for key,value in GAIN_SETS.items():self.gains.addItem(value['label'],key)
        self.direction=QComboBox()
        for key,(label,vector) in DIRECTIONS.items():self.direction.addItem(label,key)
        self.direction.setToolTip('以 LR/RR 一端为前方；左右表示侧向平移。切换方向后需重新预览 / 预检。')
        self.duration=self.spin(4,60,6);self.period=self.spin(2,8,3.6);self.speed=self.spin(0,.04,.01);self.height=self.spin(3,25,8)
        self.duration.setDecimals(2)
        self.cycles=QSpinBox();self.cycles.setRange(1,8);self.cycles.setValue(2)
        for label,w in [('动作',self.operation),('起点来源',self.source),('控制数据组',self.gains),('站立过渡时长 / s',self.duration),('步态周期 / s',self.period),
                        ('行走方向',self.direction),('行走速度 / m/s',self.speed),('抬脚高度 / mm',self.height),('步态周期数',self.cycles)]:form.addRow(label,w)
        form.addRow(plain_label('以 LR/RR 端为前方；左右为机身侧向平移。'))
        layout.addLayout(form);self.budget=plain_label('整机参数等待 Nano 回报');layout.addWidget(self.budget)
        controls=QHBoxLayout();self.preview=QPushButton('整机预览 / 预检');self.start_button=QPushButton('明确执行整机动作')
        self.preview.clicked.connect(self.prepare);self.start_button.clicked.connect(self.start)
        controls.addWidget(self.preview);controls.addWidget(self.start_button);layout.addLayout(controls)
        self.progress=QProgressBar();self.progress.setRange(0,1000);layout.addWidget(self.progress)
        self.action_result=plain_label('默认全零参考只读预览。实机初始姿态越界时会拒绝执行，不自动拉回。');layout.addWidget(self.action_result)
        self.table=QTableWidget(18,5);self.table.setHorizontalHeaderLabels(['关节','反馈 °','站立目标 °','下发 Kp','下发 Kd'])
        self.table.setEditTriggers(QTableWidget.NoEditTriggers);self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        for i,n in enumerate(JOINTS):
            for j in range(5):self.table.setItem(i,j,QTableWidgetItem(n if j==0 else '—'))
        layout.addWidget(self.table,1)
        for w in (self.operation,self.source,self.gains,self.direction):w.currentIndexChanged.connect(self.edited)
        for w in (self.duration,self.period,self.speed,self.height,self.cycles):w.valueChanged.connect(self.edited)
        self.update_controls(False,False)
    @staticmethod
    def spin(lo,hi,value):
        w=QDoubleSpinBox();w.setRange(lo,hi);w.setDecimals(3);w.setValue(value);w.setKeyboardTracking(False);return w
    def settings(self):
        return {'operation':'stand' if self.operation.currentIndex()==0 else 'stand_walk','stand_duration_sec':self.duration.value(),
                'period_sec':self.period.value(),'forward_m_s':self.speed.value(),'direction':self.direction.currentData(),'step_height_mm':self.height.value(),'cycles':self.cycles.value(),'gain_profile':self.gains.currentData()}
    def settings_signature(self):return json.dumps({'settings':self.settings(),'source':self.source.currentIndex()},sort_keys=True)
    def edited(self,*_):self.prepared=None;self.update_controls(self.connected,self.idle,self.busy)
    def current_position(self):
        return [self.motors[n]['position_deg'] for n in JOINTS] if time.monotonic()-self.last_snapshot<2 and all(self.motors.get(n,{}).get('feedback_fresh') for n in JOINTS) else None
    def update_controls(self,connected,idle,busy=False):
        self.connected=connected;self.idle=idle;self.busy=busy;active=self.session.get('active') is True
        for w in (self.operation,self.source,self.gains,self.duration,self.period,self.speed,self.height,self.cycles):w.setEnabled(not active and not busy)
        self.direction.setEnabled(not active and not busy and self.operation.currentIndex()==1)
        ready=bool(self.prepared and self.prepared['signature']==self.settings_signature() and time.monotonic()<self.prepared_until)
        self.preview.setEnabled(bool(connected and idle and not active and not busy and self.caps.get('whole_body_supported')))
        self.start_button.setEnabled(bool(connected and idle and not busy and not active and self.source.currentIndex()==1 and ready and self.estop_known and not self.estop_latched and self.session.get('ready') and self.current_position() is not None))
        self.reset.setEnabled(connected and idle and not active);self.stop.setEnabled(connected)
    def prepare(self):
        self.prepared=None
        if self.source.currentIndex()==0:self.request.emit('body_session_preview',{'settings':self.settings(),'start_deg':[0.]*18})
        elif self.estop_known and not self.estop_latched:self.request.emit('body_session_prepare',{'settings':self.settings()})
        else:self.action_result.setText('先明确复位急停，再做实机预检；全零参考预览不需要复位。')
    def start(self):
        self.update_controls(self.connected,self.idle,self.busy)
        if self.start_button.isEnabled():
            token=self.prepared['prepared_id'];self.prepared=None;self.request.emit('body_session_start',{'prepared_id':token})
    def show_session_result(self,operation,output):
        r=json.loads(output);p=r['plan']
        if p.get('mode')!='whole_body' or body_settings(p['settings'])!=self.settings():raise ValueError('整机规划与当前参数不一致')
        for i,q in enumerate(p['target_deg']):self.table.item(i,2).setText(f'{q:.2f}')
        if operation=='body_session_prepare':
            self.prepared={'prepared_id':r['prepared_id'],'signature':self.settings_signature()};self.prepared_until=time.monotonic()+r['expires_in_sec']
            self.action_result.setText(f"整机预检通过 · 轨迹 {p['duration_sec']:.2f} s · 请单独点击执行")
        elif operation=='body_session_start':self.session.update(active=True,mode='whole_body');self.action_result.setText('整机会话已接受，等待 18 台使能确认')
        else:self.action_result.setText(f"仅软件预览 · {'站立' if self.settings()['operation']=='stand' else DIRECTIONS[self.settings()['direction']][0]} · 轨迹 {p['duration_sec']:.2f} s · 峰值参考速度 {p['peak_reference_velocity_rad_s']:.3f} rad/s · 无执行令牌")
    def show_snapshot(self,output,force=False):
        r=json.loads(output);self.motors,_=read_motor_snapshot(output,self.names);self.session=r.get('session') or {};self.caps=r.get('motion_capabilities') or {};self.last_snapshot=time.monotonic()
        self.estop_known=self.session.get('estop_fresh') is True;self.estop_latched=self.session.get('estop') is not False
        if self.session.get('mode')=='whole_body' and self.session.get('active') and self.session.get('plan') and self.session.get('run_id')!=getattr(self,'adopted_run',None):
            p=self.session['plan'];s=body_settings(p['settings']);self.adopted_run=self.session['run_id']
            values=((self.source,1),(self.operation,int(s['operation']=='stand_walk')),(self.gains,self.gains.findData(s['gain_profile'])),(self.direction,self.direction.findData(s['direction'])))
            for w,v in values:
                with QSignalBlocker(w):w.setCurrentIndex(v)
            for w,v in ((self.duration,s['stand_duration_sec']),(self.period,s['period_sec']),(self.speed,s['forward_m_s']),(self.height,s['step_height_mm']),(self.cycles,s['cycles'])):
                with QSignalBlocker(w):w.setValue(v)
            for i,q in enumerate(p['target_deg']):self.table.item(i,2).setText(f'{q:.2f}')
        if not force and self.last_snapshot-self.last_render<.5:return
        self.last_render=self.last_snapshot;cfg=self.caps.get('whole_body_limits') or {}
        self.status.setText(('软件急停锁定' if self.estop_latched else '软件急停已复位')+' · 整机后台'+('可用' if cfg else '待更新'))
        if cfg:
            gain=GAIN_SETS[self.gains.currentData()]
            self.budget.setText(f"整机参考速度≤{cfg['reference_velocity_rad_s']} rad/s；当前数据组 Kp {gain['kp_by_type']} / Kd {gain['kd_by_type']}；短时力矩预算 {cfg['effort_by_type_nm']} N·m。实机执行：{'支撑站立已开放' if cfg.get('execution_enabled') else '先做软件与支撑启动验收，参考预览可用'}；实机步行：{'已开放' if cfg['walking_enabled'] else '待站立与落地承重验收'}")
        for i,n in enumerate(JOINTS):
            m=self.motors[n];c=m.get('controller_command') or {}
            self.table.item(i,1).setText(f"{m['position_deg']:.2f}" if m['feedback_fresh'] else '—')
            for j,k in ((3,'kp'),(4,'kd')):self.table.item(i,j).setText(f'{c[k]:.2f}' if c.get('accepted') and c.get('age_ms',1000)<200 else '—')
        if self.session.get('mode')=='whole_body':
            if self.session.get('active'):
                stage={'standing_transition':'站立过渡','standing_verification':'站立到位检查','walking':'五足支撑步行','walking_smooth_stop':'步行平滑停止','standing_hold':'站立姿态到位，持续保持'}
                label=stage.get(self.session.get('stage'),self.session.get('phase',''))
                if self.operation.currentIndex()==1:label+=' · '+self.direction.currentText()
                self.action_result.setText(label)
                self.progress.setValue(min(1000,round(self.session.get('elapsed_sec',0)/max(.01,self.session.get('duration_sec') or 1)*1000)))
            elif self.session.get('result') and not self.prepared:self.action_result.setText('整机会话结束：'+stop_description(self.session))
        self.update_controls(self.connected,self.idle,self.busy)
    def clear_feedback(self,message):
        self.motors={};self.session={};self.prepared=None;self.caps={};self.estop_known=False;self.last_snapshot=0.;self.status.setText(message);self.update_controls(False,False)
