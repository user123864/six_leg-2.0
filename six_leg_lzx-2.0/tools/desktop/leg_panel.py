"""Single-leg Cartesian IK preview and explicit, leased physical execution."""
from collections import deque
import json
import math
import time

from PySide6.QtCore import Qt,QPointF,QRectF,Signal,QTimer,QSignalBlocker
from PySide6.QtGui import QColor,QPainter,QPen
from PySide6.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QFormLayout,QComboBox,QDoubleSpinBox,
    QCheckBox,QPushButton,QLabel,QScrollArea,QTableWidget,QTableWidgetItem,QHeaderView,QProgressBar,QFrame)
from motor_panel import plain_label,read_motor_snapshot,stop_description
from motor_motion import confirmed_command,load_limits
from leg_motion import LEGS,KINDS,MAX_FOOT_OFFSET_MM

DEFAULT_OFFSETS={'lf':[3.,-3.,3.],'lm':[1.,-1.,1.],'lr':[3.,3.,3.],
                 'rf':[3.,3.,3.],'rm':[1.,-1.,1.],'rr':[3.,-3.,3.]}


class FootCoordinateCard(QFrame):
    def __init__(self,color,background):
        super().__init__();self.setStyleSheet(f'FootCoordinateCard {{background:{background};border:1px solid {color};border-radius:5px;}}')
        layout=QVBoxLayout(self);layout.setContentsMargins(10,8,10,8);layout.setSpacing(5)
        self.title=plain_label('');self.title.setStyleSheet(f'font-size:14px;font-weight:650;color:{color}')
        layout.addWidget(self.title);axes=QHBoxLayout();axes.setSpacing(7);self.values=[]
        for axis in ('X','Y','Z'):
            column=QVBoxLayout();column.setSpacing(0);column.addWidget(plain_label(axis+' / mm'))
            value=plain_label('—');value.setWordWrap(False);value.setStyleSheet(f'font:650 18px monospace;color:{color}')
            value.setTextInteractionFlags(Qt.TextSelectableByMouse);column.addWidget(value);self.values.append(value);axes.addLayout(column,1)
        layout.addLayout(axes);self.detail=plain_label('等待坐标数据');self.detail.setStyleSheet('font-size:11px;color:#475569');layout.addWidget(self.detail)

    def display(self,title,position,detail):
        self.title.setText(title);self.detail.setText(detail)
        for i,label in enumerate(self.values):
            text=f'{position[i]*1000:.3f}' if position is not None else '—'
            if label.text()!=text:label.setText(text)


class LegPlot(QWidget):
    colors=('#1976b5','#21805b','#8951b1')
    def __init__(self):
        super().__init__();self.preview=[];self.trace=deque(maxlen=1200);self.setMinimumHeight(210)
    def paintEvent(self,event):
        p=QPainter(self);p.fillRect(self.rect(),QColor('#f8fafc'));p.setRenderHint(QPainter.Antialiasing)
        points=self.preview+list(self.trace)
        if not points:
            p.setPen(QColor('#64748b'));p.drawText(self.rect(),Qt.AlignCenter,'预览由 C++ 逆运动学生成的三个关节轨迹');return
        end=max(.5,max(t for t,q in points));channel=(self.height()-25)/3
        for j,color in enumerate(self.colors):
            lo=min(q[j] for t,q in points)-.15;hi=max(q[j] for t,q in points)+.15
            box=QRectF(67,18+j*channel,max(1,self.width()-85),max(1,channel-32))
            p.setPen(QColor(color));p.drawText(QRectF(box.left(),box.top()-16,150,16),Qt.AlignLeft,('coxa','femur','tibia')[j])
            for i in range(3):
                y=box.top()+box.height()*i/2;p.setPen(QColor('#dae3ed'));p.drawLine(QPointF(box.left(),y),QPointF(box.right(),y))
                p.setPen(QColor('#64748b'));p.drawText(QRectF(0,y-9,60,18),Qt.AlignRight,f'{hi-(hi-lo)*i/2:.2f}°')
            for series,style in ((self.preview,Qt.DashLine),(self.trace,Qt.SolidLine)):
                p.setPen(QPen(QColor(color),2,style));previous=None
                for t,q in series:
                    point=QPointF(box.left()+box.width()*t/end,box.bottom()-box.height()*(q[j]-lo)/(hi-lo))
                    if previous is not None:p.drawLine(previous,point)
                    previous=point
        p.setPen(QColor('#64748b'));p.drawText(QRectF(box.left(),box.bottom()+8,box.width(),20),Qt.AlignRight,f'{end:.1f} s')


class LegPanel(QWidget):
    request=Signal(str,object)
    def __init__(self,names):
        super().__init__();self.names=names;self.connected=False;self.idle=False;self.busy=False
        self.motors={};self.session={};self.caps={};self.estop_known=False;self.estop_latched=True
        self.prepared=None;self.prepared_until=0.;self.last_snapshot=0.;self.last_render=0.;self.run_id=None
        self.plan_data=None;self.plan_run_id=None;self.foot_feedback={}
        self.plan_from_feedback=False
        self.planning_failure=None;self.angle_limits=load_limits()
        self.selected_leg='lf';self.leg_edits={}
        root=QVBoxLayout(self)
        header=QHBoxLayout();self.status=plain_label('未连接 Nano · 默认仅做参考姿态的软件 IK 预览');header.addWidget(self.status,1)
        version=plain_label('足端 / 电机角度 v4');version.setStyleSheet('color:#64748b');header.addWidget(version)
        self.refresh=QPushButton('刷新足端坐标');self.refresh.clicked.connect(lambda:self.request.emit('motor_snapshot',None));header.addWidget(self.refresh)
        self.reset=QPushButton('明确复位急停');self.reset.clicked.connect(lambda:self.request.emit('software_estop_reset',None));header.addWidget(self.reset)
        self.stop=QPushButton('急停 / 全部失能');self.stop.setStyleSheet('background:#ae3543;color:white;padding:10px')
        self.stop.clicked.connect(lambda:self.request.emit('software_estop_stop',None));header.addWidget(self.stop);root.addLayout(header)
        root.addWidget(plain_label('机身参考原点 base_link · 毫米 · −X 朝 LR/RR，−Y 朝操作者左侧，+Z 向上；每次只控制选中腿，其他十五台失能。'))
        body=QHBoxLayout();root.addLayout(body,1)
        scroll=QScrollArea();scroll.setWidgetResizable(True);scroll.setMinimumWidth(370);card=QWidget();form_box=QVBoxLayout(card);form=QFormLayout()
        self.leg=QComboBox();self.leg.addItems(LEGS);form.addRow('测试腿',self.leg)
        self.mode=QComboBox();self.mode.addItems(['参考姿态 IK 预览（不动作）','实机姿态 IK 预检 / 执行']);form.addRow('模式',self.mode)
        self.offset=[self.spin(-MAX_FOOT_OFFSET_MM,MAX_FOOT_OFFSET_MM,v,' mm') for v in (3.,-3.,3.)]
        for name,w in zip(('足端 ΔX','足端 ΔY','足端 ΔZ'),self.offset):form.addRow(name,w)
        self.duration=self.spin(1,180,3,' s');form.addRow('总时长',self.duration)
        self.back=QCheckBox('往返一次，返回起点');self.back.setChecked(True);form.addRow(self.back)
        form_box.addLayout(form)
        form_box.addWidget(plain_label('足端合成位移 ≤100 mm；大行程须通过 IK、机械限位与参考速度预检。'))
        self.use_feedback=QPushButton('将当前反馈填为参考起点（不动作）');self.use_feedback.clicked.connect(self.fill_current_start)
        form_box.addWidget(self.use_feedback)
        buttons=QHBoxLayout();self.preview=QPushButton('IK 预览 / 预检');self.execute=QPushButton('执行单腿')
        self.preview.clicked.connect(self.prepare);self.execute.clicked.connect(self.start)
        buttons.addWidget(self.preview);buttons.addWidget(self.execute);form_box.addLayout(buttons)
        self.progress=QProgressBar();self.progress.setRange(0,1000);form_box.addWidget(self.progress)
        self.action_result=plain_label('参考姿态默认 0° / -15° / +30°；预览不使能电机。');form_box.addWidget(self.action_result)
        advanced=QFormLayout();self.start_fields=[self.spin(-180,180,v,' °') for v in (0.,-15.,30.)]
        self.kp=[self.spin(0,20,20) for _ in range(3)];self.kd=[self.spin(0,2,v) for v in (.5,.8,.8)]
        for i,kind in enumerate(('coxa','femur','tibia')):
            advanced.addRow(kind+' 参考起点',self.start_fields[i]);advanced.addRow(kind+' Kp',self.kp[i]);advanced.addRow(kind+' Kd',self.kd[i])
        form_box.addLayout(advanced);form_box.addStretch();scroll.setWidget(card);body.addWidget(scroll,1)
        monitor_scroll=QScrollArea();monitor_scroll.setWidgetResizable(True);monitor_scroll.setFrameShape(QFrame.NoFrame)
        monitor_widget=QWidget();monitor=QVBoxLayout(monitor_widget);monitor.setContentsMargins(0,0,0,0)
        monitor_scroll.setWidget(monitor_widget);body.addWidget(monitor_scroll,3)
        monitor.addWidget(plain_label('所选腿足端位置 · 相对机身参考原点 base_link · 单位 mm'))
        cards=QHBoxLayout();cards.setSpacing(8)
        self.current_foot=FootCoordinateCard('#17649b','#edf6ff');self.target_foot=FootCoordinateCard('#217354','#edf8f1')
        cards.addWidget(self.current_foot,1);cards.addWidget(self.target_foot,1);monitor.addLayout(cards)
        self.end_position=plain_label('往返结束位置：等待当前坐标或轨迹');monitor.addWidget(self.end_position)
        self.summary=plain_label('未生成轨迹');monitor.addWidget(self.summary)
        self.solution_title=plain_label('IK 解算电机角度 · 单位 ° · 等待预览 / 预检');monitor.addWidget(self.solution_title)
        self.solution_table=QTableWidget(3,7)
        self.solution_table.setHorizontalHeaderLabels(['关节','解算起点 °','去程目标 °','结束目标 °','允许范围 °','规划判定','求解终止角 °'])
        self.solution_table.setEditTriggers(QTableWidget.NoEditTriggers);self.solution_table.verticalHeader().hide()
        self.solution_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.solution_table.verticalHeader().setDefaultSectionSize(25)
        for i,kind in enumerate(KINDS):
            for j in range(7):self.solution_table.setItem(i,j,QTableWidgetItem(kind if j==0 else '—'))
        self.solution_table.setFixedHeight(122);monitor.addWidget(self.solution_table)
        self.failure_note=plain_label('');self.failure_note.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.failure_note.setStyleSheet('color:#9a3412;background:#fff7ed;padding:8px;');self.failure_note.hide();monitor.addWidget(self.failure_note)
        monitor.addWidget(plain_label('实时反馈与实际下发值（下表）；解算结果本身不会驱动电机。'))
        self.table=QTableWidget(3,7);self.table.setHorizontalHeaderLabels(['关节','起点 °','参考范围 °','反馈 °','下发目标 °','下发 Kp','下发 Kd'])
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch);self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(23)
        for i,kind in enumerate(('coxa','femur','tibia')):
            for j in range(7):self.table.setItem(i,j,QTableWidgetItem(kind if j==0 else '—'))
        self.table.setFixedHeight(116);monitor.addWidget(self.table)
        self.details_toggle=QPushButton('展开完整坐标表：起点 / 去程 / 结束 / 运行参考 / 误差');self.details_toggle.setCheckable(True)
        monitor.addWidget(self.details_toggle)
        self.coordinates=QTableWidget(6,4);self.coordinates.setHorizontalHeaderLabels(['坐标来源','X (mm)','Y (mm)','Z (mm)'])
        self.coordinates.setEditTriggers(QTableWidget.NoEditTriggers);self.coordinates.verticalHeader().hide()
        self.coordinates.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.coordinates.horizontalHeader().setSectionResizeMode(0,QHeaderView.ResizeToContents)
        self.coordinates.verticalHeader().setDefaultSectionSize(23)
        for i,label in enumerate(('规划起点','去程目标','结束目标','当前反馈 FK','同刻运行参考','误差：反馈 − 参考')):
            for j in range(4):self.coordinates.setItem(i,j,QTableWidgetItem(label if j==0 else '—'))
        self.coordinates.setFixedHeight(172);self.coordinates.hide();monitor.addWidget(self.coordinates)
        self.details_toggle.toggled.connect(self.coordinates.setVisible)
        self.coordinate_note=plain_label('当前坐标由电机反馈和模型 FK 推算；不是外部位置传感器测量。');monitor.addWidget(self.coordinate_note)
        monitor.addWidget(plain_label('蓝：coxa · 绿：femur · 紫：tibia；虚线为 IK 参考，实线为实际角度反馈。'))
        self.plot=LegPlot();monitor.addWidget(self.plot,1)
        for w in (*self.offset,self.duration,*self.start_fields,*self.kp,*self.kd):w.valueChanged.connect(self.edited)
        self.leg.currentIndexChanged.connect(self.select_leg);self.mode.currentIndexChanged.connect(self.edited);self.back.toggled.connect(self.edited)
        self.update_controls(False,False)
        self.render_coordinates()
        self.timer=QTimer(self);self.timer.setInterval(500);self.timer.timeout.connect(self.refresh_age);self.timer.start()
    @staticmethod
    def spin(lo,hi,value,suffix=''):
        w=QDoubleSpinBox();w.setRange(lo,hi);w.setDecimals(3);w.setValue(value);w.setSuffix(suffix);w.setKeyboardTracking(False);return w
    def settings(self):
        return {'leg':self.leg.currentText(),'offset_mm':[w.value() for w in self.offset],
                'duration_sec':self.duration.value(),'return_to_start':self.back.isChecked(),
                'kp':[w.value() for w in self.kp],'kd':[w.value() for w in self.kd]}
    def settings_signature(self):
        return json.dumps({'settings':self.settings(),'mode':self.mode.currentIndex(),'start':[w.value() for w in self.start_fields]},sort_keys=True)
    def edited(self,*_):
        self.prepared=None;self.plan_data=None;self.plan_run_id=None;self.planning_failure=None;self.plot.preview=[];self.plot.trace.clear();self.plot.update()
        self.clear_solution()
        self.progress.setValue(0);self.summary.setText(self.leg.currentText().upper()+' · 参数已更新，请重新预览 / 预检')
        for i in range(3):
            for j in (1,2):self.table.item(i,j).setText('—')
        self.render_motor_feedback();self.render_coordinates();self.update_controls(self.connected,self.idle,self.busy)

    def select_leg(self,*_):
        widgets=(*self.offset,self.duration,*self.start_fields,*self.kp,*self.kd)
        self.leg_edits[self.selected_leg]=([w.value() for w in widgets],self.back.isChecked())
        self.selected_leg=self.leg.currentText()
        values,back=self.leg_edits.get(self.selected_leg,
            (DEFAULT_OFFSETS[self.selected_leg]+[3.,0.,-15.,30.,20.,20.,20.,.5,.8,.8],True))
        for w,v in zip(widgets,values):
            with QSignalBlocker(w):w.setValue(v)
        with QSignalBlocker(self.back):self.back.setChecked(back)
        self.edited();self.action_result.setText(self.selected_leg.upper()+' 已选中，请重新预览 / 预检；切换腿不会使能电机。')
    def update_controls(self,connected,idle,busy=False):
        self.connected=connected;self.idle=idle;self.busy=busy
        active=self.session.get('active') is True
        for w in (self.leg,self.mode,*self.offset,self.duration,self.back,*self.kp,*self.kd):w.setEnabled(not active and not busy)
        for w in self.start_fields:w.setEnabled(self.mode.currentIndex()==0 and not active and not busy)
        self.preview.setEnabled(bool(connected and idle and not active and not busy and self.caps.get('single_leg_supported')))
        ready=self.prepared and self.prepared['signature']==self.settings_signature() and time.monotonic()<self.prepared_until
        fresh=time.monotonic()-self.last_snapshot<2.
        allowed=self.leg.currentText() in self.caps.get('single_leg_test_legs',['lf'])
        self.execute.setEnabled(bool(connected and idle and not active and not busy and allowed and self.mode.currentIndex()==1 and ready and fresh and self.estop_known and not self.estop_latched and self.session.get('ready')))
        self.use_feedback.setEnabled(bool(connected and idle and not active and not busy and self.mode.currentIndex()==0 and self.current_position() is not None))
        self.stop.setEnabled(connected);self.reset.setEnabled(connected and idle and not active);self.refresh.setEnabled(connected and idle and not busy)
    def current_position(self):
        if time.monotonic()-self.last_snapshot>2:return None
        values=[self.motors.get(self.leg.currentText()+'_'+k+'_joint') for k in ('coxa','femur','tibia')]
        return [m['position_deg'] for m in values] if all(m and m['feedback_fresh'] for m in values) else None
    def prepare(self):
        self.prepared=None
        if self.mode.currentIndex()==0:
            self.request.emit('leg_session_preview',{'settings':self.settings(),'start_deg':[w.value() for w in self.start_fields]})
        elif self.estop_known and not self.estop_latched:
            if self.leg.currentText() not in self.caps.get('single_leg_test_legs',['lf']):
                self.action_result.setText('Nano 当前配置未开放这条腿的实机预检；仍可切换到参考姿态预览。');return
            self.request.emit('leg_session_prepare',{'settings':self.settings()})
        else:self.action_result.setText('软件急停锁定或状态未知，实机预检前需明确复位。参考姿态预览不需要复位。')
    def start(self):
        self.update_controls(self.connected,self.idle,self.busy)
        if not self.execute.isEnabled() or self.current_position() is None:return
        token=self.prepared['prepared_id'];self.prepared=None
        self.request.emit('leg_session_start',{'prepared_id':token})
    def show_session_result(self,operation,output):
        data=json.loads(output)
        if data.get('planning_failed') is True:
            diag=data['diagnostics']
            if diag['leg']!=self.leg.currentText() or diag['settings']!=self.settings():raise ValueError('单腿诊断回执与参数不一致')
            self.prepared=None;self.plan_data=None;self.plan_run_id=None;self.planning_failure=diag
            if operation=='leg_session_prepare':
                for w,value in zip(self.start_fields,diag['start_deg']):
                    with QSignalBlocker(w):w.setValue(value)
            self.plot.preview=[];self.plot.trace.clear();self.plot.update()
            self.show_solution(diag,False)
            for i,n in enumerate(diag['joints']):
                self.table.item(i,1).setText(f"{diag['start_deg'][i]:.3f}")
                values=diag.get('joint_ranges_deg',{}).get(n)
                self.table.item(i,2).setText(' ～ '.join(f'{v:.3f}' for v in values) if values else '—')
            self.summary.setText(diag['leg'].upper()+' · 只显示解算结果，预检未通过；不会下发电机')
            self.action_result.setText(data['error']+'\n本次只显示解算角度，不执行电机动作。')
            self.render_coordinates();self.update_controls(self.connected,self.idle,self.busy);return
        plan=data['plan']
        if plan.get('mode')!='single_leg' or plan['leg']!=self.leg.currentText() or plan.get('settings')!=self.settings():raise ValueError('单腿规划回执与参数不一致')
        self.display_plan(plan,operation!='leg_session_preview');self.plot.trace.clear();self.plot.update()
        self.plan_run_id=data.get('run_id')
        if operation=='leg_session_prepare':
            self.prepared={'prepared_id':data['prepared_id'],'signature':self.settings_signature()};self.prepared_until=time.monotonic()+min(20.,data['expires_in_sec'])
            self.action_result.setText('实机三关节预检通过；20 秒内明确点击“执行单腿”。')
        elif operation=='leg_session_start':
            self.run_id=data['run_id'];self.session.update(active=True,mode='single_leg');self.action_result.setText('单腿会话已接受，等待三个关节使能确认。')
        else:self.action_result.setText('参考姿态 IK 预览完成；不含执行令牌，没有电机动作。')
        self.render_coordinates();self.update_controls(self.connected,self.idle,self.busy)

    def display_plan(self,plan,real=False):
        self.plan_data=plan;self.plan_from_feedback=real;self.planning_failure=None
        self.show_solution(plan,True)
        self.plot.preview=[(k['t'],k['q']) for k in plan['preview']]
        if real:
            settings=plan['settings']
            widgets=(*self.offset,self.duration,*self.start_fields,*self.kp,*self.kd)
            values=settings['offset_mm']+[settings['duration_sec']]+plan['start_deg']+settings['kp']+settings['kd']
            for w,value in zip(widgets,values):
                with QSignalBlocker(w):w.setValue(value)
            with QSignalBlocker(self.back):self.back.setChecked(settings['return_to_start'])
        for i,n in enumerate(plan['joints']):
            self.table.item(i,1).setText(f"{plan['start_deg'][i]:.3f}")
            self.table.item(i,2).setText(' ～ '.join(f'{v:.3f}' for v in plan['joint_ranges_deg'][n]))
        self.summary.setText(f"{plan['leg'].upper()} · {'实机反馈起点' if real else '手动参考起点（与实机反馈独立）'} · 求解器误差 {plan['max_ik_error_m']*1000:.6f} mm")

    def clear_solution(self):
        self.solution_title.setText('IK 解算电机角度 · 单位 ° · 等待预览 / 预检')
        self.solution_title.setStyleSheet('')
        self.solution_table.horizontalHeaderItem(2).setText('去程目标 °');self.failure_note.clear();self.failure_note.hide()
        for i in range(3):
            for j in range(1,7):
                self.solution_table.item(i,j).setText('—');self.solution_table.item(i,j).setForeground(QColor('#334155'))

    def show_solution(self,data,valid):
        def vector(v):return isinstance(v,list) and len(v)==3 and all(type(x) in (int,float) and math.isfinite(x) for x in v)
        complete=valid or data.get('complete') is True
        outbound=data.get('outbound_deg');end=data.get('end_deg')
        failure=data.get('failure') or {};stop=failure.get('motor_deg');endpoint=data.get('endpoint_attempt') or {}
        independent_endpoint=not vector(outbound) and endpoint.get('converged') is True and vector(endpoint.get('motor_deg'))
        if independent_endpoint:outbound=endpoint['motor_deg']
        self.solution_table.horizontalHeaderItem(2).setText('终点独立解 °' if independent_endpoint else '去程目标 °')
        # Compatibility with an older backend: its sampled preview includes the turn point.
        if valid and (not vector(outbound) or not vector(end)):
            points=data.get('preview',[])
            if points:
                last=points[-1]['t'];turn=last/2 if data['settings']['return_to_start'] else last
                if not vector(outbound):outbound=min(points,key=lambda k:abs(k['t']-turn))['q']
                if not vector(end):end=points[-1]['q']
        label='轨迹校验通过；角度为规划值，实际下发见下表' if valid else '仅几何解，预检未通过，不可执行'
        if not complete:label+='；未算到的终点显示 —'
        if independent_endpoint:label+='；终点有独立解，路径仍未通过'
        self.solution_title.setText(data['leg'].upper()+' · IK 解算电机角度 / ° · '+label)
        self.solution_title.setStyleSheet('font-weight:650;color:'+('#17649b' if valid else '#b42318'))
        limits=data.get('motor_limits_deg') or self.angle_limits
        for i,n in enumerate(data['joints']):
            low,high=limits[n];ranges=data.get('joint_ranges_deg',{}).get(n)
            bad=bool(ranges and (ranges[0]<low-1e-7 or ranges[1]>high+1e-7))
            for col,values in ((1,data['start_deg']),(2,outbound),(3,end),(6,stop)):
                value=values[i] if vector(values) else None;item=self.solution_table.item(i,col)
                item.setText(f'{value:.3f}' if value is not None else '—')
                item.setForeground(QColor('#b42318' if value is not None and not low-1e-7<=value<=high+1e-7 else '#334155'))
            self.solution_table.item(i,4).setText(f'{low:g} ～ {high:g}')
            reason=failure.get('reason')
            status='轨迹超限' if bad else '奇异停止' if reason=='singularity' else '未收敛' if reason=='ik_not_converged' else '限位内' if complete else '未完成'
            self.solution_table.item(i,5).setText(status)
            self.solution_table.item(i,5).setForeground(QColor('#b42318' if bad else '#217354' if valid else '#8a5300'))
        self.render_failure_details(data,valid)

    def render_failure_details(self,data,valid):
        if valid:
            self.failure_note.clear();self.failure_note.hide();return
        failure=data.get('failure') or {};lines=[]
        def vec(v,scale=1.):
            if not isinstance(v,list) or len(v)!=3:return '未返回'
            return ' / '.join(f'{x*scale:.3f}' for x in v)
        if 'sample' in failure:
            total=data.get('sample_intervals');sample=str(failure['sample'])+(f' / {total}' if total else '')
            lines.append(f"求解阻断位置：采样 {sample}，规划时间 {failure.get('time_sec',0):.4f} s。表中阻断点角是离线解算值，电机未实际运动到这里。")
        if failure.get('reason')=='singularity':
            condition=failure.get('condition_number');text=f'{condition:.1f}' if type(condition) in (int,float) and math.isfinite(condition) else '∞'
            lines.append(f"停止原因：接近伸直 / 奇异姿态，条件数 {text} > {failure.get('condition_limit',1000):g}，无法可靠换算关节速度；这不等于电机角度已超限。")
        elif failure.get('reason')=='ik_not_converged':lines.append('停止原因：该采样点的逆运动学未收敛；阻断点角只是迭代候选值，不能作为执行目标。')
        elif failure.get('reason')=='motor_limit':lines.append(f"首次超限：{failure.get('joint','')} 需要 {failure.get('angle_deg',0):.3f}°，允许 {failure.get('lower_deg',0):g}°～{failure.get('upper_deg',0):g}°。")
        last=data.get('last_valid') or {}
        if last.get('q') is not None:lines.append(f"上一可解采样（几何 / 限位）：{last.get('t',0):.4f} s；coxa / femur / tibia = {vec(last['q'])}°。")
        if failure.get('target_foot_m') is not None:
            lines.append('阻断点足端目标 XYZ = '+vec(failure['target_foot_m'],1000.)+' mm。')
        endpoint=data.get('endpoint_attempt') or {}
        if endpoint:
            error=endpoint.get('position_error_m');error_text=f'{error*1000:.3f} mm' if type(error) in (int,float) else '未知'
            state='已收敛，但原路径未通过' if endpoint.get('converged') else '未收敛，以下仅为本次迭代候选值'
            lines.append('最终目标独立求解：'+state+'；位置残差 '+error_text+'。')
            lines.append('终点候选 coxa / femur / tibia = '+vec(endpoint.get('motor_deg'))+'°；不可据此直接执行。')
            lines.append('最终足端目标 XYZ = '+vec(endpoint.get('target_foot_m'),1000.)+' mm。')
        self.failure_note.setText('\n'.join(lines) if lines else '规划未通过；没有执行令牌。');self.failure_note.show()

    def fill_current_start(self):
        q=self.current_position()
        if q is not None and self.mode.currentIndex()==0:
            for w,value in zip(self.start_fields,q):w.setValue(value)
            self.action_result.setText('已填入当前角度；仅修改参考起点，请重新预览，不会使能电机。')

    def render_motor_feedback(self):
        snapshot_age=max(0.,time.monotonic()-self.last_snapshot);fresh_snapshot=snapshot_age<=2.
        for i,kind in enumerate(KINDS):
            m=self.motors.get(self.leg.currentText()+'_'+kind+'_joint',{});fresh=fresh_snapshot and m.get('feedback_fresh');cmd=confirmed_command(m,snapshot_age) if fresh else None
            self.table.item(i,3).setText(f"{m['position_deg']:.3f}" if fresh else '—')
            for col,key in ((4,'target_deg'),(5,'kp'),(6,'kd')):self.table.item(i,col).setText(f'{cmd[key]:.3f}' if cmd else '—')

    def render_coordinates(self):
        def vector(value):
            return isinstance(value,list) and len(value)==3 and all(type(x) in (int,float) and math.isfinite(x) for x in value)
        values=[None]*6;plan=self.plan_data
        if plan and plan.get('leg')==self.leg.currentText():
            points=plan.get('preview',[]);start=plan.get('foot_start_m',points[0].get('foot_m') if points else None)
            values[0]=start
            values[1]=plan.get('foot_outbound_m',[start[j]+plan['settings']['offset_mm'][j]*.001 for j in range(3)] if vector(start) else None)
            values[2]=plan.get('foot_end_m',points[-1].get('foot_m') if points else None)
        foot=(self.foot_feedback.get('feet') or {}).get(self.leg.currentText(),{})
        age=foot.get('age_ms');sample_age=foot.get('feedback_age_ms_at_sample')
        fresh=(self.foot_feedback.get('frame')=='base_link' and self.current_position() is not None and
            type(age) in (int,float) and math.isfinite(age) and type(sample_age) in (int,float) and math.isfinite(sample_age) and
            0<=age+(time.monotonic()-self.last_snapshot)*1000+sample_age<=1000 and vector(foot.get('position_m')))
        note='当前坐标为反馈角度经模型 FK 推算；'
        if fresh:
            values[3]=foot['position_m'];note+=f"{self.leg.currentText().upper()} · 数据龄约 {age+sample_age:.0f} ms"
            if self.plan_run_id and foot.get('reference_run_id')==self.plan_run_id and self.session.get('run_id')==self.plan_run_id and vector(foot.get('reference_m')):
                values[4]=foot['reference_m'];values[5]=[a-b for a,b in zip(values[3],values[4])]
                note+=f" · 跟踪误差 {math.sqrt(sum(x*x for x in values[5]))*1000:.3f} mm"
            else:note+=' · 未执行时不将手动预览与实机位置计算为跟踪误差'
        else:note+=str(self.foot_feedback.get('error') or ('等待所选腿的新鲜 FK 数据' if self.foot_feedback else '需新版 Nano 后台提供实时 FK'))
        leg=self.leg.currentText().upper()
        if fresh:
            total_age=age+(time.monotonic()-self.last_snapshot)*1000+sample_age
            current_detail=f'电机实时反馈 → FK · 约 2 次/秒 · 数据龄 {total_age:.0f} ms'
        else:current_detail='无有效实时坐标：'+str(self.foot_feedback.get('error') or '等待新鲜反馈；请连接 Nano 或刷新坐标')
        self.current_foot.display(leg+' 当前动态足端坐标',values[3],current_detail)
        target=values[1];end=values[2];target_title=leg+' 预计到达坐标（去程）'
        if vector(target):
            if self.plan_from_feedback:
                target_detail='已按实机反馈规划，目标锁定；'+('本次会话运行中' if self.session.get('active') else '执行需有效预检')
            else:
                target_title=leg+' 参考预览预计到达坐标';target_detail='按手动参考角度规划；与当前实机姿态独立，不会自动执行'
        elif fresh:
            target=[values[3][j]+self.offset[j].value()*.001 for j in range(3)]
            end=values[3] if self.back.isChecked() else target
            target_title=leg+' 实机预计到达坐标（候选）'
            target_detail='当前 XYZ + 输入的 ΔXYZ；尚未通过 IK / 实机预检'
            if self.mode.currentIndex()==0:target_detail+='；手动参考预览需另点“预览”'
        else:target_detail='等待当前坐标以估算实机目标，或点击 IK 预览计算参考目标'
        self.target_foot.display(target_title,target,target_detail)
        if vector(end):
            position=' / '.join(f'{v*1000:.3f}' for v in end)
            self.end_position.setText(('往返结束将返回起点' if self.back.isChecked() else '单程结束将停在去程目标')+f' · XYZ = ({position}) mm')
        else:self.end_position.setText('往返结束位置：等待当前坐标或轨迹')
        for i,row in enumerate(values):
            for j in range(3):
                text=f'{row[j]*1000:.3f}' if vector(row) else '—'
                if self.coordinates.item(i,j+1).text()!=text:self.coordinates.item(i,j+1).setText(text)
        self.coordinate_note.setText(note)

    def refresh_age(self):
        if self.prepared and time.monotonic()>self.prepared_until:
            self.prepared=None;self.action_result.setText('预检已过期，请重新预检。')
        self.render_motor_feedback();self.render_coordinates();self.update_controls(self.connected,self.idle,self.busy)
    def show_snapshot(self,output,force=False):
        raw=json.loads(output);self.motors,_=read_motor_snapshot(output,self.names)
        self.caps=raw.get('motion_capabilities') or {};self.session=raw.get('session') or {}
        self.foot_feedback=raw.get('foot_feedback') or {}
        self.estop_known=self.session.get('estop_fresh') is True;self.estop_latched=self.session.get('estop') is not False
        self.last_snapshot=time.monotonic()
        if self.session.get('mode')=='single_leg' and self.session.get('active') and self.session.get('plan'):
            plan=self.session['plan']
            if self.leg.currentText()!=plan['leg']:self.leg.setCurrentText(plan['leg'])
            if self.plan_run_id!=self.session.get('run_id'):
                self.mode.setCurrentIndex(1);self.display_plan(plan,True);self.plan_run_id=self.session.get('run_id')
        selected_foot=(self.foot_feedback.get('feet') or {}).get(self.leg.currentText(),{})
        coordinate_state=(self.leg.currentText(),self.current_position() is not None,json.dumps({
            'frame':self.foot_feedback.get('frame'),'error':self.foot_feedback.get('error'),
            **{k:selected_foot.get(k) for k in ('position_m','reference_m','reference_run_id')}}))
        if coordinate_state!=getattr(self,'coordinate_render_state',None):
            self.render_coordinates();self.coordinate_render_state=coordinate_state
        state=(self.session.get('phase'),self.session.get('run_id'),self.estop_latched,self.session.get('disable_confirmed'))
        if not force and self.last_snapshot-self.last_render<.5 and state==getattr(self,'render_state',None):return
        self.render_state=state
        self.last_render=self.last_snapshot
        self.render_motor_feedback();self.render_coordinates()
        self.status.setText(('软件急停锁定' if self.estop_latched else '软件急停已复位')+' · '+('单腿后台可用' if self.caps.get('single_leg_supported') else '需更新单腿后台'))
        if self.session.get('mode')=='single_leg' and self.session.get('leg')==self.leg.currentText():
            if self.session.get('active'):
                if self.run_id!=self.session.get('run_id'):self.plot.trace.clear();self.run_id=self.session.get('run_id')
                q=self.current_position()
                if q is not None:self.plot.trace.append((self.session.get('elapsed_sec',0.),q));self.plot.update()
                self.progress.setValue(min(1000,round(self.session.get('elapsed_sec',0)/max(.01,self.session.get('duration_sec') or 1)*1000)))
                self.action_result.setText('单腿运行：'+self.session.get('phase',''))
            elif self.session.get('result') and not self.prepared and not self.planning_failure:
                result=self.session['result'];self.action_result.setText(('单腿到位并确认全部失能' if result.get('passed') else '单腿停止：'+stop_description(self.session)))
        self.update_controls(self.connected,self.idle,self.busy)
    def clear_feedback(self,message):
        self.motors={};self.session={};self.caps={};self.foot_feedback={};self.prepared=None;self.estop_known=False;self.last_snapshot=0.;self.status.setText(message)
        self.plan_data=None;self.plan_run_id=None;self.planning_failure=None;self.clear_solution()
        self.render_motor_feedback();self.render_coordinates()
        self.update_controls(False,False)

    def closeEvent(self,event):
        self.timer.stop();super().closeEvent(event)
