"""Offline UI checks; these tests never create an SSH connection."""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import QEvent, QObject, Signal, Slot
from PySide6.QtWidgets import QApplication
from motor_motion import MotionPlan, MotionSettings, confirmed_command, load_limits
from motor_panel import MotorPanel, read_motor_snapshot, stop_description
from jetson_ssh import remote_command
from hexapod_gui import Desktop

NAMES = [leg+'_'+joint+'_joint' for leg in ('lf','lm','lr','rf','rm','rr')
         for joint in ('coxa','femur','tibia')]


def snapshot(command=None):
    rows = []
    for name in NAMES:
        row = {'joint':name,'position_frame':'motor','position_deg':0.,'velocity_rad_s':0.,
               'torque_nm':0.,'driver_output_enabled':False,'feedback_fresh':True,
               'firmware':{'state':'disabled','last_request':None},
               'can_health':{'status':'ONLINE','interface_ready':True,'feedback_age_ms':5.,'interface':'can0'}}
        if name==NAMES[0] and command is not None:
            row['controller_command'] = command
        rows.append(row)
    return json.dumps({'source':'socketcan','read_only':True,'errors':{},'joints':rows})


class MotionPlanningTests(unittest.TestCase):
    def setUp(self):
        self.limits = load_limits()

    def test_full_ranges_and_all_leg_stand_targets(self):
        for name in NAMES:
            kind = name.split('_')[1]
            target = {'coxa':0.,'femur':-35.,'tibia':110.}[kind]
            plan = MotionPlan.create(name,replace(MotionSettings.defaults(name),target_deg=target,
                duration_sec=60.),self.limits)
            for i in range(101):
                q,v = plan.sample(plan.duration_sec*i/100)
                self.assertTrue(self.limits[name][0]<=q<=self.limits[name][1])
                self.assertLessEqual(abs(v),plan.speed_limit_deg_s+1e-8)
            self.assertAlmostEqual(plan.sample(0)[1],0.)
            self.assertAlmostEqual(plan.sample(plan.duration_sec)[0],target)
            self.assertAlmostEqual(plan.sample(plan.duration_sec)[1],0.)

    def test_relative_target_rejects_overrun_instead_of_clamping(self):
        settings = replace(MotionSettings(),mode='relative',target_deg=30.,delta_deg=20.,duration_sec=30.)
        with self.assertRaisesRegex(ValueError,'超出机械限位'):
            MotionPlan.create('lf_tibia_joint',settings,self.limits,start_deg=120.)

    def test_too_short_move_requires_more_time(self):
        settings = replace(MotionSettings.defaults('lf_tibia_joint'),target_deg=110.,duration_sec=2.)
        with self.assertRaisesRegex(ValueError,'时长过短'):
            MotionPlan.create('lf_tibia_joint',settings,self.limits)

    def test_nonfinite_and_invalid_gains_are_rejected(self):
        for key,value in (('kp',float('nan')),('kd',float('inf')),('kp',501.),('kd',-1.),('duration_sec',True)):
            with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                MotionPlan.create('lf_coxa_joint',replace(MotionSettings(),**{key:value}),self.limits)

    def test_gain_reports_require_explicit_recent_controller_confirmation(self):
        command = {'source':'controller_command','accepted':True,'target_deg':10.,'kp':3.,'kd':.2,'age_ms':10.}
        self.assertEqual(confirmed_command({'controller_command':command})['kp'],3.)
        self.assertIsNone(confirmed_command({'controller_command':command},.3))
        for key,value in (('source','editor'),('accepted',False),('kp',float('nan')),('kd',6.)):
            self.assertIsNone(confirmed_command({'controller_command':dict(command,**{key:value})}))
        self.assertIsNone(confirmed_command({'kp':3.,'kd':.2}))

    def test_large_editor_range_does_not_expand_legacy_hardware_jog(self):
        with self.assertRaises(ValueError):
            remote_command('motor_jog',('lf_tibia_joint',110.))
        self.assertIn('estop.sh stop',remote_command('software_estop_stop'))


class PanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.panel = MotorPanel(NAMES)
        self.panel.timer.stop()

    def tearDown(self):
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()

    def test_offline_editing_and_full_tibia_range(self):
        p = self.panel
        p.joint.setCurrentText('lf_tibia_joint')
        self.assertAlmostEqual(p.target.minimum(),-10.)
        self.assertEqual(p.target.maximum(),130.)
        p.set_stand_target()
        p.fit_duration()
        p.preview_motion()
        self.assertEqual(p.plot.preview[-1][1],110.)
        self.assertFalse(p.jog_button.isEnabled())
        self.assertEqual(p.table.item(2,4).text(),'—')

    def test_all_femur_editors_allow_positive_ten_degree_boundary(self):
        p=self.panel
        for name in NAMES:
            if '_femur_' not in name:continue
            with self.subTest(joint=name):
                p.joint.setCurrentText(name)
                self.assertEqual(p.target.minimum(),-90.)
                self.assertEqual(p.target.maximum(),10.)
                p.start_angle.setValue(5.)
                p.target.setValue(10.)
                p.duration.setValue(10.)
                p.preview_motion()
                self.assertEqual(p.plot.preview[-1][1],10.)

    def test_each_joint_keeps_its_own_parameters(self):
        p = self.panel
        p.kp.setValue(7.5)
        p.joint.setCurrentText('lf_femur_joint')
        p.kp.setValue(4.)
        p.joint.setCurrentText('lf_coxa_joint')
        self.assertEqual(p.kp.value(),7.5)

    def test_current_gains_are_not_invented_from_edit_fields(self):
        p = self.panel
        p.kp.setValue(30.)
        p.show_snapshot(snapshot())
        self.assertEqual(p.table.item(0,4).text(),'—')
        command = {'source':'controller_command','accepted':True,'target_deg':10.,'kp':3.,'kd':.2,'age_ms':10.}
        p.show_snapshot(snapshot(command))
        self.assertEqual(p.table.item(0,4).text(),'3')
        self.assertEqual(p.table.item(0,5).text(),'0.2')
        p.last_snapshot-=3
        p.tick()
        self.assertEqual(p.table.item(0,4).text(),'—')
        self.assertEqual(p.table.item(0,2).text(),'—')

    def test_demo_large_move_gains_stop_and_reset_without_ssh(self):
        p = self.panel
        calls=[]
        p.request.connect(lambda *args:calls.append(args))
        p.joint.setCurrentText('lf_tibia_joint')
        p.set_stand_target()
        p.fit_duration()
        p.kp.setValue(4.)
        p.kd.setValue(.25)
        p.source.setCurrentIndex(1)
        self.assertFalse(p.jog_button.isEnabled())
        p.reset_estop()
        p.start_demo()
        self.assertIsNotNone(p.active_plan)
        p.run_started-=p.active_plan.duration_sec/2
        p.tick()
        self.assertGreater(p.motors['lf_tibia_joint']['position_deg'],50.)
        self.assertEqual(p.table.item(2,4).text(),'4')
        self.assertEqual(p.table.item(2,5).text(),'0.25')
        p.stop_motion()
        position=p.motors['lf_tibia_joint']['position_deg']
        p.reset_estop()
        p.tick()
        self.assertIsNone(p.active_plan)
        self.assertEqual(p.motors['lf_tibia_joint']['position_deg'],position)
        self.assertEqual(calls,[])

    def test_parameter_import_is_atomic_and_preserves_direction_convention(self):
        p = self.panel
        before=p.parameter_document()
        invalid=json.loads(json.dumps(before))
        invalid['parameters']['rr_tibia_joint']['target_deg']=131.
        with self.assertRaises(ValueError):p.apply_parameter_document(invalid)
        self.assertEqual(p.parameter_document(),before)
        invalid=json.loads(json.dumps(before));invalid['forward_end']='LF_RF'
        with self.assertRaises(ValueError):p.apply_parameter_document(invalid)

    def test_saved_parameters_restore_without_starting_a_session(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'parameters.json'
            p=MotorPanel(NAMES,settings_path=path);p.timer.stop()
            p.kp.setValue(8.);p.close()
            q=MotorPanel(NAMES,settings_path=path);q.timer.stop()
            self.assertEqual(q.kp.value(),8.)
            self.assertFalse(q.demo_mode)
            self.assertIsNone(q.active_plan)
            q.close()

    def test_switching_source_discards_all_demo_feedback(self):
        p=self.panel
        p.source.setCurrentIndex(1);p.reset_estop();p.start_demo()
        p.source.setCurrentIndex(0)
        self.assertEqual(p.motors,{})
        self.assertIsNone(p.active_plan)
        self.assertFalse(p.jog_button.isEnabled())

    def test_invalid_snapshot_does_not_replace_good_data(self):
        p=self.panel;p.show_snapshot(snapshot())
        invalid=json.loads(snapshot());invalid['joints'][0]['position_frame']='urdf'
        with self.assertRaises(ValueError):p.show_snapshot(json.dumps(invalid))
        self.assertEqual(len(p.motors),18)

    def test_live_plot_clock_is_not_restarted_on_every_snapshot(self):
        p=self.panel;p.plot_origin=time.monotonic()-10
        p.show_snapshot(snapshot());first=p.plot.trace[-1][0]
        p.show_snapshot(snapshot());second=p.plot.trace[-1][0]
        self.assertGreater(first,9.)
        self.assertGreaterEqual(second,first)

    def test_invalid_saved_file_is_preserved_for_review(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'parameters.json';path.write_text('{invalid')
            p=MotorPanel(NAMES,settings_path=path);p.timer.stop()
            self.assertEqual(path.read_text(),'{invalid')
            p.close()

    @staticmethod
    def real_snapshot(active=False, plan=None):
        raw=json.loads(snapshot())
        raw['read_only']=False
        raw['motion_capabilities']={'backend':'single_motor_v1','version':1,'max_kp':20.,'max_kd':2.,
            'max_velocity_rad_s':.5,'actual_velocity_limit_rad_s':1.,'max_effort_nm':.5,'position_tolerance_deg':.022}
        raw['session']={'active':active,'ready':not active,'estop':False,'estop_fresh':True,
            'phase':'moving' if active else 'idle','disable_confirmed':not active,'joint':NAMES[0],
            'elapsed_sec':1.,'duration_sec':plan['duration_sec'] if plan else 5.,'plan':plan,'run_id':'run' if active else None}
        return raw

    def test_real_execution_requires_backend_prepare_and_explicit_click(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        p.show_snapshot(json.dumps(self.real_snapshot()))
        calls=[];p.request.connect(lambda *args:calls.append(args))
        p.preview_motion()
        self.assertEqual([c[0] for c in calls],['motor_session_prepare'])
        self.assertFalse(p.jog_button.isEnabled())
        plan=p.make_plan().to_dict()
        p.show_session_result('motor_session_prepare',json.dumps({'prepared_id':'token','expires_in_sec':20.,'plan':plan}))
        self.assertTrue(p.jog_button.isEnabled())
        p.execute_motion()
        self.assertEqual(calls[-1],('motor_session_start',{'prepared_id':'token'}))
        self.assertIsNone(p.prepared)

    def test_saved_low_gains_can_be_replaced_explicitly_without_motor_requests(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        p.show_snapshot(json.dumps(self.real_snapshot()))
        calls=[];p.request.connect(lambda *args:calls.append(args))
        for name in NAMES:
            p.joint.setCurrentText(name)
            p.kp.setValue(4.);p.kd.setValue(.1)
            before=p.target.value()
            p.set_reference_gains()
            self.assertEqual(p.kp.value(),20.)
            self.assertEqual(p.kd.value(),.5 if '_coxa_' in name else .8)
            self.assertEqual(p.target.value(),before)
            self.assertFalse(p.jog_button.isEnabled())
        self.assertEqual(calls,[])

    def test_reference_gains_explain_old_backend_cap_instead_of_silent_clipping(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        raw=self.real_snapshot();raw['motion_capabilities'].update(max_kp=5.,max_kd=.2)
        p.show_snapshot(json.dumps(raw));p.kp.setValue(4.);p.kd.setValue(.1)
        p.set_reference_gains()
        self.assertEqual(p.kp.value(),4.)
        self.assertIn('需先同步后台和配置',p.action_result.text())

    def test_stop_report_distinguishes_torque_budget_from_tracking_error(self):
        torque=stop_description({'reason':'predicted_torque_limit','result':{'diagnostics':{
            'predicted_effort_nm':-.53,'effort_limit_nm':.5}}})
        tracking=stop_description({'reason':'position_tracking_error','result':{'diagnostics':{
            'tracking_error_deg':-5.1,'tracking_limit_deg':5.}}})
        self.assertIn('预计力矩超过预算',torque)
        self.assertIn('-0.530',torque)
        self.assertIn('位置跟踪误差超过限制',tracking)
        self.assertIn('-5.10',tracking)

    def test_feedback_stop_reports_specific_metric_and_original_threshold(self):
        cases=(('selected_velocity_limit',{'velocity_rad_s':.241758,'velocity_limit_rad_s':.2},'0.242'),
               ('selected_position_limit',{'position_deg':131.,'position_min_deg':0.,'position_max_deg':130.},'131.00'),
               ('selected_effort_limit',{'feedback_effort_nm':3.1,'effort_limit_nm':3.},'3.100'),
               ('selected_temperature_limit',{'mos_temp_c':30.,'coil_temp_c':51.,'temperature_limit_c':50.},'线圈 51'))
        for reason,data,expected in cases:
            with self.subTest(reason=reason):
                text=stop_description({'reason':reason,'result':{'diagnostics':data}})
                self.assertIn(expected,text)
                self.assertNotIn('角度、速度、力矩或温度',text)

    def test_backend_note_separates_reference_limit_from_actual_protection(self):
        report=self.real_snapshot()
        report['motion_capabilities'].update(max_velocity_rad_s=.05,actual_velocity_limit_rad_s=.5,max_effort_nm=3.)
        self.panel.show_snapshot(json.dumps(report))
        self.assertIn('参考速度≤2.86°/s',self.panel.backend_note.text())
        self.assertIn('实际超速保护 ±28.65°/s',self.panel.backend_note.text())

    def test_editing_after_prepare_invalidates_real_execution(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        p.show_snapshot(json.dumps(self.real_snapshot()))
        p.show_session_result('motor_session_prepare',json.dumps({'prepared_id':'token','expires_in_sec':20.,'plan':p.make_plan().to_dict()}))
        p.kp.setValue(3.)
        self.assertIsNone(p.prepared);self.assertFalse(p.jog_button.isEnabled())

    def test_running_relative_plan_keeps_its_original_start_and_goal(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        p.mode.setCurrentIndex(1);p.delta.setValue(2.)
        p.show_snapshot(json.dumps(self.real_snapshot()))
        plan=p.make_plan().to_dict()
        p.show_session_result('motor_session_start',json.dumps({'run_id':'run','plan':plan}))
        report=self.real_snapshot(True,plan);report['joints'][0]['position_deg']=1.
        p.show_snapshot(json.dumps(report))
        self.assertEqual(p.make_plan().target_deg,2.)
        self.assertEqual(p.make_plan().start_deg,0.)
        self.assertFalse(p.kp.isEnabled())

    def test_unchanged_telemetry_does_not_restyle_or_repaint_idle_plot(self):
        p=self.panel
        p.show_snapshot(snapshot())
        p.show();self.app.processEvents()
        events=[]
        class Watch(QObject):
            def eventFilter(self, obj, event):
                if event.type() in (QEvent.Type.StyleChange,QEvent.Type.Paint):
                    events.append((obj,event.type()))
                return False
        watch=Watch()
        p.plan_status.installEventFilter(watch);p.plot.installEventFilter(watch)
        for _ in range(10):
            p.update_controls(True);p.tick();self.app.processEvents()
        self.assertEqual(events,[])

    def test_stale_connected_feedback_does_not_become_editable_assumed_start(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        report=self.real_snapshot();report['joints'][0]['position_deg']=4.
        p.show_snapshot(json.dumps(report))
        label=p.start_label.text()
        report['joints'][0]['feedback_fresh']=False
        p.show_snapshot(json.dumps(report))
        self.assertEqual(p.start_label.text(),label)
        self.assertEqual(p.start_angle.value(),4.)
        self.assertFalse(p.start_angle.isEnabled())
        self.assertEqual(p.table.item(0,2).text(),'—')
        with self.assertRaisesRegex(ValueError,'新鲜反馈'):p.make_plan()
        self.assertFalse(p.jog_button.isEnabled())

    def test_varying_active_telemetry_is_displayed_at_two_hz(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        plan=MotionPlan.create(
            NAMES[0],MotionSettings.defaults(NAMES[0]),p.limits).to_dict()
        report=self.real_snapshot(True,plan)
        with patch('motor_panel.time.monotonic',return_value=100.) as clock:
            p.show_snapshot(json.dumps(report))
            for step in range(1,25):
                clock.return_value=100.+step*.04
                if step%2==0:
                    report['joints'][0]['position_deg']=step*.01
                    report['session']['elapsed_sec']=step*.04
                    p.show_snapshot(json.dumps(report),force=False)
                p.tick()
            # All samples are ingested, but the table and trace paint at 2 Hz.
            self.assertEqual(p.current_position(),.24)
            self.assertEqual(len(p.plot.trace),2)
            self.assertEqual(p.table.item(0,2).text(),'0.120')

    def test_estop_transition_bypasses_display_throttle(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        report=self.real_snapshot()
        with patch('motor_panel.time.monotonic',return_value=100.) as clock:
            p.show_snapshot(json.dumps(report))
            p.show_session_result('motor_session_prepare',json.dumps({
                'prepared_id':'token','expires_in_sec':20.,'plan':p.make_plan().to_dict()}))
            self.assertTrue(p.jog_button.isEnabled())
            clock.return_value=100.05
            report['session']['estop']=True
            self.assertTrue(p.show_snapshot(json.dumps(report),force=False))
            self.assertFalse(p.jog_button.isEnabled())
            self.assertIn('软件急停已锁定',p.execution_hint.text())

    def test_locked_preview_explains_reset_and_never_submits_prepare(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        report=self.real_snapshot();report['session']['estop']=True
        p.show_snapshot(json.dumps(report))
        calls=[];p.request.connect(lambda *args:calls.append(args))
        p.preview_motion()
        self.assertEqual(calls,[])
        self.assertIn('明确复位急停',p.action_result.text())
        self.assertIn('明确复位急停',p.execution_hint.text())
        self.assertFalse(p.jog_button.isEnabled())

    def test_click_checks_latest_feedback_before_next_display_refresh(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        report=self.real_snapshot()
        calls=[];p.request.connect(lambda *args:calls.append(args))
        with patch('motor_panel.time.monotonic',return_value=100.) as clock:
            p.show_snapshot(json.dumps(report))
            p.show_session_result('motor_session_prepare',json.dumps({
                'prepared_id':'token','expires_in_sec':20.,'plan':p.make_plan().to_dict()}))
            clock.return_value=100.05
            report['joints'][0]['feedback_fresh']=False
            self.assertFalse(p.show_snapshot(json.dumps(report),force=False))
            p.execute_motion()
            self.assertEqual(calls,[])
            self.assertIn('新鲜反馈',p.action_result.text())

    def test_idle_preview_does_not_shrink_as_observation_time_grows(self):
        p=self.panel;p.remote_connected=True;p.remote_idle=True
        report=self.real_snapshot();report['session']['estop']=True
        p.show_snapshot(json.dumps(report));p.preview_motion()
        trace=list(p.plot.trace)
        p.plot_origin-=60.
        p.show_snapshot(json.dumps(report))
        self.assertEqual(list(p.plot.trace),trace)
        self.assertEqual(p.plot.preview[-1][0],p.duration.value())


class FakeWorker(QObject):
    result=Signal(str,str,str,bool)

    def __init__(self,urgent=False):
        super().__init__();self.calls=[];self.urgent=urgent
        self.client=type('FakeClient',(),{'connected':True})()

    @Slot(str,object)
    def execute(self,operation,settings):
        self.calls.append(operation)
        if self.urgent:
            self.result.emit(operation,json.dumps({'mode':'software_only','estop':True,'motor_disable_confirmed':None}),'',True)
        elif operation=='disconnect':
            self.result.emit(operation,'','',False)


class DesktopPriorityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.normal=FakeWorker();self.urgent=FakeWorker(True)
        self.window=Desktop(worker=self.normal,priority_worker=self.urgent,log_directory=Path(self.temp.name))
        self.window.motor_panel.timer.stop()
        self.window.connected=True;self.window.update_buttons()

    def spin_until(self,predicate):
        end=time.monotonic()+2
        while not predicate() and time.monotonic()<end:
            self.app.processEvents();time.sleep(.005)
        self.assertTrue(predicate())

    def tearDown(self):
        w=self.window
        if w.pending:
            self.normal.result.emit(w.pending,'','cancelled',False)
            self.app.processEvents()
        w.close()
        self.spin_until(lambda:not w.thread.isRunning() and not w.priority_thread.isRunning())
        self.temp.cleanup()

    def test_urgent_stop_is_not_queued_behind_slow_snapshot(self):
        w=self.window
        w.dispatch('motor_snapshot')
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        w.motor_panel.stop_motion()
        self.spin_until(lambda:'software_estop_stop' in self.urgent.calls and w.estop_pending is None)
        self.assertEqual(w.pending,'motor_snapshot')
        self.assertTrue(w.motor_panel.estop_latched)
        self.assertIn('须另看固件反馈',w.motor_panel.estop_status.text())

    def test_old_reset_result_cannot_override_a_new_stop(self):
        w=self.window
        w.dispatch_estop('software_estop_reset')
        self.spin_until(lambda:'software_estop_reset' in self.normal.calls)
        w.dispatch_estop('software_estop_stop')
        self.spin_until(lambda:w.estop_pending is None)
        self.normal.result.emit('software_estop_reset',json.dumps({'mode':'software_only','estop':False}),'',True)
        self.spin_until(lambda:self.urgent.calls.count('software_estop_stop')==2 and w.estop_pending is None)
        self.assertTrue(w.motor_panel.estop_latched)

    def ready_panel(self):
        p=self.window.motor_panel
        p.show_snapshot(json.dumps(PanelTests.real_snapshot()))
        self.window.update_buttons()
        p.show_session_result('motor_session_prepare',json.dumps({
            'prepared_id':'token','expires_in_sec':20.,'plan':p.make_plan().to_dict()}))
        return p

    def test_background_poll_keeps_buttons_and_status_stable(self):
        w=self.window;p=self.ready_panel()
        changes=[]
        class Watch(QObject):
            def eventFilter(self,obj,event):
                if event.type() in (QEvent.Type.EnabledChange,QEvent.Type.StyleChange):
                    changes.append((obj,event.type()))
                return False
        watch=Watch()
        for widget in (p.refresh,p.jog_button,p.reset_button,p.preview_button,p.plan_status):
            widget.installEventFilter(watch)
        for _ in range(10):
            status=p.status.text()
            w.dispatch('motor_snapshot')
            self.assertEqual(p.status.text(),status)
            self.assertTrue(p.jog_button.isEnabled())
            self.assertTrue(p.reset_button.isEnabled())
            w.finished_request('motor_snapshot',json.dumps(PanelTests.real_snapshot()),'',True)
            w.poll.stop()
        self.assertEqual(changes,[])

    def test_execute_click_during_read_is_sent_once_after_read(self):
        w=self.window;p=self.ready_panel()
        w.dispatch('motor_snapshot')
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        p.execute_motion()
        self.assertEqual(w.pending,'motor_snapshot')
        self.assertEqual(w.deferred_request[0],'motor_session_start')
        self.assertFalse(p.jog_button.isEnabled())
        self.normal.result.emit('motor_snapshot',json.dumps(PanelTests.real_snapshot()),'',True)
        self.spin_until(lambda:'motor_session_start' in self.normal.calls)
        self.assertEqual(self.normal.calls.count('motor_session_start'),1)
        self.assertIsNone(w.deferred_request)

    def test_stop_cancels_click_waiting_for_read(self):
        w=self.window;p=self.ready_panel()
        w.dispatch('motor_snapshot')
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        p.execute_motion();p.stop_motion()
        self.spin_until(lambda:w.estop_pending is None)
        self.assertIsNone(w.deferred_request)
        self.normal.result.emit('motor_snapshot',json.dumps(PanelTests.real_snapshot()),'',True)
        self.spin_until(lambda:w.pending is None)
        w.poll.stop()
        self.assertNotIn('motor_session_start',self.normal.calls)

    def test_changed_parameters_cancel_click_waiting_for_read(self):
        w=self.window;p=self.ready_panel()
        w.dispatch('motor_snapshot')
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        p.execute_motion();p.kp.setValue(3.)
        self.normal.result.emit('motor_snapshot',json.dumps(PanelTests.real_snapshot()),'',True)
        self.spin_until(lambda:w.pending is None)
        w.poll.stop()
        self.assertNotIn('motor_session_start',self.normal.calls)
        self.assertIn('参数已改变',p.action_result.text())

    def test_reset_click_during_read_is_not_lost(self):
        w=self.window;self.ready_panel()
        w.dispatch('motor_snapshot')
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        w.motor_panel.reset_estop()
        self.assertEqual(w.deferred_request[0],'software_estop_reset')
        self.normal.result.emit('motor_snapshot',json.dumps(PanelTests.real_snapshot()),'',True)
        self.spin_until(lambda:'software_estop_reset' in self.normal.calls)

    def test_slow_idle_poll_and_fast_active_lease_have_separate_cadence(self):
        w=self.window;p=self.ready_panel()
        self.assertEqual(w.motor_poll_interval(),500)
        p.hardware_running=True
        self.assertEqual(w.motor_poll_interval(),100)


if __name__=='__main__':unittest.main()
