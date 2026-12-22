"""No-CAN tests of the real state machine and real MIT encoder."""
from dataclasses import replace
import math
import struct
from pathlib import Path
import unittest
import yaml
from single_motor_core import SingleMotorCore
from single_motor_can import SingleMotorCAN

ROOT=Path(__file__).resolve().parents[2]


def profile():
    path=ROOT/'deploy/robot/jetson/coordinates-20261204/motors.bench.yaml'
    if path.exists():return yaml.safe_load(path.read_text())
    names=[l+'_'+j+'_joint' for l in ('lf','lm','lr','rf','rm','rr') for j in ('coxa','femur','tibia')]
    return {'profile':{'coordinate_alignment_confirmed':True,'allowed_control_modes':['single_motor'],
                      'single_motor_limits':{'actual_velocity_limit_rad_s':1.}},'motors':[
        {'joint':n,'calibration':{'velocity_limit_rad_s':.5,'effort_limit_nm':3.},
         'operating_limits':{'position_min_rad':math.radians({'coxa':-50,'femur':-90,'tibia':-10}[n.split('_')[1]]),
         'position_max_rad':math.radians({'coxa':50,'femur':10,'tibia':130}[n.split('_')[1]]),'kp_max':20.,'kd_max':2.}}
        for n in names]}


class FakeCAN:
    def __init__(self,p):
        self.rows={m['joint']:m for m in p['motors']};self.codec=SingleMotorCAN.__new__(SingleMotorCAN);self.codec.rows=self.rows
        self.positions={n:0. for n in self.rows};self.enabled=None;self.selected=None;self.enable_calls=[];self.commands=[]
        self.disable_calls=0;self.now=1.;self.follow=True;self.missing=False;self.confirm_disable=True
    def receive(self,now):
        self.now=now
        if self.missing:return {}
        return {n:{'status':1 if self.enabled==n else 0,'received':now,'received_ns':int(now*1e9),
            'position_rad':q,'velocity_rad_s':0.,'effort_nm':0.,'mos_temp':25,'coil_temp':25} for n,q in self.positions.items()}
    def query_next(self):pass
    def disable_all(self):
        self.disable_calls+=1
        if self.confirm_disable:self.enabled=None
        return {n:int(self.now*1e9) for n in self.rows}
    def enable(self,n):self.enabled=n;self.enable_calls.append(n);return int(self.now*1e9)
    def encode(self,*args):return self.codec.encode(*args)
    def send_command(self,n,*args):return self.send_encoded(n,self.encode(n,*args))
    def send_encoded(self,n,packet):
        self.commands.append((n,packet))
        if self.follow and self.enabled==n:self.positions[n]=packet['position_rad']
        return {k:v for k,v in packet.items() if k!='raw'}


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.p=profile();self.c=SingleMotorCore(self.p);self.io=FakeCAN(self.p);self.now=1.
        self.c.estop_update(True,self.now);self.step();self.step()
        self.c.estop_update(False,self.now)
        self.owner='a'*32
        self.settings={'mode':'relative','target_deg':1.,'delta_deg':1.,'preview_start_deg':0.,'duration_sec':1.,'kp':2.,'kd':.1,'speed_limit_deg_s':2.5}
    def step(self,renew=True,estop=True):
        self.now+=.01
        if estop:self.c.estop_update(False,self.now)
        if renew:self.c.heartbeat(self.owner if hasattr(self,'owner') else None,self.c.run_id,self.now)
        self.c.tick(self.io,self.now)
    def start(self):
        prepared=self.c.prepare(self.owner,'lf_coxa_joint',self.settings,self.now)
        self.c.start(self.owner,prepared['prepared_id'],self.now);self.io.selected='lf_coxa_joint'
    def test_preparation_never_enables_and_rejects_invalid_limits(self):
        self.c.prepare(self.owner,'lf_coxa_joint',self.settings,self.now)
        for change in ({'delta_deg':60.},{'kp':20.1},{'kd':2.1},{'duration_sec':.5,'delta_deg':20.}):
            with self.assertRaises(ValueError):self.c.prepare(self.owner,'lf_coxa_joint',dict(self.settings,**change),self.now)
        self.assertEqual(self.io.enable_calls,[])

    def test_all_motors_are_read_with_freshness_margin_without_enable_frames(self):
        io=SingleMotorCAN.__new__(SingleMotorCAN)
        io.rows={f'{side}_{index}':{'bus':side,'command_id':index+1}
                 for side in ('left','right') for index in range(9)}
        io.query_index=0;sent=[]
        io._send=lambda name,payload,kind:sent.append((name,payload,kind))
        for _ in range(5):io.query_next()
        self.assertEqual(len(sent),20)
        self.assertEqual({name for name,_,_ in sent},set(io.rows))
        for name,payload,kind in sent:
            self.assertEqual(kind,'state')
            self.assertEqual(payload,struct.pack('<HBB4x',io.rows[name]['command_id'],0xCC,0))
    def test_normal_session_only_enables_selected_motor_and_confirms_disable(self):
        self.start()
        for _ in range(220):self.step()
        self.assertEqual(self.io.enable_calls,['lf_coxa_joint'])
        self.assertTrue(self.c.result['passed']);self.assertTrue(self.c.disable_confirmed)
        self.assertTrue(all(n=='lf_coxa_joint' for n,_ in self.io.commands))
    def test_client_loss_stops_and_latches(self):
        self.start()
        for _ in range(80):self.step()
        for _ in range(60):self.step(renew=False)
        self.assertEqual(self.c.reason,'gui_heartbeat_timeout');self.assertTrue(self.c.local_latch)
        self.assertIsNone(self.io.enabled)
    def test_estop_source_loss_stops(self):
        self.start()
        for _ in range(80):self.step()
        for _ in range(20):self.step(estop=False)
        self.assertEqual(self.c.reason,'estop_or_source_lost');self.assertIsNone(self.io.enabled)
    def test_feedback_loss_and_unselected_enable_stop(self):
        self.start()
        for _ in range(80):self.step()
        self.io.missing=True
        for _ in range(20):self.step()
        self.assertEqual(self.c.reason,'selected_feedback_timeout');self.assertGreater(self.io.disable_calls,1)
    def test_scheduling_gap_stops_without_replaying(self):
        self.start()
        for _ in range(80):self.step()
        count=len(self.io.commands);self.now+=.05;self.step()
        self.assertEqual(len(self.io.commands),count);self.assertEqual(self.c.reason,'control_scheduling_gap')
    def test_no_motion_replay_after_stop_or_expired_prepare(self):
        p=self.c.prepare(self.owner,'lf_coxa_joint',self.settings,self.now)
        with self.assertRaises(ValueError):self.c.start(self.owner,p['prepared_id'],self.now+21)
        self.start()
        for _ in range(80):self.step()
        self.c.stop('operator_stop',self.now)
        for _ in range(10):self.step()
        count=len(self.io.enable_calls)
        for _ in range(20):self.step()
        self.assertEqual(len(self.io.enable_calls),count)
    def test_motion_after_preflight_requires_new_prepare(self):
        p=self.c.prepare(self.owner,'lf_coxa_joint',self.settings,self.now)
        self.c.samples['lf_coxa_joint']['position_rad']=math.radians(1)
        with self.assertRaises(ValueError):self.c.start(self.owner,p['prepared_id'],self.now)
    def test_tracking_failure_stops(self):
        self.settings['delta_deg']=10.;self.settings['duration_sec']=10.;self.io.follow=False;self.start()
        for _ in range(1150):self.step()
        self.assertEqual(self.c.reason,'position_tracking_error');self.assertIsNone(self.io.enabled)
        self.assertGreater(abs(self.c.result['diagnostics']['tracking_error_deg']),5.)
        self.assertLess(abs(self.c.result['diagnostics']['predicted_effort_nm']),.5)

    def test_legacy_gain_session_passes_encoder_and_reports_actual_gains(self):
        self.settings.update(kp=20.,kd=.8)
        self.assertEqual((self.c.capabilities()['max_kp'],self.c.capabilities()['max_kd']),(20.,2.))
        self.start()
        for _ in range(220):self.step()
        self.assertTrue(self.c.result['passed'])
        maximum=max(self.io.commands,key=lambda row:(row[1]['kp'],row[1]['kd']))[1]
        self.assertAlmostEqual(maximum['kp'],20.,delta=500/4095)
        self.assertAlmostEqual(maximum['kd'],.8,delta=5/4095)
        self.assertEqual(self.io.enable_calls,['lf_coxa_joint'])

    def test_stricter_half_nm_profile_budget_is_still_enforced(self):
        for motor in self.p['motors']:motor['calibration']['effort_limit_nm']=.5
        self.settings.update(kp=20.,kd=.8,delta_deg=10.,duration_sec=10.)
        self.io.follow=False;self.start()
        for _ in range(1150):self.step()
        self.assertEqual(self.c.reason,'predicted_torque_limit')
        data=self.c.result['diagnostics']
        self.assertGreater(abs(data['predicted_effort_nm']),.5)
        self.assertLess(abs(data['tracking_error_deg']),5.)
        self.assertEqual(data['effort_limit_nm'],.5)
        self.assertTrue(self.c.local_latch)
        self.assertIsNone(self.io.enabled)
        self.assertTrue(self.c.disable_confirmed)
        elapsed=self.c.session_status(self.now)['elapsed_sec']
        self.assertGreater(elapsed,0.)
        self.step()
        self.assertEqual(self.c.session_status(self.now)['elapsed_sec'],elapsed)

    def test_three_nm_budget_allows_effort_above_old_limit_and_checks_feedback(self):
        self.assertEqual(self.c.capabilities()['max_effort_nm'],3.)
        self.settings.update(kp=20.,kd=.8,delta_deg=3.,duration_sec=3.)
        self.io.follow=False;self.start()
        for _ in range(400):
            self.step()
            if self.c.phase=='moving' and self.c.last_command and self.c.last_command['target_deg']>=2.:
                break
        self.assertEqual(self.c.phase,'moving')
        cmd=self.c.last_command
        predicted=cmd['kp']*cmd['position_rad']+cmd['kd']*cmd['velocity_rad_s']+cmd['effort_nm']
        self.assertGreater(predicted,.5)
        self.assertLess(predicted,3.)
        receive=self.io.receive
        def excess_feedback(now):
            samples=receive(now)
            samples['lf_coxa_joint']['effort_nm']=3.01
            return samples
        self.io.receive=excess_feedback
        self.step()
        self.assertEqual(self.c.reason,'selected_effort_limit')
        self.assertTrue(self.c.local_latch)
        for _ in range(10):self.step()
        self.assertIsNone(self.io.enabled)
        self.assertTrue(self.c.disable_confirmed)

    def check_feedback_limit(self,changes,reason,violations):
        self.start()
        for _ in range(80):self.step()
        receive=self.io.receive
        def inject(now):
            samples=receive(now);samples['lf_coxa_joint'].update(changes)
            return samples
        self.io.receive=inject
        command_count=len(self.io.commands)
        self.step()
        self.assertEqual(self.c.reason,reason)
        self.assertEqual(len(self.io.commands),command_count)
        d=self.c.result['diagnostics']
        self.assertEqual(d['violations'],violations)
        self.assertEqual(d['joint'],'lf_coxa_joint')
        self.assertIn('last_command',d)
        saved=dict(d)
        for _ in range(10):self.step()
        self.assertIsNone(self.io.enabled)
        self.assertTrue(self.c.disable_confirmed)
        self.assertEqual(self.c.result['diagnostics'],saved)
        return d

    def test_velocity_stop_preserves_trigger_value_after_disable(self):
        limit=self.c.actual_velocity_limit_rad_s
        d=self.check_feedback_limit({'velocity_rad_s':limit+.041758},'selected_velocity_limit',['velocity'])
        self.assertEqual(d['velocity_rad_s'],limit+.041758)
        self.assertEqual(d['velocity_limit_rad_s'],limit)

    def test_position_stop_reports_position_and_range(self):
        d=self.check_feedback_limit({'position_rad':math.radians(51.)},'selected_position_limit',['position'])
        self.assertAlmostEqual(d['position_deg'],51.)
        self.assertAlmostEqual(d['position_max_deg'],50.)

    def test_temperature_stop_reports_both_sensor_values(self):
        d=self.check_feedback_limit({'coil_temp':50},'selected_temperature_limit',['temperature'])
        self.assertEqual(d['coil_temp_c'],50)
        self.assertEqual(d['mos_temp_c'],25)

    def test_multiple_feedback_violations_are_all_recorded(self):
        self.check_feedback_limit({'velocity_rad_s':self.c.actual_velocity_limit_rad_s+.05,'effort_nm':3.01},
                                  'selected_velocity_limit',['velocity','effort'])

    def test_reference_and_actual_speed_caps_remain_distinct(self):
        self.assertEqual(self.c.capabilities()['actual_velocity_limit_rad_s'],1.)
        self.assertEqual(self.c.capabilities()['max_velocity_rad_s'],.5)
        self.start()
        for _ in range(80):self.step()
        receive=self.io.receive
        velocity=[.75]
        def inject(now):
            samples=receive(now);samples['lf_coxa_joint']['velocity_rad_s']=velocity[0]
            return samples
        self.io.receive=inject
        count=len(self.io.commands)
        self.step()
        self.assertEqual(self.c.phase,'moving')
        self.assertGreater(len(self.io.commands),count)
        velocity[0]=1.;self.step()
        self.assertEqual(self.c.phase,'moving')
        velocity[0]=1.01;self.step()
        self.assertEqual(self.c.reason,'selected_velocity_limit')
        self.assertEqual(self.c.result['diagnostics']['velocity_limit_rad_s'],1.)
        for _ in range(10):self.step()
        self.assertTrue(self.c.disable_confirmed)

    def test_thirty_degree_two_second_plan_is_allowed_but_faster_reference_is_rejected(self):
        settings=dict(self.settings,mode='absolute',target_deg=30.,duration_sec=2.,speed_limit_deg_s=30.)
        receipt=self.c.prepare(self.owner,'lf_coxa_joint',settings,self.now)
        self.assertAlmostEqual(receipt['plan']['speed_limit_deg_s'],math.degrees(.5))
        self.assertEqual(receipt['plan']['duration_sec'],2.)
        settings['duration_sec']=1.9
        with self.assertRaisesRegex(ValueError,'时长过短'):self.c.prepare(self.owner,'lf_coxa_joint',settings,self.now)
        self.assertEqual(self.io.enable_calls,[])

    def test_velocity_protection_config_rejects_invalid_values_and_keeps_old_default(self):
        self.p['profile'].pop('single_motor_limits',None)
        self.assertEqual(SingleMotorCore(self.p).actual_velocity_limit_rad_s,.2)
        for value in (0.,-1.,float('nan'),float('inf'),True,31.):
            self.p['profile']['single_motor_limits']={'actual_velocity_limit_rad_s':value}
            with self.subTest(value=value),self.assertRaises(ValueError):SingleMotorCore(self.p)

    def test_stricter_profile_budget_is_used_by_preflight_capabilities_and_encoder(self):
        for motor in self.p['motors']:
            motor['operating_limits'].update(kp_max=5.,kd_max=.2)
        self.assertEqual((self.c.capabilities()['max_kp'],self.c.capabilities()['max_kd']),(5.,.2))
        with self.assertRaises(ValueError):
            self.c.prepare(self.owner,'lf_coxa_joint',dict(self.settings,kp=20.,kd=.8),self.now)
        with self.assertRaises(ValueError):
            self.io.encode('lf_coxa_joint',0.,0.,20.,.8)
    def test_exact_zero_boundary_encodes_inside_motor_limits(self):
        for name in ('lf_femur_joint','lf_tibia_joint'):
            encoded=self.io.encode(name,0.,0.,2.,.1)
            limits=self.io.rows[name]['operating_limits']
            self.assertGreaterEqual(encoded['position_rad'],limits['position_min_rad'])
            self.assertLessEqual(encoded['position_rad'],limits['position_max_rad'])
            self.assertNotEqual(encoded['kp'],2.)
    def test_outside_selected_start_is_rejected_without_pulling_it_home(self):
        self.c.samples['rm_femur_joint']['position_rad']=math.radians(11.)
        with self.assertRaisesRegex(ValueError,'当前位置超出'):self.c.prepare(self.owner,'rm_femur_joint',self.settings,self.now)
        self.assertEqual(self.io.enable_calls,[])

    def test_all_femurs_accept_positive_start_and_ten_degree_target(self):
        settings=dict(self.settings,mode='absolute',target_deg=10.,duration_sec=10.)
        for name in self.c.motors:
            if '_femur_' not in name:continue
            with self.subTest(joint=name):
                self.c.samples[name]['position_rad']=math.radians(5.)
                prepared=self.c.prepare(self.owner,name,settings,self.now)
                self.assertAlmostEqual(prepared['plan']['start_deg'],5.)
                self.assertEqual(prepared['plan']['target_deg'],10.)
                encoded=self.io.encode(name,10.,0.,2.,.1)
                self.assertLessEqual(encoded['position_rad'],math.radians(10.))
                self.assertGreater(encoded['position_rad'],math.radians(9.97))
                with self.assertRaisesRegex(ValueError,'超出机械'):
                    self.c.prepare(self.owner,name,dict(settings,target_deg=10.1),self.now)
        self.assertEqual(self.io.enable_calls,[])
    def test_missing_disable_ack_never_reports_confirmed(self):
        self.start()
        for _ in range(80):self.step()
        self.io.confirm_disable=False;self.c.stop('operator_stop',self.now)
        for _ in range(40):self.step()
        self.assertFalse(self.c.disable_confirmed)


if __name__=='__main__':unittest.main()
