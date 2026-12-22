"""No-CAN checks for synchronized leg control and the real MIT encoder."""
import copy
import math
from pathlib import Path
import sys
import unittest

from single_motor_can import SingleMotorCAN
from single_leg_can import SingleLegCAN
from single_leg_core import SingleLegCore,copy_idle_state
from test_single_motor_session import profile
from leg_motion import LegPlan,LegPlanner,LegPlanningError,LEGS,leg_settings


def leg_profile():
    p=profile()
    if 'single_leg' not in p['profile']['allowed_control_modes']:p['profile']['allowed_control_modes'].append('single_leg')
    p['profile']['single_leg_test_legs']=['lf']
    for i,m in enumerate(p['motors']):
        kind=m['joint'].split('_')[1]
        m.setdefault('bus','left' if i<9 else 'right')
        m.setdefault('command_id',i%9+1)
        m['calibration'].setdefault('motor_zero_rad',0.)
        m['calibration'].setdefault('direction',-1 if kind in ('coxa','tibia') or m['joint']=='rf_femur_joint' else 1)
    return p


def test_settings():
    return {'leg':'lf','offset_mm':[1.,-1.,1.],'duration_sec':4.,'return_to_start':True,
            'kp':[20.,20.,20.],'kd':[.5,.8,.8]}


def synthetic_plan(p,leg='lf'):
    start=[0.,-15.,30.];knots=[]
    for i in range(5):
        s=(0.,.5,1.,.5,0.)[i]
        knots.append({'t':float(i),'q':[start[j]+s*(.6,-.6,.6)[j] for j in range(3)],
                      'v':[0.,0.,0.],'foot_m':[.3+s*.001,.3-s*.001,-.05+s*.001]})
    payload={'solver':'hexapod_model::RobotModel::inverse_kinematics','frame':'base_link',
             'leg':leg,'knots':knots,'max_ik_error_m':1e-8,'max_jacobian_condition':12.}
    settings=test_settings();settings['leg']=leg
    return LegPlan(payload,settings,p,start)


class FakeLegIO:
    def __init__(self,p):
        self.rows={m['joint']:m for m in p['motors']}
        self.codec=SingleMotorCAN.__new__(SingleMotorCAN);self.codec.rows=self.rows
        self.positions={n:0. for n in self.rows};self.positions.update(lf_femur_joint=math.radians(-15),lf_tibia_joint=math.radians(30))
        self.enabled=set();self.commands=[];self.enable_calls=[];self.disable_calls=0
        self.now=1.;self.follow=True;self.overrides={}
    def receive(self,now):
        self.now=now
        return {n:{'status':int(n in self.enabled),'received':now,'received_ns':round(now*1e9),
                   'position_rad':q,'velocity_rad_s':0.,'effort_nm':0.,'mos_temp':25,'coil_temp':25,
                   **self.overrides.get(n,{})} for n,q in self.positions.items()}
    def query_next(self):pass
    def encode(self,*args):return self.codec.encode(*args)
    def send_encoded(self,name,packet):
        self.commands.append((self.now,name,packet))
        if self.follow and name in self.enabled:self.positions[name]=packet['position_rad']
        return {k:v for k,v in packet.items() if k!='raw'}
    def enable(self,name):
        self.enabled.add(name);self.enable_calls.append(name);return round(self.now*1e9)
    def disable_all(self):
        self.disable_calls+=1;self.enabled.clear()
        return {n:round(self.now*1e9) for n in self.rows}


class LegSessionTests(unittest.TestCase):
    def setUp(self):
        self.p=leg_profile();self.c=SingleLegCore(self.p);self.io=FakeLegIO(self.p)
        self.now=1.;self.owner='l'*32;self.plan=synthetic_plan(self.p)
        self.step(released=False);self.step(released=False);self.step()
    def step(self,released=True,renew=True):
        self.now+=.01;self.c.estop_update(not released,self.now)
        if renew:self.c.heartbeat(self.owner,self.c.run_id,self.now)
        self.c.tick(self.io,self.now)
    def start(self):
        p=self.c.prepare_leg(self.owner,self.plan,self.now)
        self.c.start_leg(self.owner,p['prepared_id'],self.now)
    def test_preflight_does_not_enable_and_all_three_share_one_clock(self):
        self.start()
        self.assertEqual(self.io.enable_calls,[])
        for _ in range(700):self.step()
        self.assertTrue(self.c.result['passed'],self.c.result)
        self.assertEqual(self.io.enable_calls,self.plan.joints)
        self.assertEqual({n for _,n,_ in self.io.commands},set(self.plan.joints))
        counts={}
        for t,n,p in self.io.commands:counts[t]=counts.get(t,0)+1
        self.assertTrue(all(count==3 for count in counts.values()))
        self.assertTrue(self.c.disable_confirmed)
        self.assertFalse(self.io.enabled)
        self.assertEqual(self.c.session_status(self.now)['mode'],'single_leg')
    def test_unmoving_round_trip_is_not_reported_as_success(self):
        self.io.follow=False;self.start()
        for _ in range(700):self.step()
        self.assertFalse(self.c.result['passed'])
        self.assertEqual(self.c.reason,'leg_motion_not_observed')
        self.assertTrue(self.c.disable_confirmed)
    def test_one_joint_fault_stops_entire_leg_before_another_batch(self):
        self.start()
        for _ in range(100):self.step()
        before=len(self.io.commands)
        self.io.overrides['lf_femur_joint']={'velocity_rad_s':self.c.actual_velocity_limit_rad_s+.1}
        self.step()
        self.assertEqual(self.c.reason,'selected_velocity_limit')
        self.assertEqual(self.c.result['diagnostics']['joint'],'lf_femur_joint')
        self.assertEqual(len(self.io.commands),before)
        for _ in range(10):self.step()
        self.assertFalse(self.io.enabled)

    def test_settling_timeout_identifies_actual_error_on_each_joint(self):
        self.start()
        self.io.overrides['lf_femur_joint']={'position_rad':math.radians(-15.4)}
        for _ in range(750):self.step()
        self.assertEqual(self.c.reason,'target_not_reached')
        d=self.c.result['diagnostics']
        self.assertAlmostEqual(d['joints']['lf_femur_joint']['error_deg'],.4)
        self.assertEqual(d['position_tolerance_deg'],.3)
        self.assertTrue(self.c.disable_confirmed)
    def test_heartbeat_loss_and_other_motor_enable_stop_the_group(self):
        self.start()
        for _ in range(100):self.step()
        for _ in range(60):self.step(renew=False)
        self.assertEqual(self.c.reason,'gui_heartbeat_timeout')
        self.assertFalse(self.io.enabled)
    def test_unselected_motor_must_remain_disabled(self):
        self.start()
        for _ in range(100):self.step()
        self.io.enabled.add('rf_coxa_joint');self.step()
        self.assertEqual(self.c.reason,'unselected_motor_not_disabled_or_stale')
        for _ in range(10):self.step()
        self.assertFalse(self.io.enabled)
    def test_prepare_drift_owner_expiry_and_mode_switch_are_checked(self):
        p=self.c.prepare_leg(self.owner,self.plan,self.now)
        with self.assertRaises(ValueError):self.c.start_leg('x'*32,p['prepared_id'],self.now)
        with self.assertRaises(ValueError):self.c.start_leg(self.owner,p['prepared_id'],self.now+21)
        self.c.samples['lf_tibia_joint']['position_rad']+=math.radians(.3)
        with self.assertRaises(ValueError):self.c.start_leg(self.owner,p['prepared_id'],self.now)
        self.assertEqual(self.io.enable_calls,[])
        self.c.phase='moving'
        with self.assertRaises(ValueError):copy_idle_state(self.c,SingleLegCore(self.p))
    def test_plan_rejects_overrun_gain_and_too_fast_trajectory(self):
        settings=test_settings();settings['kp'][1]=21.
        with self.assertRaises(ValueError):LegPlan(self.plan.payload,settings,self.p,self.plan.start_deg)
        raw=copy.deepcopy(self.plan.payload);raw['knots'][2]['q'][2]=131.
        with self.assertRaises(ValueError):LegPlan(raw,test_settings(),self.p,self.plan.start_deg)

    def test_100mm_boundary_is_a_vector_length_limit(self):
        for offset in ([100.,0.,0.],[-100.,0.,0.],[60.,80.,0.]):
            settings=test_settings();settings['offset_mm']=offset;leg_settings(settings)
        for offset in ([100.001,0.,0.],[100.,1.,0.]):
            settings=test_settings();settings['offset_mm']=offset
            with self.assertRaisesRegex(ValueError,'100 mm'):leg_settings(settings)

    def test_large_joint_excursion_uses_mechanical_and_velocity_limits(self):
        raw=copy.deepcopy(self.plan.payload);settings=test_settings();settings['duration_sec']=30.
        for i,k in enumerate(raw['knots']):
            k['t']=i*7.5;k['q']=[s+(q-s)*60 for q,s in zip(k['q'],self.plan.start_deg)]
        plan=LegPlan(raw,settings,self.p,self.plan.start_deg)
        self.assertGreater(plan.sample(15.)[0][0],3.)
        short=copy.deepcopy(raw);settings['duration_sec']=1.
        for i,k in enumerate(short['knots']):k['t']=i*.25
        with self.assertRaisesRegex(ValueError,'总时长至少需'):LegPlan(short,settings,self.p,self.plan.start_deg)
        raw['knots'][2]['q'][0]=51.;settings['duration_sec']=30.
        with self.assertRaisesRegex(ValueError,'机械限位'):LegPlan(raw,settings,self.p,self.plan.start_deg)


class CANSelectionTests(unittest.TestCase):
    def test_each_leg_session_only_commands_its_own_three_motors(self):
        for leg in LEGS:
            with self.subTest(leg=leg):
                p=leg_profile();p['profile']['single_leg_test_legs']=list(LEGS)
                c=SingleLegCore(p);io=FakeLegIO(p);plan=synthetic_plan(p,leg);now=1.;owner='m'*32
                for n,q in zip(plan.joints,plan.start_deg):io.positions[n]=math.radians(q)
                for i in range(3):
                    now+=.01;c.estop_update(i<2,now);c.tick(io,now)
                token=c.prepare_leg(owner,plan,now)['prepared_id'];c.start_leg(owner,token,now)
                for i in range(700):
                    now+=.01;c.estop_update(False,now);c.heartbeat(owner,c.run_id,now);c.tick(io,now)
                self.assertTrue(c.result['passed'],c.result)
                self.assertEqual(set(io.enable_calls),set(plan.joints))
                self.assertEqual({n for _,n,_ in io.commands},set(plan.joints))
                self.assertTrue(c.disable_confirmed)

    def test_permission_is_exactly_one_complete_leg(self):
        io=SingleLegCAN.__new__(SingleLegCAN)
        io.rows={m['joint']:m for m in leg_profile()['motors']}
        io.selected=None;io.selection_mode='single_motor';io.selected_group=frozenset()
        io.select_leg(['lf_coxa_joint','lf_femur_joint','lf_tibia_joint'])
        self.assertTrue(io._is_selected('lf_tibia_joint'))
        self.assertFalse(io._is_selected('rf_tibia_joint'))
        with self.assertRaises(ValueError):io.enable('rf_tibia_joint')
        with self.assertRaises(ValueError):io.select_leg(['lf_coxa_joint','rf_femur_joint','lf_tibia_joint'])
        io.select_motor('rm_coxa_joint')
        self.assertTrue(io._is_selected('rm_coxa_joint'))
        self.assertFalse(io._is_selected('lf_coxa_joint'))


@unittest.skipUnless(Path('/opt/hexapod/single_leg_ik').is_file(),'C++ model bridge available in deployment image')
class RealIKTests(unittest.TestCase):
    def test_100mm_cartesian_path_passes_full_model_checks(self):
        p=leg_profile();settings=test_settings()
        settings.update(offset_mm=[-60.,-60.,math.sqrt(2800.)],duration_sec=180.)
        plan=LegPlanner(p).plan(settings,[0.,-15.,30.])
        self.assertAlmostEqual(sum(x*x for x in settings['offset_mm']),10000.)
        self.assertGreater(max(abs(q-s) for k in plan.knots for q,s in zip(k['q'],plan.start_deg)),3.)
        self.assertLess(plan.payload['max_ik_error_m'],1e-6)

    def test_all_six_fk_poses_agree_with_individual_fk_and_ik_origin(self):
        p=leg_profile();planner=LegPlanner(p)
        positions={leg:[0.,-15.,30.] for leg in LEGS};feet=planner.feedback(positions)
        self.assertEqual(set(feet),set(LEGS))
        offsets={'lf':[3.,-3.,3.],'lm':[1.,-1.,1.],'lr':[3.,3.,3.],
                 'rf':[3.,3.,3.],'rm':[1.,-1.,1.],'rr':[3.,-3.,3.]}
        for leg in LEGS:
            with self.subTest(leg=leg):
                settings=test_settings();settings.update(leg=leg,offset_mm=offsets[leg],duration_sec=6.)
                plan=planner.plan(settings,positions[leg])
                for a,b in zip(feet[leg],plan.to_dict()['foot_start_m']):self.assertAlmostEqual(a,b,places=9)
                for a,b in zip(plan.to_dict()['foot_outbound_m'],plan.sample_foot(3.)):self.assertAlmostEqual(a,b,places=7)
                for a,b in zip(plan.sample_foot(6.),feet[leg]):self.assertAlmostEqual(a,b,places=7)
                endpoint=planner.feedback({leg:plan.sample(3.)[0]})[leg]
                for a,b in zip(endpoint,plan.sample_foot(3.)):self.assertAlmostEqual(a,b,places=6)

    def test_real_cpp_ik_moves_three_joints_and_returns_to_start(self):
        p=leg_profile();settings=test_settings();settings['duration_sec']=6.
        plan=LegPlanner(p).plan(settings,[0.,-15.,30.])
        self.assertLess(plan.payload['max_ik_error_m'],1e-6)
        for name,bounds in plan.to_dict()['joint_ranges_deg'].items():self.assertGreater(bounds[1]-bounds[0],.05,name)
        for a,b in zip(plan.sample(6.)[0],plan.start_deg):self.assertAlmostEqual(a,b,places=4)
        summary=plan.to_dict()
        self.assertEqual(summary['outbound_deg'],plan.sample(3.)[0]);self.assertEqual(summary['end_deg'],plan.sample(6.)[0])

    def test_rejected_cpp_ik_still_returns_full_candidate_angles_without_execution_plan(self):
        p=leg_profile();settings=test_settings();settings.update(offset_mm=[3.,-15.,-14.],duration_sec=3.)
        start=[1.6501988835117494,-.40435336880751477,-2.3277639880000174]
        with self.assertRaises(LegPlanningError) as caught:LegPlanner(p).plan(settings,start)
        error=caught.exception;diag=error.diagnostics;self.assertTrue(diag['complete'])
        self.assertEqual(diag['failure']['joint'],'lf_tibia_joint');self.assertEqual(diag['failure']['sample'],51)
        self.assertAlmostEqual(diag['failure']['motor_deg'][2],-10.105,places=2)
        self.assertLess(diag['last_valid']['t'],diag['failure']['time_sec'])
        self.assertAlmostEqual(diag['outbound_deg'][1],18.112,places=2);self.assertAlmostEqual(diag['outbound_deg'][2],-28.86,places=2)
        for a,b in zip(diag['end_deg'],start):self.assertAlmostEqual(a,b,places=3)
        self.assertNotIn('prepared_id',error.reply());self.assertTrue(error.reply()['preview_only'])

    def test_singularity_returns_exact_stop_pose_and_last_valid_sample(self):
        p=leg_profile();settings=test_settings();settings.update(offset_mm=[3.,18.,15.],duration_sec=3.)
        with self.assertRaises(LegPlanningError) as caught:
            LegPlanner(p).plan(settings,[1.6501988835117494,-.40435336880751477,-2.3277639880000174])
        diag=caught.exception.diagnostics;failure=diag['failure']
        self.assertEqual(failure['reason'],'singularity');self.assertEqual(len(failure['motor_deg']),3)
        self.assertGreater(failure['condition_number'],failure['condition_limit'])
        self.assertLess(diag['last_valid']['t'],failure['time_sec']);self.assertFalse(diag['complete'])
        self.assertIsNone(diag['end_deg']);self.assertIsNotNone(diag['endpoint_attempt'])
        self.assertEqual(len(diag['endpoint_attempt']['motor_deg']),3)
        self.assertNotIn('prepared_id',caught.exception.reply())


if __name__=='__main__':unittest.main()
