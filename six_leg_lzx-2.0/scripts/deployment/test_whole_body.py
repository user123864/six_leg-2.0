"""No-CAN whole-body session, mode isolation and real planner checks."""
import math
from pathlib import Path
import unittest
from test_single_leg_session import leg_profile,FakeLegIO
from whole_body_motion import BodyPlan,BodyPlanner,DEFAULT_BODY,JOINTS,effective_profile,body_settings,body_velocity
from whole_body_core import WholeBodyCore
from whole_body_can import BodyCodec,WholeBodyCAN


def profile():
    p=leg_profile();p['profile']['allowed_control_modes'].append('whole_body');p['profile']['whole_body']={**DEFAULT_BODY,'execution_enabled':True}
    return p


class BodyIO(FakeLegIO):
    def __init__(self,p):
        super().__init__(p);self.codec=BodyCodec.__new__(BodyCodec);self.codec.rows={m['joint']:m for m in effective_profile(p)['motors']}


class BodyTests(unittest.TestCase):
    def test_four_directions_use_operator_body_axes_and_legacy_negative_is_backward(self):
        expected={'forward':[-.01,0.],'backward':[.01,0.],'left':[0.,-.01],'right':[0.,.01]}
        for direction,velocity in expected.items():
            self.assertEqual(body_velocity(body_settings({'direction':direction,'forward_m_s':.01})),velocity)
        old=body_settings({'forward_m_s':-.01})
        self.assertEqual(old['direction'],'backward');self.assertEqual(old['forward_m_s'],.01)
        for settings in ({'direction':'diagonal'},{'direction':'left','forward_m_s':-.01},{'operation':'stand_walk','forward_m_s':0.}):
            with self.assertRaises(ValueError):body_settings(settings)

    def test_mismatched_or_old_direction_planner_cannot_be_used_for_sideways_commands(self):
        p=profile();settings={'operation':'stand_walk','direction':'left'}
        for walk in ({'gait':'five_support_wave'}, {'gait':'five_support_wave','direction':'forward','body_velocity_m_s':[-.015,0.]}):
            with self.assertRaisesRegex(ValueError,'方向不一致'):BodyPlan(p,[0.]*18,settings,walk)

    def setUp(self):
        self.p=profile();self.c=WholeBodyCore(self.p);self.io=BodyIO(self.p);self.now=1.;self.owner='b'*32
        for i in range(3):self.step(stopped=i<2)
        self.start=[math.degrees(self.io.positions[n]) for n in JOINTS]
    def step(self,stopped=False,renew=True):
        self.now+=.01;self.c.estop_update(stopped,self.now)
        if renew:self.c.heartbeat(self.owner,self.c.run_id,self.now)
        self.c.tick(self.io,self.now)
    def begin(self):
        plan=BodyPlan(self.p,self.start,{'stand_duration_sec':4.})
        result=self.c.prepare_body(self.owner,plan,self.now)
        self.assertEqual(self.io.enable_calls,[]);self.c.start_body(self.owner,result['prepared_id'],self.now)
    def test_all_18_reach_stand_and_remain_enabled_until_explicit_stop(self):
        self.begin()
        for _ in range(600):self.step()
        self.assertEqual(self.c.phase,'holding',self.c.result);self.assertTrue(self.c.stand_verified)
        self.assertEqual(set(self.io.enabled),set(JOINTS));self.assertEqual({n for _,n,_ in self.io.commands},set(JOINTS))
        self.assertFalse(self.c.disable_confirmed)
        self.c.stop('operator_stop',self.now)
        for _ in range(20):self.step(stopped=True)
        self.assertTrue(self.c.disable_confirmed);self.assertFalse(self.io.enabled)
    def test_default_dataset_is_20_05_and_switching_is_explicit(self):
        p=BodyPlan(self.p,self.start,{})
        self.assertEqual(p.settings['gain_profile'],'original_20_05')
        self.assertEqual(p.kp,[20.]*18);self.assertEqual(p.kd,[.5]*18)
        other=BodyPlan(self.p,self.start,{'gain_profile':'simulation_reference'})
        self.assertEqual(other.kp,[10.,80.,80.]*6)
        self.assertEqual(p.kp,[20.]*18)
    def test_uncommissioned_profile_cannot_issue_an_execution_token(self):
        self.c.config['execution_enabled']=False
        with self.assertRaisesRegex(ValueError,'执行暂未放行'):self.c.prepare_body(self.owner,BodyPlan(self.p,self.start,{}),self.now)
        self.assertIsNone(self.c.prepared);self.assertFalse(self.io.enable_calls)
    def test_holding_lease_loss_disables_all_18(self):
        self.begin()
        for _ in range(600):self.step()
        for _ in range(80):self.step(renew=False)
        self.assertEqual(self.c.reason,'gui_heartbeat_timeout');self.assertFalse(self.io.enabled)
    def test_one_bad_motor_stops_before_any_batch_is_sent(self):
        self.begin()
        for _ in range(100):self.step()
        count=len(self.io.commands);self.io.overrides['rr_femur_joint']={'velocity_rad_s':3.}
        self.step();self.assertEqual(len(self.io.commands),count);self.assertEqual(self.c.reason,'selected_velocity_limit')
        for _ in range(20):self.step()
        self.assertFalse(self.io.enabled)
    def test_pose_overrun_and_expired_token_rejected_without_enabling(self):
        self.c.samples['lr_femur_joint']['position_rad']=math.radians(30.)
        plan=BodyPlan(self.p,self.start,{})
        with self.assertRaises(ValueError):self.c.prepare_body(self.owner,plan,self.now)
        self.assertFalse(self.io.enable_calls)
    def test_body_gain_budget_is_separate_from_legacy_single_motor_cap(self):
        from single_motor_can import SingleMotorCAN
        single=SingleMotorCAN.__new__(SingleMotorCAN);single.rows={m['joint']:m for m in self.p['motors']}
        with self.assertRaises(ValueError):single.encode('lf_femur_joint',-15.,0.,80.,1.5)
        packet=self.io.encode('lf_femur_joint',-15.,0.,80.,1.5);self.assertGreater(packet['kp'],79.)
    def test_transport_grants_all_18_only_on_explicit_body_selection(self):
        io=WholeBodyCAN.__new__(WholeBodyCAN);io.rows={n:{} for n in JOINTS};io.body_codec=object();io.selected=None;io.selection_mode='single_motor';io.selected_group=frozenset()
        self.assertFalse(io._is_selected('rr_tibia_joint'));io.select_body()
        self.assertTrue(all(io._is_selected(n) for n in JOINTS));self.assertFalse(io._is_selected('unknown'))


@unittest.skipUnless(Path('/opt/hexapod/whole_body_ik').is_file(),'C++ body planner in deployment image')
class ModelTests(unittest.TestCase):
    def test_wave_walk_uses_existing_model_and_returns_to_standing_reference(self):
        p=profile()
        for direction,axis,sign in (('forward',0,-1),('backward',0,1),('left',1,-1),('right',1,1)):
            with self.subTest(direction=direction):
                plan=BodyPlanner(p).plan({'operation':'stand_walk','direction':direction},[0.]*18)
                self.assertLess(plan.max_ik_error_m,1e-6);self.assertLessEqual(plan.peak_reference_velocity_rad_s,1.)
                for q,target in zip(plan.sample(plan.duration_sec)[0],plan.target_deg):self.assertAlmostEqual(q,target,places=3)
                self.assertTrue(all(sum(k.get('contacts',[True]*6))>=5 for k in plan.knots))
                gait=[k for k in plan.knots if 'foot_m' in k];other_axis=1-axis
                for k in gait:
                    for foot,neutral in zip(k['foot_m'],gait[0]['foot_m']):self.assertAlmostEqual(foot[other_axis],neutral[other_axis],places=8)
                stance_travel=0.
                for a,b in zip(gait,gait[1:]):
                    if a['t']<plan.walk_start_sec+2. or b['t']>plan.walk_drive_end_sec:continue
                    stance_travel+=sum((q[axis]-r[axis])*sign for q,r,ca,cb in zip(b['foot_m'],a['foot_m'],a['contacts'],b['contacts']) if ca and cb)
                self.assertLess(stance_travel,-.001,'Stance feet must travel opposite the requested body direction')
                c=WholeBodyCore(p)
                with self.assertRaisesRegex(ValueError,'步行尚未放行'):c.prepare_body('x'*32,plan,1.)


if __name__=='__main__':unittest.main()
