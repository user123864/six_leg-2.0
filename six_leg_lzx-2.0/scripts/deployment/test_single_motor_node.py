"""Exercise real node methods without starting ROS, CAN or background threads."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from single_motor_core import SingleMotorCore
from test_single_motor_session import profile


def node_class():
    stubs={'rclpy':SimpleNamespace(), 'rclpy.node':SimpleNamespace(Node=object),
           'std_msgs':SimpleNamespace(), 'std_msgs.msg':SimpleNamespace(Bool=object,String=object),
           'std_srvs':SimpleNamespace(), 'std_srvs.srv':SimpleNamespace(Trigger=object)}
    path=Path(__file__).with_name('single_motor_node.py')
    spec=importlib.util.spec_from_file_location('node_clock_test_target',path)
    module=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,stubs):spec.loader.exec_module(module)
    return module.MotorNode


class ClockTests(unittest.TestCase):
    def test_failed_geometry_is_display_only_and_invalidates_previous_prepare(self):
        import threading,time
        from leg_motion import LegPlanningError
        from test_single_motor_session import FakeCAN
        from test_single_leg_session import test_settings
        cls=node_class();node=cls.__new__(cls);p=profile();node.core=SingleMotorCore(p)
        now=time.monotonic();node.core.samples=FakeCAN(p).receive(now)
        node.core.phase='idle';node.core.disable_confirmed=True;node.core.estop=False;node.core.local_latch=False;node.core.estop_at=now
        node.lock=threading.RLock();original=node.core
        def reject(*_):raise LegPlanningError('motor limit',{'outbound_deg':[0.,18.,-29.]})
        node.leg_planner=SimpleNamespace(plan=reject)
        for operation in ('leg_preview','leg_prepare'):
            node.core.prepared={'token':'old'}
            reply=node.request({'operation':operation,'owner':'a'*32,'settings':test_settings(),'start_deg':[0.,0.,0.]})
            self.assertTrue(reply['planning_failed']);self.assertTrue(reply['preview_only'])
            self.assertNotIn('prepared_id',reply);self.assertIsNone(node.core.prepared)
            self.assertIs(node.core,original);self.assertIsNone(node.core.plan)

    def test_fk_inputs_exclude_stale_legs_and_keep_reference_run_identity(self):
        from single_leg_core import SingleLegCore
        from test_single_leg_session import leg_profile,synthetic_plan,FakeLegIO
        cls=node_class();node=cls.__new__(cls);p=leg_profile();node.core=SingleLegCore(p)
        node.core.samples=FakeLegIO(p).receive(10.)
        node.core.leg_plan=synthetic_plan(p);node.core.run_id='test-leg-run';node.core.phase='moving';node.core.motion_started=9.
        node.core.samples['lm_tibia_joint']['received']=9.8
        positions,metadata=node.capture_foot_inputs(10.)
        self.assertEqual(set(positions),{'lf','lr','rf','rm','rr'})
        self.assertEqual(metadata['lf']['reference_run_id'],'test-leg-run')
        self.assertEqual(metadata['lf']['reference_m'],node.core.leg_plan.sample_foot(1.))
        self.assertNotIn('reference_m',metadata['rr'])

    def test_snapshot_samples_clock_after_lock_and_new_estop_callback(self):
        cls=node_class();node=cls.__new__(cls)
        p=profile()
        for motor in p['motors']:motor['bus']='left'
        node.core=SingleMotorCore(p)
        node.io=SimpleNamespace(mapping={'left':{'interface':'can0'}})
        clock=SimpleNamespace(now=100.)
        class DelayedLock:
            def __enter__(self):
                clock.now+=.02
                node.core.estop_update(True,clock.now)
            def __exit__(self,*_):pass
        node.lock=DelayedLock()
        with patch('time.monotonic',side_effect=lambda:clock.now):
            report=node.snapshot()
        self.assertTrue(report['session']['estop_fresh'],
                        'A callback received while waiting for the lock is fresh, not from the future')
        self.assertEqual(report['session']['estop_age_ms'],0.)

    def test_control_tick_uses_clock_after_waiting_for_shared_lock(self):
        cls=node_class();node=cls.__new__(cls)
        clock=SimpleNamespace(now=100.);ticks=[]
        node.core=SimpleNamespace(phase='idle',estop_at=100.,tick=lambda io,now:ticks.append(now))
        node.io=object();node.journal=SimpleNamespace(failed=False)
        class DelayedLock:
            def __enter__(self):
                clock.now+=.02;node.core.estop_at=clock.now
            def __exit__(self,*_):pass
        class Once:
            done=False
            def is_set(self):return self.done
            def wait(self,delay):self.done=True
        node.lock=DelayedLock();node.exit=Once()
        with patch('time.monotonic',side_effect=lambda:clock.now):node.control()
        self.assertEqual(ticks,[node.core.estop_at],
                         'Control must not reject a fresh e-stop callback using a pre-lock timestamp')


if __name__=='__main__':unittest.main()
