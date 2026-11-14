import csv
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from protocol import State
from trajectory import QuinticPlan, TrackingRecord, trajectory_settings
from ui_server import MotorController, DemoBus

class PlannerTest(unittest.TestCase):
    def test_endpoints_and_analytic_peaks_both_directions(self):
        for target in (.03,-.03):
            settings=trajectory_settings(dict(target=target,duration=0))
            plan=QuinticPlan.create(2.,settings)
            self.assertAlmostEqual(plan.sample(0)['q'],2.)
            self.assertAlmostEqual(plan.sample(plan.duration)['q'],2.+target)
            for t in (-1,0,plan.duration,plan.duration+1):
                self.assertAlmostEqual(plan.sample(t)['dq'],0.)
                self.assertAlmostEqual(plan.sample(t)['ddq'],0.)
            preview=plan.preview()
            for peak,limit in [('velocity','v_max'),('acceleration','a_max'),('jerk','j_max')]:
                self.assertLessEqual(preview['peak_reference_'+peak],settings[limit]+1e-9)
            self.assertAlmostEqual(plan.sample(plan.duration/2)['dq'],target*1.875/plan.duration)
    def test_rejects_unreachable_or_invalid_before_enable(self):
        for data in ({'kp':0},{'target':True},{'duration':math.nan},{'v_max':2},
                     {'position_tolerance':.05},{'hold_seconds':5,'settle_timeout':5}):
            with self.assertRaises(ValueError):trajectory_settings(data)
        for start,data in [(12.49,{}),(2,{'target':1}), (2,{'duration':.1}),
                           (2,{'target_mode':'absolute','target':-12})]:
            with self.assertRaises(ValueError):QuinticPlan.create(start,trajectory_settings(data))
    def test_absolute_and_stationary_reference(self):
        plan=QuinticPlan.create(2,trajectory_settings(dict(target_mode='absolute',target=2,duration=0)))
        self.assertEqual(plan.duration,.05)
        self.assertEqual(plan.sample(.02)['q'],2)

class MeasurementsTest(unittest.TestCase):
    def setUp(self):
        self.settings=trajectory_settings(dict(duration=3))
        self.plan=QuinticPlan.create(2.,self.settings)
        self.record=TrackingRecord(self.plan,self.settings,10.)
    def feed(self,t,error=0,dq=0,status=1):
        self.record.observe(State(status,self.plan.sample(t)['q']-error,dq,0,25,24,10+t))
    def test_noisy_reported_velocity_does_not_fake_position_movement(self):
        for i in range(220):self.feed(i*.02,dq=(-1)**i*.08)
        self.assertTrue(self.record.qualified)
        self.record.completion='met'
        self.assertTrue(self.record.finish(self.record.last_state,'通过')['passed'])
        self.assertFalse(self.record.finish(None,'通过')['passed'])
    def test_error_and_hold_reset_and_csv(self):
        for i in range(180):self.feed(i*.02,error=.008)
        self.assertFalse(self.record.qualified)
        for i in range(180,220):self.feed(i*.02)
        self.assertFalse(self.record.qualified)
        self.feed(4.4,error=.006)
        self.assertIsNone(self.record.settled_since)
        self.feed(4.42)
        self.assertEqual(self.record.settled_since,14.42)
        self.record.completion='not_met'
        self.assertFalse(self.record.finish(self.record.last_state,'超时')['passed'])
        self.assertAlmostEqual(self.record.max_error,.008)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'samples.csv';self.record.save_csv(path)
            with path.open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),len(self.record.samples))
            self.assertIn('q_des_rad',rows[0])

class IntegrationTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.bus=DemoBus()
        self.controller=MotorController(lambda:self.bus,demo=True,log_path=Path(self.temp.name)/'run.jsonl')
        self.controller.submit('connect')
    def tearDown(self):
        self.controller.close();self.temp.cleanup()
    def wait(self,timeout=8):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            self.controller.heartbeat();state=self.controller.snapshot()
            if state['phase'] in ('disabled','fault'):return state
            time.sleep(.01)
        self.fail('tracking did not stop')
    def test_time_varying_packets_and_arrival_with_csv(self):
        self.controller.heartbeat();self.controller.submit('trajectory',{})
        state=self.wait()
        self.assertEqual(state['phase'],'disabled',state['error'])
        result=state['last_run']['tracking']
        self.assertTrue(result['passed'],result)
        self.assertEqual(result['outcome'],'met')
        self.assertTrue(Path(result['csv']).exists())
        self.assertGreater(result['sample_count'],100)
        self.assertLess(abs(result['terminal_error_before_disable']),.005)
        packets=[data for can_id,data in self.bus.bus.sent if can_id==1 and data[:7]!=bytes([255]*7)]
        self.assertGreater(len(set(p[:2] for p in packets)),20)
        self.assertGreater(len(set(p[2:4] for p in packets)),1)
        self.assertFalse(self.bus.bus.enabled)
    def test_stop_cancels_and_disables(self):
        self.controller.submit('trajectory',{})
        time.sleep(.1)
        state=self.controller.submit('stop')
        self.assertTrue(state['disabled_confirmed'])
        self.assertEqual(state['last_run']['tracking']['outcome'],'cancelled')
        self.assertFalse(state['last_run']['tracking']['passed'])
    def test_frozen_motor_finishes_not_met_instead_of_false_pass(self):
        self.bus.bus.breakaway=(100,100)
        self.controller.submit('trajectory',dict(target=.01,duration=.5,v_max=.1,a_max=1,j_max=10,
                                                 hold_seconds=.2,settle_timeout=1))
        state=self.wait()
        self.assertTrue(state['disabled_confirmed'])
        self.assertEqual(state['last_run']['tracking']['outcome'],'not_met')
        self.assertFalse(state['last_run']['tracking']['passed'])
    def test_tracking_deviation_stops_before_deadline(self):
        self.bus.bus.breakaway=(100,100)
        self.controller.submit('trajectory',dict(target=.03,duration=3,tracking_error_limit=.006))
        state=self.wait()
        self.assertEqual(state['phase'],'fault')
        self.assertIn('偏差',state['error'])
        self.assertTrue(state['disabled_confirmed'])
        self.assertEqual(state['last_run']['tracking']['outcome'],'fault')
    def test_invalid_duration_does_not_enable(self):
        with self.assertRaises(ValueError):self.controller.submit('trajectory',{'duration':.1})
        self.assertFalse(self.bus.bus.enabled)
        self.assertFalse(any(d==bytes([255]*7+[0xFC]) for _,d in self.bus.bus.sent))
    def test_heartbeat_stops_tracking(self):
        self.controller.submit('trajectory',{})
        time.sleep(1.3)
        state=self.controller.snapshot()
        self.assertEqual(state['phase'],'disabled')
        self.assertIn('心跳中断',state['last_run']['reason'])
        self.assertFalse(state['last_run']['tracking']['passed'])

if __name__=='__main__':unittest.main()
