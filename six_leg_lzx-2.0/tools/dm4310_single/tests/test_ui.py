import json
import math
from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ui_server import DemoBus, MotorController, jog_parameters, mit_settings, prepare_mit
from protocol import command, quantize
from transport import Frame


class UIControllerTest(unittest.TestCase):
    def setUp(self):
        self.created = []
        def factory():
            bus = DemoBus()
            self.created.append(bus)
            return bus
        self.controller = MotorController(factory, demo=True)

    def tearDown(self):
        self.controller.close()
        self.assertFalse(self.controller.thread.is_alive())

    def wait_for_stop(self, heartbeat=True, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if heartbeat:
                self.controller.heartbeat()
            state = self.controller.snapshot()
            if state['phase'] in ('disabled', 'fault', 'disconnected'):
                return state
            time.sleep(.01)
        self.fail('controller did not stop')

    def test_connect_only_reads_and_sets_volatile_timeout(self):
        state = self.controller.submit('connect')
        self.assertEqual(state['phase'], 'disabled')
        self.assertEqual(state['parameters']['TIMEOUT'], 2000)
        sent = self.created[0].bus.sent
        self.assertTrue(all(i == 0x7FF and d[2] in (0x33, 0x55, 0xCC) for i, d in sent))
        self.assertFalse(self.created[0].bus.enabled)

    def test_both_directions_stop_on_timer(self):
        self.controller.submit('connect')
        for direction in (1, -1):
            self.controller.heartbeat()
            self.controller.submit('jog', {'direction': direction, 'speed': .3, 'seconds': .25})
            state = self.wait_for_stop()
            self.assertEqual(state['phase'], 'disabled', state['error'])
            self.assertTrue(state['last_run']['disabled_confirmed'])
            self.assertGreater(direction * state['last_run']['displacement'], 0)
            self.assertFalse(self.created[0].bus.enabled)

    def test_stop_interrupts_long_jog(self):
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 5})
        time.sleep(.05)
        state = self.controller.submit('stop')
        self.assertEqual(state['phase'], 'disabled')
        self.assertLess(state['last_run']['finished'] - state['last_run']['started'], 1)
        self.assertFalse(self.created[0].bus.enabled)

    def test_stop_cancels_a_queued_start(self):
        entered, release = threading.Event(), threading.Event()
        original_factory = self.controller.factory
        def slow_factory():
            entered.set()
            release.wait(2)
            return original_factory()
        self.controller.factory = slow_factory
        results = {}
        def call(key, action, body=None):
            try:
                results[key] = self.controller.submit(action, body)
            except Exception as error:
                results[key] = error
        connect = threading.Thread(target=call, args=('connect', 'connect'))
        jog = threading.Thread(target=call, args=('jog', 'jog', {'direction': 1, 'speed': .3, 'seconds': 1}))
        stop = threading.Thread(target=call, args=('stop', 'stop'))
        connect.start()
        self.assertTrue(entered.wait(1))
        jog.start()
        end = time.monotonic() + 1
        while self.controller.commands.qsize() < 1 and time.monotonic() < end:
            time.sleep(.001)
        stop.start()
        self.assertTrue(self.controller.stop_requested.wait(1))
        release.set()
        for thread in (connect, jog, stop):
            thread.join(3)
            self.assertFalse(thread.is_alive())
        self.assertIsInstance(results['jog'], ValueError)
        self.assertIn('停止请求取消', str(results['jog']))
        self.assertFalse(any(i == 1 and data[-1] == 0xFC and data[:7] == bytes([255]*7)
                             for i, data in self.created[0].bus.sent))
        self.assertEqual(self.controller.snapshot()['phase'], 'disabled')

    def test_no_browser_heartbeat_stops(self):
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 3})
        state = self.wait_for_stop(heartbeat=False)
        self.assertEqual(state['phase'], 'disabled')
        self.assertIn('心跳中断', state['last_run']['reason'])
        self.assertTrue(state['disabled_confirmed'])

    def test_shutdown_disables_before_releasing_transport(self):
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 5})
        self.controller.close()
        self.assertFalse(self.created[0].bus.enabled)
        self.assertEqual(self.controller.snapshot()['phase'], 'disconnected')

    def test_reverse_requires_explicit_stop(self):
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 2})
        with self.assertRaisesRegex(ValueError, '请先停止'):
            self.controller.submit('jog', {'direction': -1, 'speed': .3, 'seconds': 1})
        self.assertEqual(self.controller.snapshot()['target_velocity'], .3)
        self.controller.submit('stop')

    def test_invalid_parameters_never_open_hardware(self):
        for bad in ({'speed': math.nan, 'seconds': 1, 'direction': 1},
                    {'speed': 30.1, 'seconds': 1, 'direction': 1},
                    {'speed': .3, 'seconds': 61, 'direction': 1},
                    {'speed': .3, 'seconds': 1, 'direction': 0},
                    {'speed': True, 'seconds': 1, 'direction': 1}):
            with self.assertRaises(ValueError):
                self.controller.submit('jog', bad)
        self.assertEqual(self.created, [])

    def test_full_protocol_ranges_are_available_without_actuation(self):
        data = dict(speed=30, seconds=60, direction=-1, kp=500, kd=5,
                    position_mode='absolute', position=12.5, torque=10,
                    velocity_limit=30, torque_limit=10, temperature_limit=100)
        velocity, seconds = jog_parameters(data)
        settings = mit_settings(data)
        mit = prepare_mit(2, velocity, settings)
        self.assertEqual((velocity, seconds), (-30, 60))
        self.assertEqual(mit, dict(position=12.5, velocity=-30, kp=500, kd=5, torque=10))
        self.assertEqual(len(command(mit['position'], mit['velocity'], mit['kp'], mit['kd'], mit['torque'])), 8)
        self.assertEqual(self.created, [])

    def test_custom_gains_position_and_torque_reach_actual_packet(self):
        self.controller.submit('connect')
        self.controller.submit('jog', dict(direction=1, speed=1.2, seconds=.2,
                                          kp=2, kd=.5, position_mode='relative', position=.003,
                                          torque=.01, velocity_limit=3, torque_limit=2))
        state = self.wait_for_stop()
        self.assertEqual(state['phase'], 'disabled', state['error'])
        run = state['last_run']
        expected = dict(position=run['initial_position']+.003, velocity=1.2, kp=2, kd=.5, torque=.01)
        self.assertEqual(run['mit_command'], expected)
        payload = command(expected['position'], 1.2, 2, .5, .01)
        self.assertIn((1, payload), self.created[0].bus.sent)
        self.assertEqual(run['protection']['velocity_limit'], 3)

    def test_relative_target_out_of_range_is_rejected_before_enable(self):
        self.controller.submit('connect')
        with self.assertRaises(ValueError):
            self.controller.submit('jog', dict(direction=1, speed=0, seconds=1,
                                              kp=1, position=12.5, position_mode='relative'))
        self.assertFalse(self.created[0].bus.enabled)
        self.assertFalse(any(i == 1 and d == bytes([255]*7+[0xFC]) for i,d in self.created[0].bus.sent))

    def test_invalid_gains_and_monitor_limits_are_rejected(self):
        for extra in ({'kp':501}, {'kd':5.1}, {'torque':11}, {'position_mode':'unknown'},
                      {'velocity_limit':.1}, {'torque_limit':0}, {'temperature_limit':101}):
            with self.assertRaises(ValueError):
                self.controller.submit('jog', dict(speed=.3, seconds=1, direction=1, **extra))
        self.assertEqual(self.created, [])

    def test_custom_monitor_thresholds_replace_old_hidden_thresholds(self):
        class FeedbackBus(DemoBus):
            def receive(self, timeout=0):
                f = super().receive(timeout)
                if f and f.data[0] >> 4 == 1:
                    data = bytearray(f.data)
                    v, t = quantize(1.2,-30,30,12), quantize(1.2,-10,10,12)
                    data[3],data[4],data[5] = v>>4, ((v&15)<<4)|(t>>8), t&255
                    return Frame(f.can_id,bytes(data),f.received)
                return f
        bus=FeedbackBus();self.controller.factory=lambda:bus
        self.controller.submit('connect')
        self.controller.submit('jog',dict(direction=1,speed=.3,seconds=.2,velocity_limit=3,torque_limit=2))
        state=self.wait_for_stop()
        self.assertEqual(state['phase'],'disabled',state['error'])
        self.assertGreater(state['last_run']['max_abs_velocity'],1)
        self.assertGreater(state['last_run']['max_abs_reported_torque'],.6)

    def test_wrong_mode_rejected_without_enable(self):
        bus = DemoBus()
        bus.bus.regs[10] = 2
        self.controller.factory = lambda: bus
        with self.assertRaisesRegex(OSError, 'CTRL_MODE'):
            self.controller.submit('connect')
        self.assertFalse(bus.bus.enabled)
        self.assertFalse(self.controller.snapshot()['connected'])

    def test_motor_baud_code_must_match_transport_mode(self):
        bus=DemoBus();bus.bus.regs[35]=9
        self.controller.factory=lambda:bus
        with self.assertRaisesRegex(OSError,'CAN_BR'):
            self.controller.submit('connect')
        self.assertFalse(bus.bus.enabled)

    def test_feedback_fault_stops_and_confirms_disable(self):
        class HotBus(DemoBus):
            hot = False
            def receive(self, timeout=0):
                frame = super().receive(timeout)
                if frame and self.hot and frame.data[0] >> 4 == 1:
                    data = bytearray(frame.data)
                    data[6] = 55
                    return Frame(frame.can_id, bytes(data), frame.received)
                return frame
        bus = HotBus()
        self.controller.factory = lambda: bus
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 2})
        bus.hot = True
        state = self.wait_for_stop()
        self.assertEqual(state['phase'], 'fault')
        self.assertIn('温度', state['error'])
        self.assertTrue(state['disabled_confirmed'])
        self.assertFalse(bus.bus.enabled)

    def test_unconfirmed_stop_is_not_reported_as_disabled(self):
        class SilentBus(DemoBus):
            silent = False
            def receive(self, timeout=0):
                frame = super().receive(timeout)
                return None if self.silent else frame
        bus = SilentBus()
        self.controller.factory = lambda: bus
        self.controller.submit('connect')
        self.controller.submit('jog', {'direction': 1, 'speed': .3, 'seconds': 2})
        bus.silent = True
        state = self.wait_for_stop(timeout=3)
        self.assertFalse(state['disabled_confirmed'])
        self.assertIn('未确认失能', state['error'])
        self.assertFalse(state['last_run']['disabled_confirmed'])
        self.assertIsNone(state['last_run']['displacement'])


if __name__ == '__main__':
    unittest.main()
