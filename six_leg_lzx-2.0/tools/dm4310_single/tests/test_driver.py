import ctypes
import csv
from dataclasses import replace
import io
import json
import math
from pathlib import Path
import struct
import sys
import unittest
import tempfile
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import (Config, IntegralTrim, Quintic, SafetyError, SettlingWindow,
                     check_command, check_state, feedforward)
from driver import Motor
from diagnostics import measure_timing, timing_summary
from protocol import State, command, feedback, register_request, register_reply
from simulation import SimulatedBus
from transport import Frame, SocketCAN, USB2CANFD, _Rx, _Baud, load_sdk, DEFAULT_SDK

STOP = bytes([255] * 7 + [0xFD])
ENABLE = bytes([255] * 7 + [0xFC])


class CodecTest(unittest.TestCase):
    def test_golden_command(self):
        # Same external protocol vector as hexapod_can/test_motor_can_converter.cpp.
        self.assertEqual(command(0, 0, 100, 1, 0).hex(), "7fff7ff3333337ff")
        self.assertEqual(command(-12.5, -30, 0, 0, -10), bytes(8))
        self.assertEqual(command(12.5, 30, 500, 5, 10), bytes([255] * 8))

    def test_invalid_commands(self):
        for q in (math.nan, math.inf, 12.6):
            with self.assertRaises(ValueError):
                command(q, 0, 12, 1, 0)

    def test_feedback(self):
        s = feedback(bytes.fromhex("117fff7ff7ff1a18"), 1, 3.0)
        self.assertEqual(s.status, 1)
        self.assertLess(abs(s.q), 0.0002)
        self.assertLess(abs(s.dq), 0.008)
        self.assertEqual((s.mos_temp, s.coil_temp, s.received), (26, 24, 3.0))
        for data in (bytes(6), bytes(8), register_request(1, 9)):
            with self.assertRaises(ValueError):
                feedback(data, 1, 0)

    def test_register_bytes(self):
        self.assertEqual(register_request(1, 9, 2000).hex(), "01005509d0070000")
        self.assertEqual(register_reply(bytes.fromhex("01003309d0070000"), 1, 9), 2000)
        self.assertIsNone(register_reply(bytes.fromhex("02003309d0070000"), 1, 9))
        with self.assertRaises(ValueError):
            register_request(1, 10, 1)


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.c = Config().validate()

    def test_trajectory_extrema_and_endpoints(self):
        for delta in (0.02, -0.03, 0):
            t = Quintic(1.0, delta, self.c)
            self.assertEqual(t.sample(0), (1.0, 0.0, 0.0))
            q, v, a = t.sample(t.duration)
            self.assertAlmostEqual(q, 1 + delta)
            self.assertEqual((v, a), (0, 0))
            for i in range(1001):
                _, v, a = t.sample(t.duration * i / 1000)
                self.assertLessEqual(abs(v), self.c.velocity_limit + 1e-12)
                self.assertLessEqual(abs(a), self.c.acceleration_limit + 1e-12)
            self.assertLessEqual(60 * abs(delta) / t.duration**3, self.c.jerk_limit + 1e-12)
        for delta, duration in ((0.06, 0), (0.02, 0.1), (math.nan, 0)):
            with self.assertRaises(ValueError):
                Quintic(0, delta, self.c, duration)

    def test_feedforward_direction_and_budget(self):
        self.assertAlmostEqual(feedforward(0, 0.1, 0, self.c), 0.18268747)
        self.assertAlmostEqual(feedforward(0, -0.1, 0, self.c), -0.10268747)
        self.assertEqual(feedforward(0, 0, 0, self.c), 0)
        self.assertEqual(feedforward(0, 0, 1000, self.c), 0.2)

    def test_guards(self):
        s = State(1, 0, 0, 0, 26, 24, 0)
        for bad in (replace(s, status=8), replace(s, q=0.06), replace(s, dq=0.2),
                    replace(s, mos_temp=50), replace(s, coil_temp=50), replace(s, effort=0.4)):
            with self.assertRaises(SafetyError):
                check_state(bad, 0, self.c, enabled=True)
        with self.assertRaises(SafetyError):
            check_command(0.04, 0, 0, s, self.c)
        for bad in (replace(self.c, hz=0), replace(self.c, kd=6),
                    replace(self.c, motor_id=1.5), replace(self.c, kp=math.nan)):
            with self.assertRaises(ValueError):
                bad.validate()


class LifecycleTest(unittest.TestCase):
    def make(self, bus_type=SimulatedBus, **kwargs):
        c = Config().validate()
        bus = bus_type(c, **kwargs)
        return bus, Motor(bus, c, bus.clock, bus.sleep)

    def assert_stopped(self, bus):
        self.assertFalse(bus.enabled)
        self.assertIn((1, STOP), bus.sent)
        self.assertFalse(any(d[2:3] == b'\xAA' for can_id, d in bus.sent if can_id == 0x7FF))

    def test_bidirectional_motion_with_delayed_feedback(self):
        for delta in (0.02, -0.03):
            bus, motor = self.make(period=0.1)
            result = motor.move(delta)
            self.assertLess(abs(result['error']), 0.005)
            self.assertGreaterEqual(result['elapsed'], result['duration'] + 1.0)
            self.assertEqual(bus.regs[9], 2000)
            self.assert_stopped(bus)

    def test_probe_is_read_only(self):
        bus, motor = self.make()
        result = motor.probe()
        self.assertEqual(result['registers']['CTRL_MODE'], 1)
        self.assertEqual(bus.regs[9], 0)
        self.assertTrue(all(i == 0x7FF and d[2] in (0x33, 0xCC) for i, d in bus.sent))

    def test_invalid_target_sends_nothing(self):
        bus, motor = self.make()
        with self.assertRaises(ValueError):
            motor.move(0.1)
        self.assertEqual(bus.sent, [])

    def test_mode_mismatch_refuses_enable(self):
        bus, motor = self.make()
        bus.regs[10] = 2
        with self.assertRaisesRegex(SafetyError, 'CTRL_MODE'):
            motor.move(0.02)
        self.assertNotIn((1, ENABLE), bus.sent)
        self.assert_stopped(bus)

    def test_timeout_readback_failure_refuses_enable(self):
        class IgnoreTimeout(SimulatedBus):
            def send(self, can_id, data):
                if can_id == 0x7FF and data[2] == 0x55:
                    return
                super().send(can_id, data)
        bus, motor = self.make(IgnoreTimeout)
        with self.assertRaisesRegex(SafetyError, 'TIMEOUT'):
            motor.move(0.02)
        self.assertNotIn((1, ENABLE), bus.sent)
        self.assert_stopped(bus)

    def test_feedback_loss_stops(self):
        class Drop(SimulatedBus):
            def emit_state(self):
                if not self.enabled or self.now < 0.35:
                    super().emit_state()
        bus, motor = self.make(Drop)
        with self.assertRaisesRegex(SafetyError, 'feedback timeout'):
            motor.move(0.02)
        self.assert_stopped(bus)

    def test_scheduler_gap_stops(self):
        bus, motor = self.make()
        sleep = bus.sleep
        def delay(t):
            sleep(t + (0.06 if bus.enabled and bus.now > 0.3 else 0))
        motor.sleep = delay
        with self.assertRaisesRegex(SafetyError, 'scheduling gap'):
            motor.move(0.02)
        self.assert_stopped(bus)

    def test_fault_in_middle_of_batch_stops(self):
        class Hot(SimulatedBus):
            def emit_state(self):
                super().emit_state()
                if self.enabled and self.now > 0.3:
                    last = self.queue.pop()
                    data = bytearray(last.data)
                    data[6] = 50
                    self.queue.extend([Frame(last.can_id, bytes(data), last.received), last])
        bus, motor = self.make(Hot)
        with self.assertRaisesRegex(SafetyError, 'temperature'):
            motor.move(0.02)
        self.assert_stopped(bus)

    def test_velocity_fault_sample_survives_shutdown_feedback(self):
        class Spike(SimulatedBus):
            def emit_state(self):
                super().emit_state()
                if self.enabled and self.now > 0.3:
                    frame = self.queue.pop()
                    data = bytearray(frame.data)
                    # 12-bit raw velocity 2063 decodes to +0.227106 rad/s.
                    data[3] = 2063 >> 4
                    data[4] = ((2063 & 15) << 4) | (data[4] & 15)
                    self.queue.extend([Frame(frame.can_id, bytes(data), frame.received), frame])
        bus, motor = self.make(Spike)
        with self.assertRaisesRegex(SafetyError, r'dq=0.227106.*0.200000'):
            motor.move(0.02)
        report = motor.report
        self.assertEqual(report['failure_phase'], 'trajectory')
        self.assertGreater(report['failure_feedback']['state']['dq'], 0.2)
        self.assertEqual(report['feedback_history'][-1], report['failure_feedback'])
        self.assertEqual(report['disabled_state']['status'], 0)
        self.assertTrue(report['disabled_confirmed'])
        self.assertIn('data_hex', report['failure_feedback'])
        self.assertIn('data_hex', report['last_command'])
        # Cleanup must not overwrite the rejected state or resend a control command.
        self.assertEqual(bus.sent[-2:], [(1, STOP), (0x7FF, bytes((1, 0, 0xCC, 0, 0, 0, 0, 0)))])
        self.assert_stopped(bus)

    def test_cli_saves_report_on_motion_failure(self):
        import main
        class Hot(SimulatedBus):
            def emit_state(self):
                super().emit_state()
                if self.enabled and self.now > 0.3:
                    last = self.queue.pop()
                    data = bytearray(last.data)
                    data[6] = 50
                    self.queue.append(Frame(last.can_id, bytes(data), last.received))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'failure.csv'
            errors = io.StringIO()
            with patch('simulation.SimulatedBus', Hot), patch('main.sys.stderr', errors):
                code = main.main(['simulate', '--delta', '0.02', '--log', str(path)])
            self.assertEqual(code, 1)
            report = json.loads(path.with_suffix('.report.json').read_text())
            self.assertEqual(report['outcome'], 'failed')
            self.assertEqual(report['failure_feedback']['state']['mos_temp'], 50)
            self.assertTrue(report['disabled_confirmed'])
            self.assertIn('已确认失能', errors.getvalue())
            with path.open() as source:
                self.assertGreater(len(list(csv.DictReader(source))), 0)

    def test_diagnostic_profile_keeps_velocity_protection(self):
        root = Path(__file__).resolve().parents[1]
        usual = Config.load(root / 'calibrated_drive_config.json')
        diagnostic = Config.load(root / 'diagnostic_drive_config.json')
        self.assertEqual(diagnostic.actual_velocity_limit, usual.actual_velocity_limit)
        self.assertEqual((diagnostic.kp, diagnostic.kd), (12, 1))
        for field in ('feedforward_limit', 'estimated_torque_limit', 'velocity_limit',
                      'acceleration_limit', 'jerk_limit'):
            self.assertLess(getattr(diagnostic, field), getattr(usual, field))
        self.assertAlmostEqual(Quintic(0, 0.01, diagnostic).duration, 3.75)

    def test_integral_overcomes_synthetic_stall_with_fast_feedback(self):
        root = Path(__file__).resolve().parents[1]
        original = Config.load(root / 'diagnostic_drive_config.json')
        improved = Config.load(root / 'integral_drive_config.json')
        bus = SimulatedBus(original, period=0.1, breakaway=(0.24, 0.18))
        motor = Motor(bus, original, bus.clock, bus.sleep)
        with self.assertRaisesRegex(SafetyError, 'arrival/hold timeout'):
            motor.move(0.01)
        self.assert_stopped(bus)
        for delta in (0.01, -0.01):
            bus = SimulatedBus(improved, period=0.005, breakaway=(0.24, 0.18))
            motor = Motor(bus, improved, bus.clock, bus.sleep)
            result = motor.move(delta)
            self.assertLess(abs(result['error']), improved.position_tolerance)
            self.assertLess(motor.report['peaks']['abs_velocity_rad_s'], 0.2)
            self.assertLessEqual(abs(motor.report['integral_trim_Nm']), improved.integral_limit)
            self.assert_stopped(bus)

    def test_integral_stops_when_feedback_slows_after_enable(self):
        c = Config.load(Path(__file__).resolve().parents[1] / 'integral_drive_config.json')
        bus = SimulatedBus(c, period=.1)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        with self.assertRaisesRegex(SafetyError, 'integral control feedback age limit'):
            motor.move(.01)
        self.assert_stopped(bus)

    def test_integral_refuses_enable_on_batched_feedback(self):
        class Batched(SimulatedBus):
            def __init__(self, *a, **kw):
                super().__init__(*a, **kw)
                self.next_release, self.ready = .1, []
            def receive(self, timeout=0):
                if self.ready:
                    return self.ready.pop(0)
                self.sleep(min(timeout, max(0, self.next_release - self.now)))
                if self.now + 1e-9 >= self.next_release:
                    self.ready = [Frame(f.can_id, f.data, self.now) for f in self.queue]
                    self.queue.clear()
                    self.next_release += .1
                    return self.ready.pop(0) if self.ready else None
                return None
        c = Config.load(Path(__file__).resolve().parents[1] / 'integral_drive_config.json')
        bus = Batched(c)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        with self.assertRaisesRegex(SafetyError, 'motor enable withheld'):
            motor.move(.01)
        self.assertNotIn((1, ENABLE), bus.sent)
        self.assertEqual(motor.report['failure_phase'], 'prepare')
        self.assertGreater(motor.report['preflight_max_feedback_gap_s'], .02)
        self.assert_stopped(bus)

    def test_stationary_window_accepts_jitter_before_enable(self):
        class Jitter(SimulatedBus):
            def emit_state(self):
                super().emit_state()
                if not self.enabled:
                    frame = self.queue.pop()
                    data = bytearray(frame.data)
                    raw = 2045  # -0.03663 rad/s, with unchanged position.
                    data[3] = raw >> 4
                    data[4] = ((raw & 15) << 4) | (data[4] & 15)
                    self.queue.append(Frame(frame.can_id, bytes(data), frame.received))
        c = Config.load(Path(__file__).resolve().parents[1] / 'integral_drive_config.json')
        bus = Jitter(c)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        state = motor.prepare()
        self.assertEqual(state.status, 0)
        self.assertGreater(abs(state.dq), c.velocity_tolerance)
        self.assertNotIn((1, ENABLE), bus.sent)

    def test_stationary_window_rejects_actual_position_drift(self):
        class Drift(SimulatedBus):
            def __init__(self, *a, **kw):
                super().__init__(*a, **kw)
                self.origin = self.q
            def emit_state(self):
                if not self.enabled:
                    self.q = self.origin + .05 * self.now
                super().emit_state()
        c = Config.load(Path(__file__).resolve().parents[1] / 'integral_drive_config.json')
        bus = Drift(c)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        with self.assertRaisesRegex(SafetyError, 'moving before enable'):
            motor.move(.01)
        self.assertNotIn((1, ENABLE), bus.sent)
        self.assert_stopped(bus)


    def test_interrupt_stops(self):
        bus, motor = self.make()
        sleep = bus.sleep
        def interrupt(t):
            if bus.enabled and bus.now > 0.3:
                raise KeyboardInterrupt
            sleep(t)
        motor.sleep = interrupt
        with self.assertRaises(KeyboardInterrupt):
            motor.move(0.02)
        self.assert_stopped(bus)

    def test_no_disabled_confirmation_is_failure(self):
        class SilentStop(SimulatedBus):
            def emit_state(self):
                if self.enabled or self.now < 0.3:
                    super().emit_state()
        bus, motor = self.make(SilentStop)
        with self.assertRaisesRegex(SafetyError, '未确认电机失能'):
            motor.move(0.02)
        self.assertGreater(sum(d == STOP for i, d in bus.sent), 10)


class IntegralTest(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.c = Config.load(root / 'integral_drive_config.json')
        self.s = State(1, 0, 0, 0, 26, 24, 0)

    def test_off_by_default(self):
        self.assertEqual(Config().integral_gain, 0)
        trim = IntegralTrim(Config())
        self.assertEqual(trim.update(0.01, 0, 0.1, self.s), 0.1)
        self.assertEqual(trim.update(0.01, 0, 0.1, replace(self.s, received=0.1)), 0.1)
        self.assertEqual(trim.value, 0)

    def test_time_rate_and_freshness(self):
        trim = IntegralTrim(self.c)
        trim.update(0.01, 0, 0, self.s)
        self.assertAlmostEqual(trim.update(0.01, 0, 0, replace(self.s, received=.1)), .001)
        self.assertAlmostEqual(trim.update(0.01, 0, 0, replace(self.s, received=.1)), .001)
        self.assertAlmostEqual(trim.update(0.01, 0, 0, replace(self.s, received=.2)), .002)
        trim.update(0.01, 0, 0, replace(self.s, received=.6))
        self.assertEqual(trim.freeze_reason, 'stale_or_disabled')
        self.assertAlmostEqual(trim.value, .002)

    def test_freeze_fast_motion_and_deadband(self):
        trim = IntegralTrim(self.c)
        trim.update(.01, 0, 0, self.s)
        trim.update(.01, 0, 0, replace(self.s, dq=.06, received=.1))
        self.assertEqual(trim.freeze_reason, 'moving_fast')
        trim.update(.001, 0, 0, replace(self.s, received=.2))
        self.assertEqual(trim.freeze_reason, 'deadband')
        self.assertEqual(trim.value, 0)

    def test_saturation_freeze_and_unwind(self):
        trim = IntegralTrim(self.c)
        trim.update(.01, 0, .16, self.s)
        trim.update(.01, 0, .16, replace(self.s, received=.1))
        self.assertEqual(trim.value, 0)
        self.assertEqual(trim.freeze_reason, 'effort_saturation')
        trim.value = .01
        trim.update(-.01, 0, .16, replace(self.s, received=.2))
        self.assertAlmostEqual(trim.value, .009)

    def test_torque_budget_and_amplitude(self):
        trim = IntegralTrim(self.c)
        trim.update(.02, 0, .06, self.s)
        trim.update(.02, 0, .06, replace(self.s, received=.1))
        self.assertEqual(trim.value, 0)
        self.assertEqual(trim.freeze_reason, 'estimated_torque_budget')
        for i in range(2, 301):
            ff = trim.update(.01, 0, 0, replace(self.s, received=i * .1))
            self.assertLessEqual(abs(ff), .16)
            self.assertLessEqual(abs(trim.value), .16)
        self.assertAlmostEqual(trim.value, .16)

    def test_integral_does_not_duplicate_pd(self):
        trim = IntegralTrim(self.c)
        trim.update(.01, 0, .1, self.s)
        ff = trim.update(.01, 0, .1, replace(self.s, received=.1))
        self.assertAlmostEqual(ff, .101)
        # Kp*error is .12; that term remains inside the motor, not the effort field.
        self.assertAlmostEqual(check_command(.01, 0, ff, self.s, self.c), .221)

    def test_window_rejects_drift_but_accepts_stationary_velocity_noise(self):
        window = SettlingWindow(self.c)
        for i in range(4):
            ready = window.observe(replace(self.s, received=i * .1,
                                           q=(i % 2) * .0003815, dq=-.03663))
        self.assertTrue(ready)
        self.assertLess(window.speed, .002)
        with self.assertRaises(SafetyError):
            check_state(replace(self.s, dq=.21), 0, self.c, enabled=True)
        moving = SettlingWindow(self.c)
        for i in range(4):
            ready = moving.observe(replace(self.s, received=i * .1, q=i * .004))
        self.assertFalse(ready)
        self.assertGreater(moving.speed, .02)

    def test_raw_velocity_criterion_remains_default(self):
        window = SettlingWindow(Config())
        self.assertFalse(window.observe(replace(self.s, dq=-.03663)))



class SocketCANTest(unittest.TestCase):
    def test_classic_frame_layout_and_filter(self):
        sock = Mock()
        sock.send.return_value = 16
        payload = bytes.fromhex('117fff7ff7ff1a18')
        sock.recv.return_value = struct.pack('=IB3x8s', 6, 8, payload)
        with patch('transport.socket.socket', return_value=sock), patch('transport.select.select', return_value=([sock], [], [])):
            bus = SocketCAN('can0', 6)
            self.assertEqual(sock.setsockopt.call_args.args[2], struct.pack('=II', 6, 0xE00007FF))
            bus.send(1, bytes(8))
            self.assertEqual(sock.send.call_args.args[0], bytes.fromhex('01000000080000000000000000000000'))
            self.assertEqual(bus.receive().data, payload)
            sock.recv.return_value = struct.pack('=IB3x8s', 0x80000006, 8, payload)
            self.assertIsNone(bus.receive())
            bus.close()
            sock.close.assert_called_once()

    def test_bind_failure_closes_socket(self):
        sock = Mock()
        sock.bind.side_effect = OSError('no such interface')
        with patch('transport.socket.socket', return_value=sock):
            with self.assertRaises(OSError):
                SocketCAN('absent', 6)
        sock.close.assert_called_once()


class TimingTest(unittest.TestCase):
    def test_grouping_preserves_batched_arrivals(self):
        records = [{'received': t} for t in (0, .0001, .0002, .1, .1001, .1002)]
        summary = timing_summary(records)
        self.assertEqual(summary['groups_separated_by_20ms'], 2)
        self.assertEqual(summary['median_group_size'], 3)
        self.assertAlmostEqual(summary['median_group_start_interval_s'], .1)
        self.assertAlmostEqual(summary['max_interarrival_s'], .0998)

    def test_timing_only_sends_state_requests(self):
        c = Config()
        bus = SimulatedBus(c)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        result = measure_timing(motor, seconds=.5, request_hz=100)
        self.assertGreater(result['summary']['received_frames'], 10)
        self.assertTrue(all(i == 0x7FF and d == bytes((1, 0, 0xCC, 0, 0, 0, 0, 0))
                            for i, d in bus.sent))
        self.assertFalse(bus.enabled)
        self.assertEqual(bus.regs[9], 0)

    def test_enabled_motor_refused_without_control_commands(self):
        c = Config()
        bus = SimulatedBus(c)
        bus.enabled = True
        motor = Motor(bus, c, bus.clock, bus.sleep)
        with self.assertRaisesRegex(SafetyError, 'requires a disabled motor'):
            measure_timing(motor)
        self.assertTrue(bus.enabled)
        self.assertTrue(all(i == 0x7FF and d[2] == 0xCC for i, d in bus.sent))

    def test_invalid_arguments_send_nothing(self):
        c = Config()
        bus = SimulatedBus(c)
        motor = Motor(bus, c, bus.clock, bus.sleep)
        with self.assertRaises(ValueError):
            measure_timing(motor, seconds=-1)
        self.assertEqual(bus.sent, [])

    def test_recorded_motion_burst_keeps_speed_protection(self):
        # Actual accepted and rejected frames from the 2026-11-09 bench report.
        packets = ['11973e80082c1715', '1197408058231715',
                   '11974380b8191715', '11974680f80e1715']
        states = [feedback(bytes.fromhex(p), 1, i * .005) for i, p in enumerate(packets)]
        self.assertTrue(all(b.q > a.q for a, b in zip(states, states[1:])))
        c = Config.load(Path(__file__).resolve().parents[1] / 'integral_drive_config.json')
        with self.assertRaisesRegex(SafetyError, '0.227106'):
            for state in states:
                check_state(state, states[0].q, c, enabled=True)


class SDKTest(unittest.TestCase):
    def make_close_bus(self, opened=True):
        bus = USB2CANFD.__new__(USB2CANFD)
        bus.lib = Mock()
        bus.context, bus.device = ctypes.c_void_p(100), ctypes.c_void_p(200)
        bus.opened = bus.channel_enabled = opened
        bus._closing = False
        return bus

    def test_close_has_single_owner_and_is_idempotent(self):
        bus = self.make_close_bus()
        bus.close()
        self.assertEqual([c[0] for c in bus.lib.mock_calls],
                         ['dmcan_device_hook_recv_callback', 'dmcan_device_disable_channel',
                          'dmcan_context_destroy'])
        self.assertFalse(bus.lib.dmcan_device_hook_recv_callback.call_args.args[1])
        bus.close()
        bus.lib.dmcan_context_destroy.assert_called_once()
        bus.lib.dmcan_device_close.assert_not_called()
        self.assertFalse(bus.context)
        self.assertFalse(bus.device)
        with self.assertRaisesRegex(OSError, 'closed'):
            bus.send(1, bytes(8))
        # Late SDK notifications must not touch a now-invalid frame pointer.
        bus._receive_callback(None, None)

    def test_partial_initialization_still_destroys_context(self):
        bus = self.make_close_bus(opened=False)
        bus.close()
        self.assertEqual([c[0] for c in bus.lib.mock_calls], ['dmcan_context_destroy'])

    def test_channel_cleanup_failure_still_destroys_context(self):
        bus = self.make_close_bus()
        bus.lib.dmcan_device_disable_channel.side_effect = OSError('USB disconnected')
        with self.assertRaises(OSError):
            bus.close()
        bus.close()
        bus.lib.dmcan_context_destroy.assert_called_once()
        bus.lib.dmcan_device_close.assert_not_called()

    def test_packed_abi(self):
        self.assertEqual(ctypes.sizeof(_Rx), 80)
        self.assertEqual(_Rx.payload.offset, 16)
        self.assertEqual(ctypes.sizeof(_Baud), 18)

    @unittest.skipUnless(sys.platform == 'linux', 'Linux runtime')
    def test_native_library_loads_without_opening_usb(self):
        load_sdk(DEFAULT_SDK)

    def test_callback_filters_channel_and_tx_echo(self):
        import queue
        bus = USB2CANFD.__new__(USB2CANFD)
        bus.frames, bus.feedback_id, bus.overflow = queue.Queue(maxsize=1), 6, False
        rx = _Rx()
        rx.timestamp = 123456
        rx.id_flags, rx.flags = 6, 0x80
        rx.payload[:8] = bytes.fromhex('117fff7ff7ff1a18')
        for bad_id, flags, channel in ((7, 0x80, 0), (6, 0x82, 0),
                                        (6, 0x81, 0), (6 | 1 << 30, 0x80, 0),
                                        (6, 0x80, 1)):
            rx.id_flags, rx.flags, rx.channel = bad_id, flags, channel
            bus._receive_callback(None, ctypes.pointer(rx))
        self.assertTrue(bus.frames.empty())
        rx.id_flags, rx.flags, rx.channel = 6, 0x80, 0
        bus._receive_callback(None, ctypes.pointer(rx))
        frame = bus.receive()
        self.assertEqual(frame.data.hex(), '117fff7ff7ff1a18')
        self.assertEqual(frame.device_timestamp_raw, 123456)
        bus._receive_callback(None, ctypes.pointer(rx))
        bus._receive_callback(None, ctypes.pointer(rx))
        with self.assertRaisesRegex(OSError, 'overflow'):
            bus.receive()


if __name__ == '__main__':
    unittest.main()
