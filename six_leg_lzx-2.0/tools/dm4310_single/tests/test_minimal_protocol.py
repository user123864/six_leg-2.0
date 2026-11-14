"""Protocol/lifecycle checks; the synthetic bus is only a test double here."""
from pathlib import Path
import io
import json
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import Config
import dm4310
from dm4310 import DM4310
from protocol import command
from simulation import SimulatedBus
from transport import Frame

STOP = bytes([255] * 7 + [0xFD])


class MinimalProtocolTest(unittest.TestCase):
    def make(self, bus_type=SimulatedBus):
        bus = bus_type(Config())
        return bus, DM4310(bus, clock=bus.clock, sleep=bus.sleep)

    def test_exact_mit_payload_without_added_terms(self):
        bus, motor = self.make()
        motor.send_mit(0, 0, 100, 1, 0)
        self.assertEqual(bus.sent, [(1, bytes.fromhex('7fff7ff3333337ff'))])
        self.assertFalse(bus.enabled)

    def test_read_queries_do_not_change_motor_configuration(self):
        bus, motor = self.make()
        self.assertEqual(motor.read_register('CTRL_MODE'), 1)
        self.assertEqual(motor.get_state().status, 0)
        self.assertEqual(bus.regs[9], 0)
        self.assertTrue(all(i == 0x7FF and data[2] in (0x33, 0xCC) for i, data in bus.sent))

    def test_explicit_volatile_timeout_write(self):
        bus, motor = self.make()
        self.assertEqual(motor.set_timeout(2000), 2000)
        self.assertEqual(bus.regs[9], 2000)
        self.assertFalse(any(i == 0x7FF and d[2] == 0xAA for i, d in bus.sent))

    def test_neutral_enable_disable_roundtrip(self):
        bus, motor = self.make()
        result = motor.run_mit(seconds=.1)
        self.assertEqual(result['enabled_state']['status'], 1)
        self.assertEqual(result['disabled_state']['status'], 0)
        self.assertTrue(result['disabled_confirmed'])
        self.assertFalse(bus.enabled)
        self.assertEqual(bus.regs[9], 0)
        for can_id, data in bus.sent:
            if can_id == 1 and data not in (bytes([255] * 7 + [0xFC]), STOP):
                self.assertEqual(data, command(0, 0, 0, 0, 0))

    def test_invalid_mit_sends_nothing(self):
        bus, motor = self.make()
        with self.assertRaises(ValueError):
            motor.run_mit(position=13)
        self.assertEqual(bus.sent, [])

    def test_valid_speed_feedback_is_returned_without_positioning_filters(self):
        bus, motor = self.make()
        bus.queue.append(Frame(6, bytes.fromhex('11974680f80e1715'), 0))
        self.assertAlmostEqual(motor.receive().dq, .2271062271062263)

    def test_fault_response_still_disables(self):
        class Fault(SimulatedBus):
            def send(self, can_id, data):
                super().send(can_id, data)
                if can_id == 1 and self.enabled and data == command(0, 0, 0, 0, .01):
                    self.queue.append(Frame(6, bytes.fromhex('817fff7ff7ff1a18'), self.now))
        bus, motor = self.make(Fault)
        with self.assertRaisesRegex(OSError, 'status changed'):
            motor.run_mit(torque=.01, seconds=.1)
        self.assertFalse(bus.enabled)
        self.assertIn((1, STOP), bus.sent)

    def test_interrupt_still_disables(self):
        class Interrupted(SimulatedBus):
            def receive(self, timeout=0):
                if self.enabled and self.now > .03:
                    raise KeyboardInterrupt
                return super().receive(timeout)
        bus, motor = self.make(Interrupted)
        with self.assertRaises(KeyboardInterrupt):
            motor.run_mit(seconds=.1)
        self.assertFalse(bus.enabled)
        self.assertEqual(motor.state.status, 0)

    def test_pack_is_offline(self):
        output = io.StringIO()
        with patch('dm4310.USB2CANFD') as usb, patch('dm4310.sys.stdout', output):
            code = dm4310.main(['pack', '--kp', '100', '--kd', '1'])
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(output.getvalue())['data_hex'], '7fff7ff3333337ff')
        usb.assert_not_called()

    def test_position_gain_requires_explicit_target(self):
        with patch('dm4310.USB2CANFD') as usb, patch('dm4310.sys.stderr', io.StringIO()):
            code = dm4310.main(['mit', '--kp', '12'])
        self.assertEqual(code, 1)
        usb.assert_not_called()


if __name__ == '__main__':
    unittest.main()
