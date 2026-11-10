"""Explicit error recovery must not enable, retain torque, or accept a latched fault."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from control import Config
from dm4310 import DM4310
from protocol import command
from simulation import SimulatedBus
from transport import Frame

FB=bytes([255]*7+[0xFB])
FC=bytes([255]*7+[0xFC])
FD=bytes([255]*7+[0xFD])

class FaultBus(SimulatedBus):
    fault=13
    refuses_clear=False
    def emit_state(self):
        super().emit_state()
        if self.fault:
            f=self.queue[-1];data=bytearray(f.data);data[0]=(self.fault<<4)|1
            self.queue[-1]=Frame(f.can_id,bytes(data),f.received)
    def send(self,can_id,data):
        if can_id==1 and data==FB:
            self.sent.append((can_id,data))
            if not self.refuses_clear:self.fault=0
            self.enabled=False
            self.emit_state()
            return
        super().send(can_id,data)

class FaultRecoveryTest(unittest.TestCase):
    def make(self):
        b=FaultBus(Config());return b,DM4310(b,clock=b.clock,sleep=b.sleep)
    def test_expected_timeout_fault_clears_to_disabled_without_enable(self):
        b,m=self.make();s=m.clear_error(expected_status=13)
        self.assertEqual(s.status,0);self.assertFalse(b.enabled)
        self.assertIn((1,FB),b.sent);self.assertIn((1,FD),b.sent)
        self.assertNotIn((1,FC),b.sent)
        self.assertEqual([d for i,d in b.sent if i==1 and d not in (FB,FD)],[command(0,0,0,0,0)])
    def test_changed_fault_sends_no_motor_control(self):
        b,m=self.make();b.fault=11
        with self.assertRaises(ValueError):m.clear_error(expected_status=13)
        self.assertTrue(all(i==0x7FF for i,_ in b.sent))
    def test_enabled_motor_refused_without_implicit_stop_or_clear(self):
        b,m=self.make();b.fault=0;b.enabled=True
        with self.assertRaises(ValueError):m.clear_error()
        self.assertTrue(all(i==0x7FF for i,_ in b.sent))
    def test_latched_fault_is_not_reported_as_disabled(self):
        b,m=self.make();b.refuses_clear=True
        with self.assertRaises(TimeoutError):m.clear_error(expected_status=13)
        self.assertNotIn((1,FC),b.sent)
        self.assertEqual(m.state.status,13)
    def test_disabled_no_op_does_not_send_clear(self):
        b,m=self.make();b.fault=0
        self.assertEqual(m.clear_error().status,0)
        self.assertTrue(all(i==0x7FF for i,_ in b.sent))
    def test_interruption_after_clear_still_sends_disable(self):
        class Interrupted(FaultBus):
            def send(self,can_id,data):
                super().send(can_id,data)
                if data==FB:raise KeyboardInterrupt
        b=Interrupted(Config());m=DM4310(b,clock=b.clock,sleep=b.sleep)
        with self.assertRaises(KeyboardInterrupt):m.clear_error(expected_status=13)
        self.assertEqual(m.state.status,0)
        clear_index=b.sent.index((1,FB))
        self.assertIn((1,FD),b.sent[clear_index+1:])
        self.assertNotIn((1,FC),b.sent)

if __name__=='__main__':unittest.main()
