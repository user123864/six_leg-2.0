from collections import deque
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from dm4310 import DM4310
from transport import Frame

def frame(status,raw,host):
    data=bytearray.fromhex('11889f7ff7ff1615');data[0]=(status<<4)|1
    return Frame(6,bytes(data),host,raw)

class QueueBus:
    def __init__(self,frames):self.frames=deque(frames)
    def receive(self,timeout=0):return self.frames.popleft() if self.frames else None

class FeedbackOrderTest(unittest.TestCase):
    def test_old_disabled_frame_cannot_override_new_enabled_confirmation(self):
        motor=DM4310(QueueBus([frame(1,200,1.),frame(0,100,1.001),frame(1,201,1.002)]))
        self.assertEqual(motor.receive().status,1)
        self.assertIsNone(motor.receive())
        self.assertEqual(motor.state.status,1)
        self.assertEqual(motor.receive().status,1)
        self.assertEqual(motor.stale_feedback_count,1)
    def test_delayed_fault_is_never_hidden_by_order_filter(self):
        motor=DM4310(QueueBus([frame(1,200,1.),frame(13,100,1.001)]))
        motor.receive();self.assertEqual(motor.receive().status,13)
        self.assertEqual(motor.last_device_timestamp_raw,200)
        self.assertEqual(motor.stale_feedback_count,0)
    def test_duplicate_normal_is_not_fresh_evidence(self):
        motor=DM4310(QueueBus([frame(0,200,1.),frame(0,200,1.001)]))
        motor.receive();self.assertIsNone(motor.receive())
        self.assertEqual(motor.state.received,1.)
    def test_missing_device_clock_keeps_socketcan_compatible(self):
        motor=DM4310(QueueBus([frame(1,None,1.),frame(0,None,1.001)]))
        self.assertEqual(motor.receive().status,1)
        self.assertEqual(motor.receive().status,0)
    def test_clock_reset_does_not_create_fresh_normal_evidence(self):
        motor=DM4310(QueueBus([frame(1,200,1.),frame(0,0,1.001)]))
        motor.receive();self.assertIsNone(motor.receive())
        self.assertEqual(motor.state.received,1.)
    def test_unknown_status_is_also_preserved(self):
        motor=DM4310(QueueBus([frame(1,200,1.),frame(7,100,1.001)]))
        motor.receive();self.assertEqual(motor.receive().status,7)

if __name__=='__main__':unittest.main()
