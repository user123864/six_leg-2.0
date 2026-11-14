from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from ui_server import next_send_deadline

class SendScheduleTest(unittest.TestCase):
    def test_latency_does_not_accumulate_into_frequency_drift(self):
        deadline=10.
        for i in range(1000):
            deadline=next_send_deadline(deadline,deadline+.0007)
            self.assertAlmostEqual(deadline,10+(i+1)*.005,places=8)
    def test_missed_slots_are_skipped_without_replay(self):
        deadline=next_send_deadline(10.,10.018)
        self.assertAlmostEqual(deadline,10.020)
        self.assertGreater(deadline,10.018)
        self.assertLessEqual(deadline-10.018,.005)

if __name__=='__main__':unittest.main()
