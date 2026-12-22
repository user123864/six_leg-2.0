from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from estop_core import ReleaseGate,read_gpio

class EstopTests(unittest.TestCase):
    def test_unconfigured_never_reports_release(self):
        gate=ReleaseGate()
        self.assertTrue(all(gate.update(1,True) for _ in range(20)))
        self.assertIsNone(read_gpio("")[0]);self.assertIsNone(read_gpio("/tmp/fake/value")[0])
    def test_release_debounce_stop_and_read_failure(self):
        gate=ReleaseGate(1)
        self.assertEqual([gate.update(1,True) for _ in range(5)],[True,True,True,True,False])
        self.assertTrue(gate.update(0,True))
        self.assertTrue(gate.update(1,False))
        self.assertEqual(gate.count,0)
    def test_explicit_active_low_wiring_is_supported(self):
        gate=ReleaseGate(0)
        self.assertFalse([gate.update(0,True) for _ in range(5)][-1])
        self.assertTrue(gate.update(1,True))

if __name__=="__main__":unittest.main()
