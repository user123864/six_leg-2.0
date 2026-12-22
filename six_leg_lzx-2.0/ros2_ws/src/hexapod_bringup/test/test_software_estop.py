import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from software_estop_core import SoftwareStopLatch, single_motor_allows_reset


class SoftwareEstopTests(unittest.TestCase):
    def test_start_and_restart_require_reset(self):
        source = SoftwareStopLatch()
        self.assertTrue(source.stopped)
        self.assertTrue(source.reset(True))
        self.assertFalse(source.stopped)
        self.assertTrue(SoftwareStopLatch().stopped)

    def test_stop_is_latched_until_explicit_reset(self):
        source = SoftwareStopLatch()
        source.reset(True)
        source.stop()
        generation = source.generation
        source.stop()
        self.assertEqual(source.generation, generation)
        self.assertTrue(source.stopped)
        self.assertTrue(source.reset(True))
        self.assertIsNone(source.snapshot()["motor_disable_confirmed"])
        self.assertFalse(source.snapshot()["automatic_resume"])

    def test_multiple_sources_cannot_release(self):
        source = SoftwareStopLatch()
        source.reset(True)
        self.assertFalse(source.reset(False))
        self.assertTrue(source.stopped)

    def test_old_motion_session_blocks_reset(self):
        source = SoftwareStopLatch()
        self.assertFalse(source.reset(True, commands_quiet=False))
        self.assertTrue(source.stopped)
        self.assertEqual(source.reason, "stop_motion_session_before_reset")

    def test_single_motor_reset_requires_fresh_disabled_idle_state(self):
        status = {"backend": "single_motor_v1", "active": False, "disable_confirmed": True}
        self.assertTrue(single_motor_allows_reset(False, None, 100))
        self.assertTrue(single_motor_allows_reset(True, status, .02))
        for state, age in ((dict(status, active=True), .02),
                           (dict(status, disable_confirmed=False), .02), (status, .4), (None, .02)):
            self.assertFalse(single_motor_allows_reset(True, state, age))


if __name__ == "__main__":
    unittest.main()
