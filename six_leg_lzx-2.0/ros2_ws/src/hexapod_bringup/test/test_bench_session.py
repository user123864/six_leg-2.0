"""Bench bounds and configuration gates without hardware or ROS."""
import copy
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bench_core import BenchSession, NAMES


def fixture():
    model = ET.fromstring('<robot>' + ''.join(
        f'<joint name="{n}"><limit lower="-1" upper="1"/></joint>' for n in NAMES) + '</robot>')
    profile = {"profile": {"coordinate_alignment_confirmed": True}, "motors": [
        {"joint": n, "calibration": {"direction": 1, "motor_zero_rad": 0.,
            "velocity_limit_rad_s": 1., "effort_limit_nm": 1.},
         "operating_limits": {"position_min_rad": -1., "position_max_rad": 1., "kp_max": 20., "kd_max": 2.}}
        for n in NAMES]}
    return profile, model


class BenchTests(unittest.TestCase):
    def session(self):
        return BenchSession(*fixture(), [NAMES[0]])

    def test_requires_real_alignment_and_all_calibrations(self):
        profile, model = fixture()
        for change in ("alignment", "calibration"):
            p = copy.deepcopy(profile)
            if change == "alignment":
                p["profile"]["coordinate_alignment_confirmed"] = False
            else:
                p["motors"][17]["calibration"] = None
            with self.assertRaises(ValueError):
                BenchSession(p, model, [NAMES[0]])

    def test_cannot_select_two_legs(self):
        with self.assertRaises(ValueError):
            BenchSession(*fixture(), [NAMES[0], NAMES[3]])

    def test_no_command_without_arm_and_invalid_initial_state_rejected(self):
        s = self.session()
        q = dict.fromkeys(NAMES, 0.)
        with self.assertRaises(ValueError):
            s.step(.005, q, q, q)
        with self.assertRaises(ValueError):
            s.arm({**q, NAMES[0]: 2.}, q)

    def test_two_degree_envelope_speed_and_unselected_joints(self):
        s = self.session()
        q = dict.fromkeys(NAMES, 0.)
        s.arm(q, q)
        s.set_target({NAMES[0]: math.radians(1.)})
        rows = s.step(.005, q, q, q)
        self.assertLessEqual(rows[0][1], .05 * .005)
        self.assertTrue(all(row[4:] == (0., 0.) for row in rows[1:]))
        for target in ({NAMES[0]: math.radians(2.1)}, {NAMES[1]: .01}, {NAMES[0]: math.nan}):
            with self.assertRaises(ValueError):
                s.set_target(target)

    def test_timeout_and_fault_cannot_rearm(self):
        s = self.session()
        q = dict.fromkeys(NAMES, 0.)
        s.arm(q, q)
        rows = True
        for _ in range(301):
            rows = s.step(.01, q, q, q)
            if rows is None:
                break
        self.assertIsNone(rows)
        with self.assertRaises(ValueError):
            s.arm(q, q)

    def test_feedback_effort_and_predicted_torque_limits(self):
        q = dict.fromkeys(NAMES, 0.)
        for measured, effort in ((-.2, 0.), (0., .6)):
            s = self.session()
            s.arm(q, q)
            with self.assertRaises(ValueError):
                s.step(.005, {**q, NAMES[0]: measured}, q, {**q, NAMES[0]: effort})


if __name__ == "__main__":
    unittest.main()
