import unittest
from calibration_capture import summarize

def sample(position,velocity=0.):
    return {"position_rad":position,"velocity_rad_s":velocity,"firmware_interpretation":{"auto":"disabled"}}

class CaptureTests(unittest.TestCase):
    def test_unconfirmed_pose_does_not_become_zero(self):
        result=summarize([sample(.2)]*10)
        self.assertTrue(result["stable_for_reference_capture"])
        self.assertIsNone(result["candidate_motor_zero_rad"])
        self.assertFalse(result["ready_for_motion"])
    def test_signed_reference_conversion_requires_both_inputs(self):
        with self.assertRaises(ValueError):summarize([sample(.2)],10,None)
        self.assertAlmostEqual(summarize([sample(.2)],0,-1)["candidate_motor_zero_rad"],.2)
    def test_moving_pose_or_enabled_feedback_is_not_accepted(self):
        self.assertFalse(summarize([sample(0),sample(.01)])["stable_for_reference_capture"])
        invalid=sample(0);invalid["firmware_interpretation"]["auto"]="enabled"
        with self.assertRaises(ValueError):summarize([invalid])

if __name__=="__main__":unittest.main()
