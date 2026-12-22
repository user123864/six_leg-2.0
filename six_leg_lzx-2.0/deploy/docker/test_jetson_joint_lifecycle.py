"""Regression checks for the single-motor CAN lifecycle and jog interlock."""

from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import jetson_joint
import jetson_joint_lifecycle as lifecycle


class JointLifecycleTests(unittest.TestCase):
    def test_feedback_does_not_guess_when_id_overlaps_state(self):
        for can_id, feedback, expected in (
            (0x21, 0x21, "disabled"),
            (0x21, 0x31, "ambiguous"),
            (0x01, 0x31, "fault"),
            (0x01, 0x41, "fault"),
            (0x01, 0x51, "fault"),
            (0x12, 0x12, "ambiguous"),
            (0x32, 0x32, "ambiguous"),
            (0x21, 0x31 | 0x80, "fault"),
            (0x21, 0x32, "unavailable"),
        ):
            with self.subTest(id=can_id, feedback=feedback):
                self.assertEqual(lifecycle.decode_state(can_id, feedback), expected)

    def test_enable_and_disable_use_selected_address_and_verify_feedback(self):
        controller = SimpleNamespace()
        motor = SimpleNamespace(can_id=0x01, mst_id=0x06)
        can = {"interface": "can0"}
        for action, command, feedback in (("disable", 0xFD, 0x01), ("enable", 0xFC, 0x11)):
            with self.subTest(action=action):
                with patch.object(lifecycle, "joint_can", return_value=can), \
                        patch.object(lifecycle, "feedback_bytes",
                                     side_effect=[{motor.mst_id: 0x11}, {motor.mst_id: feedback}]), \
                        patch.object(lifecycle.socket, "socket") as factory:
                    result = lifecycle.change_firmware(controller, "rm_coxa_joint", motor, action)
                bus = factory.return_value.__enter__.return_value
                bus.bind.assert_called_once_with(("can0",))
                bus.sendall.assert_called_once_with(
                    lifecycle.FRAME.pack(motor.can_id, 8, b"\xff" * 7 + bytes((command,)))
                )
                self.assertTrue(result["confirmed"])
                self.assertEqual(result["firmware"]["last_request"], action)

    def test_fault_does_not_send_enable(self):
        motor = SimpleNamespace(can_id=0x21, mst_id=0x26)
        with patch.object(lifecycle, "joint_can", return_value={"interface": "can0"}), \
                patch.object(lifecycle, "feedback_bytes", return_value={0x26: 0xB1}), \
                patch.object(lifecycle.socket, "socket") as factory:
            with self.assertRaisesRegex(RuntimeError, "reports a fault"):
                lifecycle.change_firmware(SimpleNamespace(), "rm_coxa_joint", motor, "enable")
        factory.assert_not_called()

    def test_disabled_jog_never_sets_driver_output(self):
        controller = SimpleNamespace(lock=RLock())
        with patch.object(jetson_joint, "idle_motor", return_value=(None, 0, None)), \
                patch.object(lifecycle, "read_firmware", return_value={"state": "disabled"}):
            with self.assertRaisesRegex(RuntimeError, "Enable the selected motor"):
                jetson_joint.jog_joint(controller, {
                    "joint": "rm_coxa_joint", "delta_deg": 1, "execute": True,
                })

    def test_ambiguous_enable_is_rejected_before_transmit(self):
        motor = SimpleNamespace(can_id=0x21, mst_id=0x26)
        with patch.object(lifecycle, "joint_can", return_value={"interface": "can0"}), \
                patch.object(lifecycle, "feedback_bytes", return_value={0x26: 0x31}), \
                patch.object(lifecycle.socket, "socket") as factory:
            with self.assertRaisesRegex(RuntimeError, "ambiguous firmware"):
                lifecycle.change_firmware(SimpleNamespace(), "rm_coxa_joint", motor, "enable")
        factory.assert_not_called()

    def test_previous_enable_request_cannot_authorize_ambiguous_jog(self):
        controller = SimpleNamespace(lock=RLock())
        with patch.object(jetson_joint, "idle_motor", return_value=(None, 0, None)), \
                patch.object(lifecycle, "read_firmware", return_value={
                    "state": "ambiguous", "last_request": "enable"}):
            with self.assertRaisesRegex(RuntimeError, "Enable the selected motor"):
                jetson_joint.jog_joint(controller, {
                    "joint": "rm_coxa_joint", "delta_deg": 1, "execute": True})

    def test_decoder_agrees_with_receive_only_audit_for_all_bytes(self):
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts/deployment"))
        from audit_firmware_feedback import interpretations
        for identifier in (*range(1, 16), 0x11, 0x12, 0x13, 0x21, 0x22, 0x23, 0x31, 0x32, 0x33):
            for byte in range(256):
                observed = lifecycle.decode_state(identifier, byte)
                if observed == "unavailable":
                    observed = "ambiguous"
                self.assertEqual(observed, interpretations(identifier, byte)["auto"],
                                 (identifier, byte))

    def test_jog_rejects_integrator_windup_and_limits_estimated_torque(self):
        state = SimpleNamespace(position=0.0, velocity=0.0)
        first, bias = jetson_joint.jog_torque(20.0, 0.03, state, 0.0, 0.04)
        self.assertAlmostEqual(first, 0.04 * jetson_joint.JOG_BIAS_RATE_NM_S)
        for _ in range(100):
            feedforward, bias = jetson_joint.jog_torque(20.0, 0.03, state, bias, 0.04)
        limit = jetson_joint.JOG_TORQUE_LIMIT_NM
        self.assertAlmostEqual(20.0 * 0.03 + feedforward, limit)
        self.assertAlmostEqual(bias, limit - 20.0 * 0.03)


if __name__ == "__main__":
    unittest.main()
