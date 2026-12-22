"""Check read-only requests and reject stale, echoed or unrelated replies."""
import socket
import struct
import unittest
from unittest import mock

import read_motor_parameters as reader


class ParameterReaderTests(unittest.TestCase):
    def test_version_register_ascii_is_not_treated_as_board_identity(self):
        parameters = {
            "SW_VER": {"raw": (struct.pack("<HBB", 17, 0x33, 14) + b"5017").hex()},
            "SUB_VER": {"value": ord("4")}}
        self.assertEqual(reader.version_label(parameters), "5017_04")
        parameters["SW_VER"]["raw"] = (struct.pack("<HBB", 17, 0x33, 14) + b"7038").hex()
        parameters["SUB_VER"]["value"] = ord("2")
        self.assertEqual(reader.version_label(parameters), "7038_02")

    def test_state_refresh_is_read_only_and_keeps_firmware_ambiguity(self):
        payload = bytes((0x31, 0x80, 0, 0x80, 8, 0, 20, 22))
        sample = (reader.FRAME.pack(0x26, 8, payload), [(socket.SOL_SOCKET,
            getattr(socket, "SO_TIMESTAMPNS", 35), reader.TIMESPEC.pack(1000, 0))], 0, None)
        bus = mock.Mock()
        bus.recvmsg.side_effect = [BlockingIOError(), sample]
        parameters = {"PMAX": {"value": 12.5}, "VMAX": {"value": 30.}, "TMAX": {"value": 10.}}
        with mock.patch.object(reader.time, "time", return_value=1000.):
            result = reader.read_state(bus, {"command_id": 0x21, "feedback_id": 0x26}, parameters)
        self.assertEqual(result["firmware_interpretation"]["auto"], "ambiguous")
        self.assertEqual(result["position_frame"], "motor")
        bus.sendall.assert_called_once_with(reader.FRAME.pack(0x7FF, 8, struct.pack("<HBB4x", 0x21, 0xCC, 0)))

    def test_only_read_request_and_fresh_remote_reply_are_accepted(self):
        motor, register = 0x21, 8
        data = struct.pack("<HBBI", motor, 0x33, register, motor)
        frame = reader.FRAME.pack(0x26, 8, data)
        kind = getattr(socket, "SO_TIMESTAMPNS", 35)
        def sample(seconds, flags=0):
            return (frame, [(socket.SOL_SOCKET, kind, reader.TIMESPEC.pack(seconds, 0))], flags, None)
        bus = mock.Mock()
        bus.recvmsg.side_effect = [BlockingIOError(), sample(1000, socket.MSG_DONTROUTE),
                                   sample(999), sample(1000)]
        with mock.patch.object(reader.time, "time", return_value=1000.):
            result = reader.read_register(bus, motor, register)
        self.assertEqual(result["value"], motor)
        self.assertEqual(result["response_id"], 0x26)
        bus.sendall.assert_called_once_with(reader.FRAME.pack(0x7FF, 8,
            struct.pack("<HBB4x", motor, 0x33, register)))

    def test_timeout_returns_unknown(self):
        bus = mock.Mock()
        bus.recvmsg.side_effect = [BlockingIOError(), socket.timeout()]
        self.assertIsNone(reader.read_register(bus, 1, 8))


if __name__ == "__main__":
    unittest.main()
