import struct
import unittest
from unittest.mock import Mock

from desktop_motor_snapshot import ReadOnlyBus
from read_motor_parameters import FRAME


class ReadOnlyAngleTests(unittest.TestCase):
    def test_only_range_reads_and_state_queries_are_sent(self):
        transport = Mock()
        bus = ReadOnlyBus(transport, [1])
        for opcode, register in ((0x33, 21), (0x33, 22), (0x33, 23), (0xCC, 0)):
            bus.sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBB4x", 1, opcode, register)))
        self.assertEqual(transport.sendall.call_count, 4)

    def test_enable_disable_zero_save_and_parameter_writes_are_rejected(self):
        transport = Mock()
        bus = ReadOnlyBus(transport, [1])
        forbidden = [(1, b"\xff" * 7 + bytes([opcode])) for opcode in (0xFC, 0xFD, 0xFE)]
        forbidden += [(0x7FF, struct.pack("<HBBI", 1, opcode, register, value))
                      for opcode, register, value in ((0x55, 9, 2000), (0xAA, 1, 0), (0x33, 8, 0))]
        for identifier, payload in forbidden:
            with self.subTest(payload=payload.hex()), self.assertRaises(ValueError):
                bus.sendall(FRAME.pack(identifier, 8, payload))
        transport.sendall.assert_not_called()

    def test_unknown_motor_and_nonzero_reserved_bytes_are_rejected(self):
        bus = ReadOnlyBus(Mock(), [1])
        for address, reserved in ((2, 0), (1, 1)):
            with self.assertRaises(ValueError):
                bus.sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBBI", address, 0xCC, 0, reserved)))


if __name__ == "__main__":
    unittest.main()
