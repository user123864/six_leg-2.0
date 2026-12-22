import json
from pathlib import Path
import socket
import struct
import tempfile
import unittest
from unittest import mock

import watchdog_probe as probe


class Clock:
    value = 0.
    def monotonic(self): return self.value
    def time(self): return 1000. + self.value
    def sleep(self, value): self.value += max(0., value)


class FakeBus:
    def __init__(self, clock, ignore=False, fault=13):
        self.clock, self.ignore, self.fault_code = clock, ignore, fault
        self.timeout = self.last = self.fault = 0
        self.enabled = False
        self.queue, self.sent = [], []
        self.wait = None
    def setblocking(self, value): self.wait = None if value else 0
    def settimeout(self, value): self.wait = value
    def sendall(self, frame):
        self.sent.append(frame)
        identifier, _, data = probe.FRAME.unpack(frame)
        if self.enabled and self.timeout and self.clock.value - self.last > self.timeout * .00005 and not self.ignore:
            self.enabled, self.fault = False, self.fault_code
        if identifier == 0x7FF:
            _, opcode, register = struct.unpack("<HBB", data[:4])
            if opcode == 0x55: self.timeout = struct.unpack("<I", data[4:])[0]
            if opcode == 0x33:
                self.emit(struct.pack("<HBBI", 1, 0x33, 9, self.timeout)); return
            if opcode == 0xCC: self.state()
        elif data == b"\xff" * 7 + b"\xfc":
            self.enabled, self.last = True, self.clock.value; self.state()
        elif data == b"\xff" * 7 + b"\xfd":
            self.enabled = False; self.state()
        elif data == b"\xff" * 7 + b"\xfb":
            self.fault, self.enabled = 0, False; self.state()
        else:
            self.last = self.clock.value; self.state()
    def emit(self, data):
        stamp = int(self.clock.time() * 1e9)
        sec, ns = divmod(stamp, 1000000000)
        self.queue.append((probe.FRAME.pack(0x16, 8, data), [(socket.SOL_SOCKET,
            getattr(socket, "SO_TIMESTAMPNS", 35), probe.TIMESPEC.pack(sec, ns))], 0, None))
    def state(self):
        code = self.fault or (1 if self.enabled else 0)
        self.emit(bytes(((code << 4) | 1, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 25, 25)))
    def recvmsg(self, *_args):
        if self.queue: return self.queue.pop(0)
        if self.wait:
            self.clock.sleep(self.wait)
            raise socket.timeout()
        raise BlockingIOError()


class WatchdogTests(unittest.TestCase):
    def run_probe(self, ignore=False, fault=13):
        clock = Clock()
        motor = {"command_id": 1, "feedback_id": 0x16}
        parameters = {k: {"value": v} for k, v in {"PMAX": 12.5, "VMAX": 30., "TMAX": 10., "TIMEOUT": 0}.items()}
        before = {"position_rad": 0., "velocity_rad_s": 0., "effort_nm": 0., "firmware_interpretation": {"auto": "disabled"}}
        raw = FakeBus(clock, ignore, fault)
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory) / "journal").open("w") as journal, \
                    mock.patch.object(probe.time, "monotonic", clock.monotonic), \
                    mock.patch.object(probe.time, "time", clock.time), \
                    mock.patch.object(probe.time, "sleep", clock.sleep):
                bus = probe.ProbeBus(raw, motor, 0, 2000, probe.neutral_packet(0., parameters), journal)
                report = {}
                probe.probe(bus, motor, parameters, before, report, lambda: None)
        return report, raw

    def test_timeout_clears_only_expected_fault_and_restores_disabled(self):
        report, raw = self.run_probe()
        self.assertTrue(report["passed"], report)
        self.assertEqual(report["short_silence"]["state"]["status"], 1)
        self.assertEqual(report["long_silence"]["state"]["status"], 13)
        self.assertEqual(raw.timeout, 0)
        self.assertFalse(raw.enabled)
        self.assertEqual(sum(probe.FRAME.unpack(f)[2] == b"\xff" * 7 + b"\xfc" for f in raw.sent), 1)

    def test_missing_watchdog_fails_but_still_disables_and_restores(self):
        report, raw = self.run_probe(ignore=True)
        self.assertFalse(report["passed"])
        self.assertTrue(report["cleanup"]["disabled_confirmed"])
        self.assertEqual(raw.timeout, 0)
        self.assertFalse(raw.enabled)

    def test_unrelated_fault_is_not_cleared(self):
        report, raw = self.run_probe(fault=11)
        self.assertFalse(report["passed"])
        self.assertIn("cleanup_error", report)
        self.assertFalse(any(probe.FRAME.unpack(f)[2] == b"\xff" * 7 + b"\xfb" for f in raw.sent))

    def test_whitelist_blocks_gain_motion_zero_flash_and_unrelated_write(self):
        raw = mock.Mock()
        parameters = {k: {"value": v} for k,v in {"PMAX":12.5,"VMAX":30.,"TMAX":10.}.items()}
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory)/"journal").open("w") as journal:
                bus = probe.ProbeBus(raw, {"command_id":1}, 0, 2000, probe.neutral_packet(0.,parameters), journal)
                invalid = [probe.FRAME.pack(1,8,b"\xff"*7+bytes((op,))) for op in (0xFC,0xFE,0xFB)]
                for opcode, register, value in ((0xAA,1,0),(0x55,8,2),(0x55,9,9999)):
                    invalid.append(probe.FRAME.pack(0x7FF,8,struct.pack("<HBBI",1,opcode,register,value)))
                for frame in invalid:
                    with self.assertRaises(ValueError): bus.sendall(frame)
        raw.sendall.assert_not_called()


if __name__ == "__main__":
    unittest.main()
