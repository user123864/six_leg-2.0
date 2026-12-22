"""Transaction, rollback, flash gating and frame whitelist regression."""
import copy
import tempfile
from pathlib import Path
import unittest
from unittest import mock

import readdress_motors as migration


def fixture():
    old_ids = (0x11, 0x12, 0x13, 0x21, 0x22, 0x23, 0x31, 0x32, 0x33)
    baseline = {"complete": True, "motors": []}
    target = {"motors": []}
    for index in range(18):
        joint = "joint_" + str(index)
        old = old_ids[index % 9]
        params = {key: {"value": value} for key, value in {
            "ESC_ID": old, "MST_ID": old + 5, "CTRL_MODE": 1, "TIMEOUT": 0,
            "CAN_BR": 9, "PMAX": 12.5, "VMAX": 30., "TMAX": 10., "SW_VER": 1, "SUB_VER": 1}.items()}
        side = "left" if index < 9 else "right"
        baseline["motors"].append({"joint": joint, "bus": side, "parameters": params})
        target["motors"].append({"index": index, "joint": joint, "bus": side,
                                 "command_id": index % 9 + 1, "feedback_id": old + 5})
    return migration.make_plan(baseline, target)


class FakeIO:
    def __init__(self, plan):
        self.plan = plan
        self.buses = {s: s for s in ("left", "right")}
        self.address = {r["joint"]: r["old_id"] for r in plan}
        self.writes, self.saves = [], []
        self.fail_write = self.fail_save = None

    def parameters(self, row, address):
        if self.address[row["joint"]] != address:
            raise RuntimeError("No response")
        values = copy.deepcopy(row["baseline"])
        values["ESC_ID"]["value"] = address
        return values

    def disable(self, *_args):
        pass

    def write_id(self, row, address, target):
        if row["joint"] == self.fail_write and target == row["new_id"]:
            raise RuntimeError("Injected write failure")
        assert self.address[row["joint"]] == address
        self.address[row["joint"]] = target
        self.writes.append((row["joint"], address, target))

    def state(self, *_args):
        return {"velocity_rad_s": 0., "effort_nm": 0., "firmware_interpretation": {"auto": "disabled"}}

    def probe(self, side, address, _register):
        for row in self.plan:
            if row["bus"] == side and self.address[row["joint"]] == address:
                return {"value": address}
        return None

    def save(self, row):
        self.saves.append(row["joint"])
        return row["joint"] != self.fail_save


class ReaddressTests(unittest.TestCase):
    def run_transaction(self, io):
        report = {"phase": "plan", "before": {}, "staged": {}, "saved": [], "after": {}}
        with mock.patch.object(migration, "read_register", side_effect=io.probe):
            migration.migrate(io, io.plan, report, lambda: None, save=True)
        return report

    def test_all_ram_ids_verified_before_flash(self):
        io = FakeIO(fixture())
        original = io.save
        def save(row):
            self.assertTrue(all(io.address[r["joint"]] == r["new_id"] for r in io.plan))
            return original(row)
        io.save = save
        report = self.run_transaction(io)
        self.assertTrue(report["passed"])
        self.assertEqual(len(report["saved"]), 18)
        self.assertEqual(len(io.writes), 18)

    def test_staging_failure_rolls_back_and_never_saves(self):
        io = FakeIO(fixture())
        io.fail_write = "joint_3"
        with self.assertRaisesRegex(RuntimeError, "Injected"):
            self.run_transaction(io)
        self.assertFalse(io.saves)
        self.assertTrue(all(io.address[r["joint"]] == r["old_id"] for r in io.plan))

    def test_uncertain_save_is_not_replayed_or_rolled_back(self):
        io = FakeIO(fixture())
        io.fail_save = "joint_0"
        with self.assertRaisesRegex(RuntimeError, "acknowledgement missing"):
            self.run_transaction(io)
        self.assertEqual(io.saves, ["joint_0"])
        self.assertEqual(len(io.writes), 18)
        self.assertTrue(all(io.address[r["joint"]] == r["new_id"] for r in io.plan))

    def test_no_enable_zero_motion_or_unrelated_parameter_writes(self):
        plan = fixture()
        bus = mock.Mock()
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory) / "journal").open("w") as stream:
                wrapped = migration.JournalBus(bus, plan, stream, "left")
                for data in (b"\xff" * 7 + b"\xfc", b"\xff" * 7 + b"\xfe", bytes(8)):
                    with self.assertRaises(ValueError):
                        wrapped.sendall(migration.FRAME.pack(1, 8, data))
                with self.assertRaises(ValueError):
                    wrapped.sendall(migration.FRAME.pack(0x7FF, 8,
                        migration.struct.pack("<HBBI", 1, 0x55, 9, 2000)))
        bus.sendall.assert_not_called()

    def test_short_save_ack_is_recovered_without_flash_replay(self):
        plan = fixture()
        report = {"plan": plan, "saved": [], "save_responses": {"joint_0": [
            {"raw": "0100aa0100000000", "dlc": 4, "received_ns": 1100}]}}
        transmissions = [{"time_ns": 1000, "bus": "left", "can_id": 0x7FF, "data": "0100aa0100000000"}]
        self.assertEqual(migration.recover_saved(report, transmissions), ["joint_0"])
        self.assertEqual(migration.recover_saved(report, transmissions), [])
        io = FakeIO(plan)
        io.address = {r["joint"]: r["new_id"] for r in plan}
        report.update(phase="save_flash", before={}, staged={r["joint"]: {
            "parameters": io.parameters(r, r["new_id"])} for r in plan}, after={})
        with mock.patch.object(migration, "read_register", side_effect=io.probe):
            migration.migrate(io, plan, report, lambda: None, save=True, resume=True)
        self.assertTrue(report["passed"])
        self.assertEqual(len(io.saves), 17)
        self.assertNotIn("joint_0", io.saves)
        self.assertFalse(io.writes)

    def test_live_save_accepts_four_byte_reply(self):
        row = fixture()[0]
        bus = mock.Mock()
        payload = migration.struct.pack("<HBB4x", 1, 0xAA, 1)
        received = (migration.FRAME.pack(row["feedback_id"], 4, payload),
            [(migration.socket.SOL_SOCKET, getattr(migration.socket, "SO_TIMESTAMPNS", 35),
              migration.TIMESPEC.pack(1000, 0))], 0, None)
        bus.recvmsg.side_effect = [BlockingIOError(), received]
        with mock.patch.object(migration.time, "time", return_value=1000.), \
                mock.patch.object(migration.time, "sleep"):
            self.assertTrue(migration.MotorIO({"left": bus}).save(row))
        bus.sendall.assert_called_once_with(migration.FRAME.pack(0x7FF, 8, payload))


if __name__ == "__main__":
    unittest.main()
