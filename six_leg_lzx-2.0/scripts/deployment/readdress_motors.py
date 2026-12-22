#!/usr/bin/env python3
"""Journaled ESC_ID migration; preserves MST_ID and all other motor parameters."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from read_motor_parameters import FRAME, TIMESPEC, REGISTERS, read_register, read_state


def make_plan(baseline, target):
    if not baseline.get("complete") or len(baseline["motors"]) != 18 or len(target["motors"]) != 18:
        raise ValueError("Requires a complete 18-motor baseline and target map")
    old = {m["joint"]: m for m in baseline["motors"]}
    plan = []
    for index, motor in enumerate(target["motors"]):
        row = old[motor["joint"]]
        if motor["index"] != index or row["bus"] != motor["bus"] or \
                motor["command_id"] != index % 9 + 1 or \
                motor["feedback_id"] != row["parameters"]["MST_ID"]["value"]:
            raise ValueError("Target must use 1..9 per bus and retain verified MST_ID")
        old_id = row["parameters"]["ESC_ID"]["value"]
        if old_id == motor["command_id"] or old_id < 16:
            raise ValueError("Baseline must describe the original high-ID configuration")
        plan.append({"joint": motor["joint"], "bus": motor["bus"], "old_id": old_id,
                     "new_id": motor["command_id"], "feedback_id": motor["feedback_id"],
                     "baseline": row["parameters"]})
    for side in ("left", "right"):
        rows = [r for r in plan if r["bus"] == side]
        old_ids, new_ids, feedback = (set(r[k] for r in rows) for k in ("old_id", "new_id", "feedback_id"))
        if len(rows) != 9 or min(map(len, (old_ids, new_ids, feedback))) != 9 or \
                new_ids & old_ids or new_ids & feedback or 0x7FF in old_ids | new_ids | feedback:
            raise ValueError("Duplicate, overlapping or reserved CAN addresses")
    return plan


class JournalBus:
    def __init__(self, bus, rows, journal, side):
        self.bus, self.journal, self.side = bus, journal, side
        self.ids = {r[k] for r in rows for k in ("old_id", "new_id")}

    def __getattr__(self, key):
        return getattr(self.bus, key)

    def sendall(self, frame):
        identifier, length, data = FRAME.unpack(frame)
        if length != 8:
            raise ValueError("Only eight-byte protocol requests are permitted")
        if identifier == 0x7FF:
            address, opcode, register = struct.unpack("<HBB", data[:4])
            valid = address in self.ids and (
                opcode == 0x33 and register in REGISTERS.values() or
                opcode == 0xCC and register == 0 or
                opcode == 0x55 and register == 8 and struct.unpack("<I", data[4:])[0] in self.ids or
                opcode == 0xAA and register == 1 and data[4:] == bytes(4))
        else:
            valid = identifier in self.ids and data == b"\xff" * 7 + b"\xfd"
        if not valid:
            raise ValueError("Frame is outside ID migration, read, save and disable operations")
        self.journal.write(json.dumps({"time_ns": int(time.time() * 1e9), "bus": self.side,
                                      "can_id": identifier, "data": data.hex()}) + "\n")
        self.journal.flush()
        os.fsync(self.journal.fileno())
        return self.bus.sendall(frame)


class MotorIO:
    def __init__(self, buses):
        self.buses = buses

    def parameters(self, row, address):
        result = {}
        for name, register in REGISTERS.items():
            result[name] = read_register(self.buses[row["bus"]], address, register)
            if result[name] is None:
                raise RuntimeError("No {} reply from {} at {}".format(name, row["joint"], address))
        return result

    def disable(self, row, address):
        self.buses[row["bus"]].sendall(FRAME.pack(address, 8, b"\xff" * 7 + b"\xfd"))
        time.sleep(.01)

    def write_id(self, row, address, target):
        self.buses[row["bus"]].sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBBI", address, 0x55, 8, target)))
        time.sleep(.03)

    def state(self, row, address, parameters):
        return read_state(self.buses[row["bus"]], {"command_id": address,
                          "feedback_id": row["feedback_id"]}, parameters)

    def save(self, row):
        bus = self.buses[row["bus"]]
        self.last_save_replies = []
        bus.setblocking(False)
        for _ in range(4096):
            try:
                bus.recvmsg(FRAME.size, 128)
            except BlockingIOError:
                break
        else:
            raise RuntimeError("Receive backlog before flash save")
        request = struct.pack("<HBB4x", row["new_id"], 0xAA, 1)
        sent_ns = int(time.time() * 1e9)
        bus.sendall(FRAME.pack(0x7FF, 8, request))
        end = time.monotonic() + .5
        acknowledged = False
        while time.monotonic() < end:
            bus.settimeout(max(.001, end - time.monotonic()))
            try:
                frame, ancillary, flags, _ = bus.recvmsg(FRAME.size, 128)
            except socket.timeout:
                break
            if len(frame) != FRAME.size or flags & socket.MSG_DONTROUTE:
                continue
            received_ns = None
            for level, kind, value in ancillary:
                if level == socket.SOL_SOCKET and kind == getattr(socket, "SO_TIMESTAMPNS", 35) and len(value) >= TIMESPEC.size:
                    sec, ns = TIMESPEC.unpack(value[:TIMESPEC.size])
                    received_ns = sec * 1000000000 + ns
            identifier, size, data = FRAME.unpack(frame)
            if received_ns is not None and received_ns >= sent_ns and identifier == row["feedback_id"]:
                self.last_save_replies.append({"raw": data.hex(), "received_ns": received_ns, "dlc": size})
            if received_ns is not None and received_ns >= sent_ns and identifier == row["feedback_id"] and \
                    size in (4, 8) and data[:4] == request[:4]:
                acknowledged = True
                break
        time.sleep(.05)
        return acknowledged


def same_parameters(before, after, expected_id):
    for key in ("MST_ID", "TIMEOUT", "CTRL_MODE", "SW_VER", "SUB_VER", "CAN_BR", "PMAX", "VMAX", "TMAX"):
        if before[key]["value"] != after[key]["value"]:
            raise RuntimeError("Unexpected change to " + key)
    if after["ESC_ID"]["value"] != expected_id:
        raise RuntimeError("ESC_ID readback mismatch")


def recover_saved(report, transmissions):
    """Recover short save ACKs already captured before fixing DLC validation."""
    recovered = []
    for row in report["plan"]:
        payload = struct.pack("<HBB4x", row["new_id"], 0xAA, 1).hex()
        sends = [t["time_ns"] for t in transmissions if t["bus"] == row["bus"] and
                 t["can_id"] == 0x7FF and t["data"] == payload]
        replies = report.get("save_responses", {}).get(row["joint"], [])
        valid = any(reply["dlc"] in (4, 8) and reply["raw"][:8] == payload[:8] and
                    any(0 <= reply["received_ns"] - sent <= 500000000 for sent in sends) for reply in replies)
        if valid and row["joint"] not in report["saved"]:
            report["saved"].append(row["joint"])
            recovered.append(row["joint"])
    return recovered


def migrate(io, plan, report, checkpoint, save=False, resume=False):
    attempted = []
    try:
        report["phase"] = "resume_verify" if resume else "preflight"
        checkpoint()
        for row in plan:
            address = row["new_id"] if resume else row["old_id"]
            before = io.parameters(row, address)
            same_parameters(row["baseline"], before, address)
            if before["CTRL_MODE"]["value"] != 1:
                raise RuntimeError("Migration requires verified MIT mode")
            vacant = row["old_id"] if resume else row["new_id"]
            if read_register(io.buses[row["bus"]], vacant, 8) is not None:
                raise RuntimeError("Target ID already responds: " + row["joint"])
            state = io.state(row, address, before)
            if state is None or abs(state["velocity_rad_s"]) > .08 or abs(state["effort_nm"]) > .5:
                raise RuntimeError("Missing or nonstationary feedback: " + row["joint"])
            if resume and state["firmware_interpretation"]["auto"] != "disabled":
                raise RuntimeError("Resume requires all new IDs to confirm disabled")
            report.setdefault("resume_before" if resume else "before", {})[row["joint"]] = {"parameters": before, "state": state}
            checkpoint()
        if not resume:
            for row in plan:
                io.disable(row, row["old_id"])
        report["phase"] = "stage_ids"
        checkpoint()
        for row in ([] if resume else plan):
            attempted.append(row)
            report["write_in_progress"] = row["joint"]
            checkpoint()
            io.write_id(row, row["old_id"], row["new_id"])
            after = io.parameters(row, row["new_id"])
            same_parameters(row["baseline"], after, row["new_id"])
            state = io.state(row, row["new_id"], after)
            if state is None or state["firmware_interpretation"]["auto"] != "disabled":
                raise RuntimeError("Fresh disabled state not confirmed: " + row["joint"])
            report["staged"][row["joint"]] = {"parameters": after, "state": state}
            checkpoint()
        if save:
            report["phase"] = "save_flash"
            checkpoint()
            for row in plan:
                if row["joint"] in report["saved"]:
                    continue
                state = io.state(row, row["new_id"], report["staged"][row["joint"]]["parameters"])
                if state is None or state["firmware_interpretation"]["auto"] != "disabled":
                    raise RuntimeError("Disabled feedback lost before save")
                report["save_in_progress"] = row["joint"]
                checkpoint()
                acknowledged = io.save(row)
                report.setdefault("save_responses", {})[row["joint"]] = getattr(io, "last_save_replies", [])
                checkpoint()
                if not acknowledged:
                    raise RuntimeError("Flash save acknowledgement missing; do not replay automatically: " + row["joint"])
                report["saved"].append(row["joint"])
                checkpoint()
        report["phase"] = "verify"
        checkpoint()
        for row in plan:
            parameters = io.parameters(row, row["new_id"])
            same_parameters(row["baseline"], parameters, row["new_id"])
            state = io.state(row, row["new_id"], parameters)
            if state is None or state["firmware_interpretation"]["auto"] != "disabled":
                raise RuntimeError("Final disabled state missing: " + row["joint"])
            if read_register(io.buses[row["bus"]], row["old_id"], 8) is not None:
                raise RuntimeError("Old command ID still responds")
            report["after"][row["joint"]] = {"parameters": parameters, "state": state}
            checkpoint()
        report["phase"], report["passed"] = "complete", True
        checkpoint()
    except Exception as error:
        report["error"] = str(error)
        # Before any save, compensate RAM writes. Once flash saving starts,
        # preserve exact partial state and never guess/replay flash operations.
        if report["phase"] in ("preflight", "stage_ids"):
            report["rollback"] = {}
            for row in reversed(attempted):
                try:
                    current = read_register(io.buses[row["bus"]], row["new_id"], 8)
                    if current is not None:
                        io.write_id(row, row["new_id"], row["old_id"])
                    restored = io.parameters(row, row["old_id"])
                    same_parameters(row["baseline"], restored, row["old_id"])
                    report["rollback"][row["joint"]] = "restored"
                except Exception as rollback_error:
                    report["rollback"][row["joint"]] = str(rollback_error)
        checkpoint()
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--target-config", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--apply", action="store_true")
    parser.add_argument("--save", action="store_true", help="Save all parameters once per motor after all RAM-stage checks pass")
    parser.add_argument("--resume-from", type=Path, help="Resume a journaled save phase after validating captured save ACKs")
    args = parser.parse_args()
    if args.save and not args.apply:
        parser.error("--save requires --apply")
    if args.resume_from and not (args.apply and args.save):
        parser.error("--resume-from requires --apply --save")
    baseline = json.loads(args.baseline.read_text())
    target = yaml.safe_load(args.target_config.read_text())
    plan = make_plan(baseline, target)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started_at_utc": datetime.now(timezone.utc).isoformat(), "passed": False,
              "phase": "plan", "plan": plan, "before": {}, "staged": {}, "saved": [], "after": {},
              "baseline_sha256": hashlib.sha256(args.baseline.read_bytes()).hexdigest(),
              "target_sha256": hashlib.sha256(args.target_config.read_bytes()).hexdigest(),
              "enable_frames_sent": 0, "motion_frames_sent": 0, "zeroing_frames_sent": 0,
              "power_cycle_verified": False}
    if args.resume_from:
        prior = json.loads((args.resume_from / "result.json").read_text())
        if prior["phase"] != "save_flash" or len(prior["staged"]) != 18 or \
                prior["target_sha256"] != report["target_sha256"] or prior["baseline_sha256"] != report["baseline_sha256"]:
            raise ValueError("Resume journal does not match the verified migration")
        events = [json.loads(line) for line in (args.resume_from / "transmissions.jsonl").read_text().splitlines()]
        recovered = recover_saved(prior, events)
        uncertain = prior.get("save_in_progress")
        if uncertain and uncertain not in prior["saved"]:
            raise ValueError("Uncertain save has no matching recorded acknowledgement; do not replay")
        report.update({key: prior[key] for key in ("before", "staged", "saved", "save_responses")})
        report["resumed_from"] = str(args.resume_from)
        report["recovered_short_acknowledgements"] = recovered
    def checkpoint():
        path = args.output_dir / "result.json"
        temporary = path.with_suffix(".tmp")
        with temporary.open("w") as stream:
            stream.write(json.dumps(report, indent=2) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    checkpoint()
    if not args.apply:
        print(json.dumps({"plan_only": True, "motors": len(plan)}))
        return
    state = subprocess.check_output(["systemctl", "show", "hexapod.service", "-p", "ActiveState", "--value"],
                                    universal_newlines=True).strip()
    if state != "inactive":
        raise RuntimeError("Legacy controller must remain inactive")
    mapping = resolve_mapping({s: target["buses"][s]["expected_adapter_serial"] for s in ("left", "right")})
    report["mapping"] = mapping
    buses, sockets = {}, []
    with (args.output_dir / "transmissions.jsonl").open("x") as journal:
        try:
            for side in ("left", "right"):
                adapter = mapping[side]
                if not adapter["up"] or adapter["mtu"] != 16 or adapter["speed_selector"] != "8":
                    raise RuntimeError("Adapter configuration changed")
                bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                sockets.append(bus)
                bus.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_TIMESTAMPNS", 35), 1)
                bus.bind((adapter["interface"],))
                buses[side] = JournalBus(bus, [r for r in plan if r["bus"] == side], journal, side)
            migrate(MotorIO(buses), plan, report, checkpoint, args.save, bool(args.resume_from))
        finally:
            for bus in sockets:
                bus.close()
    print(json.dumps({"passed": report["passed"], "verified_motors": len(report["after"]),
                      "flash_save_acks": len(report["saved"]), "motion_frames_sent": 0}))


if __name__ == "__main__":
    main()
