#!/usr/bin/env python3
"""Set and save verified firmware TIMEOUT on disabled motors, never enables."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from read_motor_parameters import FRAME, REGISTERS, read_register, read_state, version_label
from readdress_motors import MotorIO
from watchdog_probe import write_timeout


class ConfigBus:
    def __init__(self, raw, rows, journal):
        self.raw, self.journal = raw, journal
        self.original = {m["command_id"]: m["parameters"]["TIMEOUT"]["value"] for m in rows}
        self.allow_save = False
    def __getattr__(self, key): return getattr(self.raw, key)
    def sendall(self, frame):
        identifier, size, data = FRAME.unpack(frame)
        address, opcode, register = struct.unpack("<HBB", data[:4])
        valid = size == 8 and identifier == 0x7FF and address in self.original and (
            opcode == 0x33 and register in REGISTERS.values() or
            opcode == 0xCC and register == 0 or
            opcode == 0x55 and register == 9 and struct.unpack("<I", data[4:])[0] in (2000, self.original[address]) or
            opcode == 0xAA and register == 1 and data[4:] == bytes(4) and self.allow_save)
        if not valid: raise ValueError("Only TIMEOUT writes, reads and explicitly gated saves are allowed")
        self.journal.write(json.dumps({"time_ns": int(time.time() * 1e9),
            "can_id": identifier, "address": address, "data": data.hex()}) + "\n")
        self.journal.flush(); os.fsync(self.journal.fileno())
        return self.raw.sendall(frame)


class IO:
    def __init__(self, buses): self.buses = buses
    def parameters(self, motor):
        result = {name: read_register(self.buses[motor["bus"]], motor["command_id"], rid) for name, rid in REGISTERS.items()}
        if not all(v is not None for v in result.values()): raise RuntimeError("Incomplete parameter reply: " + motor["joint"])
        return result
    def state(self, motor, parameters): return read_state(self.buses[motor["bus"]], motor, parameters)
    def set(self, motor, value): write_timeout(self.buses[motor["bus"]], motor, value)
    def allow_save(self):
        for bus in self.buses.values(): bus.allow_save = True
    def save(self, motor):
        return MotorIO(self.buses).save({"bus": motor["bus"], "new_id": motor["command_id"], "feedback_id": motor["feedback_id"]})


def check_parameters(motor, before, after, timeout):
    for key in ("ESC_ID", "MST_ID", "CTRL_MODE", "SW_VER", "SUB_VER", "CAN_BR", "PMAX", "VMAX", "TMAX"):
        if before[key]["value"] != after[key]["value"]: raise RuntimeError("Unexpected parameter change: " + key)
    if after["TIMEOUT"]["value"] != timeout: raise RuntimeError("TIMEOUT mismatch: " + motor["joint"])


def apply(io, motors, baseline, report, checkpoint, save):
    attempted = []
    try:
        report["phase"] = "preflight"; checkpoint()
        for motor in motors:
            before = io.parameters(motor)
            check_parameters(motor, baseline[motor["joint"]]["parameters"], before, baseline[motor["joint"]]["parameters"]["TIMEOUT"]["value"])
            state = io.state(motor, before)
            if state is None or state["firmware_interpretation"]["auto"] != "disabled": raise RuntimeError("Disabled state required")
            report["before"][motor["joint"]] = {"parameters": before, "state": state}
        report["phase"] = "stage"; checkpoint()
        for motor in motors:
            attempted.append(motor)
            io.set(motor, 2000)
            after = io.parameters(motor)
            check_parameters(motor, report["before"][motor["joint"]]["parameters"], after, 2000)
            state = io.state(motor, after)
            if state is None or state["firmware_interpretation"]["auto"] != "disabled": raise RuntimeError("Disabled state lost")
            report["staged"][motor["joint"]] = {"parameters": after, "state": state}; checkpoint()
        if save:
            report["phase"] = "save"; checkpoint(); io.allow_save()
            for motor in motors:
                state = io.state(motor, report["staged"][motor["joint"]]["parameters"])
                if state is None or state["firmware_interpretation"]["auto"] != "disabled": raise RuntimeError("Save requires fresh disabled state")
                report["save_in_progress"] = motor["joint"]; checkpoint()
                if not io.save(motor): raise RuntimeError("Save ACK missing; inspect journal, do not replay")
                report["saved"].append(motor["joint"]); checkpoint()
        report["phase"] = "verify"; checkpoint()
        for motor in motors:
            after = io.parameters(motor)
            check_parameters(motor, report["before"][motor["joint"]]["parameters"], after, 2000)
            state = io.state(motor, after)
            if state is None or state["firmware_interpretation"]["auto"] != "disabled": raise RuntimeError("Final disabled state missing")
            report["after"][motor["joint"]] = {"parameters": after, "state": state}
        report.update(passed=True, phase="complete"); checkpoint()
    except BaseException as error:
        report["error"] = repr(error)
        if report["phase"] in ("preflight", "stage"):
            report["rollback"] = {}
            for motor in reversed(attempted):
                try:
                    io.set(motor, report["before"][motor["joint"]]["parameters"]["TIMEOUT"]["value"])
                    report["rollback"][motor["joint"]] = "restored"
                except Exception as failure: report["rollback"][motor["joint"]] = repr(failure)
        checkpoint(); raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--probe-report", type=Path, action="append", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--apply", action="store_true")
    parser.add_argument("--save", action="store_true")
    args = parser.parse_args()
    if args.save and not args.apply: parser.error("--save requires --apply")
    config = yaml.safe_load(args.config.read_text())
    initial = json.loads(args.baseline.read_text())
    baseline = {m["joint"]: m for m in initial["motors"]}
    if not initial["complete"] or not initial["state_queries_complete"] or len(baseline) != 18: raise ValueError("Complete baseline required")
    probes = [json.loads(path.read_text()) for path in args.probe_report]
    if any(not p["passed"] or p["nominal_timeout_ms"] != 100 or not p["cleanup"]["disabled_confirmed"] for p in probes):
        raise ValueError("Successful, cleaned-up 100 ms probes required")
    if not {m["software_identifier_ascii"] for m in baseline.values()} <= {p["firmware"] for p in probes}:
        raise ValueError("A software version lacks functional probe evidence")
    if len(config["motors"]) != 18 or {m["joint"] for m in config["motors"]} != set(baseline): raise ValueError("Incomplete target map")
    for motor in config["motors"]:
        row = baseline[motor["joint"]]
        if motor["bus"] != row["bus"] or motor["command_id"] != row["command_id"] or motor["feedback_id"] != row["parameters"]["MST_ID"]["value"]:
            raise ValueError("Config and verified baseline addresses differ")
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"passed": False, "phase": "plan", "started_at_utc": datetime.now(timezone.utc).isoformat(),
              "timeout_ticks": 2000, "nominal_timeout_ms": 100, "before": {}, "staged": {}, "saved": [], "after": {},
              "enable_frames_sent": 0, "motion_frames_sent": 0, "power_cycle_verified": False,
              "probe_reports": [str(p) for p in args.probe_report]}
    def checkpoint():
        path = args.output_dir / "result.json"; temporary = path.with_suffix(".tmp")
        with temporary.open("w") as stream:
            stream.write(json.dumps(report, indent=2) + "\n"); stream.flush(); os.fsync(stream.fileno())
        temporary.replace(path)
    checkpoint()
    if not args.apply: print(json.dumps({"plan_only":True,"motors":18,"timeout_ticks":2000})); return
    state = subprocess.check_output(["systemctl","show","hexapod.service","-p","ActiveState","--value"], universal_newlines=True).strip()
    if state != "inactive" or subprocess.check_output(["sudo","-n","docker","ps","-q"]).strip(): raise RuntimeError("Stop all control processes first")
    mapping = resolve_mapping({s: config["buses"][s]["expected_adapter_serial"] for s in ("left","right")})
    sockets, buses = [], {}
    with (args.output_dir / "transmissions.jsonl").open("x") as journal:
        try:
            for side in ("left", "right"):
                adapter = mapping[side]
                if not adapter["up"] or adapter["mtu"] != 16 or adapter["speed_selector"] != "8": raise RuntimeError("Unexpected CAN setup")
                bus = socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW); sockets.append(bus)
                bus.setsockopt(socket.SOL_SOCKET,getattr(socket,"SO_TIMESTAMPNS",35),1); bus.bind((adapter["interface"],))
                buses[side] = ConfigBus(bus,[m for m in initial["motors"] if m["bus"]==side],journal)
            apply(IO(buses),config["motors"],baseline,report,checkpoint,args.save)
        finally:
            for bus in sockets: bus.close()
    print(json.dumps({"passed":report["passed"],"verified":len(report["after"]),"saved":len(report["saved"]),"enable_frames_sent":0}))


if __name__ == "__main__": main()
