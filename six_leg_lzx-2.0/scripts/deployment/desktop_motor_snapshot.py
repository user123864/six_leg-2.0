#!/usr/bin/env python3
"""Read-only desktop angles, independent of the retired motor control service."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from read_motor_parameters import FRAME, read_register, read_state


class ReadOnlyBus:
    def __init__(self, bus, ids):
        self.bus, self.ids = bus, set(ids)

    def __getattr__(self, name):
        return getattr(self.bus, name)

    def sendall(self, frame):
        identifier, length, data = FRAME.unpack(frame)
        address, opcode, register = struct.unpack("<HBB", data[:4])
        if identifier != 0x7FF or length != 8 or address not in self.ids or data[4:] != bytes(4) or not (
                opcode == 0x33 and register in (21, 22, 23) or opcode == 0xCC and register == 0):
            raise ValueError("Angle display permits only range reads and state queries")
        return self.bus.sendall(frame)


def read_side(side, config, mapping):
    adapter = mapping[side]
    if not adapter["up"] or adapter["mtu"] != 16 or adapter["speed_selector"] != "8":
        raise RuntimeError("Unexpected CAN setup for " + side)
    motors = [m for m in config["motors"] if m["bus"] == side]
    result = {}
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as raw:
        raw.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_TIMESTAMPNS", 35), 1)
        raw.bind((adapter["interface"],))
        bus = ReadOnlyBus(raw, [m["command_id"] for m in motors])
        parameters = {}
        for motor in motors:
            values = {name: read_register(bus, motor["command_id"], register, timeout=.08)
                      for name, register in (("PMAX", 21), ("VMAX", 22), ("TMAX", 23))}
            if all(v is not None and v["value"] > 0 for v in values.values()):
                parameters[motor["joint"]] = values
        for motor in motors:
            values = parameters.get(motor["joint"])
            result[motor["joint"]] = read_state(bus, motor, values, timeout=.08) if values else None
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    args = parser.parse_args()
    state = subprocess.check_output(["systemctl", "show", "hexapod.service", "-p", "ActiveState", "--value"],
                                    universal_newlines=True).strip()
    if state != "inactive":
        raise RuntimeError("Stop the legacy motion service before manual calibration")
    config = yaml.safe_load(args.config.read_text())
    if len(config["motors"]) != 18:
        raise ValueError("Expected all 18 joints")
    mapping = resolve_mapping({s: config["buses"][s]["expected_adapter_serial"] for s in ("left", "right")})
    report = {"source": "socketcan", "read_only": True, "position_frame": "motor", "errors": {}, "joints": []}
    samples = {}
    with ThreadPoolExecutor(max_workers=2) as executor:
        futures = {side: executor.submit(read_side, side, config, mapping) for side in ("left", "right")}
        for side, future in futures.items():
            try:
                samples.update(future.result())
            except (OSError, RuntimeError, ValueError) as error:
                report["errors"][side] = str(error)
    now = int(time.time() * 1e9)
    for motor in config["motors"]:
        sample = samples.get(motor["joint"])
        firmware = sample["firmware_interpretation"]["auto"] if sample else "unavailable"
        known = firmware in ("enabled", "disabled")
        age = max(0., (now - sample["received_ns"]) / 1e6) if sample else None
        fresh = age is not None and age <= 100
        report["joints"].append({
            "joint": motor["joint"], "position_frame": "motor",
            "position_deg": math.degrees(sample["position_rad"]) if known else None,
            "velocity_rad_s": sample["velocity_rad_s"] if known else None,
            "torque_nm": sample["effort_nm"] if known else None,
            "driver_output_enabled": firmware == "enabled" if known else None,
            "feedback_fresh": fresh,
            "firmware": {"state": firmware, "last_request": None},
            "can_health": {"interface": mapping[motor["bus"]]["interface"],
                "interface_ready": mapping[motor["bus"]]["up"], "feedback_age_ms": age,
                "status": "ONLINE" if fresh else "WARNING" if sample else "OFFLINE"}})
        if firmware != "disabled":
            report["errors"][motor["joint"]] = "Fresh disabled feedback not confirmed: " + firmware
    print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    main()
