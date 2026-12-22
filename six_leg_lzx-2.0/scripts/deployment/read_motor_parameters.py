#!/usr/bin/env python3
"""Read DM4310 registers only; never enables, writes parameters or saves flash."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from audit_firmware_feedback import interpretations

# Same documented register IDs as tools/dm4310_single/protocol.py.
REGISTERS = {"ESC_ID": 8, "MST_ID": 7, "TIMEOUT": 9, "CTRL_MODE": 10,
             "HW_VER": 13, "SW_VER": 14, "SUB_VER": 36, "CAN_BR": 35,
             "PMAX": 21, "VMAX": 22, "TMAX": 23}
FLOAT_REGISTERS = {21, 22, 23}
FRAME = struct.Struct("=IB3x8s")
TIMESPEC = struct.Struct("@ll")


def version_label(parameters):
    """Expose ASCII register contents, without inferring driver-board hardware."""
    software = parameters.get("SW_VER")
    sub = parameters.get("SUB_VER")
    if software is None or sub is None:
        return None
    raw = bytes.fromhex(software["raw"])[4:]
    if not all(48 <= byte <= 57 for byte in raw):
        return None
    value = sub["value"]
    suffix = chr(value) if 48 <= value <= 57 else str(value)
    return raw.decode("ascii") + "_" + suffix.zfill(2)


def read_state(bus, motor, parameters, timeout=.25):
    bus.setblocking(False)
    for _ in range(4096):
        try:
            bus.recvmsg(FRAME.size, 128)
        except BlockingIOError:
            break
    else:
        raise RuntimeError("CAN receive backlog")
    sent_ns = int(time.time() * 1e9)
    bus.sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBB4x", motor["command_id"], 0xCC, 0)))
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        bus.settimeout(max(.001, end - time.monotonic()))
        try:
            frame, ancillary, flags, _ = bus.recvmsg(FRAME.size, 128)
        except socket.timeout:
            break
        if len(frame) != FRAME.size or flags & socket.MSG_DONTROUTE:
            continue
        identifier, size, data = FRAME.unpack(frame)
        received_ns = None
        for level, kind, value in ancillary:
            if level == socket.SOL_SOCKET and kind == getattr(socket, "SO_TIMESTAMPNS", 35) and len(value) >= TIMESPEC.size:
                seconds, nanos = TIMESPEC.unpack(value[:TIMESPEC.size])
                received_ns = seconds * 1000000000 + nanos
        if received_ns is None or received_ns < sent_ns or size != 8 or identifier != motor["feedback_id"]:
            continue
        if data[0] & 15 != motor["command_id"] & 15 or (
                data[:2] == struct.pack("<H", motor["command_id"]) and data[2] in (0x33, 0x55)):
            continue
        def scale(value, bits, name):
            maximum = parameters[name]["value"]
            return (2.0 * value / ((1 << bits) - 1) - 1.0) * maximum
        return {"raw": data.hex(), "received_ns": received_ns,
                "firmware_interpretation": interpretations(motor["command_id"], data[0]),
                "position_frame": "motor", "position_rad": scale((data[1] << 8) | data[2], 16, "PMAX"),
                "velocity_rad_s": scale((data[3] << 4) | (data[4] >> 4), 12, "VMAX"),
                "effort_nm": scale(((data[4] & 15) << 8) | data[5], 12, "TMAX"),
                "mos_temperature_raw": data[6], "coil_temperature_raw": data[7]}
    return None


def read_register(bus, motor_id, register, timeout=.2):
    # Drop old replies before each request; bound the work on a busy bus.
    bus.setblocking(False)
    for _ in range(4096):
        try:
            bus.recvmsg(FRAME.size, 128)
        except BlockingIOError:
            break
    else:
        raise RuntimeError("CAN receive backlog")
    sent_ns = int(time.time() * 1e9)
    request = struct.pack("<HBB4x", motor_id, 0x33, register)
    bus.sendall(FRAME.pack(0x7FF, 8, request))
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        bus.settimeout(max(.001, end - time.monotonic()))
        try:
            frame, ancillary, flags, _ = bus.recvmsg(FRAME.size, 128)
        except socket.timeout:
            break
        if len(frame) != FRAME.size or flags & socket.MSG_DONTROUTE:
            continue
        identifier, size, data = FRAME.unpack(frame)
        received_ns = None
        for level, kind, value in ancillary:
            if level == socket.SOL_SOCKET and kind == getattr(socket, "SO_TIMESTAMPNS", 35) and len(value) >= TIMESPEC.size:
                seconds, nanos = TIMESPEC.unpack(value[:TIMESPEC.size])
                received_ns = seconds * 1000000000 + nanos
        if received_ns is None or received_ns < sent_ns or identifier & 0xE0000000 or size != 8:
            continue
        if data[:4] != struct.pack("<HBB", motor_id, 0x33, register):
            continue
        value = struct.unpack("<f" if register in FLOAT_REGISTERS else "<I", data[4:])[0]
        if not math.isfinite(value):
            raise ValueError("Nonfinite register reply")
        return {"value": value, "response_id": identifier, "received_ns": received_ns, "raw": data.hex()}
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--query-state", action="store_true", help="Also send read-only 0xCC state queries")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output report; existing reports are not overwritten")
    state = subprocess.check_output(["systemctl", "show", "hexapod.service", "-p", "ActiveState", "--value"],
                                    universal_newlines=True).strip()
    if state != "inactive":
        parser.error("Stop the legacy controller before register inspection")
    raw = args.config.read_bytes()
    config = yaml.safe_load(raw)
    if len(config["motors"]) != 18:
        parser.error("Expected the complete 18-motor map")
    mapping = resolve_mapping({s: config["buses"][s]["expected_adapter_serial"] for s in ("left", "right")})
    report = {"read_requests_only": True, "motion_frames_transmitted": 0, "parameter_writes": 0,
              "parameter_notes": {"HW_VER": "0x0D is reserved in J4310 V1.1 manual V1.3; not confirmed hardware version",
                                  "software_identifier_ascii": "ASCII interpretation only; does not establish board compatibility"},
              "config_sha256": hashlib.sha256(raw).hexdigest(), "mapping": mapping,
              "captured_at_utc": datetime.now(timezone.utc).isoformat(), "motors": [], "requests": 0}
    for side in ("left", "right"):
        adapter = mapping[side]
        if not adapter["up"] or adapter["mtu"] != 16 or adapter["speed_selector"] != "8":
            parser.error("Adapter must match the verified SLCAN configuration")
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
            bus.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_TIMESTAMPNS", 35), 1)
            bus.bind((adapter["interface"],))
            for motor in config["motors"]:
                if motor["bus"] != side:
                    continue
                row = {"joint": motor["joint"], "bus": side, "command_id": motor["command_id"],
                       "expected_feedback_id": motor["feedback_id"], "parameters": {}}
                report["motors"].append(row)
                for name, register in REGISTERS.items():
                    report["requests"] += 1
                    value = read_register(bus, motor["command_id"], register)
                    row["parameters"][name] = value
                    if name == "ESC_ID" and value is None:
                        row["error"] = "No ESC_ID reply; remaining registers were not queried"
                        break
                row["software_identifier_ascii"] = version_label(row["parameters"])
                if args.query_state and all(row["parameters"].get(k) is not None for k in ("PMAX", "VMAX", "TMAX")):
                    report["requests"] += 1
                    row["state_query"] = read_state(bus, motor, row["parameters"])
    report["complete"] = all(len(m["parameters"]) == len(REGISTERS) and
        all(v is not None for v in m["parameters"].values()) for m in report["motors"])
    if args.query_state:
        report["state_queries_complete"] = all(m.get("state_query") is not None for m in report["motors"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"complete": report["complete"], "requests": report["requests"],
        "responding_motors": sum(m["parameters"].get("ESC_ID") is not None for m in report["motors"]),
        "motion_frames_transmitted": 0, "parameter_writes": 0}))
    return 0 if report["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
