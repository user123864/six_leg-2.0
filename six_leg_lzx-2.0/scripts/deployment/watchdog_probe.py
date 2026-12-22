#!/usr/bin/env python3
"""Bounded, zero-gain firmware watchdog probe; restores original TIMEOUT."""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from read_motor_parameters import FRAME, TIMESPEC, REGISTERS, read_register, read_state, version_label


def neutral_packet(position, parameters):
    def encode(value, maximum, bits):
        if not math.isfinite(value) or not 0 < maximum or not -maximum <= value <= maximum:
            raise ValueError("Invalid neutral command")
        return int((value + maximum) * ((1 << bits) - 1) / (2 * maximum))
    p = encode(position, parameters["PMAX"]["value"], 16)
    v = encode(0., parameters["VMAX"]["value"], 12)
    t = encode(0., parameters["TMAX"]["value"], 12)
    # kp/kd have exactly zero codes. Effort zero has half-LSB quantization.
    return bytes((p >> 8, p & 255, v >> 4, (v & 15) << 4, 0, 0, t >> 8, t & 255))


def decode_packet(frame, ancillary, flags, motor, parameters):
    if len(frame) != FRAME.size or flags & socket.MSG_DONTROUTE:
        return None
    identifier, size, payload = FRAME.unpack(frame)
    if identifier != motor["feedback_id"] or size != 8 or payload[0] & 15 != motor["command_id"]:
        return None
    if payload[:2] == struct.pack("<H", motor["command_id"]) and payload[2] in (0x33, 0x55, 0xAA):
        return None
    received_ns = None
    for level, kind, raw in ancillary:
        if level == socket.SOL_SOCKET and kind == getattr(socket, "SO_TIMESTAMPNS", 35) and len(raw) >= TIMESPEC.size:
            sec, ns = TIMESPEC.unpack(raw[:TIMESPEC.size])
            received_ns = sec * 1000000000 + ns
    if received_ns is None or not 0 <= int(time.time() * 1e9) - received_ns <= 150000000:
        return None
    def scale(value, name, bits):
        return (2 * value / ((1 << bits) - 1) - 1) * parameters[name]["value"]
    return {"status": payload[0] >> 4, "received_ns": received_ns, "raw": payload.hex(),
            "position_rad": scale(payload[1] << 8 | payload[2], "PMAX", 16),
            "velocity_rad_s": scale(payload[3] << 4 | payload[4] >> 4, "VMAX", 12),
            "effort_nm": scale((payload[4] & 15) << 8 | payload[5], "TMAX", 12)}


class ProbeBus:
    def __init__(self, bus, motor, original_timeout, ticks, neutral, journal):
        self.bus, self.motor, self.neutral, self.journal = bus, motor, neutral, journal
        self.timeout_values = (original_timeout, ticks)
        self.allow_enable = self.allow_timeout_clear = False
        self.enable_count = self.neutral_count = 0
        self.last_neutral_monotonic = self.last_neutral_wall_ns = 0

    def __getattr__(self, name):
        return getattr(self.bus, name)

    def sendall(self, frame):
        identifier, length, payload = FRAME.unpack(frame)
        kind = None
        if length != 8:
            raise ValueError("Invalid outgoing length")
        if identifier == 0x7FF:
            address, opcode, register = struct.unpack("<HBB", payload[:4])
            if address == self.motor["command_id"]:
                if opcode == 0x33 and register in REGISTERS.values(): kind = "read"
                elif opcode == 0xCC and register == 0: kind = "state"
                elif opcode == 0x55 and register == 9 and struct.unpack("<I", payload[4:])[0] in self.timeout_values:
                    kind = "volatile_timeout"
        elif identifier == self.motor["command_id"]:
            if payload == self.neutral:
                kind = "zero_gain"
            elif payload == b"\xff" * 7 + b"\xfd": kind = "disable"
            elif payload == b"\xff" * 7 + b"\xfc" and self.allow_enable and self.enable_count == 0 and self.neutral_count >= 5:
                kind = "enable"
            elif payload == b"\xff" * 7 + b"\xfb" and self.allow_timeout_clear:
                kind = "clear_expected_timeout"
        if kind is None:
            raise ValueError("Probe frame rejected: only zero gains, TIMEOUT and guarded lifecycle allowed")
        now = time.monotonic()
        wall_ns = int(time.time() * 1e9)
        self.journal.write(json.dumps({"monotonic": now, "time_ns": wall_ns,
            "kind": kind, "can_id": identifier, "data": payload.hex()}) + "\n")
        self.journal.flush()
        if kind not in ("zero_gain", "read", "state"):
            os.fsync(self.journal.fileno())
        self.bus.sendall(frame)
        if kind == "enable": self.enable_count += 1
        if kind == "zero_gain":
            self.neutral_count += 1
            self.last_neutral_monotonic, self.last_neutral_wall_ns = now, wall_ns


def write_timeout(bus, motor, ticks):
    bus.sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBBI", motor["command_id"], 0x55, 9, ticks)))
    time.sleep(.01)
    actual = read_register(bus, motor["command_id"], 9)
    if actual is None or actual["value"] != ticks:
        raise RuntimeError("TIMEOUT readback failed")


def lifecycle(bus, motor, opcode):
    bus.sendall(FRAME.pack(motor["command_id"], 8, b"\xff" * 7 + bytes((opcode,))))


def probe(bus, motor, parameters, before, report, checkpoint):
    original = parameters["TIMEOUT"]["value"]
    origin = before["position_rad"]
    def snapshot():
        sample = read_state(bus, motor, parameters)
        if sample is None: raise RuntimeError("Fresh motor state missing")
        sample["status"] = bytes.fromhex(sample["raw"])[0] >> 4
        return sample
    def require_quiet(sample):
        if abs(sample["position_rad"] - origin) > .02 or abs(sample["velocity_rad_s"]) > .2 or abs(sample["effort_nm"]) > .2:
            raise RuntimeError("Unexpected movement or effort; stop probe")
    def receive_all():
        bus.setblocking(False)
        samples = []
        for _ in range(128):
            try: frame, ancillary, flags, _ = bus.recvmsg(FRAME.size, 128)
            except BlockingIOError: break
            sample = decode_packet(frame, ancillary, flags, motor, parameters)
            if sample:
                require_quiet(sample)
                samples.append(sample)
        return samples
    def pump(seconds):
        end = time.monotonic() + seconds
        next_send = 0.
        previous = None
        samples = []
        max_gap = 0.
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                if previous is not None:
                    max_gap = max(max_gap, now - previous)
                    if now - previous > .04: raise RuntimeError("Sender scheduling gap invalidates watchdog test")
                bus.sendall(FRAME.pack(motor["command_id"], 8, bus.neutral))
                previous, next_send = now, now + .01
            samples.extend(receive_all())
            time.sleep(.001)
        return samples, max_gap
    def silence(seconds):
        end = bus.last_neutral_monotonic + seconds
        samples = []
        while time.monotonic() < end:
            samples.extend(receive_all())
            time.sleep(.001)
        elapsed = time.monotonic() - bus.last_neutral_monotonic
        return samples, elapsed
    try:
        if before["firmware_interpretation"]["auto"] != "disabled":
            raise RuntimeError("Probe requires disabled state")
        require_quiet(before)
        report["phase"] = "temporary_timeout"
        checkpoint()
        write_timeout(bus, motor, 2000)
        for _ in range(5):
            bus.sendall(FRAME.pack(motor["command_id"], 8, bus.neutral))
            time.sleep(.01)
        if snapshot()["status"] != 0: raise RuntimeError("Disabled priming failed")
        report["phase"] = "zero_gain_enabled"
        checkpoint()
        bus.allow_enable = True
        lifecycle(bus, motor, 0xFC)
        samples, max_gap = pump(.35)
        if len([s for s in samples if s["status"] == 1]) < 10 or any(s["status"] not in (0, 1) for s in samples):
            raise RuntimeError("Continuous zero-gain commands did not maintain healthy enabled feedback")
        report["continuous"] = {"enabled_samples": sum(s["status"] == 1 for s in samples), "maximum_send_gap_ms": max_gap * 1000}
        report["phase"] = "short_silence"
        checkpoint()
        _, elapsed = silence(.06)
        short = snapshot()
        require_quiet(short)
        report["short_silence"] = {"silence_ms": elapsed * 1000, "state": short}
        if short["status"] != 1: raise RuntimeError("Unexpected stop before nominal 100 ms timeout")
        samples, gap = pump(.15)
        if not any(s["status"] == 1 for s in samples): raise RuntimeError("Enabled feedback lost before long silence")
        report["phase"] = "long_silence"
        checkpoint()
        samples, elapsed = silence(.25)
        long = snapshot()
        require_quiet(long)
        report["long_silence"] = {"silence_ms": elapsed * 1000, "state": long,
            "spontaneous_timeout_frames": [s for s in samples if s["status"] == 13]}
        if long["status"] not in (0, 13): raise RuntimeError("Watchdog did not stop the motor, or an unrelated fault occurred")
        report["functional_test_passed"] = True
        checkpoint()
    except BaseException as error:
        report["error"] = repr(error)
        checkpoint()
    finally:
        report["phase"] = "cleanup"
        checkpoint()
        try:
            bus.allow_enable = False
            lifecycle(bus, motor, 0xFD)
            time.sleep(.02)
            stopped = snapshot()
            if stopped["status"] == 13:
                bus.allow_timeout_clear = True
                lifecycle(bus, motor, 0xFB)
                lifecycle(bus, motor, 0xFD)
                time.sleep(.02)
                stopped = snapshot()
            if stopped["status"] != 0:
                raise RuntimeError("Disabled state not confirmed; use onsite hardware stop")
            write_timeout(bus, motor, original)
            final = snapshot()
            if final["status"] != 0: raise RuntimeError("Final disabled confirmation missing")
            report["cleanup"] = {"disabled_confirmed": True, "original_timeout_restored": original, "state": final}
        except BaseException as error:
            report["cleanup_error"] = repr(error)
        report["passed"] = bool(report.get("functional_test_passed") and report.get("cleanup", {}).get("disabled_confirmed"))
        report["phase"] = "complete" if report["passed"] else "failed"
        checkpoint()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--joint", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--apply", action="store_true", help="Briefly enable selected motor with zero gains and nominal zero feedforward")
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    motor = next(m for m in config["motors"] if m["joint"] == args.joint)
    if not 1 <= motor["command_id"] <= 9: raise ValueError("Requires unambiguous low motor ID")
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"passed": False, "joint": args.joint, "nominal_timeout_ms": 100,
        "timeout_ticks": 2000, "site_safety_confirmed_by_user": True,
        "started_at_utc": datetime.now(timezone.utc).isoformat(), "flash_writes": 0,
        "scope": "zero gains, nominal zero feedforward; no position tracking"}
    def checkpoint():
        path = args.output_dir / "result.json"
        temp = path.with_suffix(".tmp")
        with temp.open("w") as stream:
            stream.write(json.dumps(report, indent=2) + "\n"); stream.flush(); os.fsync(stream.fileno())
        temp.replace(path)
    if not args.apply:
        report["plan_only"] = True
        checkpoint()
        print(json.dumps(report, indent=2)); return
    state = subprocess.check_output(["systemctl", "show", "hexapod.service", "-p", "ActiveState", "--value"], universal_newlines=True).strip()
    if state != "inactive": raise RuntimeError("Legacy controller must be stopped")
    if subprocess.check_output(["sudo", "-n", "docker", "ps", "-q"]).strip(): raise RuntimeError("Stop all control/test containers")
    mapping = resolve_mapping({s: config["buses"][s]["expected_adapter_serial"] for s in ("left", "right")})
    adapter = mapping[motor["bus"]]
    if not adapter["up"] or adapter["mtu"] != 16 or adapter["speed_selector"] != "8": raise RuntimeError("Unexpected CAN setup")
    def interrupted(_signal, _frame): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupted)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as raw, (args.output_dir / "transmissions.jsonl").open("x") as journal:
        raw.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_TIMESTAMPNS", 35), 1)
        raw.bind((adapter["interface"],))
        parameters = {name: read_register(raw, motor["command_id"], rid) for name, rid in REGISTERS.items()}
        if not all(v is not None for v in parameters.values()) or parameters["CTRL_MODE"]["value"] != 1:
            raise RuntimeError("Complete MIT-mode parameters required")
        before = read_state(raw, motor, parameters)
        if before is None or before["firmware_interpretation"]["auto"] != "disabled": raise RuntimeError("Fresh disabled baseline required")
        neutral = neutral_packet(before["position_rad"], parameters)
        report.update(before={"parameters": parameters, "state": before}, firmware=version_label(parameters),
            encoded_effort_nm=-parameters["TMAX"]["value"] / 4095, neutral_payload=neutral.hex())
        checkpoint()
        bus = ProbeBus(raw, motor, parameters["TIMEOUT"]["value"], 2000, neutral, journal)
        probe(bus, motor, parameters, before, report, checkpoint)
    print(json.dumps({"passed": report["passed"], "joint": args.joint, "firmware": report["firmware"],
                      "cleanup": report.get("cleanup"), "error": report.get("error"), "cleanup_error": report.get("cleanup_error")}, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
