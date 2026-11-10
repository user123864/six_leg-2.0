"""DM MIT classic-CAN codec. All mechanical quantities are output-shaft SI units."""
from dataclasses import dataclass
import math
import struct

REGISTERS = {"MST_ID": 7, "ESC_ID": 8, "TIMEOUT": 9, "CTRL_MODE": 10,
             "PMAX": 21, "VMAX": 22, "TMAX": 23,
             "HW_VER": 13, "SW_VER": 14, "CAN_BR": 35, "SUB_VER": 36}
INTEGER_REGISTERS = {7, 8, 9, 10, 13, 14, 35, 36}


def quantize(value, low, high, bits):
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{value} outside [{low}, {high}]")
    return int((value - low) * ((1 << bits) - 1) / (high - low))


def dequantize(value, low, high, bits):
    return low + value * (high - low) / ((1 << bits) - 1)


def command(q, dq, kp, kd, effort):
    p = quantize(q, -12.5, 12.5, 16)
    v = quantize(dq, -30, 30, 12)
    k = quantize(kp, 0, 500, 12)
    d = quantize(kd, 0, 5, 12)
    t = quantize(effort, -10, 10, 12)
    return bytes((p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (k >> 8),
                  k & 255, d >> 4, ((d & 15) << 4) | (t >> 8), t & 255))


@dataclass(frozen=True)
class State:
    status: int
    q: float
    dq: float
    effort: float
    mos_temp: int
    coil_temp: int
    received: float


def feedback(data, motor_id, received):
    # Parameter replies use the same CAN ID. A valid state has 8 bytes and
    # the low nibble of byte 0 is the motor ID; routing alone is insufficient.
    if (len(data) != 8 or data[0] & 15 != motor_id
            or (data[:2] == struct.pack("<H", motor_id)
                and data[2] in (0x33, 0x55) and data[3] in REGISTERS.values())):
        raise ValueError("invalid motor feedback")
    return State(data[0] >> 4,
                 dequantize((data[1] << 8) | data[2], -12.5, 12.5, 16),
                 dequantize((data[3] << 4) | (data[4] >> 4), -30, 30, 12),
                 dequantize(((data[4] & 15) << 8) | data[5], -10, 10, 12),
                 data[6], data[7], received)


def register_request(motor_id, rid, value=None):
    if rid not in REGISTERS.values():
        raise ValueError("unsupported register")
    if value is not None and rid != REGISTERS["TIMEOUT"]:
        raise ValueError("only volatile TIMEOUT writes are supported")
    tail = bytes(4) if value is None else struct.pack("<I", value)
    return struct.pack("<HBB", motor_id, 0x33 if value is None else 0x55, rid) + tail


def register_reply(data, motor_id, rid):
    if (len(data) != 8 or data[:2] != struct.pack("<H", motor_id)
            or data[2] not in (0x33, 0x55) or data[3] != rid):
        return None
    return struct.unpack("<I" if rid in INTEGER_REGISTERS else "<f", data[4:])[0]
