"""Single-motor DM4310 firmware commands on the Jetson host."""

import socket
import struct
import time

from jetson_joint import JOINT_NAMES, MAX_FEEDBACK_AGE_MS, motor_health, request


FRAME = struct.Struct("=IB3x8s")
CAN_FILTER = struct.Struct("=II")
STANDARD_DATA_MASK = 0xC00007FF
COMMANDS = {"enable": 0xFC, "disable": 0xFD}
EXPECTED = {"enable": "enabled", "disable": "disabled"}


def decode_state(can_id, data_byte):
    low = can_id & 0x0F
    if data_byte & 0x0F != low:
        return "unavailable"
    # Include faults 3/4/5 as well as 8..E. Full-ID OR can hide fault
    # bits, so a matching enabled bit does not establish enabled state.
    statuses = {0: "disabled", 1: "enabled",
                **{code: "fault" for code in (3, 4, 5, 8, 9, 10, 11, 12, 13, 14)}}
    states = {name for code, name in statuses.items()
              if data_byte in (low | (code << 4), (can_id & 255) | (code << 4))}
    return next(iter(states)) if len(states) == 1 else "ambiguous"


def feedback_bytes(interface, feedback_ids, query_motor=None):
    if not feedback_ids:
        return {}
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b"".join(
            CAN_FILTER.pack(feedback_id, STANDARD_DATA_MASK) for feedback_id in feedback_ids
        ))
        bus.bind((interface,))
        if query_motor is not None:
            # DaMiao status query, including when the motor is disabled.
            bus.settimeout(0.12)
            bus.sendall(FRAME.pack(0x7FF, 8, struct.pack("<HBB4x", query_motor, 0xCC, 0)))
        received = {}
        deadline = time.monotonic() + 0.12
        while len(received) < len(feedback_ids):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            bus.settimeout(remaining)
            try:
                data = bus.recv(FRAME.size)
            except socket.timeout:
                break
            if len(data) == FRAME.size:
                frame_id, length, payload = FRAME.unpack(data)
                if frame_id in feedback_ids and length == 8:
                    received[frame_id] = payload[0]
    return received


def available(can):
    age = can["feedback_age_ms"]
    return (can["interface"] in ("can0", "can1") and can["interface_ready"]
            and can["status"] == "ONLINE" and age is not None and age <= MAX_FEEDBACK_AGE_MS)


def result_for(controller, name, can_id, data_byte):
    return {
        "state": "unavailable" if data_byte is None else decode_state(can_id, data_byte),
        "raw_byte": data_byte,
        "last_request": getattr(controller, "_docker_firmware_requests", {}).get(name),
    }


def firmware_snapshot(controller):
    report = request("127.0.0.1", 5001, {"type": "get_health"}, timeout=0.25)
    targets = {name: motor_health(report, *indices) for name, indices in JOINT_NAMES.items()}
    frames = {}
    for interface in ("can0", "can1"):
        ids = {can["mst_id"] for can in targets.values()
               if can["interface"] == interface and available(can)}
        try:
            frames[interface] = feedback_bytes(interface, ids)
        except OSError:
            frames[interface] = {}
    with controller.lock:
        return {
            "success": True,
            "firmware": {
                name: result_for(controller, name, can["can_id"],
                                 frames.get(can["interface"], {}).get(can["mst_id"]))
                for name, can in targets.items()
            },
        }


def joint_can(name, config):
    report = request("127.0.0.1", 5001, {"type": "get_health"}, timeout=0.25)
    can = motor_health(report, *JOINT_NAMES[name])
    if (can["interface"] not in ("can0", "can1") or not can["interface_ready"]
            or can["can_id"] != config.can_id
            or can["mst_id"] != config.mst_id):
        raise RuntimeError("Selected motor's configured CAN interface is unavailable")
    return can


def read_firmware(controller, name, config):
    can = joint_can(name, config)
    data = feedback_bytes(can["interface"], {config.mst_id}, config.can_id).get(config.mst_id)
    return result_for(controller, name, config.can_id, data)


def change_firmware(controller, name, config, action):
    can = joint_can(name, config)
    before = feedback_bytes(can["interface"], {config.mst_id}, config.can_id).get(config.mst_id)
    if before is None or decode_state(config.can_id, before) == "unavailable":
        raise RuntimeError("Cannot identify the selected motor's CAN feedback")
    if action == "enable" and decode_state(config.can_id, before) == "fault":
        raise RuntimeError("Selected motor reports a fault")
    if action == "enable" and decode_state(config.can_id, before) == "ambiguous":
        raise RuntimeError("Cannot enable a motor with ambiguous firmware state")
    requests = getattr(controller, "_docker_firmware_requests", {})
    controller._docker_firmware_requests = requests
    requests.pop(name, None)
    payload = b"\xff" * 7 + bytes((COMMANDS[action],))
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.settimeout(0.12)
        bus.bind((can["interface"],))
        bus.sendall(FRAME.pack(config.can_id, 8, payload))
    deadline = time.monotonic() + 0.35
    while time.monotonic() < deadline:
        time.sleep(0.04)
        data = feedback_bytes(can["interface"], {config.mst_id}, config.can_id).get(config.mst_id)
        state = result_for(controller, name, config.can_id, data)["state"]
        if state == EXPECTED[action]:
            requests[name] = action
            return {
                "success": True, "joint": name, "action": action,
                "firmware": result_for(controller, name, config.can_id, data),
                "confirmed": state == EXPECTED[action],
            }
        if state == "fault":
            break
    raise RuntimeError("Firmware command sent, but the requested state could not be confirmed")
