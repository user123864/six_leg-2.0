#!/usr/bin/env python3
"""Single-joint jog for the Jetson host driver, with a Docker-side CLI."""

import argparse
import json
import math
import socket
import struct
import time


LEGS = ("FL", "ML", "RL", "FR", "MR", "RR")
JOINTS = ("Coxa", "Femur", "Tibia")
JOINT_NAMES = {
    "{}_{}_joint".format(prefix, name.lower()): (leg, joint)
    for leg, prefix in enumerate(("lf", "lm", "lr", "rf", "rm", "rr"))
    for joint, name in enumerate(JOINTS)
}
MAX_STEP_DEG = 2.0
JOG_RAMP_SECONDS = 0.5
JOG_SETTLE_SECONDS = 1.6
MAX_JOG_OVERRUN_SECONDS = 0.15
MAX_FEEDBACK_AGE_MS = 100
JOG_KP_LIMIT = 20.0
KD = 0.5
JOG_TORQUE_LIMIT_NM = 0.75
JOG_FEEDBACK_TORQUE_LIMIT_NM = 0.95
JOG_BIAS_GAIN = 110.0
JOG_BIAS_RATE_NM_S = 0.7
JOG_TARGET_TOLERANCE_RAD = math.radians(0.15)


def request(host, port, payload, timeout=3.0):
    data = json.dumps(payload, allow_nan=False).encode("utf-8")
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.sendall(struct.pack("!I", len(data)) + data)
        with sock.makefile("rb") as reply:
            header = reply.read(4)
            if len(header) != 4:
                raise RuntimeError("Jetson service closed the connection")
            length, = struct.unpack("!I", header)
            if not 0 < length <= 65536:
                raise RuntimeError("Invalid response length from Jetson")
            body = reply.read(length)
            if len(body) != length:
                raise RuntimeError("Incomplete response from Jetson")
    result = json.loads(body.decode("utf-8"))
    if result.get("success") is not True:
        raise RuntimeError(result.get("error", "Jetson service rejected the request"))
    return result


def selected_motor(motors, leg, joint):
    matches = [
        motor for motor in motors
        if motor["leg"] == LEGS[leg] and motor["joint"] == JOINTS[joint]
    ]
    if len(matches) != 1:
        raise RuntimeError("Expected exactly one matching joint in Jetson feedback")
    return matches[0]


def motor_health(snapshot, leg, joint):
    side = snapshot["sides"]["left" if leg < 3 else "right"]
    motor = selected_motor(side["motors"], leg, joint)
    return dict(motor, interface_ready=side["interface_ready"])


def health(host, leg, joint, timeout=1.0):
    return motor_health(request(host, 5001, {"type": "get_health"}, timeout), leg, joint)


def motor_status(name, state, can):
    age = can["feedback_age_ms"] if can else None
    return {
        "leg": state["leg"] if state else can["leg"] if can else None,
        "joint": name,
        "position_frame": "motor",
        "position_deg": state["position_deg"] if state else None,
        "velocity_rad_s": state["velocity"] if state else None,
        "torque_nm": state["torque"] if state else None,
        "driver_output_enabled": state["enabled"] if state else None,
        "can_health": can,
        "feedback_fresh": bool(
            can and can["interface_ready"] and can["status"] == "ONLINE"
            and age is not None and age <= MAX_FEEDBACK_AGE_MS
        ),
    }


def motor_snapshot(host):
    states = {}
    can = {}
    errors = {}
    try:
        data = request(host, 5000, {"type": "get_states"})["states"]
        if len(data) != len(JOINT_NAMES):
            raise RuntimeError("Incomplete motor state from the host driver")
        states = {name: selected_motor(data, *indices) for name, indices in JOINT_NAMES.items()}
    except (KeyError, TypeError, OSError, RuntimeError, ValueError) as error:
        errors["driver"] = str(error)
    try:
        report = request(host, 5001, {"type": "get_health"})
        can = {name: motor_health(report, *indices) for name, indices in JOINT_NAMES.items()}
    except (KeyError, TypeError, OSError, RuntimeError, ValueError) as error:
        errors["can"] = str(error)
    firmware = {}
    if states:
        try:
            firmware = request(host, 5000, {
                "type": "docker_joint_jog", "action": "firmware_snapshot",
            })["firmware"]
        except (KeyError, TypeError, OSError, RuntimeError, ValueError) as error:
            errors["firmware"] = str(error)
    return {
        "source": "socketcan",
        "joints": [
            dict(motor_status(name, states.get(name), can.get(name)), firmware=firmware.get(name))
            for name in JOINT_NAMES
        ],
        "errors": errors,
    }


def fresh_feedback(leg, joint, motor_id):
    motor = health("127.0.0.1", leg, joint, timeout=0.25)
    age = motor["feedback_age_ms"]
    if (motor["can_id"] != motor_id or not motor["interface_ready"] or
            motor["status"] != "ONLINE" or age is None or age > MAX_FEEDBACK_AGE_MS):
        raise RuntimeError("Selected joint has no fresh CAN feedback")
    return motor["feedback_counter"]


def read_joint(driver, index, motor_id):
    states = driver.read_states()
    if len(states) != driver.num_motors:
        raise RuntimeError("Incomplete motor feedback from the host driver")
    state = states[index]
    if state.motor_id != motor_id or not all(
            math.isfinite(value) for value in (state.position, state.velocity, state.torque)):
        raise RuntimeError("Invalid motor state from the host driver")
    return state


def release_joint(driver, index, motor_id):
    for _ in range(3):
        driver.send_command(index, 0, 0, 0, enabled=False)
        time.sleep(0.04)
        try:
            if not read_joint(driver, index, motor_id).enabled:
                return
        except RuntimeError:
            continue
    raise RuntimeError("Could not verify that the host driver cleared the joint output")


def idle_motor(controller, leg, joint):
    if controller.walking_active:
        raise RuntimeError("The host controller is walking")
    states = controller.driver.read_states()
    if len(states) != 18 or any(state.enabled for state in states):
        raise RuntimeError("All 18 host driver outputs must be idle")
    driver, local_leg = controller.driver._resolve_leg(leg)
    index = driver.get_leg_motors(local_leg)[joint]
    return driver, index, driver.motors[index]


def jog_torque(kp, target, state, bias, dt):
    """Integrate residual position error within the single-joint torque budget."""
    error = target - state.position
    proportional_damping = kp * error - KD * state.velocity
    if dt > 0:
        bias_rate = max(-JOG_BIAS_RATE_NM_S, min(JOG_BIAS_RATE_NM_S, JOG_BIAS_GAIN * error))
        bias += bias_rate * dt
    output = max(-JOG_TORQUE_LIMIT_NM, min(JOG_TORQUE_LIMIT_NM, proportional_damping + bias))
    feedforward = output - proportional_damping
    return feedforward, max(-JOG_TORQUE_LIMIT_NM, min(JOG_TORQUE_LIMIT_NM, feedforward))


def jog_joint(controller, payload):
    """Run in the existing host controller and keep its lock through cleanup."""
    from jetson_joint_lifecycle import change_firmware, firmware_snapshot, read_firmware

    action = payload.get("action")
    if action == "firmware_snapshot":
        return firmware_snapshot(controller)
    name = payload["joint"]
    leg, joint = JOINT_NAMES[name]
    if action in ("enable", "disable"):
        with controller.lock:
            _, _, config = idle_motor(controller, leg, joint)
            return change_firmware(controller, name, config, action)
    if action is not None:
        raise ValueError("Unknown single-joint operation")
    delta = float(payload["delta_deg"])
    if not math.isfinite(delta) or not 0 < abs(delta) <= MAX_STEP_DEG:
        raise ValueError("Jog delta must be nonzero and within +/-{} degrees".format(MAX_STEP_DEG))
    with controller.lock:
        driver, index, config = idle_motor(controller, leg, joint)
        firmware = read_firmware(controller, name, config)
        allowed = firmware["state"] == "enabled"
        if payload.get("execute") is True and not allowed:
            raise RuntimeError("Enable the selected motor before jogging")
        first_count = fresh_feedback(leg, joint, config.can_id)
        time.sleep(0.05)
        count = fresh_feedback(leg, joint, config.can_id)
        if count <= first_count:
            raise RuntimeError("Selected joint feedback counter is not advancing")
        start = read_joint(driver, index, config.can_id)
        target = start.position + math.radians(delta)
        if not all(config.pos_min <= position <= config.pos_max
                   for position in (start.position, target)):
            raise ValueError("Start or target is outside the configured joint limits")
        if abs(start.velocity) > 0.2:
            raise RuntimeError("Selected joint is already moving")
        kp = min(JOG_KP_LIMIT, config.init_kp, config.kp_max)
        if not (kp > 0 and config.kp_min <= kp and config.kd_min <= KD <= config.kd_max):
            raise ValueError("Jog gains are outside the configured driver limits")
        result = {
            "success": True, "joint": name, "position_frame": "motor",
            "start_deg": math.degrees(start.position), "target_deg": math.degrees(target),
            "kp": kp, "kd": KD,
        }
        if payload.get("execute") is not True:
            return dict(result, preview=True, firmware=firmware, jog_allowed=allowed)

        began = time.monotonic()
        last_feedback = began
        observed_output = False
        duration = JOG_RAMP_SECONDS + JOG_SETTLE_SECONDS
        bias = 0.0
        previous_elapsed = 0.0
        state = start
        settled_samples = 0
        try:
            while True:
                now = time.monotonic()
                elapsed = now - began
                if elapsed > duration + MAX_JOG_OVERRUN_SECONDS:
                    raise RuntimeError("Host driver was too slow to complete the jog")
                fraction = min(1.0, elapsed / JOG_RAMP_SECONDS)
                progress = fraction * fraction * (3.0 - 2.0 * fraction)
                position = start.position + (target - start.position) * progress
                settle_dt = max(0.0, elapsed - max(previous_elapsed, JOG_RAMP_SECONDS))
                feedforward, new_bias = jog_torque(kp, position, state, bias, settle_dt)
                if settle_dt:
                    bias = new_bias
                previous_elapsed = elapsed
                driver.send_command(index, kp, KD, position, target_torque=feedforward)
                time.sleep(0.04)
                newest_count = fresh_feedback(leg, joint, config.can_id)
                finished = time.monotonic()
                if newest_count > count:
                    count, last_feedback = newest_count, finished
                if finished - last_feedback > MAX_FEEDBACK_AGE_MS / 1000.0:
                    raise RuntimeError("Selected joint feedback stopped advancing")
                state = read_joint(driver, index, config.can_id)
                observed_output |= state.enabled
                if (abs(state.velocity) > 0.5 or
                        not config.pos_min <= state.position <= config.pos_max or
                        abs(state.position - start.position) > math.radians(abs(delta) + 1.0)):
                    raise RuntimeError("Joint exceeded the jog velocity or travel limit")
                if abs(state.torque) > JOG_FEEDBACK_TORQUE_LIMIT_NM:
                    raise RuntimeError("Joint feedback exceeded the jog torque limit")
                settled = (fraction >= 1.0 and abs(state.position - target) <= JOG_TARGET_TOLERANCE_RAD
                           and abs(state.velocity) <= 0.1)
                settled_samples = settled_samples + 1 if settled else 0
                if settled_samples >= 3 or elapsed >= duration:
                    break
            if not observed_output:
                raise RuntimeError("The host driver did not acknowledge an enabled output")
            result.update(
                observed_deg=math.degrees(state.position),
                velocity_rad_s=state.velocity,
                torque_nm=state.torque,
            )
        finally:
            release_joint(driver, index, config.can_id)
        return dict(result, driver_output_cleared=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True)
    parser.add_argument("operation", choices=("snapshot", "status", "enable", "disable", "preview", "jog"))
    parser.add_argument("joint", nargs="?", choices=sorted(JOINT_NAMES))
    parser.add_argument("--delta-deg", type=float)
    args = parser.parse_args()
    if args.operation != "snapshot" and args.joint is None:
        parser.error("a joint name is required")
    if args.operation == "snapshot" and args.joint is not None:
        parser.error("snapshot reads all joints")
    try:
        if args.operation == "snapshot":
            result = motor_snapshot(args.host)
        elif args.operation == "status":
            leg, joint = JOINT_NAMES[args.joint]
            state = request(args.host, 5000, {"type": "get_states"})
            if len(state["states"]) != len(JOINT_NAMES):
                raise RuntimeError("Incomplete motor state from the host driver")
            result = motor_status(
                args.joint, selected_motor(state["states"], leg, joint),
                health(args.host, leg, joint),
            )
        elif args.operation in ("enable", "disable"):
            result = request(args.host, 5000, {
                "type": "docker_joint_jog", "joint": args.joint, "action": args.operation,
            })
        else:
            if args.delta_deg is None:
                parser.error("preview and jog require --delta-deg")
            result = request(args.host, 5000, {
                "type": "docker_joint_jog",
                "joint": args.joint,
                "delta_deg": args.delta_deg,
                "execute": args.operation == "jog",
            }, timeout=6.0)
    except (KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, "{}\n".format(error))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
