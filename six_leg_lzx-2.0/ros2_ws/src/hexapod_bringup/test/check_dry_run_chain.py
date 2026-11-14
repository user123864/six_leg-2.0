#!/usr/bin/env python3
"""Manual topic integration check against a running default control.launch.py.

Requires exclusive use of /motor_command_controller/commands during the check.
Results include the actual JointState samples; no CAN interface is opened here.
"""

import argparse
import copy
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = {"status": "failed", "checks": []}
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node("hexapod_dry_run_check")
        samples = []
        descriptions = []
        node.create_subscription(JointState, "/joint_states", samples.append, qos_profile_sensor_data)
        node.create_subscription(
            String, "/robot_description", descriptions.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher = node.create_publisher(
            MotorCommandArray, "/motor_command_controller/commands", 10)

        def wait_for(predicate, seconds, label):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if predicate():
                    return
                rclpy.spin_once(node, timeout_sec=min(0.005, max(0, deadline - time.monotonic())))
            require(predicate(), "Timed out: " + label)

        wait_for(lambda: descriptions and samples and publisher.get_subscription_count() > 0,
                 20.0, "description, joint states and command subscriber")
        robot = ET.fromstring(descriptions[-1].data)
        hardware = robot.find("./ros2_control/hardware")
        require(hardware is not None and
                hardware.findtext("plugin") == "hexapod_hardware/HexapodSystemHardware" and
                hardware.findtext("param[@name='dry_run']") == "true",
                "The running description must select the hexapod dry-run plugin")
        joints = [j for j in robot.findall("joint") if j.get("type") == "revolute"]
        names = [j.get("name") for j in joints]
        require(len(names) == len(set(names)) == 18, "Expected 18 unique URDF joints")
        params = node.create_client(GetParameters, "/motor_command_controller/get_parameters")
        require(params.wait_for_service(timeout_sec=5.0), "Controller parameter service missing")
        future = params.call_async(GetParameters.Request(names=["command_timeout_sec"]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        require(future.done() and future.result() is not None, "Could not read command timeout")
        timeout = future.result().values[0].double_value
        require(math.isclose(timeout, 0.1), "This check requires the default 0.1 s timeout")

        def values(sample):
            require(len(sample.name) == len(set(sample.name)) == 18 and
                    set(sample.name) == set(names), "JointState names differ from URDF")
            require(all(len(getattr(sample, field)) == 18
                        for field in ("position", "velocity", "effort")),
                    "Incomplete JointState arrays")
            return {name: [sample.position[i], sample.velocity[i], sample.effort[i]]
                    for i, name in enumerate(sample.name)}

        zero = {name: [0.0, 0.0, 0.0] for name in names}

        def matches(sample, expected):
            actual = values(sample)
            return all(math.isclose(a, b, abs_tol=1e-9, rel_tol=0)
                       for name in names for a, b in zip(actual[name], expected[name]))

        def capture(expected, label, seconds, after):
            wait_for(lambda: any(matches(s, expected) for s in samples[after:]), seconds, label)
            sample = next(s for s in samples[after:] if matches(s, expected))
            report["checks"].append({"check": label, "status": "passed",
                                     "stamp": {"sec": sample.header.stamp.sec,
                                               "nanosec": sample.header.stamp.nanosec},
                                     "joints": values(sample)})
            print("PASS:", label, flush=True)

        capture(zero, "initial zero output and 18 names", 2.0, len(samples))
        message = MotorCommandArray()
        expected = {}
        for i, joint in enumerate(joints):
            limit = joint.find("limit")
            position = 0.01 * (i + 1)
            velocity = -0.02 * (i + 1)
            effort = 0.03 * (i + 1)
            require(float(limit.get("lower")) <= position <= float(limit.get("upper")) and
                    abs(velocity) <= float(limit.get("velocity")) and
                    abs(effort) <= float(limit.get("effort")), "Fixture exceeds URDF limits")
            message.commands.append(MotorCommand(joint_name=joint.get("name"),
                                    position=position, velocity=velocity, effort=effort,
                                    kp=1.0 + i, kd=0.1 + 0.01 * i))
            expected[joint.get("name")] = [position, velocity, effort]
        message.commands.reverse()  # Prove addressing is by name, not array position.
        report["command"] = expected

        def send_valid(label):
            start = len(samples)
            sent = time.monotonic()
            publisher.publish(message)  # Exactly one complete frame.
            capture(expected, label, 0.08, start)
            return sent

        send_valid("single reversed-name frame echoes position/velocity/effort")
        capture(zero, "command timeout clears output", 1.0, len(samples))
        # Start from an observed nonzero frame for every rejection check. The
        # zero must arrive before that valid frame can expire (80 ms < 100 ms).
        for kind in ("duplicate_name", "position_limit", "negative_gain"):
            sent = send_valid("re-arm echo before " + kind)
            invalid = copy.deepcopy(message)
            if kind == "duplicate_name":
                invalid.commands[0].joint_name = invalid.commands[1].joint_name
            elif kind == "position_limit":
                invalid.commands[0].position = 100.0
            else:
                invalid.commands[0].kp = -1.0
            start = len(samples)
            publisher.publish(invalid)
            remaining = 0.08 - (time.monotonic() - sent)
            require(remaining > 0, "No pre-timeout observation window left")
            capture(zero, "invalid " + kind + " clears output before timeout", remaining, start)
        report["status"] = "passed"
    except (Exception, KeyboardInterrupt) as error:
        report["error"] = type(error).__name__ + ": " + str(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
