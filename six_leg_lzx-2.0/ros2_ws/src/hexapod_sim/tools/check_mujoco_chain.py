#!/usr/bin/env python3
"""Manual test of a running mujoco.launch.py; writes actual ROS samples to CSV.

Run with exclusive access to /motor_command_controller/commands. No Python
MuJoCo binding is needed; physics runs inside the C++ hardware plugin.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, ListHardwareInterfaces
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def require(value, message):
    if not value:
        raise AssertionError(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = {"status": "failed"}
    node = None
    samples, journal = [], []
    phase = "startup"
    origin = time.monotonic()
    try:
        rclpy.init()
        node = rclpy.create_node("hexapod_mujoco_check")
        descriptions = []
        node.create_subscription(String, "/robot_description", descriptions.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(JointState, "/joint_states",
            lambda msg: samples.append((time.monotonic()-origin, phase, msg)), qos_profile_sensor_data)
        publisher = node.create_publisher(MotorCommandArray, "/motor_command_controller/commands", 10)

        def wait(predicate, seconds, label):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if predicate():
                    return
                rclpy.spin_once(node, timeout_sec=0.002)
            require(predicate(), "Timed out: " + label)

        wait(lambda: descriptions and samples and publisher.get_subscription_count(),
             20, "description, states and command subscriber")
        robot = ET.fromstring(descriptions[-1].data)
        require(robot.findtext("./ros2_control/hardware/plugin") ==
                "hexapod_sim/MujocoSystemHardware", "Running graph must use the MuJoCo plugin")
        names = [j.get("name") for j in robot.findall("joint") if j.get("type") == "revolute"]
        require(len(names) == len(set(names)) == 18, "Expected 18 unique URDF joints")
        limits = {j.get("name"): j.find("limit").attrib for j in robot.findall("joint")
                  if j.get("name") in names}

        def service(kind, suffix):
            client = node.create_client(kind, "/controller_manager/" + suffix)
            require(client.wait_for_service(timeout_sec=10), suffix + " unavailable")
            future = client.call_async(kind.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            require(future.done() and future.result() is not None, suffix + " failed")
            return future.result()

        hardware = service(ListHardwareComponents, "list_hardware_components").component
        require(len(hardware) == 1 and hardware[0].name == "HexapodSystem" and
                hardware[0].state.id == 3, "Simulation hardware must be active")
        controllers = service(ListControllers, "list_controllers").controller
        states = {c.name: c.state for c in controllers}
        require(all(states.get(n) == "active" for n in
                    ("motor_command_controller", "joint_state_broadcaster")), "Controllers not active")
        interfaces = service(ListHardwareInterfaces, "list_hardware_interfaces")
        expected_commands = {n + "/" + f for n in names for f in ("position", "velocity", "effort", "kp", "kd")}
        expected_states = {n + "/" + f for n in names for f in ("position", "velocity", "effort")}
        require({i.name for i in interfaces.command_interfaces} == expected_commands and
                all(i.is_available and i.is_claimed for i in interfaces.command_interfaces),
                "Expected 90 available, claimed command interfaces")
        require({i.name for i in interfaces.state_interfaces} == expected_states,
                "Expected 54 state interfaces")
        report["controllers"] = states
        report["command_interfaces"] = len(expected_commands)
        report["state_interfaces"] = len(expected_states)

        def values(msg):
            require(len(msg.name) == len(set(msg.name)) == 18 and set(msg.name) == set(names),
                    "JointState names differ from URDF")
            require(all(len(getattr(msg, f)) == 18 for f in ("position", "velocity", "effort")),
                    "Incomplete JointState feedback")
            require(all(math.isfinite(x) for f in (msg.position, msg.velocity, msg.effort) for x in f),
                    "Non-finite joint feedback")
            return {n: (msg.position[i], msg.velocity[i], msg.effort[i]) for i, n in enumerate(msg.name)}

        description = Path(get_package_share_directory("hexapod_description"))
        mjcf = ET.parse(description / "mujoco/hexapod_dynamic.xml").getroot()
        model_names = [j.get("name") for j in mjcf.findall("./worldbody//joint")]
        require(model_names == names, "Stand keyframe order must match canonical joint order")
        key = [float(x) for x in mjcf.find("./keyframe/key[@name='stand']").get("qpos").split()]
        require(len(key) == 25, "Unexpected stand keyframe")
        neutral = dict(zip(names, key[7:]))
        initial = values(samples[-1][2])
        require(all(abs(initial[n][0] - neutral[n]) < 1e-8 for n in names),
                "Must start at the stand keyframe, before another publisher starts physics")
        target_name = "lf_coxa_joint"
        require(target_name in names, "Missing target joint")
        target = neutral.copy()
        target[target_name] += 0.08
        for n in names:
            require(float(limits[n]["lower"]) <= target[n] <= float(limits[n]["upper"]),
                    "Test command exceeds URDF position limits")
        report["changed_joint"] = target_name
        report["neutral_positions"] = neutral
        report["target_positions"] = target

        def run_phase(label, seconds, desired=None):
            nonlocal phase
            phase = label
            deadline = time.monotonic() + seconds
            next_send = time.monotonic()
            while time.monotonic() < deadline:
                now = time.monotonic()
                if desired is not None and now >= next_send:
                    message = MotorCommandArray()
                    message.commands = [MotorCommand(joint_name=n, position=desired[n],
                        velocity=0.0, effort=0.0, kp=60.0, kd=1.5) for n in reversed(names)]
                    publisher.publish(message)
                    journal.append({"t": now-origin, "phase": label,
                                    "position": desired.copy(), "velocity": 0.0,
                                    "effort": 0.0, "kp": 60.0, "kd": 1.5})
                    next_send = now + 0.02
                rclpy.spin_once(node, timeout_sec=0.001)

        run_phase("stand", 0.6, neutral)
        run_phase("step", 0.8, target)
        stopped = time.monotonic()-origin
        run_phase("timeout", 0.5)
        data = [(t, p, values(msg)) for t, p, msg in samples]
        baseline = [v[target_name][0] for _, p, v in data if p == "stand"][-30:]
        moved = [v[target_name][0] for _, p, v in data if p == "step"]
        require(baseline and moved, "Missing stand/step feedback")
        response = max(moved) - sum(baseline)/len(baseline)
        tracking_error = max(abs(target[target_name]-q) for q in moved)
        require(response > 0.005, "Target joint did not respond in the commanded direction")
        require(tracking_error > 1e-4, "No physical tracking error; possible loopback")
        driven = [v for t, p, v in data if p == "step" and stopped-0.15 < t < stopped]
        require(driven and any(abs(v[n][2]) > 0.01 for v in driven for n in names),
                "Need observed nonzero actuator force immediately before stopping")
        tail = [v for t, p, v in data if p == "timeout" and t > stopped+0.25]
        require(len(tail) >= 5, "Insufficient post-timeout feedback")
        zero_error = max(abs(v[n][2]) for v in tail for n in names)
        require(zero_error <= 1e-9, "Actual actuator forces did not zero after timeout")
        require(any(abs(v[n][0]) > 0.01 for v in tail for n in names),
                "Zero torque must not reset positions to zero")
        report.update(status="passed", response_rad=response,
                      max_tracking_error_rad=tracking_error,
                      post_timeout_max_abs_actuator_torque=zero_error,
                      sample_count=len(samples), stopped_at=stopped)
        print(json.dumps(report, indent=2), flush=True)
    except (Exception, KeyboardInterrupt) as error:
        report["error"] = type(error).__name__ + ": " + str(error)
        raise
    finally:
        (args.output_dir / "result.json").write_text(json.dumps(report, indent=2)+"\n")
        (args.output_dir / "commands.json").write_text(json.dumps(journal, indent=2)+"\n")
        with (args.output_dir / "joint_states.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["t_wall", "phase", "stamp_sec", "stamp_nanosec", "joint", "q", "dq", "actuator_torque"])
            for t, p, msg in samples:
                for name, q, dq, torque in zip(msg.name, msg.position, msg.velocity, msg.effort):
                    writer.writerow([t, p, msg.header.stamp.sec, msg.header.stamp.nanosec,
                                     name, q, dq, torque])
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
