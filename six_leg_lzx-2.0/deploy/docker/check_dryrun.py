"""Verify the actual ROS dry-run chain. Refuse command tests on other backends."""
import argparse
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from controller_manager_msgs.srv import ListControllers
from hexapod_interfaces.msg import MotorCommand, MotorCommandArray
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


NAMES = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
         for joint in ("coxa", "femur", "tibia")]


def call(node, client, request, seconds=30):
    if not client.wait_for_service(timeout_sec=seconds):
        raise RuntimeError(f"Service not ready: {client.srv_name}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done() or future.exception():
        raise RuntimeError(f"Service call failed: {client.srv_name}")
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = {"passed": False, "backend": "dry_run", "command_test": False}
    rclpy.init()
    node = rclpy.create_node("hexapod_dryrun_check")
    latest = []
    subscription = node.create_subscription(
        JointState, "/joint_states", lambda value: latest.append(value),
        qos_profile_sensor_data)
    try:
        params = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
        request = GetParameters.Request()
        request.names = ["robot_description"]
        values = call(node, params, request).values
        if len(values) != 1:
            raise RuntimeError("Missing robot description")
        root = ET.fromstring(values[0].string_value)
        hardware = root.find("./ros2_control/hardware")
        if hardware is None:
            raise RuntimeError("Missing ros2_control hardware description")
        plugin = hardware.findtext("plugin", "").strip()
        dry_run = hardware.findtext("param[@name='dry_run']", "").strip()
        if plugin != "hexapod_hardware/HexapodSystemHardware" or dry_run != "true":
            raise RuntimeError("Command test requires the known dry-run hardware plugin")
        result["dry_run_description_verified"] = True
        controllers = node.create_client(ListControllers, "/controller_manager/list_controllers")
        deadline = time.monotonic() + 40
        states = {}
        while time.monotonic() < deadline:
            response = call(node, controllers, ListControllers.Request(), seconds=15)
            states = {value.name: value.state for value in response.controller}
            if all(states.get(name) == "active" for name in
                   ("joint_state_broadcaster", "motor_command_controller")):
                break
            rclpy.spin_once(node, timeout_sec=0.2)
        else:
            raise RuntimeError(f"Controllers not active: {states}")
        result["controllers"] = states

        publisher = node.create_publisher(MotorCommandArray,
                                           "/motor_command_controller/commands", 1)

        def check_echo(target):
            # Complete named commands with zero gains/feedforward; dry-run only.
            command = MotorCommandArray()
            for name in NAMES:
                value = MotorCommand()
                value.joint_name = name
                value.position = target if name == NAMES[0] else 0.0
                command.commands.append(value)
            latest.clear()
            end = time.monotonic() + 5
            while time.monotonic() < end:
                command.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(command)
                rclpy.spin_once(node, timeout_sec=0.02)
                if not latest:
                    continue
                state = latest[-1]
                latest.clear()
                if len(state.name) != 18 or set(state.name) != set(NAMES):
                    continue
                if any(len(array) != 18 for array in
                       (state.position, state.velocity, state.effort)):
                    continue
                if not all(math.isfinite(x) for array in
                           (state.position, state.velocity, state.effort) for x in array):
                    raise RuntimeError("Nonfinite joint state")
                actual = dict(zip(state.name, state.position))
                if all(abs(actual[name] - (target if name == NAMES[0] else 0)) < 1e-6
                       for name in NAMES):
                    return actual
            raise RuntimeError(f"Did not receive the expected echo target {target}")

        result["echo_position_rad"] = check_echo(0.1)
        result["reset_echo_position_rad"] = check_echo(0.0)
        result.update(passed=True, command_test=True, joint_count=18)
    except Exception as error:
        result["error"] = str(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(json.dumps(result, indent=2))
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
