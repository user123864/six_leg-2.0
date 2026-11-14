#!/usr/bin/env python3

import argparse
from pathlib import Path

import yaml


EXPECTED_JOINTS = [
    "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
    "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
    "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
    "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
    "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
    "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint",
]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controllers", type=Path, required=True)
    parser.add_argument("--launch", dest="launch_file", type=Path, required=True)
    return parser.parse_args()


def main():
    args = parse_arguments()
    config = yaml.safe_load(args.controllers.read_text(encoding="utf-8"))

    manager = config["controller_manager"]["ros__parameters"]
    require(manager["update_rate"] == 500, "controller manager update rate must be 500 Hz")
    require(manager["use_sim_time"] is False, "hardware bringup must default to wall time")
    require(
        manager["joint_state_broadcaster"]["type"]
        == "joint_state_broadcaster/JointStateBroadcaster",
        "joint state broadcaster plugin type mismatch",
    )
    require(
        manager["motor_command_controller"]["type"]
        == "hexapod_controllers/MotorCommandController",
        "motor command controller plugin type mismatch",
    )

    broadcaster = config["joint_state_broadcaster"]["ros__parameters"]
    require(broadcaster["joints"] == EXPECTED_JOINTS, "broadcaster joint order changed")
    require(
        broadcaster["interfaces"] == ["position", "velocity", "effort"],
        "broadcaster state interfaces changed",
    )
    motor_controller = config["motor_command_controller"]["ros__parameters"]
    require(
        motor_controller["command_timeout_sec"] == 0.1,
        "motor command timeout must remain 0.1 seconds",
    )

    launch_source = args.launch_file.read_text(encoding="utf-8")
    compile(launch_source, str(args.launch_file), "exec")
    for required_text in (
        'package="robot_state_publisher"',
        'executable="ros2_control_node"',
        '("~/robot_description", "/robot_description")',
        '"joint_state_broadcaster"',
        '"motor_command_controller"',
        '"hardware_motor_config"',
        '"hardware_left_can_interface"',
        '"hardware_right_can_interface"',
        'default_value="true"',
    ):
        require(required_text in launch_source, f"launch contract is missing {required_text}")

    print(
        "bringup contract passed: 500 Hz dry-run manager, state broadcaster "
        "and named motor command controller"
    )


if __name__ == "__main__":
    main()
