#!/usr/bin/env python3

import argparse
from pathlib import Path

import yaml


EXPECTED_JOINTS = [
    "lf_coxa_joint",
    "lf_femur_joint",
    "lf_tibia_joint",
    "lm_coxa_joint",
    "lm_femur_joint",
    "lm_tibia_joint",
    "lr_coxa_joint",
    "lr_femur_joint",
    "lr_tibia_joint",
    "rf_coxa_joint",
    "rf_femur_joint",
    "rf_tibia_joint",
    "rm_coxa_joint",
    "rm_femur_joint",
    "rm_tibia_joint",
    "rr_coxa_joint",
    "rr_femur_joint",
    "rr_tibia_joint",
]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def validate(config_path):
    with config_path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    require(config.get("schema_version") == 1, "schema_version must be 1")

    buses = config.get("buses", {})
    require(set(buses) == {"left", "right"}, "buses must be left and right")
    interfaces = [buses[name].get("interface") for name in ("left", "right")]
    require(interfaces == ["can0", "can1"], "left/right interfaces must be can0/can1")
    require(len(set(interfaces)) == 2, "CAN interfaces must be different")

    models = config.get("motor_models", {})
    motors = config.get("motors", [])
    require(len(motors) == 18, "exactly 18 motors are required")
    require(
        [motor.get("index") for motor in motors] == list(range(18)),
        "motor indexes must be continuous from 0 to 17",
    )
    require(
        [motor.get("joint") for motor in motors] == EXPECTED_JOINTS,
        "motor joint order does not match the canonical 18-joint order",
    )

    for index, motor in enumerate(motors):
        expected_bus = "left" if index < 9 else "right"
        require(
            motor.get("bus") == expected_bus,
            f"{motor.get('joint')}: expected bus {expected_bus}",
        )
        require(
            motor.get("model") in models,
            f"{motor.get('joint')}: unknown motor model",
        )

        command_id = motor.get("command_id")
        feedback_id = motor.get("feedback_id")
        require(
            isinstance(command_id, int) and 0 <= command_id <= 0x7FF,
            f"{motor.get('joint')}: invalid 11-bit command_id",
        )
        require(
            isinstance(feedback_id, int) and 0 <= feedback_id <= 0x7FF,
            f"{motor.get('joint')}: invalid 11-bit feedback_id",
        )
        require(
            command_id != 0x7FF and feedback_id != 0x7FF,
            f"{motor.get('joint')}: parameter-service ID 0x7FF is reserved",
        )

    for bus_name in ("left", "right"):
        bus_motors = [motor for motor in motors if motor["bus"] == bus_name]
        command_ids = [motor["command_id"] for motor in bus_motors]
        feedback_ids = [motor["feedback_id"] for motor in bus_motors]
        require(len(command_ids) == 9, f"{bus_name}: exactly 9 motors are required")
        require(len(set(command_ids)) == 9, f"{bus_name}: duplicate command_id")
        require(len(set(feedback_ids)) == 9, f"{bus_name}: duplicate feedback_id")
        require(not set(command_ids) & set(feedback_ids), f"{bus_name}: command and feedback IDs overlap")


def main():
    parser = argparse.ArgumentParser(description="Validate the hexapod motor CAN map")
    parser.add_argument("--config", required=True, type=Path)
    args = parser.parse_args()
    validate(args.config)
    print(f"Motor mapping validation passed: {args.config}")


if __name__ == "__main__":
    main()
