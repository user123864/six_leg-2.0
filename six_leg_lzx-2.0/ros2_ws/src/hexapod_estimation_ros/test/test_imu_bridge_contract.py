#!/usr/bin/env python3
"""Static contract checks for the H30 IMU integration.

Mirrors the style of hexapod_bringup/test/check_bringup_contract.py: no ROS
runtime is needed, so it runs under plain colcon test / ctest.
"""

import argparse
from pathlib import Path

import yaml


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--package-root", type=Path, required=True)
    root = parser.parse_args().package_root

    config = yaml.safe_load((root / "config" / "h30_imu.yaml").read_text(encoding="utf-8"))
    sdk = config["yesense_pub"]["ros__parameters"]
    bridge = config["h30_imu_bridge"]["ros__parameters"]

    require(sdk["serial_port"] == "/dev/wheeltec_IMU", "udev alias changed")
    require(sdk["baud_rate"] == 460800, "H30 factory baud rate changed")
    require(sdk["driver_type"] == "ros_serial", "serial driver type changed")
    require(sdk["utc_to_all_headers"] is False,
            "UTC headers break frame_id and use the wrong clock")
    require(sdk["frame_id"] == bridge["sensor_frame"] == "imu_sensor",
            "SDK frame_id and ImuConfig.sensor_frame must match")
    require(bridge["imu_topic"] == "/imu/data_raw", "bridge topic changed")
    require(bridge["timeout_ms"] == 100, "timeout must match the 100 ms freshness rule")
    require(bridge["use_orientation"] is False, "orientation must be opt-in")
    require(bridge["use_specific_force"] is True, "specific force should be forwarded")
    require(bridge["mount_calibrated"] is False, "mounting pose must stay uncalibrated")
    require(bridge["mount_position_known"] is False, "mounting position must stay unset")

    launch_source = (root / "launch" / "h30_imu.launch.py").read_text(encoding="utf-8")
    compile(launch_source, str(root / "launch" / "h30_imu.launch.py"), "exec")
    for text in (
        'package="yesense_std_ros2"',
        'executable="yesense_node_publisher"',
        'name="yesense_pub"',
        'package="hexapod_estimation_ros"',
        'executable="h30_imu_bridge"',
        '"sensor_frame": frame_id',
        '"frame_id": frame_id',
        '"imu_topic_ros": imu_topic',
        '"imu_topic": imu_topic',
        '"utc_to_all_headers": False',
        'default_value="false"',
    ):
        require(text in launch_source, f"launch contract is missing {text}")

    cpp = (root / "src" / "h30_imu_bridge_node.cpp").read_text(encoding="utf-8")
    for text in (
        "ImuInterface",
        "steady_now_ns",
        "sample.received_ns = now",
        "interface_->submit(sample, now)",
        "angular_velocity_in_base(sample, mount_)",
        "interface_->read(now)",
        "measured_ns is deliberately left EMPTY",
        "sensor_to_base_quaternion",
        "mount_calibrated",
    ):
        require(text in cpp, f"bridge source is missing {text}")
    # A fabricated acquisition timestamp would violate the interface contract.
    require("sample.measured_ns =" not in cpp,
            "measured_ns must not be invented from the ROS header stamp")

    rules = (root / "rules" / "99-wheeltec-h30.rules").read_text(encoding="utf-8")
    for text in ('1a86', '55d4', '10c4', 'ea60', 'wheeltec_IMU'):
        require(text in rules, f"udev rules are missing {text}")
    rule_lines = [line for line in rules.splitlines() if line and not line.startswith("#")]
    require(len(rule_lines) == 3, "expected three udev rules")
    require(all("ATTRS{serial}" not in line for line in rule_lines),
            "udev rules must not depend on the CH34xSerCfg 0003 chip write")

    cmake = (root / "CMakeLists.txt").read_text(encoding="utf-8")
    require("find_package(hexapod_estimation REQUIRED)" in cmake,
            "bridge must link the estimation core")

    print("H30 IMU bridge contract passed: frame/topic/time/mount boundaries intact")


if __name__ == "__main__":
    main()
