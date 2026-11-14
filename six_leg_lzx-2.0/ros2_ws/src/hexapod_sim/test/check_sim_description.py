#!/usr/bin/env python3
"""SDK-independent regression of the shared URDF's three plugin selections."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro

parser = argparse.ArgumentParser()
parser.add_argument("--description", type=Path, required=True)
args = parser.parse_args()
source = args.description / "urdf/hexapod.urdf.xacro"
for label, mappings, expected, dry_run in (
    ("default", {}, "hexapod_hardware/HexapodSystemHardware", "true"),
    ("vcan", {"hardware_dry_run": "false"}, "hexapod_hardware/HexapodSystemHardware", "false"),
    ("mujoco", {"hardware_plugin": "hexapod_sim/MujocoSystemHardware"},
     "hexapod_sim/MujocoSystemHardware", "true"),
):
    root = ET.fromstring(xacro.process_file(str(source), mappings={
        "hardware_motor_config": "unused-description-test.yaml", **mappings}).toxml())
    control = root.find("ros2_control")
    assert control.findtext("./hardware/plugin") == expected
    assert control.findtext("./hardware/param[@name='dry_run']") == dry_run
    joints = control.findall("joint")
    assert len(joints) == 18 and len({j.get("name") for j in joints}) == 18
    assert [j.get("name") for j in joints] == [j.get("name") for j in root.findall("joint")
                                                   if j.get("type") == "revolute"]
    for joint in joints:
        assert {i.get("name") for i in joint.findall("command_interface")} == {
            "position", "velocity", "effort", "kp", "kd"}
        assert {i.get("name") for i in joint.findall("state_interface")} == {
            "position", "velocity", "effort"}
    print("PASS:", label, "plugin selection, 18 names, 90 command and 54 state interfaces")
