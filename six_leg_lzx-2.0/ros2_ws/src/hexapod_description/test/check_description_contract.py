#!/usr/bin/env python3

import argparse
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


EXPECTED_JOINTS = [
    "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
    "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
    "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
    "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
    "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
    "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint",
]
EXPECTED_FOOT_FRAMES = [f"{leg}_foot_link" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")]
EXPECTED_COMMAND_INTERFACES = ["position", "velocity", "effort", "kp", "kd"]
EXPECTED_STATE_INTERFACES = ["position", "velocity", "effort"]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def floats(text):
    return [float(value) for value in text.split()]


def close_vectors(left, right, tolerance=1.0e-6):
    return len(left) == len(right) and all(
        math.isclose(a, b, rel_tol=0.0, abs_tol=tolerance)
        for a, b in zip(left, right)
    )


def rotation_from_rpy(rpy):
    roll, pitch, yaw = rpy
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def matrix_product(left, right):
    return [[sum(a * b for a, b in zip(row, column)) for column in zip(*right)]
            for row in left]


def check_rf_inertia(urdf, mjcf):
    # MJCF retains the RF femur in the coxa frame with an offset joint. URDF
    # places this link at the recovered hinge, so compare in the coxa frame.
    hinge = urdf.find("./joint[@name='rf_femur_joint']/origin")
    inertial = urdf.find("./link[@name='rf_femur_link']/inertial")
    reference = mjcf.find(".//body[@name='rf_femur_link']/inertial")
    require(hinge is not None and inertial is not None and reference is not None,
            "RF femur inertial frames are missing")
    rotation = rotation_from_rpy(floats(hinge.attrib["rpy"]))
    translation = floats(hinge.attrib["xyz"])
    center = floats(inertial.find("origin").attrib["xyz"])
    center_in_coxa = [offset + sum(a * b for a, b in zip(row, center))
                      for offset, row in zip(translation, rotation)]
    require(close_vectors(center_in_coxa, floats(reference.attrib["pos"]), 1.0e-8),
            "RF femur center of mass differs from authoritative MJCF")

    rotation = matrix_product(
        rotation, rotation_from_rpy(floats(inertial.find("origin").attrib["rpy"])))
    values = inertial.find("inertia").attrib
    tensor = [[float(values["ixx"]), float(values["ixy"]), float(values["ixz"])],
              [float(values["ixy"]), float(values["iyy"]), float(values["iyz"])],
              [float(values["ixz"]), float(values["iyz"]), float(values["izz"])]]
    tensor = matrix_product(matrix_product(rotation, tensor), list(zip(*rotation)))
    quaternion = floats(reference.attrib["quat"])
    norm = math.sqrt(sum(value * value for value in quaternion))
    w, x, y, z = [value / norm for value in quaternion]
    principal = [[1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
                 [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
                 [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)]]
    diagonal = floats(reference.attrib["diaginertia"])
    expected = [[sum(principal[row][k] * diagonal[k] * principal[column][k]
                     for k in range(3)) for column in range(3)] for row in range(3)]
    require(close_vectors([value for row in tensor for value in row],
                          [value for row in expected for value in row], 1.0e-9),
            "RF femur inertia differs from authoritative MJCF")
    require(math.isclose(float(inertial.find("mass").attrib["value"]),
                         float(reference.attrib["mass"]), abs_tol=1.0e-12),
            "RF femur mass differs from authoritative MJCF")


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--xacro-executable", required=True)
    parser.add_argument("--xacro", type=Path, required=True)
    parser.add_argument("--mjcf", type=Path, required=True)
    parser.add_argument("--mesh-dir", type=Path, required=True)
    parser.add_argument("--motor-config", type=Path,
                        help="Override ROS package lookup for checks outside a ROS installation")
    return parser.parse_args()


def main():
    args = parse_arguments()
    command = [args.xacro_executable, str(args.xacro)]
    if args.motor_config is not None:
        command.append(f"hardware_motor_config:={args.motor_config.resolve()}")
    expanded = subprocess.run(
        command,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    urdf = ET.fromstring(expanded)
    mjcf = ET.parse(args.mjcf).getroot()

    require(urdf.tag == "robot" and urdf.attrib.get("name") == "hexapod", "invalid robot root")

    links = [element.attrib["name"] for element in urdf.findall("link")]
    joints = urdf.findall("joint")
    require(len(links) == len(set(links)), "duplicate URDF link names")
    require(len(joints) == len({joint.attrib["name"] for joint in joints}), "duplicate URDF joint names")
    require("base_link" in links, "base_link is missing")
    require("imu_link" in links, "imu_link is missing")
    require(all(frame in links for frame in EXPECTED_FOOT_FRAMES), "one or more foot frames are missing")

    actuated = [joint for joint in joints if joint.attrib.get("type") == "revolute"]
    actuated_names = [joint.attrib["name"] for joint in actuated]
    require(actuated_names == EXPECTED_JOINTS, "URDF canonical joint order changed")

    control_systems = urdf.findall("ros2_control")
    require(len(control_systems) == 1, "expected exactly one ros2_control system")
    control_system = control_systems[0]
    require(
        control_system.attrib == {"name": "HexapodSystem", "type": "system"},
        "invalid ros2_control system identity",
    )
    hardware = control_system.find("hardware")
    require(hardware is not None, "ros2_control hardware block is missing")
    plugin = hardware.find("plugin")
    require(
        plugin is not None and plugin.text.strip() == "hexapod_hardware/HexapodSystemHardware",
        "ros2_control hardware plugin does not match hexapod_hardware",
    )
    dry_run = hardware.find("param[@name='dry_run']")
    require(
        dry_run is not None and dry_run.text.strip() == "true",
        "ros2_control must default to dry_run=true",
    )
    motor_config = hardware.find("param[@name='motor_config']")
    left_interface = hardware.find("param[@name='left_can_interface']")
    right_interface = hardware.find("param[@name='right_can_interface']")
    require(
        motor_config is not None and motor_config.text.strip().endswith("/config/motors.yaml"),
        "ros2_control motor configuration path is missing",
    )
    require(
        left_interface is not None and left_interface.text.strip() == "vcan0",
        "left virtual CAN default must be vcan0",
    )
    require(
        right_interface is not None and right_interface.text.strip() == "vcan1",
        "right virtual CAN default must be vcan1",
    )

    control_joints = control_system.findall("joint")
    control_joint_names = [joint.attrib["name"] for joint in control_joints]
    require(control_joint_names == EXPECTED_JOINTS, "ros2_control canonical joint order changed")
    for joint in control_joints:
        command_interfaces = [
            interface.attrib["name"] for interface in joint.findall("command_interface")
        ]
        state_interfaces = [
            interface.attrib["name"] for interface in joint.findall("state_interface")
        ]
        require(
            command_interfaces == EXPECTED_COMMAND_INTERFACES,
            f"command interface mismatch for {joint.attrib['name']}",
        )
        require(
            state_interfaces == EXPECTED_STATE_INTERFACES,
            f"state interface mismatch for {joint.attrib['name']}",
        )

    mesh_uris = {
        mesh.attrib["filename"]
        for mesh in urdf.findall(".//mesh")
    }
    require(len(mesh_uris) == 19, f"expected 19 unique mesh URIs, found {len(mesh_uris)}")
    for uri in mesh_uris:
        prefix = "package://hexapod_description/meshes/"
        require(uri.startswith(prefix), f"non-package or wrong-package mesh URI: {uri}")
        require((args.mesh_dir / uri[len(prefix):]).is_file(), f"missing mesh file for {uri}")

    mjcf_joints = mjcf.findall(".//worldbody//joint")
    mjcf_joint_names = [joint.attrib["name"] for joint in mjcf_joints]
    require(mjcf_joint_names == EXPECTED_JOINTS, "MuJoCo canonical joint order changed")

    actuator_joints = [element.attrib["joint"] for element in mjcf.findall("./actuator/*")]
    require(actuator_joints == EXPECTED_JOINTS, "MuJoCo actuator order does not match joint order")

    urdf_by_name = {joint.attrib["name"]: joint for joint in actuated}
    for mjcf_joint in mjcf_joints:
        name = mjcf_joint.attrib["name"]
        urdf_limit = urdf_by_name[name].find("limit")
        require(urdf_limit is not None, f"URDF limit missing for {name}")
        urdf_range = [float(urdf_limit.attrib["lower"]), float(urdf_limit.attrib["upper"])]
        require(close_vectors(urdf_range, floats(mjcf_joint.attrib["range"])), f"limit mismatch for {name}")
        require(math.isclose(float(urdf_limit.attrib["effort"]), 7.0), f"effort limit mismatch for {name}")

    option = mjcf.find("option")
    require(option is not None and math.isclose(float(option.attrib["timestep"]), 0.002), "MuJoCo timestep must be 0.002 s")

    rf_femur = urdf_by_name["rf_femur_joint"].find("origin")
    rf_tibia = urdf_by_name["rf_tibia_joint"].find("origin")
    require(rf_femur is not None and not close_vectors(floats(rf_femur.attrib["xyz"]), [0.0, 0.0, 0.0]), "RF femur hinge repair is missing")
    require(rf_tibia is not None and close_vectors(floats(rf_tibia.attrib["xyz"]), [0.12, 0.0, 0.0]), "RF tibia frame is inconsistent with repaired femur frame")

    check_rf_inertia(urdf, mjcf)

    print(
        "description contract passed: 18 joints, ros2_control interfaces, "
        "19 meshes, 6 feet, IMU, URDF/MJCF limits"
    )


if __name__ == "__main__":
    main()
