"""Run the C++ model checks using the canonical, expanded Xacro description."""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import xacro


def expand_description(description):
    # Override the package substitution so this also works outside a ROS install.
    return xacro.process_file(
        str(description / "urdf" / "hexapod.urdf.xacro"),
        mappings={"hardware_motor_config": "unused-in-model-test.yaml"},
    ).toxml()


def compare_mujoco(payload, description):
    import mujoco
    import numpy as np
    import yaml

    contract = yaml.safe_load((description / "config" / "joint_order.yaml").read_text(encoding="utf-8"))
    if payload["joint_names"] != contract["joint_order"]:
        raise AssertionError("model joint order differs from description contract")
    mjcf_path = description / "mujoco" / "hexapod_dynamic.xml"
    mjcf = ET.parse(mjcf_path).getroot()
    compiler = mjcf.find("compiler")
    mesh_directory = mjcf_path.parent / compiler.get("meshdir", "")
    assets = {mesh.attrib["file"]: (mesh_directory / mesh.attrib["file"]).read_bytes()
              for mesh in mjcf.findall("./asset/mesh")}
    compiler.set("meshdir", "")
    # Memory-backed assets also work with Chinese Windows workspace paths.
    model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"), assets)
    data = mujoco.MjData(model)
    # Compare rigid-body inertias. MJCF armatures belong to its actuator model.
    model.dof_armature[:] = 0.0
    model.dof_damping[:] = 0.0
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                 for name in payload["joint_names"]]
    if any(joint < 0 for joint in joint_ids):
        raise AssertionError("MJCF is missing a canonical joint")
    q_indices = [int(model.jnt_qposadr[joint]) for joint in joint_ids]
    v_indices = [int(model.jnt_dofadr[joint]) for joint in joint_ids]
    permutation = list(range(6)) + v_indices
    foot_geoms = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name.replace("_link", "_collision"))
                  for name in contract["foot_frames"]]

    base_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base_body < 0 or any(geom < 0 for geom in foot_geoms):
        raise AssertionError("MJCF is missing base or foot geometry")

    def contact_jacobian(transform):
        jacobians = []
        for geom in foot_geoms:
            jacobian = np.zeros((3, model.nv))
            mujoco.mj_jac(model, data, jacobian, None, data.geom_xpos[geom],
                          int(model.geom_bodyid[geom]))
            jacobians.append(jacobian[:, permutation] @ transform)
        return np.vstack(jacobians)

    def check(actual, expected, tolerance, label):
        error = float(np.max(np.abs(np.asarray(actual) - expected)))
        if error > tolerance:
            raise AssertionError(f"{label} error {error:.3g} exceeds {tolerance:.3g}")
        return error

    maximum_errors = {}
    for sample in payload["cases"]:
        mujoco.mj_resetData(model, data)
        orientation = np.asarray(sample["base_quaternion_xyzw"])
        data.qpos[:3] = sample["base_position"]
        data.qpos[3:7] = orientation[[3, 0, 1, 2]]
        data.qpos[q_indices] = sample["joints"]
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, data.qpos[3:7])
        rotation = rotation.reshape(3, 3)
        # MuJoCo free-joint translation velocity is world expressed. Its angular
        # velocity and Pinocchio's entire base twist are body expressed.
        transform = np.eye(24)
        transform[:3, :3] = rotation
        velocity = np.asarray(sample["velocity"])
        data.qvel[permutation] = transform @ velocity
        mujoco.mj_forward(model, data)
        full_mass = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, full_mass, data.qM)
        mass = full_mass[np.ix_(permutation, permutation)]
        # Time derivative of world linear velocity at constant body velocity.
        acceleration_offset = np.zeros(24)
        acceleration_offset[:3] = rotation @ np.cross(velocity[3:6], velocity[:3])
        bias = transform.T @ (data.qfrc_bias[permutation] + mass @ acceleration_offset)

        jacobian = contact_jacobian(transform)
        errors = {
            "foot position": check(sample["feet"], data.geom_xpos[foot_geoms], 2.0e-6, "feet"),
            "contact Jacobian": check(sample["jacobian"], jacobian, 3.0e-6, "Jacobian"),
            "mass matrix": check(sample["mass"], transform.T @ mass @ transform, 2.0e-5, "mass"),
            "nonlinear effects": check(sample["bias"], bias, 3.0e-4, "bias"),
            "center of mass": check(sample["com"], data.subtree_com[base_body], 2.0e-6, "COM"),
            "total mass": check(sample["total_mass"], np.sum(model.body_mass), 1.0e-10, "total mass"),
        }
        initial_qpos = data.qpos.copy()
        world_velocity = data.qvel.copy()
        delta = 1.0e-6
        shifted_jacobians = []
        for dt in (delta, -delta):
            data.qpos[:] = initial_qpos
            mujoco.mj_integratePos(model, data.qpos, world_velocity, dt)
            mujoco.mj_forward(model, data)
            shifted_rotation = np.zeros(9)
            mujoco.mju_quat2Mat(shifted_rotation, data.qpos[3:7])
            shifted_transform = np.eye(24)
            shifted_transform[:3, :3] = shifted_rotation.reshape(3, 3)
            shifted_jacobians.append(contact_jacobian(shifted_transform))
        contact_bias = (shifted_jacobians[0] - shifted_jacobians[1]) @ velocity / (2 * delta)
        errors["contact Jdot*v"] = check(sample["contact_bias"], contact_bias, 1.0e-5, "Jdot*v")
        data.qpos[:] = initial_qpos
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        errors["gravity"] = check(sample["gravity"], transform.T @ data.qfrc_bias[permutation],
                                  3.0e-4, "gravity")
        for label, error in errors.items():
            maximum_errors[label] = max(maximum_errors.get(label, 0.0), error)
    print("MuJoCo comparison passed for five floating-base states")
    for label, error in maximum_errors.items():
        print(f"  {label} maximum absolute error {error:.3g}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--description", type=Path, required=True)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--mujoco", action="store_true")
    args = parser.parse_args()
    description = args.description.resolve()
    with tempfile.TemporaryDirectory(prefix="hexapod-model-") as directory:
        urdf = Path(directory) / "hexapod.urdf"
        urdf.write_text(expand_description(description), encoding="utf-8")
        result = subprocess.run([str(args.executable.resolve()), str(urdf)], check=True,
                                capture_output=True, text=True)
        if args.mujoco:
            compare_mujoco(json.loads(result.stdout), description)
        else:
            print(result.stdout, end="")


if __name__ == "__main__":
    main()
