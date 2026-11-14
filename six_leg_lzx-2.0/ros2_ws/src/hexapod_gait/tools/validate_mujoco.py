"""Headless gait -> C++ model/IK -> safety -> MIT servo -> MuJoCo validation."""

import argparse
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import xacro

from joint_gains import load_joint_gains


def load_description(description):
    xml = xacro.process_file(
        str(description / "urdf" / "hexapod.urdf.xacro"),
        mappings={"hardware_motor_config": "unused-offline.yaml"},
    ).toxml()
    urdf = ET.fromstring(xml)
    names = [joint.attrib["name"] for joint in urdf.findall("joint")
             if joint.get("type") == "revolute"]
    mjcf_path = description / "mujoco" / "hexapod_dynamic.xml"
    mjcf = ET.parse(mjcf_path).getroot()
    compiler = mjcf.find("compiler")
    mesh_dir = mjcf_path.parent / compiler.get("meshdir", "")
    assets = {mesh.attrib["file"]: (mesh_dir / mesh.attrib["file"]).read_bytes()
              for mesh in mjcf.findall("./asset/mesh")}
    compiler.set("meshdir", "")
    model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"), assets)
    if len(names) != 18 or model.nv != 24 or abs(model.opt.timestep - 0.002) > 1e-12:
        raise RuntimeError("Expected the canonical 18-joint, floating-base, 2 ms model")
    joint_ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in names])
    actuator_ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name + "_motor")
                             for name in names])
    if np.any(joint_ids < 0) or np.any(actuator_ids < 0):
        raise RuntimeError("Missing canonical joint or actuator")
    return xml, model, model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids], actuator_ids, names


def exchange(process, data, q_indices, v_indices, actuator_ids, now_ns, fault):
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, data.qpos[3:7])
    rotation = rotation.reshape(3, 3)
    packet = np.concatenate((
        data.qpos[:3], data.qpos[3:7][[1, 2, 3, 0]],
        rotation.T @ data.qvel[:3], data.qvel[3:6],
        data.qpos[q_indices], data.qvel[v_indices], data.actuator_force[actuator_ids],
    ))
    process.stdin.write(f"{now_ns} {fault} " + " ".join(format(x, ".17g") for x in packet) + "\n")
    process.stdin.flush()
    line = process.stdout.readline()
    if not line:
        raise RuntimeError("C++ gait bridge ended without a decision")
    fields = line.split()
    if len(fields) != 103:
        raise RuntimeError(f"Invalid bridge response with {len(fields)} fields")
    command = np.array([float(x) for x in fields[6:96]]).reshape(18, 5)
    if not np.all(np.isfinite(command)):
        raise AssertionError("Non-finite output escaped the safety gate")
    return {
        "state": int(fields[0]), "fault": fields[1], "joint": int(fields[2]),
        "ik_ok": fields[3] == "1", "disable": fields[4] == "1",
        "activation": float(fields[5]), "command": command,
        "contacts": np.array([int(x) for x in fields[96:102]]),
        "ik_error": float(fields[102]),
    }


def run_scenario(bridge, urdf, model, q_indices, v_indices, actuator_ids, gains, scenario, injected_fault=0):
    data = mujoco.MjData(model)
    stand = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    if stand < 0:
        raise RuntimeError("Missing stand keyframe")
    mujoco.mj_resetDataKeyframe(model, data, stand)
    mujoco.mj_forward(model, data)
    initial_x = float(data.qpos[0])
    foot = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "lf_foot_collision")
    duration = 3.0 if scenario == "stand" else 6.0 if scenario == "lift" else 11.0
    steps = int(round(duration / model.opt.timestep))
    minimum_height = math.inf
    maximum_tilt = 0.0
    maximum_tracking_error = 0.0
    maximum_ik_error = 0.0
    maximum_lift_z = -math.inf
    pre_lift_z = None
    swing_seen = np.zeros(6, dtype=bool)
    torque_min = np.full(18, math.inf)
    torque_max = np.full(18, -math.inf)
    feedforward_min = np.full(18, math.inf)
    feedforward_max = np.full(18, -math.inf)
    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as errors:
        process = subprocess.Popen([str(bridge), str(urdf), scenario], stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=errors, text=True, bufsize=1)
        completed = False
        try:
            initialization = np.concatenate((data.qpos[q_indices], gains.reshape(-1)))
            process.stdin.write(" ".join(format(x, ".17g") for x in initialization) + "\n")
            process.stdin.flush()
            for step in range(steps):
                now = step * 2000000
                fault = injected_fault if step == 300 else 0
                decision = exchange(process, data, q_indices, v_indices, actuator_ids, now, fault)
                command = decision["command"]
                if fault:
                    expected = {1: "emergency_stop", 2: "feedback_timeout",
                                3: "command_limit", 4: "invalid_command"}[fault]
                    if not decision["disable"] or decision["fault"] != expected or np.any(command):
                        raise AssertionError(f"Injected fault was not stopped atomically: {decision}")
                    following = exchange(process, data, q_indices, v_indices, actuator_ids,
                                         now + 2000000, 0)
                    if not following["disable"] or following["fault"] != expected or np.any(following["command"]):
                        raise AssertionError("Fault latch cleared without explicit reset")
                    completed = True
                    print(f"Fault injection {expected} passed with zero output and retained latch")
                    return
                if decision["disable"] or not decision["ik_ok"]:
                    raise AssertionError(
                        f"{scenario} stopped at {now * 1e-9:.3f}s: "
                        f"{decision['fault']} joint={decision['joint']} "
                        f"IK error={decision['ik_error']:.6g}")
                if not np.array_equal(command[:, 3:5], gains):
                    raise AssertionError("Per-joint gain configuration did not reach the controller")
                maximum_ik_error = max(maximum_ik_error, decision["ik_error"])
                torque = command[:, 3] * (command[:, 0] - data.qpos[q_indices])
                torque += command[:, 4] * (command[:, 1] - data.qvel[v_indices]) + command[:, 2]
                if np.max(np.abs(torque)) > 7.0 + 1e-9:
                    raise AssertionError("Servo demand exceeded the safety effort limit")
                torque_min = np.minimum(torque_min, torque)
                torque_max = np.maximum(torque_max, torque)
                feedforward_min = np.minimum(feedforward_min, command[:, 2])
                feedforward_max = np.maximum(feedforward_max, command[:, 2])
                data.ctrl[actuator_ids] = np.clip(torque, -7.0, 7.0)
                mujoco.mj_step(model, data)
                if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
                    raise AssertionError("Simulation diverged")
                tilt = math.acos(float(np.clip(data.xmat[1].reshape(3, 3)[2, 2], -1, 1)))
                minimum_height = min(minimum_height, float(data.qpos[2]))
                maximum_tilt = max(maximum_tilt, tilt)
                maximum_tracking_error = max(
                    maximum_tracking_error, float(np.max(np.abs(command[:, 0] - data.qpos[q_indices]))))
                swing_seen |= decision["contacts"] == 0
                time = now * 1e-9
                if scenario == "lift":
                    if 0.7 <= time <= 0.95:
                        pre_lift_z = float(data.geom_xpos[foot, 2])
                    if 1.0 < time < 4.0:
                        maximum_lift_z = max(maximum_lift_z, float(data.geom_xpos[foot, 2]))
            progress = float(data.qpos[0] - initial_x)
            if minimum_height < 0.06 or maximum_tilt > 0.45:
                raise AssertionError(f"{scenario} posture failed: height={minimum_height}, tilt={maximum_tilt}")
            if maximum_tracking_error > 0.25 or maximum_ik_error > 1e-6:
                raise AssertionError(f"{scenario} tracking or IK tolerance failed")
            if scenario == "lift" and (pre_lift_z is None or maximum_lift_z - pre_lift_z < 0.003):
                raise AssertionError(f"Single leg lift insufficient: before={pre_lift_z}, peak={maximum_lift_z}, "
                                     f"tracking={maximum_tracking_error}, tilt={maximum_tilt}")
            if scenario == "walk" and (not np.all(swing_seen) or progress < 0.005):
                raise AssertionError(f"Tripod gait did not produce forward progress: {progress:.6g} m")
            completed = True
            print(f"{scenario} passed: min height {minimum_height:.4f} m, "
                  f"max tilt {math.degrees(maximum_tilt):.2f} deg, "
                  f"max tracking error {maximum_tracking_error:.4f} rad, "
                  f"forward progress {progress:.4f} m")
        except Exception:
            errors.seek(0)
            detail = errors.read()
            if detail:
                print("C++ bridge diagnostics:", detail)
            raise
        finally:
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process.stdout.close()
            if completed and process.returncode:
                errors.seek(0)
                raise RuntimeError(f"C++ bridge failed at shutdown: {errors.read()}")

    return torque_min, torque_max, feedforward_min, feedforward_max


def print_joint_ranges(names, gains, ranges):
    torque_min, torque_max, feedforward_min, feedforward_max = ranges
    print("Per-joint ranges in the last motion scenario, torque units N*m")
    print("joint                  kp      kd       feedforward min/max      total torque min/max")
    for i, name in enumerate(names):
        print(f"{name:21} {gains[i, 0]:7.2f} {gains[i, 1]:7.2f} "
              f"{feedforward_min[i]:9.3f} {feedforward_max[i]:9.3f} "
              f"{torque_min[i]:9.3f} {torque_max[i]:9.3f}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bridge", type=Path, required=True)
    parser.add_argument("--description", type=Path, required=True)
    parser.add_argument("--scenario", choices=("all", "stand", "lift", "walk", "faults"), default="all")
    parser.add_argument("--gains", type=Path,
                        default=Path(__file__).resolve().parents[1] / "config" / "offline_gains.json")
    args = parser.parse_args()
    xml, model, q_indices, v_indices, actuator_ids, names = load_description(args.description.resolve())
    gains = np.asarray(load_joint_gains(args.gains, names))
    last_ranges = None
    with tempfile.TemporaryDirectory(prefix="hexapod-gait-") as directory:
        urdf = Path(directory) / "hexapod.urdf"
        urdf.write_text(xml, encoding="utf-8")
        if args.scenario != "faults":
            cases = ("stand", "lift", "walk") if args.scenario == "all" else (args.scenario,)
            for scenario in cases:
                last_ranges = run_scenario(
                    args.bridge.resolve(), urdf, model, q_indices, v_indices,
                    actuator_ids, gains, scenario)
        if args.scenario in ("all", "faults"):
            for fault in (1, 2, 3, 4):
                run_scenario(args.bridge.resolve(), urdf, model, q_indices, v_indices,
                             actuator_ids, gains, "stand", fault)
    if last_ranges is not None:
        print_joint_ranges(names, gains, last_ranges)
    print("Offline validation completed")


if __name__ == "__main__":
    main()
