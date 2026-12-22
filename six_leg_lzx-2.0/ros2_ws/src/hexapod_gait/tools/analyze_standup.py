#!/usr/bin/env python3
"""MuJoCo-only zero-joint prone-to-stand PD gain sweep; no ROS/CAN access.

The original MJCF, free base, inertias, contacts, damping, gears and +/-7 Nm
limits are preserved. Initial base height is computed from collision geometry.
All joints follow a quintic interpolation from zero to the original stand key.
Gains are candidate settings, not identified motor properties or hardware gains.
"""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/hexapod-matplotlib")
import mujoco
import numpy as np

from analyze_lift_torque import LEGS, JOINTS, NAMES
from ground_geometry import audit_recording, visual_meshes

MODEL = Path(__file__).parents[2]/"hexapod_description/mujoco/hexapod_dynamic.xml"
LIMITS = {"motion_error_deg": 5., "final_error_deg": 3., "tilt_deg": 3.,
          "final_base_height_m": .12, "final_joint_speed_rad_s": .05,
          "final_base_speed_m_s": .01, "final_each_foot_force_N": 1.,
          "final_nonfoot_force_N": 1., "saturated_steps": 0,
          "max_contact_penetration_m": .001, "max_visual_penetration_m": .001}


def initial_height(model):
    """Bottom support of each collision mesh/sphere, without changing geometry."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    minima = []
    for geom in range(model.ngeom):
        if not model.geom_contype[geom] or model.geom_bodyid[geom] == 0:
            continue
        if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[geom]
            adr, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            verts = model.mesh_vert[adr:adr+count]
            zmin = np.min(verts @ data.geom_xmat[geom].reshape(3, 3)[2] + data.geom_xpos[geom, 2])
        elif model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_SPHERE:
            zmin = data.geom_xpos[geom, 2] - model.geom_size[geom, 0]
        else:
            raise ValueError("Unexpected robot collision geometry")
        body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[geom]))
        minima.append({"body": body, "minimum_z_at_zero_m": float(zmin)})
    return -min(row["minimum_z_at_zero_m"] for row in minima)+.0001, minima


def reference(time, duration, target):
    u = float(np.clip((time-1)/duration, 0, 1))
    s = u**3*(10+u*(-15+6*u))
    ds = 30*u*u*(1-u)**2/duration
    return target*s, target*ds


def cases():
    yield "baseline_soft", [20., 20., 20.], [.5, .8, .8]
    yield "baseline_original", [60., 60., 60.], [1.5, 1.5, 1.5]
    yield "too_soft", [10., 10., 10.], [.5, .5, .5]
    yield "high_damping", [60., 60., 60.], [2., 2., 2.]
    for femur in (40., 60., 80.):
        for tibia in (20., 40., 60.):
            for femur_kd, tibia_kd in ((.8, .5), (1.5, 1.)):
                name = f"kp10-{femur:g}-{tibia:g}_kd0.5-{femur_kd:g}-{tibia_kd:g}"
                yield name, [10., femur, tibia], [.5, femur_kd, tibia_kd]


def simulate(model, start_z, kp_types, kd_types, duration, torque_limit, record=False):
    data = mujoco.MjData(model)
    data.qpos[2] = start_z
    ids = np.array([model.joint(name).id for name in NAMES])
    qi, vi = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
    ai = np.array([model.actuator(name+"_motor").id for name in NAMES])
    feet = [model.geom(leg+"_foot_collision").id for leg in LEGS]
    foot_lookup = {foot: leg for leg, foot in enumerate(feet)}
    tibia_lookup = {model.geom(leg+"_tibia_collision").id: (i, model.body(leg+"_tibia_link").id)
                    for i, leg in enumerate(LEGS)}
    ground = model.geom("ground").id
    base = model.body("base_link").id
    target = model.key_qpos[model.key("stand").id, qi].copy()
    kp, kd = np.tile(kp_types, 6), np.tile(kd_types, 6)
    if not np.allclose(data.qpos[qi], 0) or not np.allclose(model.actuator_gear[ai, 0], 1):
        raise ValueError("Expected zero initial joints and unit-gear motors")
    if np.any(target < model.jnt_range[ids, 0]) or np.any(target > model.jnt_range[ids, 1]):
        raise ValueError("Stand target outside model joint limits")
    dt = float(model.opt.timestep)
    steps = int(round((duration+4)/dt))
    torque_peak, demand_peak, max_error = [np.zeros(18) for _ in range(3)]
    torque_squares, error_squares = np.zeros(18), np.zeros(18)
    speed_peak = np.zeros(18)
    saturation_per_joint = np.zeros(18, dtype=int)
    saturated_steps, max_tilt, final_count = 0, 0., 0
    tail_q, tail_v, tail_z, tail_base_v, tail_forces, tail_nonfoot = [], [], [], [], [], []
    max_penetration = 0.
    buffer = {name: [] for name in ("time", "qpos", "qvel", "ctrl", "torque", "qref", "vref", "foot_force", "nonfoot_force", "base_tilt_deg")}
    final_q = None
    for step in range(steps):
        time = step*dt
        qref, vref = reference(time, duration, target)
        error = qref-data.qpos[qi]
        demand = kp*error+kd*(vref-data.qvel[vi])
        if not np.all(np.isfinite(demand)):
            raise AssertionError("Nonfinite torque")
        data.ctrl[ai] = np.clip(demand, -torque_limit, torque_limit)
        mujoco.mj_forward(model, data)
        actual = data.actuator_force[ai].copy()
        if not np.allclose(actual, np.clip(demand, -torque_limit, torque_limit), atol=1e-10, rtol=0):
            raise AssertionError("Actual actuator force differs from limited demand")
        saturated = np.abs(demand) > torque_limit+1e-9
        saturated_steps += int(np.any(saturated))
        saturation_per_joint += saturated
        torque_peak = np.maximum(torque_peak, np.abs(actual))
        demand_peak = np.maximum(demand_peak, np.abs(demand))
        torque_squares += actual**2
        error_squares += error**2
        if time >= 1:
            max_error = np.maximum(max_error, np.abs(error))
        speed_peak = np.maximum(speed_peak, np.abs(data.qvel[vi]))
        tilt = float(np.degrees(np.arccos(np.clip(data.xmat[base, 8], -1, 1))))
        max_tilt = max(max_tilt, tilt)
        forces, nonfoot = np.zeros(6), 0.
        for index in range(data.ncon):
            contact = data.contact[index]
            if ground not in (contact.geom1, contact.geom2):
                continue
            max_penetration = max(max_penetration, -float(contact.dist))
            other = contact.geom2 if contact.geom1 == ground else contact.geom1
            force = np.zeros(6)
            mujoco.mj_contactForce(model, data, index, force)
            if other in foot_lookup:
                forces[foot_lookup[other]] += max(0., force[0])
            elif other in tibia_lookup:
                leg, body = tibia_lookup[other]
                local_point = data.xmat[body].reshape(3, 3).T @ (contact.pos-data.xpos[body])
                # Contacts distal to the existing FK foot reference belong to
                # the actual pad. Proximal tibia/housing contacts remain nonfoot.
                if local_point[0] >= model.geom_pos[feet[leg], 0]-1e-6:
                    forces[leg] += max(0., force[0])
                else:
                    nonfoot += max(0., force[0])
            else:
                nonfoot += max(0., force[0])
        if time >= duration+3:
            tail_q.append(target-data.qpos[qi])
            tail_v.append(data.qvel[vi].copy())
            tail_z.append(float(data.qpos[2]))
            tail_base_v.append(float(np.linalg.norm(data.qvel[:3])))
            tail_forces.append(forces)
            tail_nonfoot.append(nonfoot)
            final_count += 1
        if record:
            for key, value in (("time", time), ("qpos", data.qpos.copy()), ("qvel", data.qvel.copy()),
                               ("ctrl", data.ctrl.copy()), ("torque", actual), ("qref", qref), ("vref", vref),
                               ("foot_force", forces), ("nonfoot_force", nonfoot), ("base_tilt_deg", tilt)):
                buffer[key].append(value)
        final_q = data.qpos[qi].copy()
        mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)) or data.qpos[2] < .01 or tilt > 45:
            raise AssertionError("Diverged or toppled")
    final_error = np.max(np.abs(np.asarray(tail_q)), axis=0)
    joint_summary = {}
    for i, name in enumerate(NAMES):
        joint_summary[name] = {
            "kp": float(kp[i]), "kd": float(kd[i]), "target_model_deg": float(np.degrees(target[i])),
            "final_model_deg": float(np.degrees(final_q[i])), "torque_peak_Nm": float(torque_peak[i]),
            "torque_rms_Nm": float(np.sqrt(torque_squares[i]/steps)), "demand_peak_Nm": float(demand_peak[i]),
            "motion_max_error_deg": float(np.degrees(max_error[i])), "full_run_rms_error_deg": float(np.degrees(np.sqrt(error_squares[i]/steps))),
            "final_max_error_deg": float(np.degrees(final_error[i])), "speed_peak_rad_s": float(speed_peak[i]),
            "saturated_steps": int(saturation_per_joint[i])}
    checks = {"motion_max_error_deg": float(np.degrees(max_error.max())),
              "final_max_error_deg": float(np.degrees(final_error.max())), "max_tilt_deg": max_tilt,
              "final_base_height_m": float(np.mean(tail_z)),
              "final_max_joint_speed_rad_s": float(np.max(np.abs(tail_v))),
              "final_max_base_speed_m_s": float(max(tail_base_v)),
              "final_min_each_foot_force_N": float(np.min(tail_forces)),
              "final_max_nonfoot_force_N": float(max(tail_nonfoot)),
              "saturated_steps": saturated_steps, "torque_peak_Nm": float(torque_peak.max()),
              "demand_peak_Nm": float(demand_peak.max()), "max_contact_penetration_m": max_penetration}
    failed = []
    for label, test in (
        ("motion_error", checks["motion_max_error_deg"] <= LIMITS["motion_error_deg"]),
        ("final_error", checks["final_max_error_deg"] <= LIMITS["final_error_deg"]),
        ("tilt", max_tilt <= LIMITS["tilt_deg"]),
        ("height", checks["final_base_height_m"] >= LIMITS["final_base_height_m"]),
        ("joint_speed", checks["final_max_joint_speed_rad_s"] <= LIMITS["final_joint_speed_rad_s"]),
        ("base_speed", checks["final_max_base_speed_m_s"] <= LIMITS["final_base_speed_m_s"]),
        ("six_feet_support", checks["final_min_each_foot_force_N"] >= LIMITS["final_each_foot_force_N"]),
        ("nonfoot_support", checks["final_max_nonfoot_force_N"] <= LIMITS["final_nonfoot_force_N"]),
        ("saturation", saturated_steps == 0),
        ("contact_penetration", max_penetration <= LIMITS["max_contact_penetration_m"])):
        if not test:
            failed.append(label)
    result = {"kp_by_type": list(kp_types), "kd_by_type": list(kd_types), "passed": not failed,
              "failed_checks": failed, "checks": checks, "joints": joint_summary}
    return result, {key: np.asarray(value) for key, value in buffer.items()} if record else None


def save_recording(path, model_path, model, result, states, duration, start_z):
    path.mkdir()
    # Archive the exact source model with absolute assets so later source edits
    # cannot change the geometry used for replay.
    snapshot = ET.parse(model_path)
    compiler = snapshot.getroot().find("compiler")
    compiler.set("meshdir", str((model_path.resolve().parent/compiler.get("meshdir", "")).resolve()))
    snapshot_path = path/"model.xml"
    snapshot.write(snapshot_path, encoding="utf-8", xml_declaration=True)
    geometry, trace = audit_recording(model, states)
    if not geometry["all_visual_meshes_covered"] or geometry["max_visual_penetration_m"] > LIMITS["max_visual_penetration_m"]:
        result["passed"] = False
        result["failed_checks"].append("visual_geometry_penetration")
    result["checks"]["max_visual_penetration_m"] = geometry["max_visual_penetration_m"]
    (path/"geometry_audit.json").write_text(json.dumps(geometry, indent=2, allow_nan=False)+"\n")
    np.savetxt(path/"ground_clearance.csv", trace, delimiter=",", header="time_s,all_mesh_min_z_m,tibia_mesh_min_z_m", comments="")
    summary = dict(result, experiment="standup", leg="lf", duration_s=duration,
                   model_snapshot="model.xml", model_source=str(model_path.resolve()),
                   timestep_s=float(model.opt.timestep), samples=len(states["time"]),
                   initial_base_height_m=start_z, initial_joints_rad=[0.]*18,
                   controller="MIT joint PD only; feedforward = 0; no hardware emulation",
                   phases={"prone_hold": [0, 1], "standup": [1, 1+duration], "standing_hold": [1+duration, duration+4]},
                   mujoco_version=mujoco.__version__, gain_units={"kp": "N*m/rad", "kd": "N*m*s/rad"},
                   sources_sha256={str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest() for p in (model_path, snapshot_path, Path(__file__), Path(__file__).with_name("ground_geometry.py"))})
    (path/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    np.savez_compressed(path/"trajectory.npz", **states)
    with (path/"joint_parameters.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["joint", *next(iter(result["joints"].values())).keys()])
        writer.writeheader()
        writer.writerows(dict(joint=name, **values) for name, values in result["joints"].items())
    with (path/"samples.csv").open("w", newline="") as stream:
        fields = ["time_s", "phase", "base_z_m", "base_tilt_deg", "nonfoot_normal_force_N"]
        fields += [leg+"_normal_force_N" for leg in LEGS]
        fields += [name+"_"+field for name in NAMES for field in ("q_rad", "q_ref_rad", "dq_rad_s", "torque_Nm")]
        writer = csv.writer(stream)
        writer.writerow(fields)
        qi = [model.jnt_qposadr[model.joint(name).id] for name in NAMES]
        vi = [model.jnt_dofadr[model.joint(name).id] for name in NAMES]
        for i, t in enumerate(states["time"]):
            row = [t, "prone_hold" if t <= 1 else "standup" if t < 1+duration else "standing_hold",
                   states["qpos"][i, 2], states["base_tilt_deg"][i], states["nonfoot_force"][i], *states["foot_force"][i]]
            for j in range(18):
                row += [states["qpos"][i, qi[j]], states["qref"][i, j], states["qvel"][i, vi[j]], states["torque"][i, j]]
            writer.writerow(row)
    plot_recording(path, model, states)


def plot_recording(path, model, states):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(5, 1, figsize=(11, 12), sharex=True, layout="constrained")
    t = states["time"]
    axes[0].plot(t, states["qpos"][:, 2]*100, label="Base height (cm)")
    axes[0].plot(t, states["base_tilt_deg"], label="Base tilt (deg)")
    axes[0].set_title("Zero-joint prone-to-stand: selected simulation PD settings")
    axes[0].legend()
    for kind in range(3):
        for leg, name in enumerate(LEGS):
            axes[kind+1].plot(t, states["torque"][:, 3*leg+kind], label=name.upper(), lw=.8)
        axes[kind+1].set_ylabel(JOINTS[kind]+" torque (N m)")
    axes[1].legend(ncol=6)
    qi = [model.jnt_qposadr[model.joint(name).id] for name in NAMES]
    axes[4].plot(t, np.max(np.abs(np.degrees(states["qref"]-states["qpos"][:, qi])), axis=1))
    axes[4].set_ylabel("Max joint error (deg)")
    axes[4].set_xlabel("Simulation time (s)")
    for ax in axes:
        ax.grid(alpha=.25)
    fig.savefig(path/"standup.png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=12.)
    parser.add_argument("--timestep", type=float, default=.001)
    parser.add_argument("--torque-limit", type=float, default=7.)
    parser.add_argument("--kp", nargs=3, type=float, help="Single case: coxa femur tibia")
    parser.add_argument("--kd", nargs=3, type=float, help="Single case: coxa femur tibia")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output directory already exists")
    if bool(args.kp) != bool(args.kd):
        parser.error("Supply both --kp and --kd, or neither for a sweep")
    values = [args.duration, args.timestep, args.torque_limit, *(args.kp or []), *(args.kd or [])]
    if not all(math.isfinite(x) for x in values) or not 2 <= args.duration <= 180 or not .0001 <= args.timestep <= .002 or not 0 < args.torque_limit <= 7:
        parser.error("Invalid duration, timestep or torque limit")
    if args.kp and (any(not 0 < x <= 500 for x in args.kp) or any(not 0 <= x <= 5 for x in args.kd)):
        parser.error("Gains outside simulation bounds")
    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    if (model.nq, model.nv, model.nu) != (25, 24, 18):
        raise ValueError("Expected canonical floating-base hexapod")
    model.opt.timestep = args.timestep
    uncovered = [row["body"] for row in visual_meshes(model) if not row["covered"]]
    if uncovered:
        raise ValueError("Visual meshes without matching ground collision: "+", ".join(uncovered))
    start_z, geometry = initial_height(model)
    args.output.mkdir(parents=True)
    trials = [("custom", args.kp, args.kd)] if args.kp else list(cases())
    results = []
    for name, kp, kd in trials:
        result, _ = simulate(model, start_z, kp, kd, args.duration, args.torque_limit)
        result["name"] = name
        results.append(result)
        print(json.dumps({"case": name, "passed": result["passed"], "checks": result["checks"]}), flush=True)
        (args.output/"sweep.json").write_text(json.dumps({"results": results}, indent=2, allow_nan=False)+"\n")
    eligible = [r for r in results if r["passed"]]
    # Prefer lower total stiffness among cases meeting fixed acceptance criteria.
    selected = min(eligible, key=lambda r: (sum(r["kp_by_type"]), r["checks"]["torque_peak_Nm"], r["checks"]["motion_max_error_deg"])) if eligible else min(results, key=lambda r: (len(r["failed_checks"]), r["checks"]["motion_max_error_deg"]))
    report = {"experiment": "standup", "mujoco_version": mujoco.__version__, "model": str(args.model.resolve()),
              "initial_base_height_m": start_z, "initial_geometry": geometry, "duration_s": args.duration,
              "timestep_s": args.timestep, "torque_limit_Nm": args.torque_limit, "controller": "joint PD only, tau_ff=0",
              "criteria": LIMITS, "passed_cases": len(eligible), "total_cases": len(results), "selected_case": selected["name"],
              "selection_rule": "lowest sum of coxa/femur/tibia Kp among passed cases; then lowest peak torque",
              "caveats": ["Candidate grid, not globally optimal or per-motor identified gains", "No hardware, delay, quantization, current or thermal model", "Mesh-plane contact uses convex mesh support; inter-leg collisions remain disabled", "Ground at zero joints initially contacts coxa/femur housings before the feet; actual chassis height unknown", "Distal tibia mesh contacts beyond the FK foot point are counted as pad support", "Acceptance limits are analysis settings, not hardware safety limits"],
              "results": results}
    (args.output/"sweep.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    with (args.output/"sweep.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["name", "passed", "kp_by_type", "kd_by_type", "failed_checks", *results[0]["checks"].keys()])
        writer.writeheader()
        writer.writerows({**{key: r[key] for key in ("name", "passed", "kp_by_type", "kd_by_type", "failed_checks")}, **r["checks"]} for r in results)
    recorded, states = simulate(model, start_z, selected["kp_by_type"], selected["kd_by_type"], args.duration, args.torque_limit, record=True)
    if recorded["checks"] != selected["checks"]:
        raise AssertionError("Recording rerun changed simulation results")
    save_recording(args.output/"selected", args.model, model, recorded, states, args.duration, start_z)
    report["selected_geometry_audit"] = recorded["checks"]["max_visual_penetration_m"]
    report["selected_passed_after_geometry_audit"] = recorded["passed"]
    (args.output/"sweep.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(json.dumps({"selected": selected["name"], "passed_cases": len(eligible), "output": str(args.output.resolve())}), flush=True)


if __name__ == "__main__":
    main()
