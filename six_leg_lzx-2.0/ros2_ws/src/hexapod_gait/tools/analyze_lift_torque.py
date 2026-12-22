#!/usr/bin/env python3
"""Headless single-leg torque measurement using the authoritative MJCF.

Reproduces gait_offline_bridge's 8 mm/3 s lift and JointSpaceControl's
gravity minus J.T*support plus MIT PD with MuJoCo-native model queries.
This is a separate analysis adapter, not execution of the C++ safety bridge.
No ROS, network, CAN or physical motor access.
"""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/hexapod-matplotlib")
import mujoco
import numpy as np

from joint_gains import load_joint_gains

LEGS = ("lf", "lm", "lr", "rf", "rm", "rr")
JOINTS = ("coxa", "femur", "tibia")
NAMES = [f"{leg}_{joint}_joint" for leg in LEGS for joint in JOINTS]


def lift(elapsed, duration, height):
    # tripod_gait.cpp::single_leg_lift, including endpoint contact semantics.
    if elapsed <= 0 or elapsed >= duration:
        return 0., 0., False
    u = elapsed / duration
    b = u * (1 - u)
    return height * 64 * b**3, height * 192 * b**2 * (1 - 2*u) / duration, True


def jacobian(model, data, geom):
    result = np.zeros((3, model.nv))
    mujoco.mj_jacGeom(model, data, result, None, int(geom))
    return result


def run(args):
    if args.output.exists():
        raise ValueError(f"Output already exists: {args.output}")
    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    if (model.nq, model.nv, model.nu) != (25, 24, 18):
        raise ValueError("Expected canonical floating-base 18-actuator model")
    if args.timestep is not None:
        model.opt.timestep = args.timestep
    dt = float(model.opt.timestep)
    ids = np.array([model.joint(name).id for name in NAMES])
    qi, vi = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
    ai = np.array([model.actuator(name + "_motor").id for name in NAMES])
    feet = np.array([model.geom(leg + "_foot_collision").id for leg in LEGS])
    if not np.allclose(model.actuator_gear[ai, 0], 1):
        raise ValueError("Torque interpretation requires unit actuator gears")
    gains = np.array(load_joint_gains(args.gains, NAMES))
    data, kin, gravity = [mujoco.MjData(model) for _ in range(3)]
    for state in (data, kin, gravity):
        mujoco.mj_resetDataKeyframe(model, state, model.key("stand").id)
        mujoco.mj_forward(model, state)
    neutral = kin.geom_xpos[feet].copy()
    selected = LEGS.index(args.leg)
    local = slice(3*selected, 3*selected+3)
    qlocal, vlocal = qi[local], vi[local]
    nominal = data.qpos[qi].copy()
    seed = nominal[local].copy()
    lower, upper = model.jnt_range[ids[local]].T
    rows = []
    states = []
    residuals, max_tilt, min_base = [], 0., np.inf
    max_error, max_demand, saturation = 0., 0., 0
    total_mass = float(model.body_mass.sum())
    # Independently check analytic trajectory velocity and model Jacobian.
    eps = 1e-6
    z1 = lift(.73+eps, args.duration, args.height)[0]
    z0 = lift(.73-eps, args.duration, args.height)[0]
    velocity_error = abs((z1-z0)/(2*eps)-lift(.73, args.duration, args.height)[1])
    analytic = jacobian(model, kin, feet[selected])[:, vlocal]
    numeric = np.zeros((3, 3))
    for j, index in enumerate(qlocal):
        positions = []
        for sign in (1, -1):
            kin.qpos[index] = nominal[local][j] + sign*eps
            mujoco.mj_forward(model, kin)
            positions.append(kin.geom_xpos[feet[selected]].copy())
        numeric[:, j] = (positions[0]-positions[1])/(2*eps)
        kin.qpos[index] = nominal[local][j]
    jac_error = float(np.max(np.abs(analytic-numeric)))
    if velocity_error > 1e-8 or jac_error > 1e-7:
        raise AssertionError("Trajectory/Jacobian finite difference check failed")

    end = 1 + args.duration + 2
    for step in range(int(round(end/dt))):
        time = step*dt
        dz, vz, swinging = lift(time-1, args.duration, args.height)
        target = neutral[selected].copy()
        target[2] += dz
        for iteration in range(101):
            kin.qpos[qlocal] = seed
            mujoco.mj_forward(model, kin)
            error = target - kin.geom_xpos[feet[selected]]
            residual = float(np.linalg.norm(error))
            if residual <= 1e-6:
                break
            if iteration == 100:
                raise AssertionError(f"IK failed at {time}: {residual}")
            jac = jacobian(model, kin, feet[selected])[:, vlocal]
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-8*np.eye(3), error)
            delta *= min(1., .2/max(float(np.max(np.abs(delta))), 1e-30))
            for trial in range(12):
                candidate = np.clip(seed + delta * .5**trial, lower, upper)
                kin.qpos[qlocal] = candidate
                mujoco.mj_forward(model, kin)
                if np.linalg.norm(target-kin.geom_xpos[feet[selected]]) < residual:
                    seed = candidate
                    break
            else:
                raise AssertionError("IK stalled")
        residuals.append(residual)
        jac = jacobian(model, kin, feet[selected])[:, vlocal]
        desired_q = nominal.copy()
        desired_q[local] = seed
        desired_v = np.zeros(18)
        desired_v[local] = jac.T @ np.linalg.solve(jac @ jac.T+1e-8*np.eye(3), [0, 0, vz])

        # Gravity at actual pose with zero velocities, excluding Coriolis.
        gravity.qpos[:] = data.qpos
        gravity.qvel[:] = 0
        mujoco.mj_forward(model, gravity)
        grav = gravity.qfrc_bias[vi].copy()
        ff = grav.copy()
        support_count = 5 if swinging else 6
        for leg, foot in enumerate(feet):
            if leg == selected and swinging:
                continue
            ff -= jacobian(model, gravity, foot)[2, vi] * total_mass*9.81/support_count
        p = gains[:, 0] * (desired_q-data.qpos[qi])
        d = gains[:, 1] * (desired_v-data.qvel[vi])
        demand = ff+p+d
        if not np.all(np.isfinite(demand)):
            raise AssertionError("Nonfinite torque")
        max_demand = max(max_demand, float(np.max(np.abs(demand))))
        saturation += int(np.any(np.abs(demand) > 7))
        data.ctrl[ai] = np.clip(demand, -7, 7)
        # mj_forward updates force and contact outputs at this exact timestamp.
        mujoco.mj_forward(model, data)
        actual = data.actuator_force[ai].copy()
        if not np.allclose(actual, np.clip(demand, -7, 7), atol=1e-10, rtol=0):
            raise AssertionError("Actual actuator torque disagrees with unit-gear demand")
        max_error = max(max_error, float(np.max(np.abs(desired_q-data.qpos[qi]))))
        min_base = min(min_base, float(data.qpos[2]))
        tilt = np.arccos(np.clip(data.xmat[model.body("base_link").id, 8], -1, 1))
        max_tilt = max(max_tilt, float(tilt))
        ground_force = np.zeros(6)
        for contact_id in range(data.ncon):
            contact = data.contact[contact_id]
            for leg, foot in enumerate(feet):
                if foot in (contact.geom1, contact.geom2) and model.geom("ground").id in (contact.geom1, contact.geom2):
                    force = np.zeros(6)
                    mujoco.mj_contactForce(model, data, contact_id, force)
                    ground_force[leg] += force[0]
        row = {"time_s": time, "phase": "stand" if time <= 1 else "rise" if time <= 1+args.duration/2 else "lower" if time < 1+args.duration else "settle",
               "reference_lift_m": dz, "foot_world_z_m": float(data.geom_xpos[feet[selected], 2]),
               "foot_base_z_m": float((data.geom_xpos[feet[selected]]-data.xpos[model.body("base_link").id]) @ data.xmat[model.body("base_link").id].reshape(3, 3)[:, 2]),
               "base_z_m": float(data.qpos[2]), "planned_contact": int(not swinging),
               "foot_normal_force_N": float(ground_force[selected])}
        for leg, force in zip(LEGS, ground_force):
            row[leg+"_normal_force_N"] = float(force)
        for i, name in enumerate(NAMES):
            for field, value in (("torque_Nm", actual[i]), ("ff_Nm", ff[i]), ("gravity_Nm", grav[i]),
                                 ("p_Nm", p[i]), ("d_Nm", d[i]), ("q_rad", data.qpos[qi[i]]),
                                 ("q_ref_rad", desired_q[i]), ("dq_rad_s", data.qvel[vi[i]])):
                row[name+"_"+field] = float(value)
        rows.append(row)
        states.append((data.qpos.copy(), data.qvel.copy(), data.ctrl.copy()))
        mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)):
            raise AssertionError("Simulation diverged")

    def metrics(window):
        return {name: {"min_Nm": min(r[name+"_torque_Nm"] for r in window),
                       "max_Nm": max(r[name+"_torque_Nm"] for r in window),
                       "peak_abs_Nm": max(abs(r[name+"_torque_Nm"]) for r in window),
                       "rms_Nm": float(np.sqrt(np.mean([r[name+"_torque_Nm"]**2 for r in window]))),
                       "peak_time_s": max(window, key=lambda r: abs(r[name+"_torque_Nm"]))["time_s"]}
                for name in NAMES}
    before = [r for r in rows if .7 <= r["time_s"] <= .95]
    rising = [r for r in rows if r["phase"] == "rise"]
    moving = [r for r in rows if 1 < r["time_s"] < 1+args.duration]
    airborne_rise = [r for r in rising if r["foot_normal_force_N"] < 1e-6]
    cycle = [r for r in rows if r["time_s"] > 1]
    peak = max(rising, key=lambda r: r["foot_world_z_m"])
    baseline = float(np.mean([r["foot_world_z_m"] for r in before]))
    checks = {"trajectory_velocity_error_m_s": velocity_error, "jacobian_error_m_rad": jac_error,
              "maximum_IK_error_m": max(residuals), "maximum_tracking_error_rad": max_error,
              "minimum_base_height_m": min_base, "maximum_base_tilt_deg": float(np.degrees(max_tilt)),
              "maximum_all_joint_demand_Nm": max_demand, "saturated_steps": saturation,
              "actual_world_lift_m": peak["foot_world_z_m"]-baseline,
              "actual_base_frame_lift_m": max(r["foot_base_z_m"] for r in rising)-float(np.mean([r["foot_base_z_m"] for r in before])),
              "peak_lift_time_s": peak["time_s"], "foot_normal_force_at_peak_N": peak["foot_normal_force_N"]}
    if saturation or max_error > .25 or min_base < .06 or max_tilt > .45 or checks["actual_world_lift_m"] < .003:
        raise AssertionError(f"Physical validation failed: {checks}")
    sources = [args.model, args.gains, Path(__file__), Path(__file__).parents[1]/"src/tripod_gait.cpp", Path(__file__).parents[1]/"src/joint_space_control.cpp"]
    summary = {"mujoco_version": mujoco.__version__, "backend": "MuJoCo-native analysis adapter; C++ bridge/safety core not executed",
               "leg": args.leg, "height_m": args.height, "duration_s": args.duration, "rise_interval_s": [1, 1+args.duration/2],
               "timestep_s": dt, "total_mass_kg": total_mass, "samples": len(rows), "units": "joint output torque N*m, canonical MJCF joint sign",
               "conditions": "floating base; five other legs support; original contact/damping/armature; no added load; configured MIT PD",
               "gains": {name: dict(zip(("kp", "kd"), gain.tolist())) for name, gain in zip(NAMES, gains)},
               "sources_sha256": {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest() for path in sources},
               "checks": checks, "rise": metrics(rising), "airborne_rise": metrics(airborne_rise),
               "lift_and_lower": metrics(moving), "cycle_with_support_return": metrics(cycle), "full_run": metrics(rows)}
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output/"samples.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    np.savez_compressed(args.output/"trajectory.npz",
                        time=np.array([r["time_s"] for r in rows]),
                        qpos=np.array([state[0] for state in states]),
                        qvel=np.array([state[1] for state in states]),
                        ctrl=np.array([state[2] for state in states]),
                        torque=np.array([[r[name+"_torque_Nm"] for name in NAMES] for r in rows]))
    plot(rows, args)
    print(json.dumps({"output": str(args.output.resolve()), "checks": checks,
                      "rise": {n: summary["rise"][n] for n in NAMES[local]}}, indent=2))
    if args.viewer:
        from view_lift_torque import replay
        replay(args.output, args.model, speed=.5)


def plot(rows, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = np.array([r["time_s"] for r in rows])
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, layout="constrained")
    for joint in JOINTS:
        name = args.leg+"_"+joint+"_joint"
        axes[0].plot(t, [r[name+"_torque_Nm"] for r in rows], label=joint)
    axes[0].set_ylabel("Actual torque (N m)")
    axes[0].legend(ncol=3)
    axes[0].set_title(f"{args.leg.upper()} lift: {args.height*1000:g} mm / {args.duration:g} s, floating-base MuJoCo {mujoco.__version__}")
    axes[1].plot(t, [r["reference_lift_m"]*1000 for r in rows], label="Reference (base frame)")
    baseline = np.mean([r["foot_world_z_m"] for r in rows if .7 <= r["time_s"] <= .95])
    axes[1].plot(t, [(r["foot_world_z_m"]-baseline)*1000 for r in rows], label="Actual (world, pre-lift mean subtracted)")
    axes[1].set_ylabel("Foot lift (mm)")
    axes[1].legend()
    axes[2].plot(t, [r["foot_normal_force_N"] for r in rows], label=args.leg.upper()+" measured contact normal")
    axes[2].set_ylabel("Foot normal force (N)")
    axes[2].set_xlabel("Simulation time (s)")
    for ax in axes:
        ax.axvspan(1, 1+args.duration/2, alpha=.09, color="green", label="Rise")
        ax.axvline(1+args.duration/2, color="gray", ls="--", lw=.8)
        ax.grid(alpha=.25)
    fig.savefig(args.output/"torque.png", dpi=160)
    fig.savefig(args.output/"torque.pdf")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path(__file__).parents[2]/"hexapod_description/mujoco/hexapod_dynamic.xml")
    parser.add_argument("--gains", type=Path, default=Path(__file__).parents[1]/"config/offline_gains.json")
    parser.add_argument("--leg", choices=LEGS, default="lf")
    parser.add_argument("--height", type=float, default=.008)
    parser.add_argument("--duration", type=float, default=3.)
    parser.add_argument("--timestep", type=float)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--viewer", action="store_true", help="Open looping 3D replay after saving the measurement")
    args = parser.parse_args()
    if not 0 < args.height <= .04 or not .2 <= args.duration <= 30 or (args.timestep is not None and not .0001 <= args.timestep <= .002):
        parser.error("Invalid height/duration/timestep")
    run(args)


if __name__ == "__main__":
    main()
