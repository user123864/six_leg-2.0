#!/usr/bin/env python3
"""Interactive 3D replay of recorded single-leg simulation and torque data.

Space pauses, R restarts, arrows scrub 0.1 s, +/- changes playback speed.
L selects another leg. Also supports analyze_standup.py recordings.
The recording loops until the window is closed. No dynamics or hardware run.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import queue
import time

import mujoco
import numpy as np


DEFAULT_MODEL = Path(__file__).parents[2]/"hexapod_description/mujoco/hexapod_dynamic.xml"


def replay(recording, model_path=None, speed=.5, max_seconds=None):
    import mujoco.viewer

    recording = Path(recording)
    if (recording/"INVALIDATED.txt").exists():
        raise ValueError((recording/"INVALIDATED.txt").read_text())
    summary = json.loads((recording/"summary.json").read_text())
    model_path = Path(model_path) if model_path is not None else recording/summary["model_snapshot"] if "model_snapshot" in summary else DEFAULT_MODEL
    expected = summary["sources_sha256"].get(str(model_path.resolve()))
    if expected is None or hashlib.sha256(model_path.read_bytes()).hexdigest() != expected:
        raise ValueError("Replay model differs from the measured model")
    with np.load(recording/"trajectory.npz", allow_pickle=False) as archive:
        states = {name: archive[name].copy() for name in ("time", "qpos", "qvel", "ctrl", "torque")}
    model = mujoco.MjModel.from_xml_path(str(model_path.resolve()))
    model.opt.timestep = summary["timestep_s"]
    times = states["time"]
    clearance = None
    if (recording/"ground_clearance.csv").exists():
        clearance = np.loadtxt(recording/"ground_clearance.csv", delimiter=",", skiprows=1)
        if clearance.shape != (len(times), 3) or not np.all(np.isfinite(clearance)) or not np.allclose(clearance[:, 0], times, atol=1e-9, rtol=0):
            raise ValueError("Ground-clearance trace does not match recording")
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("Invalid recording timestamps")
    for name, width in (("qpos", model.nq), ("qvel", model.nv), ("ctrl", model.nu), ("torque", 18)):
        if states[name].shape != (len(times), width) or not np.all(np.isfinite(states[name])):
            raise ValueError("Invalid recorded " + name)
    selected = ("lf", "lm", "lr", "rf", "rm", "rr").index(summary["leg"])
    legs = ("lf", "lm", "lr", "rf", "rm", "rr")
    standup = summary.get("experiment") == "standup"
    indices = slice(3*selected, 3*selected+3)
    torque = states["torque"][:, indices]
    original_colors = model.geom_rgba.copy()

    def highlight(leg):
        model.geom_rgba[:] = original_colors
        for geom in range(model.ngeom):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[geom])) or ""
            if name.startswith(leg+"_") and model.geom_group[geom] == 1:
                model.geom_rgba[geom] = [1., .48, .10, 1.]

    highlight(legs[selected])
    data = mujoco.MjData(model)
    events = queue.SimpleQueue()
    figure = mujoco.MjvFigure()
    mujoco.mjv_defaultFigure(figure)
    figure.title = "Recorded joint torque (N m)"
    figure.xlabel = "Time (s)"
    figure.flg_extend = 0
    figure.range[0] = [float(times[0]), float(times[-1])]
    figure.range[1] = [float(states["torque"].min()-.15), float(states["torque"].max()+.15)]
    colors = ((.2, .65, 1.), (1., .5, .1), (.2, .85, .4))
    for line, name in enumerate(("coxa", "femur", "tibia")):
        figure.linename[line] = name
        figure.linergb[line] = colors[line]
    cursor, paused = 0., False
    cycle = float(times[-1]+summary["timestep_s"])
    started = previous = time.monotonic()
    print("3D simulation replay: SPACE pause, R restart, arrows scrub, +/- speed, L next leg. Close window to exit.", flush=True)
    with mujoco.viewer.launch_passive(model, data, key_callback=events.put,
                                     show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0, 0, .10]
            viewer.cam.distance = .85
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -25
        while viewer.is_running():
            now = time.monotonic()
            if max_seconds is not None and now-started >= max_seconds:
                break
            if not paused:
                cursor = (cursor + min(now-previous, .1)*speed) % cycle
            previous = now
            while not events.empty():
                key = events.get()
                if key == 32:
                    paused = not paused
                elif key == 82:
                    cursor = 0.
                elif key in (262, 263):
                    paused = True
                    cursor = float(np.clip(cursor + (.1 if key == 262 else -.1), 0, times[-1]))
                elif key in (61, 334):
                    speed = min(speed*2, 4.)
                elif key in (45, 333):
                    speed = max(speed/2, .125)
                elif key == 76:
                    selected = (selected+1) % 6
                    indices = slice(3*selected, 3*selected+3)
                    torque = states["torque"][:, indices]
                    with viewer.lock():
                        highlight(legs[selected])
            index = min(int(np.searchsorted(times, cursor, side="right")-1), len(times)-1)
            with viewer.lock():
                data.qpos[:] = states["qpos"][index]
                data.qvel[:] = states["qvel"][index]
                data.ctrl[:] = states["ctrl"][index]
                data.time = float(times[index])
                mujoco.mj_forward(model, data)
            # Curves and numbers come from saved measurements, not viewer edits.
            sample = np.unique(np.append(np.arange(0, index+1, max(1, math.ceil(len(times)/800))), index))
            for line in range(3):
                figure.linepnt[line] = len(sample)
                figure.linedata[line, :2*len(sample):2] = times[sample]
                figure.linedata[line, 1:2*len(sample):2] = torque[sample, line]
            if standup:
                phase = "Prone rest" if cursor <= 1 else "Standing up" if cursor < 1+summary["duration_s"] else "Standing hold"
                title = "ZERO-TO-STAND | "+legs[selected].upper()
                gains = [summary["joints"][legs[selected]+"_"+kind+"_joint"] for kind in ("coxa", "femur", "tibia")]
                details = "Kp "+" / ".join(f"{g['kp']:g}" for g in gains)+" | Kd "+" / ".join(f"{g['kd']:g}" for g in gains)+f"\nBase height {data.qpos[2]*100:.2f} cm\n"
            else:
                phase = "Stand" if cursor <= 1 else "Rise" if cursor <= 1+summary["duration_s"]/2 else "Lower" if cursor < 1+summary["duration_s"] else "Support return"
                title = f"{legs[selected].upper()} {summary['height_m']*1000:g} mm"
                details = ""
            if clearance is not None:
                details += f"Lowest mesh vs ground {clearance[index, 1]*1000:+.3f} mm\n"
            viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              f"RECORDED SIMULATION | {title}\n"
                              f"t={times[index]:.3f}s | {phase} | {speed:g}x | {'PAUSED' if paused else 'PLAYING'}\n"
                              +details+
                              f"coxa {torque[index, 0]:+.3f} | femur {torque[index, 1]:+.3f} | tibia {torque[index, 2]:+.3f} N m\n"
                              "SPACE pause | R restart | arrows scrub | +/- speed | L next leg\nOrange: selected leg | mouse: rotate / zoom", ""))
            viewport = viewer.viewport
            width = min(420, max(240, viewport.width//3))
            viewer.set_figures((mujoco.MjrRect(max(0, viewport.width-width), 0, width, min(230, max(150, viewport.height//3))), figure))
            viewer.sync()
            time.sleep(max(0, 1/60-(time.monotonic()-now)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--model", type=Path, help="Override the archived recording model")
    parser.add_argument("--speed", type=float, default=.5)
    parser.add_argument("--max-seconds", type=float, help="Close automatically after a bounded smoke test")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not .125 <= args.speed <= 4:
        parser.error("Playback speed must be between .125 and 4")
    replay(args.recording, args.model, args.speed, args.max_seconds)


if __name__ == "__main__":
    main()
