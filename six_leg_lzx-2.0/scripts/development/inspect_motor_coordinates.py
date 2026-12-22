#!/usr/bin/env python3
"""Offline MuJoCo geometry audit against the operator's motor sign convention.

No stepping, CAN, motor commands or deployment changes. Requires mujoco/numpy.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import mujoco


LEGS = ("lf", "lm", "lr", "rf", "rm", "rr")
JOINTS = ("coxa", "femur", "tibia")


def inspect(path):
    model = mujoco.MjModel.from_xml_path(str(path.resolve()))
    data = mujoco.MjData(model)
    ids = {leg: [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, leg + "_" + j + "_joint")
                 for j in JOINTS] for leg in LEGS}
    feet = {leg: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, leg + "_foot_collision")
            for leg in LEGS}
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    if key < 0 or any(i < 0 for row in ids.values() for i in row) or any(i < 0 for i in feet.values()):
        raise ValueError("Expected all 18 named joints, six feet and stand keyframe")

    def pose(q):
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        return {leg: {"anchors": [data.xanchor[i].copy() for i in ids[leg]],
                      "foot": data.geom_xpos[feet[leg]].copy()} for leg in LEGS}

    zero = model.qpos0.copy()
    baseline = pose(zero)
    rows = []
    for leg in LEGS:
        for index, joint in enumerate(JOINTS):
            identifier = ids[leg][index]
            q = zero.copy()
            q[model.jnt_qposadr[identifier]] = math.radians(1.)
            moved = pose(q)[leg]
            if joint == "coxa":
                before = baseline[leg]["anchors"][1] - baseline[leg]["anchors"][0]
                after = moved["anchors"][1] - moved["anchors"][0]
                delta = math.degrees(math.atan2(before[0] * after[1] - before[1] * after[0],
                                                before[0] * after[0] + before[1] * after[1]))
                metric = "ccw_deg_per_positive_model_degree_top_view"
                # Operator's positive coxa means CCW, viewed from above.
                direction = 1 if delta > 0 else -1
            else:
                point = "anchors" if joint == "femur" else "foot"
                before = baseline[leg][point][2] if point == "anchors" else baseline[leg][point]
                after = moved[point][2] if point == "anchors" else moved[point]
                delta = float((after[2] - before[2]) * 1000.)
                metric = "up_mm_per_positive_model_degree"
                # Positive physical femur lowers the knee; positive tibia lowers the foot.
                direction = -1 if delta > 0 else 1
            if abs(delta) < .1:
                raise ValueError("Inconclusive direction at zero for " + leg + "_" + joint)
            angle = math.degrees(float(model.key_qpos[key][model.jnt_qposadr[identifier]]))
            rows.append({"joint": leg + "_" + joint + "_joint", "metric": metric,
                         "positive_one_degree_geometry_delta": delta,
                         "motor_per_model_direction": direction,
                         "nominal_motor_zero_rad": 0.,
                         "model_stand_deg": angle, "motor_stand_deg": direction * angle})
    return {"mujoco_version": mujoco.__version__, "source": str(path),
            "source_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "method": "mj_forward_only_positive_one_degree_perturbation_from_model_zero",
            "operator_front_in_model_base": [-1, 0, 0],
            "operator_left_in_model_base": [0, -1, 0],
            "coxa_clockwise_view": "top_view_assumed",
            "zero_alignment": "nominal_horizontal_extended_from_operator_statement_not_geometric_offset_fit",
            "physical_limits_confirmed": False, "ready_for_motion": False,
            "can_frames_transmitted": 0, "rows": rows}


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path,
                        default=root / "ros2_ws/src/hexapod_description/mujoco/hexapod_dynamic.xml")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = inspect(args.model)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    for leg in LEGS:
        rows = [r for r in result["rows"] if r["joint"].startswith(leg + "_")]
        print(leg, "direction", [r["motor_per_model_direction"] for r in rows],
              "motor_stand_deg", [round(r["motor_stand_deg"], 3) for r in rows])


if __name__ == "__main__":
    main()
