"""Check actual rendered mesh support against a horizontal ground plane."""
import mujoco
import numpy as np
from scipy.spatial import ConvexHull


def visual_meshes(model):
    result = []
    for geom in range(model.ngeom):
        if model.geom_group[geom] != 1 or model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mesh = int(model.geom_dataid[geom])
        body = int(model.geom_bodyid[geom])
        start, size = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        vertices = model.mesh_vert[start:start+size].copy()
        # A linear height functional has identical minimum on vertices and hull.
        support = vertices[ConvexHull(vertices).vertices]
        colliders = [g for g in range(model.ngeom)
                     if model.geom_bodyid[g] == body and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                     and model.geom_dataid[g] == mesh and model.geom_contype[g] & 2
                     and np.allclose(model.geom_pos[g], model.geom_pos[geom])
                     and np.allclose(model.geom_quat[g], model.geom_quat[geom])]
        result.append({"geom": geom, "body": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body),
                       "vertices": support, "covered": bool(colliders)})
    return result


def audit_recording(model, states):
    meshes = visual_meshes(model)
    data = mujoco.MjData(model)
    minima = {row["body"]: {"minimum_z_m": float("inf"), "time_s": None, "covered_by_collision_mesh": row["covered"]}
              for row in meshes}
    trace = []
    for index, time in enumerate(states["time"]):
        data.qpos[:] = states["qpos"][index]
        mujoco.mj_kinematics(model, data)
        all_min, tibia_min = float("inf"), float("inf")
        for row in meshes:
            geom = row["geom"]
            minimum = float(np.min(row["vertices"] @ data.geom_xmat[geom].reshape(3, 3)[2] + data.geom_xpos[geom, 2]))
            all_min = min(all_min, minimum)
            if row["body"].endswith("_tibia_link"):
                tibia_min = min(tibia_min, minimum)
            if minimum < minima[row["body"]]["minimum_z_m"]:
                minima[row["body"]].update(minimum_z_m=minimum, time_s=float(time))
        trace.append([float(time), all_min, tibia_min])
    worst = min(minima.values(), key=lambda row: row["minimum_z_m"])
    return {"method": "Every saved physics state; exact visual mesh vertex support via convex hull, no image-based estimate",
            "all_visual_meshes_covered": all(row["covered"] for row in meshes),
            "max_visual_penetration_m": max(0., -worst["minimum_z_m"]),
            "bodies": minima}, np.asarray(trace)
