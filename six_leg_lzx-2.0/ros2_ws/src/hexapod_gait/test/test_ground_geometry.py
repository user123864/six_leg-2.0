"""Regression checks for the observed shank/pad-through-ground failure."""
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/"tools"))
from ground_geometry import audit_recording, visual_meshes
from analyze_standup import MODEL, initial_height


class GroundGeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(MODEL.resolve()))

    def test_each_visible_link_has_matching_collision_geometry(self):
        rows = visual_meshes(self.model)
        self.assertEqual(len(rows), 19)
        self.assertTrue(all(row["covered"] for row in rows))

    def test_disabled_tibia_collider_is_detected(self):
        geom = self.model.geom("lf_tibia_collision").id
        old = self.model.geom_contype[geom]
        try:
            self.model.geom_contype[geom] = 0
            row = next(row for row in visual_meshes(self.model) if row["body"] == "lf_tibia_link")
            self.assertFalse(row["covered"])
        finally:
            self.model.geom_contype[geom] = old

    def test_initial_poses_do_not_start_inside_ground(self):
        data = mujoco.MjData(self.model)
        data.qpos[2] = initial_height(self.model)[0]
        zero = data.qpos.copy()
        stand = self.model.key_qpos[self.model.key("stand").id].copy()
        result, _ = audit_recording(self.model, {"time": [0., 1.], "qpos": [zero, stand]})
        self.assertEqual(result["max_visual_penetration_m"], 0.)
        self.assertTrue(result["all_visual_meshes_covered"])

    def test_old_stand_height_exposes_deep_visual_penetration(self):
        q = self.model.key_qpos[self.model.key("stand").id].copy()
        q[2] = .13
        result, _ = audit_recording(self.model, {"time": [0.], "qpos": [q]})
        self.assertGreater(result["max_visual_penetration_m"], .02)

    def test_hull_support_matches_original_mesh_vertices(self):
        data = mujoco.MjData(self.model)
        data.qpos[:] = self.model.key_qpos[self.model.key("stand").id]
        mujoco.mj_kinematics(self.model, data)
        for row in visual_meshes(self.model):
            geom = row["geom"]
            mesh = self.model.geom_dataid[geom]
            start, size = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
            vertices = self.model.mesh_vert[start:start+size]
            normal = data.geom_xmat[geom].reshape(3, 3)[2]
            self.assertAlmostEqual(float(np.min(vertices@normal)), float(np.min(row["vertices"]@normal)), places=10)


if __name__ == "__main__":
    unittest.main()
