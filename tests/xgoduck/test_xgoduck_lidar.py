"""Independent range, moving-geometry and robot/obstacle contact checks."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robots/xgoduck/scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/xgoduck/xgoduck_sim"))
AVAILABLE = all(importlib.util.find_spec(m) for m in ("mujoco", "numpy", "onnxruntime", "scipy"))


@unittest.skipUnless(AVAILABLE, "Run in the XGO simulation environment")
class LabLidarTests(unittest.TestCase):
    def setUp(self):
        if not (ROOT / "reference/xgoduck/xgoduck_runtime/python/xgoduck_walk.onnx").is_file():
            self.skipTest("Fetch pinned XGO sources first")
        from xgoduck_simulation import XgoSimulation
        self.sim = XgoSimulation(scene="lab")
        self.addCleanup(self.sim.close)

    def assert_oracle(self):
        import numpy as np
        from xgoduck_sim.range_geometry import predict_ranges
        scene, data = self.sim.scene, self.sim.data
        actual = scene.scan(data)
        expected = predict_ranges(scene.sensor_pose(data), scene.boxes(data), scene.angles, .05, 6.)
        np.testing.assert_array_equal(np.isposinf(actual), np.isposinf(expected))
        np.testing.assert_array_equal(np.isneginf(actual), np.isneginf(expected))
        finite = np.isfinite(expected)
        np.testing.assert_allclose(actual[finite], expected[finite], atol=2e-10)

    def test_cardinal_wall_ranges_and_low_object_blind_spot(self):
        import numpy as np
        scan = self.sim.scene.scan(self.sim.data)
        np.testing.assert_allclose(scan[[0, 90, 180, 270]], [1.95, 1.45, 1.95, 1.45], atol=1e-12)
        # At zero body tilt the virtual scan sits above the 10 cm low box.
        self.assertGreater(scan[315], 1.)
        self.assert_oracle()

    def test_random_tilted_poses_and_moving_obstacle_match_independent_ray_oracle(self):
        import mujoco
        import numpy as np
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(7)
        for _ in range(20):
            self.sim.data.qpos[:3] = [*rng.uniform(-.2, .2, 2), .14]
            self.sim.data.qpos[3:7] = Rotation.from_euler("xyz", [*rng.uniform(-.3, .3, 2), rng.uniform(-math.pi, math.pi)]).as_quat()[[3, 0, 1, 2]]
            self.sim.scene.update(self.sim.data, rng.uniform(0, 10))
            mujoco.mj_forward(self.sim.model, self.sim.data)
            self.assert_oracle()

    def test_range_limits_and_no_hit_are_not_reported_as_free_nearby_space(self):
        import mujoco
        import numpy as np
        geom = self.sim.model.geom("tall_box").id
        self.sim.model.geom_pos[geom] = [.17, 0., .35]
        mujoco.mj_forward(self.sim.model, self.sim.data)
        # The box's near face is 2 cm away: below the 5 cm minimum.
        self.assertTrue(np.isneginf(self.sim.scene.scan(self.sim.data)[180]))
        # Raise the scanner above all objects: an upward scan has no return.
        self.sim.data.qpos[2] = 2.
        mujoco.mj_forward(self.sim.model, self.sim.data)
        self.assertTrue(np.isposinf(self.sim.scene.scan(self.sim.data)).all())

    def test_all_robot_bodies_contact_obstacles_without_changing_mass_or_dofs(self):
        import mujoco
        import numpy as np
        model, data = self.sim.model, self.sim.data
        self.assertEqual((model.nu, model.nq, model.nv), (14, 35, 34))
        body_ids = {body for body, *_ in self.sim.body_layout}
        self.assertAlmostEqual(float(model.body_mass[list(body_ids)].sum()), .7909, places=6)
        colliding = {int(model.geom_bodyid[g]) for g in range(model.ngeom) if model.geom_contype[g] & 2}
        self.assertEqual(colliding, body_ids)
        box = model.geom("tall_box").id
        # Place the robot in the original box; moving a compiled static geom
        # alone would leave MuJoCo's static broad-phase tree at its old location.
        data.qpos[:3] = model.geom_pos[box]
        mujoco.mj_forward(model, data)
        trunk = model.geom("trunk_base_obstacle_collision").id
        pairs = [set(contact.geom) for contact in data.contact]
        self.assertIn({box, trunk}, pairs)

    def test_lab_gait_stays_upright_and_changes_ranges(self):
        import numpy as np
        first = self.sim.scene.scan(self.sim.data)
        for _ in range(50):
            self.sim.step()
        for _ in range(150):
            state = self.sim.step((.08, 0., .2))
        self.assertFalse(state["fallen"])
        self.assertGreater(np.linalg.norm(np.array(state["root_xyz_m"][:2])), .1)
        self.assertFalse(np.allclose(first, self.sim.scene.scan(self.sim.data)))
        self.assert_oracle()


if __name__ == "__main__":
    unittest.main()
