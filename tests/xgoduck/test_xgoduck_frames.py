"""Frame semantics and comparisons against independent MuJoCo kinematics."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robots/xgoduck/scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/xgoduck/xgoduck_sim"))
from xgoduck_sim.frames import FrameProjection


class FrameSemanticsTests(unittest.TestCase):
    def test_odom_twist_is_in_the_planar_child_frame(self):
        h = math.sqrt(.5)
        state = {
            "time_s": 1.02,
            "bodies": [{"name": "trunk_base", "parent": None, "joint": None,
                        "position_m": [1., 2., .14], "orientation_xyzw": [0., 0., h, h]}],
            "root_linear_velocity_world_m_s": [1., 0., 2.],
            "root_angular_velocity_world_rad_s": [0., 0., .3],
        }
        result = FrameProjection().build(state)
        odom = result["odometry"]
        self.assertEqual(result["stamp_ns"], 1020000000)
        self.assertEqual((odom["frame_id"], odom["child_frame_id"]),
                         ("xgoduck/odom", "xgoduck/base_footprint"))
        self.assertEqual(odom["position_m"], [1., 2., 0.])
        for value, expected in zip(odom["linear_velocity_m_s"], [0., -1., 0.]):
            self.assertAlmostEqual(value, expected)
        self.assertAlmostEqual(odom["angular_velocity_rad_s"][2], .3)
        self.assertEqual(result["transforms"][1]["translation_m"], [0., 0., .14])

    def test_frame_prefix_cannot_create_ambiguous_names(self):
        for prefix in ("", "/xgo", "xgo/", "xgo//robot", "xgo robot"):
            with self.subTest(prefix=prefix), self.assertRaises(ValueError):
                FrameProjection(prefix)
        self.assertEqual(FrameProjection("sim/duck").frame("odom"), "sim/duck/odom")


AVAILABLE = all(importlib.util.find_spec(m) for m in ("mujoco", "numpy", "onnxruntime", "scipy"))


@unittest.skipUnless(AVAILABLE, "Run in the XGO physics environment")
class ModelFrameTests(unittest.TestCase):
    def setUp(self):
        if not (ROOT / "reference/xgoduck/xgoduck_runtime/python/xgoduck_walk.onnx").is_file():
            self.skipTest("Fetch the pinned XGO sources first")
        from xgoduck_simulation import XgoSimulation
        self.sim = XgoSimulation()
        self.addCleanup(self.sim.close)

    def tilted_state(self):
        import mujoco
        import numpy as np
        data = self.sim.data
        data.qpos[:3] = [.8, -.3, .17]
        data.qpos[3:7] = np.array([.8, .2, -.3, .4]) / np.linalg.norm([.8, .2, -.3, .4])
        data.qvel[:6] = [.12, -.08, .03, .4, -.2, .3]
        # Output-link poses must include backlash as well as actuator rotation.
        data.qpos[self.sim.pqaddr] = .012
        mujoco.mj_forward(self.sim.model, data)
        return self.sim.snapshot()

    def test_all_16_transforms_recompose_to_actual_body_poses(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        state = self.tilted_state()
        result = FrameProjection().build(state)
        self.assertEqual(len(result["transforms"]), 16)
        worlds = {"xgoduck/odom": np.eye(4)}
        children = set()
        for transform in result["transforms"]:
            local = np.eye(4)
            local[:3, :3] = Rotation.from_quat(transform["rotation_xyzw"]).as_matrix()
            local[:3, 3] = transform["translation_m"]
            parent, child = transform["parent"], transform["child"]
            self.assertNotIn(child, children)
            children.add(child)
            worlds[child] = worlds[parent] @ local
        for body in state["bodies"]:
            name = "base_link" if body["joint"] is None else body["joint"] + "_link"
            actual = worlds["xgoduck/" + name]
            np.testing.assert_allclose(actual[:3, 3], body["position_m"], atol=1e-12)
            np.testing.assert_allclose(actual[:3, :3], Rotation.from_quat(body["orientation_xyzw"]).as_matrix(), atol=1e-12)

    def test_footprint_velocity_matches_kinematic_derivatives(self):
        import mujoco
        import numpy as np
        state = self.tilted_state()
        odom = FrameProjection().build(state)["odometry"]
        # Integration changes configuration only: no contact, gravity or motor
        # response can obscure frame/velocity convention errors in this check.
        epsilon = 1e-7
        mujoco.mj_integratePos(self.sim.model, self.sim.data.qpos, self.sim.data.qvel, epsilon)
        mujoco.mj_forward(self.sim.model, self.sim.data)
        following = self.sim.snapshot()
        global_velocity = (np.array(following["root_xyz_m"]) - state["root_xyz_m"]) / epsilon
        yaw = state["root_yaw_rad"]
        c, s = math.cos(yaw), math.sin(yaw)
        expected = [c*global_velocity[0]+s*global_velocity[1],
                    -s*global_velocity[0]+c*global_velocity[1], 0.]
        np.testing.assert_allclose(odom["linear_velocity_m_s"], expected, atol=1e-8)
        delta = following["root_yaw_rad"] - yaw
        yaw_rate = math.atan2(math.sin(delta), math.cos(delta)) / epsilon
        self.assertAlmostEqual(odom["angular_velocity_rad_s"][2], yaw_rate, places=6)
        # With a tilted body, heading rate is not simply body-local gyro Z.
        self.assertGreater(abs(yaw_rate-self.sim.data.qvel[5]), .01)


if __name__ == "__main__":
    unittest.main()
