"""Physics regressions for the incremental simulator used by the ROS lessons."""
import importlib.util
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robots/xgoduck/scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/xgoduck/xgoduck_sim"))
AVAILABLE = all(importlib.util.find_spec(name) for name in ("mujoco", "numpy", "onnxruntime"))


class VelocityCommandTests(unittest.TestCase):
    def setUp(self):
        from xgoduck_sim.velocity_command import VelocityCommand
        self.command = VelocityCommand(.5)

    def test_expiry_uses_receipt_time_without_advancing_physics(self):
        self.assertEqual(self.command.sample(0.)["state"], "waiting")
        self.command.receive((.1, 0, 0, 0, 0, .2), 100.)
        self.assertEqual(self.command.sample(100.49)["applied"], [.1, 0., .2])
        state = self.command.sample(100.5)
        self.assertEqual(state["state"], "timed_out")
        self.assertEqual(state["applied"], [0., 0., 0.])
        self.assertEqual(self.command.sample(200.)["applied"], [0., 0., 0.])

    def test_zero_stops_and_fresh_command_can_resume(self):
        self.command.receive((.1, 0, 0, 0, 0, 0), 1.)
        self.command.receive((0, 0, 0, 0, 0, 0), 1.1)
        self.assertEqual(self.command.sample(1.11)["state"], "stopped")
        self.assertEqual(self.command.sample(1.11)["applied"], [0., 0., 0.])
        self.command.receive((.05, 0, 0, 0, 0, 0), 3.)
        self.assertEqual(self.command.sample(3.01)["state"], "active")

    def test_bad_axes_and_nonfinite_values_cancel_previous_motion(self):
        for bad in ((0, .1, 0, 0, 0, 0), (0, 0, .1, 0, 0, 0),
                    (0, 0, 0, .1, 0, 0), (0, 0, 0, 0, .1, 0),
                    (-.1, 0, 0, 0, 0, 0), (float("nan"), 0, 0, 0, 0, 0),
                    (0, 0, 0, 0, 0, float("inf"))):
            with self.subTest(command=bad):
                self.command.receive((.1, 0, 0, 0, 0, 0), 1.)
                self.assertFalse(self.command.receive(bad, 1.1))
                state = self.command.sample(1.11)
                self.assertEqual(state["state"], "invalid")
                self.assertEqual(state["applied"], [0., 0., 0.])

    def test_speed_bounds_and_startup_or_fall_inhibit_motion(self):
        self.command.receive((.8, 0, 0, 0, 0, -2.), 0.)
        state = self.command.sample(.1)
        self.assertTrue(state["limited"])
        self.assertEqual(state["applied"], [.1, 0., -.3])
        self.assertEqual(self.command.sample(.1, ready=False)["applied"], [0., 0., 0.])
        self.assertEqual(self.command.sample(.1, fallen=True)["applied"], [0., 0., 0.])
        self.assertEqual(self.command.sample(1., ready=True)["state"], "timed_out")

    def test_bad_timeout_is_rejected(self):
        from xgoduck_sim.velocity_command import VelocityCommand
        for value in (0., -1., float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                VelocityCommand(value)


@unittest.skipUnless(AVAILABLE, "Run in the XGO simulation environment")
class IncrementalPhysicsTests(unittest.TestCase):
    def setUp(self):
        from xgoduck_simulation import XgoSimulation
        if not (ROOT / "reference/xgoduck/xgoduck_runtime/python/xgoduck_walk.onnx").is_file():
            self.skipTest("Fetch the pinned XGO sources first")
        self.sim = XgoSimulation()
        self.addCleanup(self.sim.close)

    def test_bam_initialization_preserves_home_pose(self):
        import numpy as np
        np.testing.assert_allclose(self.sim.data.qpos[self.sim.qaddr], self.sim.home)
        np.testing.assert_allclose(self.sim.data.qpos[:7], [0, 0, .139158, 1, 0, 0, 0])
        self.assertEqual(self.sim.data.time, 0.)

    def test_live_joint_measurements_include_passive_backlash(self):
        self.sim.data.qpos[self.sim.pqaddr[0]] = .012
        self.sim.data.qvel[self.sim.pvaddr[0]] = .2
        state = self.sim.snapshot()
        self.assertAlmostEqual(state["positions_rad"][0], self.sim.home[0] + .012)
        self.assertAlmostEqual(state["velocities_rad_s"][0], .2)
        self.assertEqual(len(state["names"]), 14)

    def test_standing_advances_physics_and_keeps_robot_upright(self):
        import numpy as np
        initial = self.sim.snapshot()
        for _ in range(300):
            state = self.sim.step()
        self.assertAlmostEqual(state["time_s"], 6., places=8)
        self.assertFalse(state["fallen"])
        self.assertTrue(np.isfinite(state["positions_rad"]).all())
        self.assertGreater(np.max(np.abs(np.array(state["positions_rad"]) - initial["positions_rad"])), .001)
        self.assertLess(np.linalg.norm(np.array(state["root_xyz_m"][:2])), .05)

    def test_fall_freezes_instead_of_resetting_pose(self):
        self.sim.data.qpos[2] = .04
        state = self.sim.step()
        self.assertTrue(state["fallen"])
        self.assertEqual(self.sim.step()["time_s"], state["time_s"])

    def test_forward_command_moves_body_and_zero_settles(self):
        import numpy as np
        for _ in range(50):
            self.sim.step()
        start = self.sim.snapshot()
        for _ in range(150):
            moving = self.sim.step((.1, 0., 0.))
        self.assertFalse(moving["fallen"])
        self.assertGreater(moving["root_xyz_m"][0] - start["root_xyz_m"][0], .15)
        for _ in range(150):
            stopped = self.sim.step()
        self.assertFalse(stopped["fallen"])
        self.assertLess(np.linalg.norm(np.array(stopped["root_xyz_m"][:2]) - moving["root_xyz_m"][:2]), .05)
        self.assertLess(stopped["planar_speed_m_s"], .03)

    def test_forward_arc_changes_measured_body_heading(self):
        for _ in range(50):
            self.sim.step()
        initial = self.sim.snapshot()["root_yaw_rad"]
        for _ in range(150):
            state = self.sim.step((.1, 0., .3))
        self.assertFalse(state["fallen"])
        self.assertGreater(state["root_yaw_rad"] - initial, .1)


if __name__ == "__main__":
    unittest.main()
