"""Check behavior-specific models, commands and policy contracts without hardware."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'robots/xgoduck/scripts'))
AVAILABLE = all(importlib.util.find_spec(m) for m in ("mujoco", "numpy", "onnxruntime"))


@unittest.skipUnless(AVAILABLE, "Use work/xgoduck/env/bin/python")
class BehaviorTests(unittest.TestCase):
    def setUp(self):
        import run_xgoduck_behaviors as demo
        self.demo = demo
        if not (demo.RUNTIME/"xgoduck_getup.onnx").exists():
            self.skipTest("Fetch sources with --behaviors first")

    def test_all_vendor_policies_load_and_emit_finite_14_joint_actions(self):
        np = self.demo.np
        for behavior in self.demo.POLICIES:
            policies = self.demo.load_policies(behavior, "runtime")
            POLICY_INDEX = self.demo.load_vendor("rl_core").POLICY_INDEX
            policy = policies[self.demo.POLICIES[behavior]]
            angles = np.zeros(15)
            angles[POLICY_INDEX] = policy.home_deg
            action = policy.infer([0., 0., -1.], [0., 0., 0.], angles, np.zeros(15))
            self.assertEqual(action.shape, (14,))
            self.assertTrue(np.isfinite(action).all())

    def test_pick_phase_and_sit_stand_share_the_correct_policy(self):
        d = self.demo
        name, cmd, head, phase, mouth = d.behavior_command("pick", 2.)
        self.assertEqual(name, "xgoduck_pick.onnx")
        self.assertTrue(d.np.allclose(cmd, [0., 1., 0.]))
        self.assertEqual(mouth, 30.)
        self.assertEqual(d.behavior_command("pick", 3.)[-1], 0.)
        sit = d.behavior_command("sitstand", 2.)
        stand = d.behavior_command("sitstand", 4.5)
        self.assertEqual(sit[0], stand[0])
        self.assertEqual((sit[1][0], stand[1][0]), (1., 0.))

    def test_getup_and_ball_kick_have_distinct_contact_masks(self):
        d = self.demo
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"scene.xml"
            d.prepare_behavior_scene("getup", path)
            model = d.mujoco.MjModel.from_xml_path(str(path))
            foot = model.geom("left_foot_collision").id
            self.assertEqual(int(model.geom_contype[foot]), 5)
            d.prepare_behavior_scene("kick_left", path)
            model = d.mujoco.MjModel.from_xml_path(str(path))
            foot, ball = model.geom("left_foot_collision").id, model.geom("ball_geom").id
            self.assertTrue(model.geom_contype[foot] & model.geom_conaffinity[ball])
            self.assertTrue(model.geom_contype[ball] & model.geom_conaffinity[foot])
            self.assertAlmostEqual(float(model.body_mass[model.body("ball").id]), .015)

    def test_roller_wheels_are_passive_and_not_policy_outputs(self):
        d = self.demo
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"scene.xml"
            d.prepare_behavior_scene("roller", path)
            model = d.mujoco.MjModel.from_xml_path(str(path))
            self.assertEqual(model.nu, 14)
            wheels = [model.joint(j).name for j in range(model.njnt) if model.joint(j).name.endswith("_wheel")]
            self.assertEqual(len(wheels), 4)
            self.assertTrue(all(name not in d.LEGACY for name in wheels))

    def test_sitstand_rollout_really_sits_and_returns_upright(self):
        with tempfile.TemporaryDirectory() as tmp:
            summary = self.demo.rollout_behavior("sitstand", Path(tmp), video=False)
            self.assertTrue(summary["checks"]["sat_down"])
            self.assertTrue(summary["checks"]["knees_folded"])
            self.assertTrue(summary["ended_upright"])
            self.assertFalse(summary["beak_joint_modeled"])

    def test_getup_actually_starts_fallen(self):
        with tempfile.TemporaryDirectory() as tmp:
            summary = self.demo.rollout_behavior("getup", Path(tmp), video=False)
            self.assertTrue(summary["checks"]["started_fallen"])


if __name__ == "__main__":
    unittest.main()
