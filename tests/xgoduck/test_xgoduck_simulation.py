"""Physics adapter checks; run using work/xgoduck/env/bin/python."""
import argparse
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robots/xgoduck/scripts'))
AVAILABLE = all(importlib.util.find_spec(m) for m in ("mujoco", "numpy", "onnxruntime"))


@unittest.skipUnless(AVAILABLE, "Run with work/xgoduck/env/bin/python after fetching XGO sources")
class PhysicsTests(unittest.TestCase):
    def setUp(self):
        import run_xgoduck_baseline as simulation
        self.sim = simulation
        if not simulation.POLICY.exists():
            self.skipTest("Run python3 robots/xgoduck/scripts/fetch_xgoduck.py first")

    def make_model(self, directory):
        path = Path(directory) / "scene.xml"
        self.sim.prepare_scene(path, .5)
        model = self.sim.mujoco.MjModel.from_xml_path(str(path))
        return model, self.sim.mujoco.MjData(model)

    def test_model_keeps_actuated_and_passive_joints_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            model, data = self.make_model(directory)
            self.assertEqual((model.nu, model.njnt, model.nq, model.nv), (14, 29, 35, 34))
            actuated = tuple(model.joint(int(j)).name for j in model.actuator_trnid[:, 0])
            self.assertEqual(actuated, self.sim.LEGACY)
            for name in actuated:
                passive = model.joint("passive_"+name+"_backlash")
                self.assertAlmostEqual(float(passive.range[1]), self.sim.math.radians(1.5))

    def test_encoder_feedback_reads_through_backlash(self):
        np = self.sim.np
        with tempfile.TemporaryDirectory() as directory:
            model, data = self.make_model(directory)
            joint_ids = [model.joint(n).id for n in self.sim.LEGACY]
            qaddr, vaddr = model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids]
            passive_ids = [model.joint("passive_"+n+"_backlash").id for n in self.sim.LEGACY]
            passive_qaddr = model.jnt_qposadr[passive_ids]
            controller = self.sim.make_motor_controller(
                model, data, 7.7, np.zeros(14), qaddr, vaddr, passive_qaddr)
            self.assertEqual(list(controller.joint_indexes), list(vaddr))
            self.assertTrue((model.actuator_forcelimited == 1).all())
            act = controller.model.actuator
            initial = act.compute_control(np.zeros(14), np.zeros(14), np.zeros(14), .005)
            self.assertTrue(np.allclose(initial, 0.))
            data.qpos[passive_qaddr[0]] = .01
            through_play = act.compute_control(np.zeros(14), np.zeros(14), np.zeros(14), .005)
            self.assertLess(through_play[0], 0.)
            self.assertTrue(np.allclose(through_play[1:], 0.))

    def test_command_delay_counts_physics_steps(self):
        np = self.sim.np
        for lag in (0, 3, 6):
            delay = self.sim.CommandDelay(lag, np.zeros(14))
            target = np.ones(14)
            for i in range(lag+1):
                self.assertTrue(np.allclose(delay.step(target), 0. if i < lag else 1.))

    def test_report_records_tracking_and_policy_provenance(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "stand.json"
            args = argparse.Namespace(scenario="stand", profile="runtime", duration=6.,
                                      delay_steps=3, friction=.5, voltage=7.7,
                                      output=output, video=None)
            self.assertEqual(self.sim.rollout(args), 0)
            summary = self.sim.json.loads(output.read_text())["summary"]
            self.assertEqual(summary["passive_backlash_joints"], 14)
            self.assertFalse(summary["mouth_joint_modeled"])
            self.assertEqual(len(summary["policy_sha256"]), 64)
            self.assertTrue(summary["assessment"]["checks"]["stayed_upright"])
            with self.assertRaises(ValueError):
                self.sim.rollout(args)


if __name__ == "__main__":
    unittest.main()
