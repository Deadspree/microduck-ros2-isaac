"""Check generated description against independently compiled MuJoCo kinematics."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / "ros2_ws/src/xgoduck/xgoduck_description"
sys.path.insert(0, str(ROOT / "robots/xgoduck/scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/xgoduck/xgoduck_sim"))


class DescriptionSourceTests(unittest.TestCase):
    def test_description_is_a_14_joint_tree_with_body_collisions_and_fixed_lidar(self):
        from xgoduck_contract import POLICY_JOINTS
        from xgoduck_sim.description import RobotDescription
        model = RobotDescription((PACKAGE / "urdf/xgoduck.urdf").read_text())
        self.assertEqual([j.get("name") for j in model.movable], list(POLICY_JOINTS))
        self.assertEqual([j.get("name") for j in model.fixed], ["lidar_mount"])
        self.assertEqual(len(set(model.meshes)), 15)
        self.assertTrue(all(m.startswith("package://xgoduck_description/meshes/") for m in model.meshes))
        collisions = [link.get("name") for link in model.root.findall("link") if link.find("collision") is not None]
        self.assertEqual(set(collisions), model.links - {"lidar_link"})

    def test_checked_in_description_matches_verified_upstream(self):
        if not (ROOT / "reference/xgoduck/xgoduck_rl/LICENSE").is_file():
            self.skipTest("Fetch the pinned XGO sources first")
        subprocess.run([sys.executable, str(PACKAGE / "scripts/generate_description.py"), "--check"],
                       check=True, capture_output=True, text=True)


AVAILABLE = all(importlib.util.find_spec(m) for m in ("mujoco", "numpy", "onnxruntime", "scipy"))


@unittest.skipUnless(AVAILABLE, "Run in the XGO physics environment")
class DescriptionKinematicsTests(unittest.TestCase):
    def test_random_poses_and_original_mesh_placements_match_mujoco(self):
        import mujoco
        import numpy as np
        from scipy.spatial.transform import Rotation
        from xgoduck_sim.description import RobotDescription
        from xgoduck_simulation import XgoSimulation
        if not (ROOT / "reference/xgoduck/xgoduck_runtime/python/xgoduck_walk.onnx").is_file():
            self.skipTest("Fetch the pinned XGO sources first")
        sim = XgoSimulation()
        self.addCleanup(sim.close)
        urdf = RobotDescription((PACKAGE / "urdf/xgoduck.urdf").read_text())
        rng = np.random.default_rng(42)

        def pose(xyz, rotation):
            result = np.eye(4)
            result[:3, :3], result[:3, 3] = rotation, xyz
            return result

        for sample in range(30):
            sim.data.qpos[:3] = rng.uniform(-1, 1, 3)
            sim.data.qpos[3:7] = Rotation.random(random_state=rng).as_quat()[[3, 0, 1, 2]]
            sim.data.qpos[sim.qaddr] = rng.uniform(-.7, .7, 14)
            sim.data.qpos[sim.pqaddr] = rng.uniform(-.025, .025, 14)
            mujoco.mj_forward(sim.model, sim.data)
            state = sim.snapshot()
            world = {"base_link": pose(state["root_xyz_m"], Rotation.from_quat(state["root_quaternion_xyzw"]).as_matrix())}
            for edge in urdf.transforms(dict(zip(state["names"], state["positions_rad"]))):
                world[edge["child"]] = world[edge["parent"]] @ pose(
                    edge["translation_m"], Rotation.from_quat(edge["rotation_xyzw"]).as_matrix())
            for body in state["bodies"]:
                name = "base_link" if body["joint"] is None else body["joint"] + "_link"
                with self.subTest(sample=sample, link=name):
                    expected = pose(body["position_m"], Rotation.from_quat(body["orientation_xyzw"]).as_matrix())
                    np.testing.assert_allclose(world[name], expected, atol=2e-12)
                # MuJoCo recenters meshes internally; undo that preprocessing to
                # compare placement of the same original STL coordinate system.
                body_id = sim.model.body(body["name"]).id
                geom = next(i for i in range(sim.model.ngeom)
                            if sim.model.geom_bodyid[i] == body_id and sim.model.geom_group[i] == 2)
                mesh = sim.model.geom_dataid[geom]
                geom_world = pose(sim.data.geom_xpos[geom], sim.data.geom_xmat[geom].reshape(3, 3))
                mesh_local = pose(sim.model.mesh_pos[mesh],
                                  Rotation.from_quat(sim.model.mesh_quat[mesh][[1, 2, 3, 0]]).as_matrix())
                visual = urdf.root.find(f"link[@name='{name}']/visual")
                origin = visual.find("origin")
                visual_local = pose([float(v) for v in origin.get("xyz").split()],
                                    Rotation.from_euler("xyz", [float(v) for v in origin.get("rpy").split()]).as_matrix())
                np.testing.assert_allclose(world[name] @ visual_local,
                                           geom_world @ np.linalg.inv(mesh_local), atol=2e-12)
                self.assertEqual(visual.find("geometry/mesh").get("scale"), "1 1 1")
            sensor = state["sensor_pose"]
            np.testing.assert_allclose(world["lidar_link"], pose(sensor["position_m"],
                                       Rotation.from_quat(sensor["orientation_xyzw"]).as_matrix()), atol=2e-12)


if __name__ == "__main__":
    unittest.main()
