"""Incremental XGO physics for the ROS 2 lessons; no ROS or HTTP dependencies."""
from __future__ import annotations

from io import BytesIO
import math
from pathlib import Path
import tempfile

import mujoco
import numpy as np

from run_xgoduck_baseline import (
    CONTROL_DT, DT, LEGACY, POLICY, CommandDelay, fetch_sources,
    load_vendor, make_motor_controller, prepare_scene,
)
from xgoduck_scene import LabScene, prepare_lab


class XgoSimulation:
    """Run the vendor walking policy with planar commands, one control tick at a time."""

    def __init__(self, scene="flat"):
        fetch_sources(offline=True)
        self.core = load_vendor("rl_core")
        self.policy = load_vendor("policy").Policy()
        ok, message = self.policy.load(POLICY)
        if not ok:
            raise ValueError(message)
        metadata = self.policy.session.get_modelmeta().custom_metadata_map
        if tuple(metadata["joint_names"].split(",")) != LEGACY:
            raise ValueError("Walking policy joint order differs from XGO model")
        self.home = np.deg2rad(self.policy.home_deg).astype(np.float64)
        with tempfile.TemporaryDirectory() as directory:
            scene_file = Path(directory) / "xgoduck.xml"
            prepare_scene(scene_file, .5)
            config = prepare_lab(scene_file, scene)
            self.model = mujoco.MjModel.from_xml_path(str(scene_file))
        self.data = mujoco.MjData(self.model)
        self.scene = LabScene(self.model, config, scene)
        joints = [self.model.joint(name).id for name in LEGACY]
        passive = [self.model.joint(f"passive_{name}_backlash").id for name in LEGACY]
        self.qaddr = self.model.jnt_qposadr[joints]
        self.vaddr = self.model.jnt_dofadr[joints]
        self.pqaddr = self.model.jnt_qposadr[passive]
        self.pvaddr = self.model.jnt_dofadr[passive]
        self.root_body = self.model.body("trunk_base").id
        root_joint = self.model.body_jntadr[self.root_body]
        if self.model.jnt_type[root_joint] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("Expected a free root joint on trunk_base")
        self.root_vaddr = self.model.jnt_dofadr[root_joint]
        joint_by_body = {int(self.model.jnt_bodyid[joint]): name for joint, name in zip(joints, LEGACY)}
        self.body_layout = []
        for body in range(1, self.model.nbody):
            if body != self.root_body and body not in joint_by_body:
                continue  # Environment mocap bodies are not robot links.
            parent = int(self.model.body_parentid[body])
            joint = joint_by_body.get(body)
            if body != self.root_body and joint is None:
                raise ValueError("Unexpected XGO body without a policy joint")
            self.body_layout.append((body, self.model.body(body).name,
                                     self.model.body(parent).name if parent else None, joint))
        self.data.qpos[:7] = (0., 0., .139158, 1., 0., 0., 0.)
        self.data.qpos[self.qaddr] = self.home
        # BAM changes model constants and resets MjData during construction.
        # Restore the intended starting pose after constructing the controller.
        initial_pose = self.data.qpos.copy()
        self.controller = make_motor_controller(
            self.model, self.data, 7.7, self.home,
            self.qaddr, self.vaddr, self.pqaddr,
        )
        self.data.qpos[:] = initial_pose
        self.data.qvel[:] = 0.
        self.scene.update(self.data, 0.)
        mujoco.mj_forward(self.model, self.data)
        self.controller.reset(self.data.qpos)
        self.controller.last_ts = -DT
        self.delay = CommandDelay(3, self.home)
        self.angles, self.velocities = np.zeros(15), np.zeros(15)
        self.fallen = False
        self.renderer = None

    def snapshot(self):
        """Effective output angles include the modeled passive backlash."""
        rotation = self.data.body("trunk_base").xmat.reshape(3, 3)
        v = self.root_vaddr
        # Free-joint translation is world-aligned, rotation is body-aligned.
        # mj_objectVelocity(BODY) linear velocity instead refers to the COM.
        linear_world = self.data.qvel[v:v+3]
        angular_world = rotation @ self.data.qvel[v+3:v+6]
        return {
            "time_s": float(self.data.time),
            "names": list(LEGACY),
            "positions_rad": (self.data.qpos[self.qaddr] + self.data.qpos[self.pqaddr]).tolist(),
            "velocities_rad_s": (self.data.qvel[self.vaddr] + self.data.qvel[self.pvaddr]).tolist(),
            "root_xyz_m": self.data.qpos[:3].tolist(),
            "root_quaternion_xyzw": self.data.xquat[self.root_body][[1, 2, 3, 0]].tolist(),
            "root_linear_velocity_world_m_s": linear_world.tolist(),
            "root_angular_velocity_world_rad_s": angular_world.tolist(),
            "root_yaw_rad": math.atan2(float(rotation[1, 0]), float(rotation[0, 0])),
            "planar_speed_m_s": float(np.linalg.norm(self.data.qvel[:2])),
            "tilt_deg": math.degrees(math.acos(float(np.clip(rotation[2, 2], -1., 1.)))),
            "fallen": self.fallen,
            "scene": self.scene.mode,
            "sensor_pose": self.scene.sensor_pose(self.data),
            "scene_boxes": self.scene.boxes(self.data),
            "bodies": [
                {"name": name, "parent": parent, "joint": joint,
                 "position_m": self.data.xpos[body].tolist(),
                 "orientation_xyzw": self.data.xquat[body][[1, 2, 3, 0]].tolist()}
                for body, name, parent, joint in self.body_layout
            ],
        }

    def step(self, command=(0., 0., 0.)):
        command = np.asarray(command, dtype=np.float32)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("Expected three finite planar command values")
        if self.fallen:
            return self.snapshot()
        rotation = self.data.body("trunk_base").xmat.reshape(3, 3)
        encoder_q = self.data.qpos[self.qaddr] + self.data.qpos[self.pqaddr]
        encoder_v = self.data.qvel[self.vaddr] + self.data.qvel[self.pvaddr]
        self.angles[self.core.POLICY_INDEX] = np.rad2deg(encoder_q)
        self.velocities[self.core.POLICY_INDEX] = np.rad2deg(encoder_v)
        action = self.policy.infer(
            rotation.T @ np.array([0., 0., -1.]),
            self.data.sensor("imu_ang_vel").data.copy(),
            self.angles, self.velocities,
            cmd=command,
        )
        target = self.home + action
        for _ in range(round(CONTROL_DT / DT)):
            self.scene.update(self.data, self.data.time)
            self.controller.q_target = self.delay.step(target)
            self.controller.update()
            mujoco.mj_step(self.model, self.data)
        self.scene.update(self.data, self.data.time)
        mujoco.mj_forward(self.model, self.data)
        state = self.snapshot()
        finite = np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all()
        if not finite:
            raise RuntimeError("Non-finite XGO simulation state")
        self.fallen = state["tilt_deg"] > 55 or state["root_xyz_m"][2] < .07
        state["fallen"] = self.fallen
        return state

    def jpeg(self, view="follow"):
        """Only call on the physics thread: MuJoCo rendering owns an EGL context."""
        from PIL import Image

        if self.renderer is None:
            self.model.vis.global_.offwidth = 800
            self.model.vis.global_.offheight = 600
            self.renderer = mujoco.Renderer(self.model, height=600, width=800)
        camera = mujoco.MjvCamera()
        camera.azimuth, camera.elevation = {
            "follow": (65, -22), "side": (90, -15), "front": (0, -15), "top": (90, -89),
        }[view]
        camera.distance = .65
        camera.lookat[:] = self.data.body("trunk_base").xpos
        option = mujoco.MjvOption()
        option.geomgroup[3] = 0
        option.sitegroup[:] = 0
        self.renderer.update_scene(self.data, camera=camera, scene_option=option)
        output = BytesIO()
        Image.fromarray(self.renderer.render()).save(output, format="JPEG", quality=80)
        return output.getvalue()

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
