#!/usr/bin/env python3
"""Run pinned XGO walking weights with XGO mechanics and HLS1910 BAM on CPU."""
from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import onnxruntime as ort

from fetch_xgoduck import fetch_sources
from xgoduck_contract import POLICY_JOINTS as LEGACY
from vendor_runtime import load_vendor
from xgoduck_metrics import assess

ROOT = Path(__file__).resolve().parents[3]
RL = ROOT / "reference/xgoduck/xgoduck_rl"
RUNTIME = ROOT / "reference/xgoduck/xgoduck_runtime/python"
ROBOT = RL / "src/mjlab_microduck/robot/xgoduck"
POLICY = RUNTIME / "xgoduck_walk.onnx"
DT = 0.005
CONTROL_DT = 0.02


def prepare_scene(destination, friction):
    """Preserve XGO mechanics; replace viewer PD actuators with BAM torque inputs."""
    tree = ET.parse(ROBOT / "robot_walk_backlash.xml")
    root = tree.getroot()
    root.find("compiler").set("meshdir", str(ROBOT / "assets"))
    actuators = root.find("actuator")
    original_names = tuple(a.get("joint") for a in actuators)
    if original_names != LEGACY:
        raise ValueError(f"Unexpected XGO actuator order: {original_names}")
    actuators.clear()
    for name in LEGACY:
        ET.SubElement(actuators, "motor", name=name, joint=name, gear="1",
                      ctrllimited="false", forcelimited="false")
    ET.SubElement(root, "option", timestep=str(DT), integrator="implicitfast", iterations="50")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", ambient=".45 .45 .45", diffuse=".7 .7 .7", specular=".1 .1 .1")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker",
                  rgb1=".24 .30 .35", rgb2=".30 .37 .42", width="256", height="256")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="5 5", texuniform="true")
    world = root.find("worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 .05",
                  material="grid", friction=f"{friction} .005 .0001")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", ambient=".3 .3 .3")
    for side in ("left", "right"):
        geom = world.find(f".//geom[@name='{side}_foot_collision']")
        geom.attrib.update(friction=f"{friction} .005 .0001", condim="3", priority="1")
    tree.write(destination)


class CommandDelay:
    """One reproducible command lag per trial, in the training range 0–6 steps."""
    def __init__(self, lag, initial):
        self.lag = lag
        self.history = deque([initial.copy() for _ in range(lag + 1)], maxlen=lag + 1)

    def step(self, target):
        self.history.append(target.copy())
        return self.history[0]


def make_motor_controller(model, data, voltage, home, qaddr, vaddr, passive_qaddr):
    sys.path.insert(0, str(RL / "vendor/bam"))
    from bam.model import load_model
    from bam.mujoco import MujocoController

    bam = load_model(str(ROBOT / "params/1910_m6.json"))
    bam.actuator.kp, bam.actuator.vin = 5., voltage
    bam.actuator.q_target_smooth = home.copy()
    controller = MujocoController(bam, list(LEGACY), model, data,
                                  vin_drop_gain=0.1, vin_min=7.0)
    # efc_id for a friction-DOF constraint indexes DOFs, not joint objects.
    # They differ on floating-base models and on the extra backlash hinges.
    controller.joint_indexes = controller.dof_indexes
    original_control = bam.actuator.compute_control

    def encoder_control(target, motor_q, motor_dq, dt):
        # Match BacklashEncoderBamActuator: position feedback reads through play;
        # rotor velocity still determines electrical back-EMF and friction.
        encoder_q = motor_q + data.qpos[passive_qaddr]
        return original_control(target, encoder_q, motor_dq, dt)

    bam.actuator.compute_control = encoder_control
    model.dof_damping[vaddr] = bam.friction_viscous.value
    model.dof_frictionloss[vaddr] = bam.friction_base.value
    model.dof_solref[vaddr, :2] = (-50000., -200.)
    model.dof_solimp[vaddr] = (.99, .9999, .001, .5, 2.)
    force_limit = 8. * bam.kt.value / bam.R.value
    model.actuator_forcelimited[:] = True
    model.actuator_forcerange[:] = (-force_limit, force_limit)
    controller.reset(data.qpos)
    controller.last_ts = -DT
    return controller


def trial_command(scenario, t):
    if scenario == "stand":
        return np.zeros(3, dtype=np.float32)
    # Start stationary; stop/turn trials also request zero after four seconds.
    if t < 1. or (t >= 5. and scenario in ("stop", "turn", "arc")):
        return np.zeros(3, dtype=np.float32)
    return np.array([.1 if scenario in ("walk", "stop", "arc") else 0., 0.,
                     .3 if scenario in ("turn", "arc") else 0.], dtype=np.float32)


def save_video(model, frames, path):
    if path.exists():
        raise ValueError(f"Refusing to overwrite video: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    width, height = 960, 720
    model.vis.global_.offwidth, model.vis.global_.offheight = width, height
    camera = mujoco.MjvCamera()
    camera.azimuth, camera.elevation, camera.distance = 65, -22, .65
    option = mujoco.MjvOption()
    option.geomgroup[3:] = 0
    option.sitegroup[:] = 0
    view_data = mujoco.MjData(model)
    command = ["ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-f", "rawvideo",
               "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", "25", "-i", "-",
               "-an", "-c:v", "libx264", "-crf", "22", "-pix_fmt", "yuv420p", str(path)]
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            for qpos in frames:
                view_data.qpos[:] = qpos
                mujoco.mj_forward(model, view_data)
                camera.lookat[:] = view_data.body("trunk_base").xpos
                renderer.update_scene(view_data, camera=camera, scene_option=option)
                encoder.stdin.write(renderer.render().tobytes())
            encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError("ffmpeg failed")


def rollout(args, quiet=False):
    fetch_sources(offline=True)
    if args.output.exists() or (args.video and args.video.exists()):
        raise ValueError("Choose new output paths; existing reports/videos are never overwritten")
    if not (math.isfinite(args.duration) and args.duration >= 6):
        raise ValueError("Use a finite duration of at least 6 seconds to include stopping")
    if not 0 <= args.delay_steps <= 6 or not .2 <= args.friction <= .8 or not 7.4 <= args.voltage <= 8.0:
        raise ValueError("Use delay steps 0–6, sole friction .2–.8, voltage 7.4–8.0")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(str(POLICY), options, providers=["CPUExecutionProvider"])
    meta = session.get_modelmeta().custom_metadata_map
    if (tuple(meta["joint_names"].split(",")) != LEGACY
            or session.get_inputs()[0].shape != [1, 61]
            or session.get_outputs()[0].shape != [1, 14]
            or float(meta["action_scale"]) != 1.):
        raise ValueError("XGO policy contract changed")
    export_home = np.array([float(x) for x in meta["default_joint_pos"].split(",")], dtype=np.float32)
    vendor_policy = load_vendor("policy")
    rl_core = load_vendor("rl_core")
    policy = vendor_policy.Policy()
    ok, message = policy.load(POLICY, use_model_home=args.profile == "export")
    if not ok:
        raise ValueError(message)
    if args.profile == "export":
        policy.set_action_alphas(leg=0., head=0.)
    home = np.deg2rad(policy.home_deg).astype(np.float64)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "xgoduck.xml"
        prepare_scene(path, args.friction)
        model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    joints = np.array([model.joint(name).id for name in LEGACY])
    qaddr, vaddr = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
    passive = np.array([model.joint(f"passive_{name}_backlash").id for name in LEGACY])
    passive_qaddr, passive_vaddr = model.jnt_qposadr[passive], model.jnt_dofadr[passive]
    data.qpos[:7] = (0., 0., .139158, 1., 0., 0., 0.)
    data.qpos[qaddr] = home
    mujoco.mj_forward(model, data)
    controller = make_motor_controller(model, data, args.voltage, home, qaddr, vaddr, passive_qaddr)
    delay = CommandDelay(args.delay_steps, home)
    target = home.copy()
    angles = np.zeros(15)
    velocities = np.zeros(15)
    frames, trace = [], []
    fallen = False
    yaw_previous = yaw_unwrapped = 0.
    for step in range(round(args.duration / CONTROL_DT)):
        command = trial_command(args.scenario, step * CONTROL_DT)
        rot = data.body("trunk_base").xmat.reshape(3, 3)
        gravity = rot.T @ np.array([0., 0., -1.])
        gyro = data.sensor("imu_ang_vel").data.copy()
        encoder_q = data.qpos[qaddr] + data.qpos[passive_qaddr]
        encoder_v = data.qvel[vaddr] + data.qvel[passive_vaddr]
        angles[rl_core.POLICY_INDEX] = np.rad2deg(encoder_q)
        velocities[rl_core.POLICY_INDEX] = np.rad2deg(encoder_v)
        action = policy.infer(gravity, gyro, angles, velocities, cmd=command)
        target[:] = home + action
        for _ in range(4):
            controller.q_target = delay.step(target)
            controller.update()
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        rot = data.body("trunk_base").xmat.reshape(3, 3)
        tilt = math.acos(float(np.clip(rot[2, 2], -1., 1.)))
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        yaw_unwrapped += math.atan2(math.sin(yaw-yaw_previous), math.cos(yaw-yaw_previous))
        yaw_previous = yaw
        finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
        fallen = bool(not finite or tilt > math.radians(55) or data.qpos[2] < .07)
        trace.append({"time_s": float(data.time), "command": command.tolist(),
                      "xyz_m": data.qpos[:3].tolist(), "yaw_rad": yaw_unwrapped,
                      "tilt_deg": math.degrees(tilt),
                      "planar_speed_m_s": float(np.linalg.norm(data.qvel[:2])),
                      "max_abs_action_rad": float(np.max(np.abs(action))), "fallen": fallen})
        if args.video and step % 2 == 0:
            frames.append(data.qpos.copy())
        if fallen:
            break
    if args.video:
        save_video(model, frames, args.video)
    post_stop = ([s for s in trace if s["time_s"] >= 5.]
                 if args.scenario in ("stop", "turn", "arc") else [])
    summary = {
        "scenario": args.scenario, "profile": args.profile,
        "requested_duration_s": args.duration, "simulated_duration_s": float(data.time),
        "completed_without_fall": not fallen, "finite": finite,
        "final_xyz_m": trace[-1]["xyz_m"], "final_yaw_deg": math.degrees(yaw_unwrapped),
        "max_tilt_deg": max(s["tilt_deg"] for s in trace),
        "final_speed_m_s": trace[-1]["planar_speed_m_s"],
        "assessment": assess(args.scenario, trace),
        "post_stop_displacement_m": (math.dist(post_stop[0]["xyz_m"][:2], post_stop[-1]["xyz_m"][:2])
                                     if post_stop else None),
        "mass_kg": float(model.body_mass.sum()), "actuated_joints": list(LEGACY),
        "passive_backlash_joints": len(passive), "mouth_joint_modeled": False,
        "observation_size": 61, "action_size": 14,
        "home_radians": home.tolist(), "export_home_radians": export_home.tolist(),
        "home_difference_from_export_deg": np.rad2deg(home-export_home).tolist(),
        "settings": {"physics_dt_s": DT, "control_dt_s": CONTROL_DT,
                     "voltage_v": args.voltage, "firmware_kp": 5.,
                     "voltage_drop_v_per_nm": .1, "voltage_floor_v": 7.,
                     "sole_friction": args.friction, "command_delay_steps": args.delay_steps,
                     "action_alpha_leg": policy.action_alpha, "action_alpha_head": policy.action_alpha_head},
        "provenance": json.loads((ROOT / "robots/xgoduck/sources.lock.json").read_text()),
        "policy_sha256": hashlib.sha256(POLICY.read_bytes()).hexdigest(),
        "toolchain": {"mujoco": mujoco.__version__, "onnxruntime": ort.__version__, "numpy": np.__version__},
        "limitations": ["CPU BAM rehearsal, not a reproduction of the full mjlab training environment",
                        "Ideal body gravity and gyro; no IMU noise, filtering, or observation latency",
                        "Fixed nominal dynamics; no domain randomization or automatic get-up",
                        "Walking model has foot contacts only and no independent mouth joint",
                        "No physical robot, ROS, navigation, or obstacle avoidance validation"],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"summary": summary, "trace": trace}, indent=2, allow_nan=False)+"\n")
    if not quiet:
        print(json.dumps({k: summary[k] for k in ("scenario", "profile", "completed_without_fall",
            "simulated_duration_s", "final_xyz_m", "final_yaw_deg", "max_tilt_deg", "final_speed_m_s")}, indent=2))
    return 0 if not fallen else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("stand", "walk", "turn", "arc", "stop"), default="stand")
    parser.add_argument("--profile", choices=("runtime", "export"), default="runtime",
                        help="runtime uses vendor home/smoothing; export uses ONNX home and raw actions")
    parser.add_argument("--duration", type=float, default=8.)
    parser.add_argument("--delay-steps", type=int, default=3)
    parser.add_argument("--friction", type=float, default=.5)
    parser.add_argument("--voltage", type=float, default=7.7)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    return rollout(args)


if __name__ == "__main__":
    raise SystemExit(main())
