#!/usr/bin/env python3
"""Render actual XGO ONNX rollouts, including unsuccessful behavior attempts."""
from __future__ import annotations

import argparse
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

from fetch_xgoduck import fetch_sources
from vendor_runtime import load_vendor
from run_xgoduck_baseline import (
    ROOT, RL, ROBOT, RUNTIME, DT, CONTROL_DT, LEGACY, CommandDelay,
    make_motor_controller, save_video,
)

POLICIES = {
    "getup": "xgoduck_getup.onnx", "sitstand": "xgoduck_sitstand.onnx",
    "pick": "xgoduck_pick.onnx", "kick_left": "xgoduck_ballkick_left.onnx",
    "kick_right": "xgoduck_ballkick_right.onnx", "roulade": "xgoduck_roulade.onnx",
    "roller": "xgoduck_roller.onnx", "backward": "xgoduck_walk.onnx",
    "sidestep": "xgoduck_walk.onnx", "head": "xgoduck_walk.onnx",
}


def prepare_behavior_scene(behavior, destination):
    roller = behavior == "roller"
    folder = ROBOT.parent / "xgoduck_roller" if roller else ROBOT
    source = folder / ("robot_backlash.xml" if roller else "robot_allcollisions_backlash.xml")
    tree = ET.parse(source)
    root = tree.getroot()
    root.find("compiler").set("meshdir", str(folder / "assets"))
    for key in root.findall("keyframe"):
        root.remove(key)
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.attrib.update(timestep=str(DT), integrator="implicitfast", iterations="50")
    actuators = root.find("actuator")
    if tuple(a.get("joint") for a in actuators) != LEGACY:
        raise ValueError("Behavior model actuator order differs from the XGO policy order")
    actuators.clear()
    for name in LEGACY:
        ET.SubElement(actuators, "motor", name=name, joint=name, gear="1",
                      ctrllimited="false", forcelimited="false")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", ambient=".45 .45 .45", diffuse=".7 .7 .7")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker",
                  rgb1=".24 .30 .35", rgb2=".30 .37 .42", width="256", height="256")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="5 5", texuniform="true")
    world = root.find("worldbody")
    for geom in world.findall(".//geom"):
        name = geom.get("name", "")
        if not name:
            geom.attrib.update(contype="0", conaffinity="0")
        elif not roller and name.endswith("_collision"):
            foot = name in ("left_foot_collision", "right_foot_collision")
            head = name == "head_collision"
            trunk = name == "trunk_collision"
            ct, ca = (3, 2) if head or trunk else (1, 0)
            if behavior == "getup":
                ct, ca = (7, 6) if head else (5, 4) if foot else (3, 2) if trunk else (1, 0)
            if behavior.startswith("kick_"):
                ct, ca = (2, 5) if foot else (0, 1)
            geom.attrib.update(contype=str(ct), conaffinity=str(ca), condim="3" if foot else "1")
            if foot:
                geom.attrib.update(priority="1", friction=".5 .005 .0001")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 .05",
                  material="grid", friction=".5 .005 .0001", contype="1", conaffinity="1")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", ambient=".3 .3 .3")
    if behavior == "roulade":
        inertial = world.find("body[@name='trunk_base']/inertial")
        xyz = inertial.get("pos").split()
        xyz[0] = "-0.01327575578150381"
        inertial.set("pos", " ".join(xyz))
    if behavior.startswith("kick_"):
        ball = ET.parse(ROBOT.parent / "microduck/ball.xml").find("worldbody/body")
        y = .04133 if behavior == "kick_left" else -.04133
        ball.set("pos", f".110 {y} .035")
        ball.find("geom").attrib.update(contype="4", conaffinity="3")
        world.append(ball)
    tree.write(destination)
    return source


def ground_initial_pose(model, data):
    """Ground only the initial state using the actual collision-mesh vertices."""
    mujoco.mj_forward(model, data)
    minimum = math.inf
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == 0 or not (model.geom_contype[g] or model.geom_conaffinity[g]):
            continue
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[g]
            begin, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            vertices = model.mesh_vert[begin:begin+count]
            rot = data.geom_xmat[g].reshape(3, 3)
            minimum = min(minimum, float((vertices @ rot.T + data.geom_xpos[g])[:, 2].min()))
    if not math.isfinite(minimum):
        raise ValueError("No collision geometry available to ground the initial pose")
    data.qpos[2] += .001 - minimum
    mujoco.mj_forward(model, data)


def load_policies(behavior, profile):
    Policy = load_vendor("policy").Policy
    core = load_vendor("rl_core")
    POLICY_IDS, ROLLER_LEG_DEFAULT_DEG = core.POLICY_IDS, core.ROLLER_LEG_DEFAULT_DEG
    result = {}
    for filename in dict.fromkeys(("xgoduck_walk.onnx", POLICIES[behavior])):
        policy = Policy()
        ok, message = policy.load(RUNTIME / filename, use_model_home=profile == "export" or behavior == "roller")
        if not ok:
            raise ValueError(message)
        meta = policy.session.get_modelmeta().custom_metadata_map
        if tuple(meta["joint_names"].split(",")) != LEGACY:
            raise ValueError(f"Unexpected joint order: {filename}")
        if filename == "xgoduck_roller.onnx":
            if profile == "runtime":
                for i, motor_id in enumerate(POLICY_IDS):
                    if motor_id in ROLLER_LEG_DEFAULT_DEG:
                        policy.home_deg[i] = ROLLER_LEG_DEFAULT_DEG[motor_id]
            policy.action_scale = .6
            policy.set_action_alphas(leg=.4, head=.5)
        if "ballkick" in filename:
            policy.set_action_alphas(leg=.2, head=.2)
        result[filename] = policy
    return result


def behavior_command(behavior, t, rolled_degrees=0.):
    """Explicit policy/command schedule; it never writes simulated body poses."""
    walk = "xgoduck_walk.onnx"
    selected = POLICIES[behavior]
    cmd, head = np.zeros(3), np.zeros(4)
    phase, mouth = "balance", 0.
    if behavior == "getup":
        return selected, cmd, head, "get up", mouth
    if behavior == "roller":
        if 1. <= t < 5.:
            cmd[0] = min(.2, (t-1.)*.5)
            phase = "skate forward"
        return selected, cmd, head, phase, mouth
    if t < 1.:
        return walk, cmd, head, phase, mouth
    elapsed = t-1.
    if behavior == "sitstand" and t < 5.2:
        cmd[0] = 1. if t < 4. else 0.
        return selected, cmd, head, "sit / hold" if t < 4. else "stand", mouth
    if behavior == "pick" and elapsed < 4.:
        phi = elapsed/4.
        cmd[:2] = (math.cos(2*math.pi*phi), math.sin(2*math.pi*phi))
        mouth = 30. if phi < .4 else 0.
        return selected, cmd, head, "pickup motion (beak not modeled)", mouth
    if behavior.startswith("kick_") and elapsed < .4:
        return selected, cmd, head, behavior.replace("_", " "), mouth
    if behavior == "roulade" and elapsed < 2.8:
        cmd[0] = float(abs(rolled_degrees) >= 300.)
        return selected, cmd, head, "roll / rise" if cmd[0] else "roll", mouth
    if 1. <= t < 5.:
        if behavior == "backward":
            cmd[0], phase = -.1, "walk backward"
        elif behavior == "sidestep":
            cmd[1], phase = .1, "step left"
        elif behavior == "head":
            head[2] = .35 * math.sin(math.pi*elapsed)
            head[0] = .12 * math.sin(math.pi*elapsed)
            phase = "head / neck commands"
    return walk, cmd, head, phase, mouth


def render_labeled(model, frames, output, behavior, result):
    raw = output.with_name(output.stem+"-raw.mp4")
    label = output.with_suffix(".txt")
    label.write_text(f"CPU SIMULATION | {behavior.replace('_', ' ').upper()}\n"
                     f"{POLICIES[behavior]}\n{result}\n"
                     + ("Beak joint absent: pickup motion only; no grasp validation" if behavior == "pick"
                        else "Ideal sensors; simplified policy transitions; no hardware validation"))
    save_video(model, frames, raw)
    font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-n", "-i", str(raw),
                    "-vf", f"drawtext=fontfile={font}:textfile={label}:fontsize=17:fontcolor=white:"
                           "box=1:boxcolor=black@0.65:boxborderw=8:x=14:y=14",
                    "-an", "-c:v", "libx264", "-crf", "21", "-pix_fmt", "yuv420p", str(output)], check=True)
    raw.unlink()


def rollout_behavior(behavior, directory, profile="runtime", video=True):
    fetch_sources(offline=True)
    fetch_sources(ROOT / "robots/xgoduck/behaviors.lock.json", offline=True)
    directory.mkdir(parents=True, exist_ok=True)
    output = directory / f"{behavior}.json"
    movie = directory / f"{behavior}.mp4"
    if output.exists() or (video and movie.exists()):
        raise ValueError("Choose a new output directory; existing demos are preserved")
    policies = load_policies(behavior, profile)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "scene.xml"
        source = prepare_behavior_scene(behavior, path)
        model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    joint_ids = [model.joint(n).id for n in LEGACY]
    qaddr, vaddr = model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids]
    passive_ids = [model.joint("passive_"+n+"_backlash").id for n in LEGACY]
    passive_qaddr = model.jnt_qposadr[passive_ids]
    passive_vaddr = model.jnt_dofadr[passive_ids]
    initial_policy = policies[POLICIES[behavior] if behavior in ("roller", "getup") else "xgoduck_walk.onnx"]
    home = np.deg2rad(initial_policy.home_deg)
    data.qpos[:7] = (0., 0., .15, 1., 0., 0., 0.)
    data.qpos[qaddr] = home
    if behavior == "getup":
        data.qpos[3:7] = (math.sqrt(.5), 0., math.sqrt(.5), 0.)
    # Exclude the separate kick ball from grounding the robot itself.
    ball_id = model.body("ball").id if behavior.startswith("kick_") else None
    if ball_id is not None:
        ball_geoms = np.flatnonzero(model.geom_bodyid == ball_id)
        old = model.geom_contype[ball_geoms].copy(), model.geom_conaffinity[ball_geoms].copy()
        model.geom_contype[ball_geoms] = model.geom_conaffinity[ball_geoms] = 0
    ground_initial_pose(model, data)
    if ball_id is not None:
        model.geom_contype[ball_geoms], model.geom_conaffinity[ball_geoms] = old
    spawn_qpos = data.qpos.copy()
    controller = make_motor_controller(model, data, 7.7, home, qaddr, vaddr, passive_qaddr)
    # BAM recomputes MuJoCo constants during construction, which resets MjData.
    # Restore the intended starting state before the first policy inference.
    data.qpos[:] = spawn_qpos
    data.qvel[:] = 0.
    mujoco.mj_forward(model, data)
    controller.reset(data.qpos)
    for j in range(model.njnt):
        if model.joint(j).name.endswith("_wheel"):
            model.dof_frictionloss[model.jnt_dofadr[j]] = .001
    delay = CommandDelay(3, home)
    POLICY_INDEX = load_vendor("rl_core").POLICY_INDEX
    Recovery = load_vendor("recovery").Recovery
    recovery = Recovery()
    if behavior == "getup":
        recovery.phase = "getup"
    trace, frames, previous, rolled = [], [], None, 0.
    ball_start = data.body(ball_id).xpos.copy() if ball_id is not None else None
    ball_contacts, contact_geoms = 0, set()
    for step in range(400):
        t = step*CONTROL_DT
        rot = data.body("trunk_base").xmat.reshape(3, 3)
        gravity = rot.T @ np.array([0., 0., -1.])
        gyro = data.sensor("imu_ang_vel").data.copy()
        filename, cmd, head, phase, mouth = behavior_command(behavior, t, rolled)
        if behavior == "getup":
            recovery.update(gravity, t)
            if recovery.phase == "walk":
                filename, phase = "xgoduck_walk.onnx", "recovered / balance"
        selected = policies[filename]
        if filename != previous:
            selected.reset_action_filter()
            if behavior == "sitstand" and previous is not None:
                selected._act_filt[:] = (controller.q_target-np.deg2rad(selected.home_deg))/selected.action_scale
            previous = filename
        if filename == "xgoduck_sitstand.onnx":
            selected.set_action_alphas(leg=.34 if cmd[0] else .32, head=.42 if cmd[0] else .45)
        if filename == "xgoduck_roulade.onnx":
            alpha = .38 if cmd[0] else .18
            selected.set_action_alphas(leg=alpha, head=alpha)
        angles, velocities = np.zeros(15), np.zeros(15)
        angles[POLICY_INDEX] = np.rad2deg(data.qpos[qaddr]+data.qpos[passive_qaddr])
        velocities[POLICY_INDEX] = np.rad2deg(data.qvel[vaddr]+data.qvel[passive_vaddr])
        action = selected.infer(gravity, gyro, angles, velocities, cmd, head)
        target = np.deg2rad(selected.home_deg) + selected.action_scale*action
        for _ in range(4):
            controller.q_target = delay.step(target)
            controller.update()
            mujoco.mj_step(model, data)
            if ball_id is not None:
                for contact in data.contact:
                    bodies = model.geom_bodyid[contact.geom]
                    if ball_id in bodies and all(int(b) != 0 for b in bodies):
                        ball_contacts += 1
                        contact_geoms.update(model.geom(int(g)).name for g in contact.geom
                                             if model.geom_bodyid[g] != ball_id)
        mujoco.mj_forward(model, data)
        if filename == "xgoduck_roulade.onnx":
            rolled += math.degrees(float(gyro[1])*CONTROL_DT)
        rot = data.body("trunk_base").xmat.reshape(3, 3)
        tilt = math.degrees(math.acos(float(np.clip(rot[2, 2], -1., 1.))))
        trace.append({"time_s": float(data.time), "policy": filename, "phase": phase,
                      "command": cmd.tolist(), "head_command": head.tolist(), "mouth_command_deg": mouth,
                      "xyz_m": data.qpos[:3].tolist(), "tilt_deg": tilt, "roll_progress_deg": rolled,
                      "head_xyz_m": data.body("jaw_soft").xpos.tolist(),
                      "joint_positions_rad": (data.qpos[qaddr]+data.qpos[passive_qaddr]).tolist(),
                      "ball_xyz_m": data.body(ball_id).xpos.tolist() if ball_id is not None else None})
        if video and step % 2 == 0:
            frames.append(data.qpos.copy())
        if not np.isfinite(data.qpos).all() or np.linalg.norm(data.qvel) > 1000:
            raise FloatingPointError(f"Simulation became unstable: {behavior} at {t:.2f}s")
    last = trace[-50:]
    upright = all(s["tilt_deg"] < 20. and s["xyz_m"][2] > .10 for s in last)
    checks = {"ended_upright": upright}
    if behavior == "getup":
        checks["started_fallen"] = trace[0]["tilt_deg"] > 60.
    elif behavior == "sitstand":
        seated = [s for s in trace if s["phase"] == "sit / hold"]
        checks["sat_down"] = min(s["xyz_m"][2] for s in seated) < .10
        checks["knees_folded"] = max(abs(s["joint_positions_rad"][3]) for s in seated) > 1.
    elif behavior.startswith("kick_"):
        side = behavior.split("_")[1]
        checks["intended_foot_hit_ball"] = f"{side}_foot_collision" in contact_geoms
        checks["ball_moved_forward"] = float(data.body(ball_id).xpos[0]-ball_start[0]) > .1
    elif behavior == "roulade":
        checks["rotated_at_least_310_degrees"] = max(abs(s["roll_progress_deg"]) for s in trace) >= 310.
    elif behavior == "roller":
        checks["moved_forward"] = trace[-1]["xyz_m"][0]-trace[0]["xyz_m"][0] > .1
        checks["has_four_passive_wheels"] = sum(model.joint(j).name.endswith("_wheel") for j in range(model.njnt)) == 4
    elif behavior == "backward":
        checks["moved_backward"] = trace[-1]["xyz_m"][0]-trace[0]["xyz_m"][0] < -.1
    elif behavior == "sidestep":
        checks["moved_left"] = trace[-1]["xyz_m"][1]-trace[0]["xyz_m"][1] > .05
    elif behavior == "head":
        yaws = [s["joint_positions_rad"][7] for s in trace]
        checks["head_yaw_sweep_over_0_3_rad"] = max(yaws)-min(yaws) > .3
    completed = all(checks.values()) if behavior != "pick" else None
    result = ("Pickup body motion only; grasp not modeled" if completed is None else
              "Behavior checks passed in simulation" if completed else "Behavior checks failed in simulation")
    summary = {"behavior": behavior, "profile": profile, "policy_file": POLICIES[behavior],
               "policy_sha256": hashlib.sha256((RUNTIME/POLICIES[behavior]).read_bytes()).hexdigest(),
               "policy_input_shape": [1, 61], "policy_output_shape": [1, 14],
               "model_source": str(source.relative_to(ROOT)), "duration_s": float(data.time),
               "ended_upright": upright, "final_xyz_m": trace[-1]["xyz_m"],
               "checks": checks, "task_completed": completed,
               "minimum_height_m": min(s["xyz_m"][2] for s in trace),
               "max_roll_progress_deg": max(abs(s["roll_progress_deg"]) for s in trace),
               "ball_contact_substeps": ball_contacts,
               "ball_contact_geoms": sorted(contact_geoms),
               "ball_displacement_m": (data.body(ball_id).xpos-ball_start).tolist() if ball_id is not None else None,
               "beak_joint_modeled": False, "grasp_validated": False,
               "result": result, "video": movie.name if video else None,
               "integration_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               "source_commits": {source["repo"]: source["commit"] for source in
                                  json.loads((ROOT/"robots/xgoduck/behaviors.lock.json").read_text())["sources"]},
               "limitations": ["CPU simulation with ideal sensors and nominal BAM dynamics",
                               "Simplified behavior transitions; not the full hardware runtime",
                               "No articulated beak; pickup is a body-motion demo only",
                               "Ended upright is not proof of task completion or hardware success"]}
    output.write_text(json.dumps({"summary": summary, "trace": trace}, indent=2, allow_nan=False)+"\n")
    if video:
        render_labeled(model, frames, movie, behavior, result)
    print(f"{behavior}: {result}", flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--behavior", choices=tuple(POLICIES), action="append")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--profile", choices=("runtime", "export"), default="runtime")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    cases = args.behavior or list(POLICIES)
    summaries = [rollout_behavior(name, args.output_dir, args.profile, not args.no_video) for name in cases]
    (args.output_dir/"index.json").write_text(json.dumps(summaries, indent=2)+"\n")


if __name__ == "__main__":
    main()
