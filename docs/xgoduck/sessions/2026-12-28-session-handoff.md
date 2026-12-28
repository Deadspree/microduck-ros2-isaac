# XGO Duck session handoff — 2026-12-28

This records the work completed so far and the context needed to continue in a
new session. Repository root: `/home/minh/Works/microduck-ros2-isaac`.

**Follow-up: milestones 4 and 5 have now been implemented and validated.** Read
[lesson 4](../ros_learn/ros2-milestone4.md) for the robot-model workflow and
[lesson 5](../ros_learn/ros2-milestone5.md) for the obstacle world and LiDAR.
The snapshot below was originally written after milestone 3; its statements
about no URDF/RobotModel and one TF publisher describe that earlier state.
The current launch uses `xgoduck_description`, robot_state_publisher and two
disjoint dynamic TF publishers plus a fixed virtual LiDAR mount on `/tf_static`.
The lab scene has ideal 360-beam scans at 10 Hz simulation time, four walls,
three boxes (one moving), and whole-body obstacle contacts. There are still
14 actuated joints; the URDF adds one virtual sensor link/fixed joint.
`run_ros2_sim.sh check-scan` is read-only; `check-scan --drive` sends a bounded
simulated forward/arc/stop trial from a fresh scene. Both work without HTTP.
The proposed milestone scopes below are retained as history. Sensor-based pose
estimation, mapping and automatic avoidance/navigation remain future work.
Validation is recorded in `artifacts/xgoduck/ros2-description-20261228/` and
`artifacts/xgoduck/ros2-sensing-20261228/`. Native local mode remains the default
user workflow; no VNC is needed at the lab desktop.

**Physical follow-up:** the real robot is now available. SSH succeeds as
`arduino@10.0.2.39`; credentials are not stored in this handoff. The board reports
ARM64 Debian 13 and `Arduino SA,Imola`. A separate `xgoduck-bridge` container
(ROS domain 83) now publishes live read-only runtime/bridge status. All 15 servo
IDs and IMU readiness were observed, with torque disabled and zero reported
MCU servo writes. The user confirmed reliable walking via vendor controls.
See the [physical bridge guide](../physical-bridge.md). The earlier
"hardware unavailable/unvalidated" statements below describe the old snapshot.
Physical ROS velocity forwarding remains untested: at a 0.15 s timeout, eight
of 30 network status reads failed, while 20/20 on-robot loopback requests passed
(maximum about 34 ms). Investigate Wi-Fi/network latency or a wired link before
supervised motion; do not increase motion timeouts to bypass the issue.
Read-only polling uses a 1 s timeout and nominal 2 Hz steady scheduling.
Artifacts are in `artifacts/xgoduck/physical-bridge-20261228/`.
Sensor follow-up found a Depstech UVC webcam: `/dev/video0` is video capture,
`/dev/video1` metadata, and video2/3 are Qualcomm codecs. No image capture was
performed. ToF status reports unavailable/disabled with null front distance and
zero valid front zones; physical presence and the initialization cause remain
unconfirmed. Neither camera nor ToF has a dedicated physical ROS sensor topic yet.
Audio/light inventory then found the webcam's Depstech microphone (`CARD=MIC`)
and a separate Generalplus USB playback device (`CARD=Device`, default PipeWire
output when inspected). The auxiliary light has vendor control support for the
matching webcam USB ID `0c45:636b`, using its binary `gain` control; readback was
0, interpreted as off by that implementation. No recording/playback/streaming or
light toggle was performed. Audio and light have no ROS interfaces yet.

**Developer-guide correction:** the user supplied the DRADUCK developer guide,
which points to `heminghaoa/xgoduck_runtime_arduino` branch `luwu-ai-i18n` as the
Japanese runtime source and documents `/api/tof/status`. This raw endpoint
confirms 8×8 data configured at 5 Hz, matching the referenced SparkFun VL53L5CX
driver/address `0x29` and device/revision `0xf0 / 0x02`. A twelve-read check
returned one stale sample then eleven fresh samples, 22–29 valid zones, advancing
sequence and zero reported sensor errors. The old negative observations above
were from the disabled `obstacle_avoidance` summary, not this full stream.
Raw acquisition works; stale-after-idle behavior, distance accuracy and mounting
geometry still need validation. No sensor restart or configuration change was
performed. Next work is ROS grid/validity publication and RViz, not assuming a
missing sensor or replacing its driver. Exact deployed runtime revision remains
unidentified; do not replace the simulation's original source locks or flash
new firmware merely because this documentation was found.

**ToF ROS follow-up:** `/xgoduck/tof` now runs as a separate read-only process
inside the physical bridge container. It publishes an 8×8 float32 range image
in metres, mono8 validity, an enlarged RGB grid and JSON quality/timing status.
Invalid/stale cells are NaN/zero-mask/gray. HTTP is in a worker thread, separate
from ROS invalidation and from the motion bridge. A duplicate source frame
cannot extend its deadline. Source-counter regression is rejected.
The native rqt_image_view is open on the lab desktop in `xgoduck-tof-viewer`,
sharing hardware bridge domain 83, network and IPC. The simulation remains
separate. `run_ros2_bridge.sh stop` closes its viewer too; `viewer-build`,
`viewer` and `check-tof` are new helper actions. All physical motion remains off.
Tests: 162 Python tests, five skips, no failures; a blocked mock HTTP request
did not prevent invalid images from clearing; final live ROS check verified 15
unique usable frames. Headers estimate time from HTTP midpoint minus reported
age; no synchronized hardware timestamp, calibrated TF/CameraInfo or 3D cloud
is claimed. Next work is measured near/far/orientation validation and geometry.
New docs are directly under `docs/xgoduck/`, including
[physical-bridge.md](../physical-bridge.md) and [tof-sensor.md](../tof-sensor.md).
Evidence is in `artifacts/xgoduck/physical-tof-20261228/`.

## Goal and working preferences

The goal is to make the physical XGO Duck navigate between places in the lab,
avoiding people, walls and other obstacles. The user understands robotics and is
learning ROS 2 through working examples, explanations and small milestones.

- Physical robot board, installed firmware/runtime and sensors are still unknown.
  Physical integration was deferred while hardware was unavailable.
- Keep XGO Duck and MicroDuck code, models, policies and documentation separate.
- Keep milestone names in learning documents, **not** ROS package, node, launch
  file or executable names. Use ordinary ROS naming conventions in code.
- Latest documentation preference: put new XGO documentation directly in
  `docs/xgoduck/`. The physical bridge guide was moved there. Earlier lessons
  already in `ros_learn/` retain their current locations.
- Use native ROS applications, especially RViz and rqt_graph, as the main GUI.
  The custom browser viewer remains an optional diagnostic interface.
- The user's personal computer is a **Mac M5, Apple Silicon**. An earlier answer
  indicating Ubuntu described it incorrectly.
- The user is now working **directly at the lab machine**. Open RViz on that
  machine's desktop; VNC and SSH tunnels are unnecessary for this situation.

## Current starting point: local RViz

Direct local display access has been implemented and tested. From a graphical
terminal on the lab machine, in the repository root:

```bash
# Inspect first; do not stop an existing session unnecessarily.
docker ps --filter name=xgoduck-sim

# Start only if the simulation is not already running.
bash robots/xgoduck/scripts/run_ros2_sim.sh local-start

# Open an inspection shell in the running container.
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

Other helpers, run from a host repository terminal:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh graph
bash robots/xgoduck/scripts/run_ros2_sim.sh rviz
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

`graph` opens rqt_graph; `rviz` opens another RViz window. Closing RViz leaves
the simulation running. `stop` ends the container and its inspection shells.
The desktop image was already built during this work. On a fresh installation,
build it using `run_ros2_sim.sh desktop-build`.

Inside the container shell:

```bash
ros2 node info /sim/xgoduck/mujoco_sim
ros2 topic echo /sim/xgoduck/odom --once
ros2 run tf2_ros tf2_echo xgoduck/odom xgoduck/base_link
```

RViz currently shows a grid, articulated TF axes and odometry arrows. It does
**not** yet show an XGO mesh RobotModel: there is no XGO URDF/description package.
Physics still runs in MuJoCo; RViz visualizes its ROS outputs.

See the [native GUI guide](../ros_learn/native-gui.md) and
[lesson 3](../ros_learn/ros2-milestone3.md) for the full workflow.

## Repository organization completed

The repository was reorganized around robot ownership:

| Location | Contents |
| --- | --- |
| `robots/microduck/` | Original MicroDuck scripts, assets and simulation integration |
| `robots/xgoduck/` | XGO scripts, source locks and simulation/container setup |
| `ros2_ws/src/microduck/` | MicroDuck ROS packages |
| `ros2_ws/src/xgoduck/` | XGO ROS packages |
| `docs/xgoduck/ros_learn/` | ROS lessons and native GUI instructions |
| `tests/xgoduck/` | XGO source, physics, behavior, bridge and ROS integration tests |
| `artifacts/xgoduck/` | Compact validation reports retained with the source |
| `reference/xgoduck/` | Ignored, fetched upstream sources/models/policies |
| `work/xgoduck/` | Ignored environments, videos, detailed results and local runtime files |

The root `scripts/` compatibility wrappers were subsequently removed at the
user's request. Use the canonical robot-specific paths; do not recreate wrappers.
Existing documentation URL redirects remain. See the
[repository layout guide](../../common/repository-layout.md).

## XGO model, policies and behavior demos

The implementation uses the manufacturer's XGO assets and released policies,
rather than substituting MicroDuck assets. Upstream revisions and fetched files
are recorded in `robots/xgoduck/sources.lock.json` and `behaviors.lock.json`.

- The physical design has **15 motors**: ten leg joints, four head/neck joints
  and an independent beak servo. The walking MJCF has **14 actuators**, fourteen
  passive backlash hinges and one free root joint: `nu=14`, `njnt=29`, `nq=35`,
  `nv=34`. Counting all MuJoCo joints differs from counting driven motors.
- There is no independent beak joint in the supplied simulation. The pickup
  policy demonstrates body/head motion, not an actual grasp or beak opening.
- Eight released ONNX policies are available: walking, get-up, pickup, roulade,
  roller, sit/stand, left kick and right kick. Each maps `[1, 61]` observations
  to `[1, 14]` actions. Backward, sidestep and head demos use the walking policy.
- The five original scenarios (`stand`, `walk`, `stop`, `turn`, `arc`) are
  validation command sequences, not the full set of available behaviors.
- Ten behavior demonstrations were generated using real policies and MuJoCo,
  with silent videos and measured task checks. Pickup is explicitly marked as
  body motion only. Behavior transitions are simplified relative to firmware.
- The nominal walking integration retains HLS1910/BAM motor dynamics, voltage
  effects, command lag and passive backlash. Physics runs at 200 Hz and policy
  control at 50 Hz. Effective joint feedback includes passive backlash.
- Integration fixes include correct DOF indexing and restoring the intended
  initial state after the motor model recomputes MuJoCo constants.

The earlier 25-trial baseline stayed upright in all trials, but only 20 passed
movement checks: all five turn-in-place cases missed the yaw criterion. Turning
capability must be addressed before assuming a navigation controller can spin.
The original walking baseline has foot/floor contacts only; the behavior demos
use different full-contact/roller models. Neither establishes obstacle avoidance.

Read [simulation setup](../simulation.md), [behavior demos](../behaviors.md) and
the baseline report at `artifacts/xgoduck/baseline-20261227/README.md`.
Previously generated videos include `work/xgoduck/behaviors/gallery.html` and
`work/xgoduck/behaviors/all-behaviors.mp4`; these are ignored local outputs and
may not be present in another checkout. Use a new output directory when rerunning.

## ROS 2 milestones implemented

### Milestone 1: simulated observations

Created the `xgoduck_sim` ament Python package, a ROS Jazzy container and an
incremental MuJoCo simulator using the existing walking policy. Published actual
joint measurements and simulation time. Initially added a browser camera for
SSH-only use. The node was later renamed from `standing_sim` to `mujoco_sim`.

### Milestone 2: velocity commands and timeout

Added bounded Twist commands, startup balance, explicit stop handling and a
command watchdog. The current limits are forward `0–0.1 m/s`, yaw
`±0.3 rad/s`; unsupported axes, reverse requests and nonfinite inputs cancel
travel. Oversized supported components are clipped. These limits describe the
ROS simulation interface, not every capability of the walking policy.

The robot balances for the first simulated second. A fresh command is required
to keep moving. `command_timeout_s` defaults to `0.5`, is read-only after startup,
and measures **steady elapsed receipt time**, independent of simulation time.
Expiry requests zero travel while balance continues. This is checked each control
tick and is not a hard deadline if the process stalls. A detected fall freezes
physics until restart. Use one command publisher at a time; no arbitration exists.

### Milestone 3: odometry, TF and RViz

Added ideal MuJoCo ground-truth planar odometry, the articulated TF tree,
TF2 validation and an RViz configuration. The current interface is:

| Topic | Type | Direction for `/sim/xgoduck/mujoco_sim` |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Publishes; also subscribes through ROS simulation-time support |
| `/sim/xgoduck/joint_states` | `sensor_msgs/msg/JointState` | Publishes 14 effective joint positions/velocities |
| `/sim/xgoduck/cmd_vel` | `geometry_msgs/msg/Twist` | Subscribes |
| `/sim/xgoduck/odom` | `nav_msgs/msg/Odometry` | Publishes planar simulator truth |
| `/tf` | `tf2_msgs/msg/TFMessage` | Publishes 16 dynamic transforms |

ROS also provides logging, parameter events and parameter service servers. The
user has discussed publishers/subscribers, services, wall versus simulation time,
and `ros2 param get`/`describe`; continue explaining new ROS concepts as used.

The TF tree contains 17 frames:

```text
xgoduck/odom
  -> xgoduck/base_footprint
    -> xgoduck/base_link
      -> 14 articulated body frames in their actual kinematic chains
```

The footprint follows trunk X/Y/yaw at floor height; the base link retains
height and full attitude. All transforms and measurements share simulation
timestamps. The simulator owns all these transforms; robot_state_publisher is
not currently used. Odometry twist is expressed in footprint axes. Body poses
include backlash, and velocities are derived from the correct root-origin state.

Odometry is **not** integrated from requested velocity and is **not** hardware
odometry. Covariance is zero for ideal truth. There is no sensor estimator,
map frame, calibrated sensor frame, mapping or autonomous planner yet.

The physics timer explicitly uses a steady clock so publishing its own `/clock`
does not deadlock startup. Outgoing stamps come from MuJoCo. Real-time factor can
vary with CPU/rendering load; simulation time need not match elapsed wall time.

## Native GUI and remote access work

The lab host is Ubuntu 26.04 with Python 3.14. ROS runs in Docker using
Ubuntu 24.04, Jazzy and Python 3.12; no host ROS installation was needed.
Mesa software OpenGL was validated without relying on the NVIDIA driver.

Three launcher modes share container name `xgoduck-sim`; run only one:

| Command | Interface |
| --- | --- |
| `local-start` | Preferred at the lab: RViz on the physical desktop, no published ports |
| `desktop-start` | Optional remote RViz/rqt desktop, VNC bound to lab loopback port 5901 |
| `start` | Optional headless/browser mode, HTTP bound to lab loopback port 8765 |

Local mode was validated on the lab Wayland/XWayland display `:0` with OpenGL
4.5, ROS odometry received by RViz and a 30 FPS RViz profile. It shares the selected
display socket and an owner-only Xauthority file. It starts no VNC, Xvfb or HTTP
viewer. Display credentials are session-specific; do not hardcode their contents
or relax access with `xhost +`.

For remote Mac access, the route is `ssh lab-jump`, then
`ssh minh@10.0.1.204`; the equivalent jump option is
`ssh -J lab-jump minh@10.0.1.204`. The jump server is already key-authorized;
the lab login requires a password. The native GUI guide documents tunneling
VNC to macOS Screen Sharing. Remote input and latency were investigated; the
remote profile now uses 1280×900, RViz 10 FPS and input-priority VNC settings.
The user reported smoother operation before switching to direct lab access.

Keep VNC passwords and Xauthority files in ignored local storage. Do not copy
their contents into session notes, Git or chat.

## Validation evidence and how to check changes

These reports describe tests run during the work, not a new full regression run
when this handoff was written. Their recorded hashes are historical snapshots.

| Evidence | Result and scope |
| --- | --- |
| Velocity: `artifacts/xgoduck/ros2-velocity-20261227/` | Real ROS publishing, forward/arc motion, explicit stop, publisher-loss timeout, bounds and invalid-axis handling passed |
| Frames: `artifacts/xgoduck/ros2-frames-20261228/` | 119 snapshots, 1,785 TF2 body lookups and 490 shared timestamps; all 16 edges consistent with MuJoCo |
| Remote GUI: `artifacts/xgoduck/native-gui-20261228/` | Actual RViz/OpenGL, rqt_graph, remote display and ROS-only motion checks |
| Local GUI: `artifacts/xgoduck/local-gui-20261228/` | Physical lab display, OpenGL 4.5, odometry subscription, no published ports/VNC/virtual display |

Each artifact directory contains a `README.md` and its recorded results.

The last recorded full Python suite ran 145 tests with five skips and no failures.
Documentation builds passed. TF errors near floating-point roundoff measure
consistency between representations of the same state, not localization accuracy.
Stop/timeout distances in reports are simulation measurements, not hardware
stopping distances; timeout settling excludes travel before observed expiry.

Useful commands from the repository root:

```bash
work/xgoduck/env/bin/python -m unittest discover -s tests -v
PATH="$PWD/work/shared/docs-node/node-v24.24.0-linux-x64/bin:$PATH" npm run docs:build
git diff --check
```

The Python environment and docs Node installation are local generated resources.
For live integration checks, `run_ros2_sim.sh check`, `check-motion` and
`check-frames` use actual ROS streams plus an HTTP truth oracle. They require
the optional **browser `start` mode**; native modes disable HTTP. Run checks one
at a time without another velocity publisher. Use ROS CLI/TF2 directly in native
mode. Do not interpret an HTTP-oracle failure there as a failed ROS simulation.

## Physical bridge and remaining work

An experimental separate `xgoduck_bridge` package implements an HTTP runtime
client, read-only status reporting and optionally enabled bounded velocity
forwarding. It has mocked tests, readiness/fault checks and timeouts, but **has
not been tested on the user's physical robot**. It does not invent hardware
odometry or IMU data. See
`ros2_ws/src/xgoduck/xgoduck_bridge/README.md`.

No autonomous navigation, obstacle sensing, lab map or XGO Isaac port is complete.
Do not describe the current simulation integration as a robot navigation system.

### Proposed milestone 4: show the XGO robot model in RViz

The next proposed learning milestone is an `xgoduck_description` package with
URDF/Xacro and XGO meshes. RViz should show the robot moving with the simulated
joint states, alongside its existing odometry and TF displays.

- Preserve the manufacturer's 14-actuator model and document the missing
  independent beak; do not invent an actuated joint or grasp capability.
- Establish one publisher per TF edge when introducing robot_state_publisher.
  Resolve how passive backlash is represented so effective joint measurements
  and the robot description reproduce the actual MuJoCo body poses.
- Keep simulator ownership of the odometry/body-motion transforms explicit and
  validate the description's articulated transforms against MuJoCo.
- Teach URDF links/joints, visual versus collision geometry, JointState,
  robot_state_publisher and RViz's RobotModel display.

Acceptance: RViz displays the complete modeled robot with no missing meshes or
TF errors; articulation follows measured joint states; walking and turning move
the displayed robot consistently with odometry; no duplicate TF publishers.

### Proposed milestone 5: obstacle world and simulated range sensing

Add a small lab-like MuJoCo scene with walls and simple obstacles, then simulated
range sensing and an explicit sensor frame. A simulated 2D LiDAR publishing
`sensor_msgs/msg/LaserScan` is a candidate starting point; this is not a decision
about which sensor to buy or mount on the physical robot.

- Use actual scene geometry for range measurements, with defined range limits,
  scan timing and mounting pose. Transform the sensor with the walking body;
  do not assume the robot stays level.
- Add suitable whole-body collision geometry before evaluating physical obstacle
  contact; the original foot-contact-only walking model is insufficient.
- Visualize scans with the robot in native RViz and teach message timestamps,
  sensor frames, TF alignment and basic ROS sensor QoS.
- Keep ground-truth odometry identified as an integration aid. Drive manually
  while checking sensing; autonomous obstacle avoidance is a later deliverable.

Acceptance: known obstacle distances agree with expected simulated ray
intersections within a defined tolerance; timestamps and TF are valid; scans
align with scene geometry while standing, walking and turning. A moving obstacle
can then verify that fresh observations update correctly.

These are proposed next milestone scopes, not completed implementations. After
them, add sensor-based odometry/localization, mapping and a first Nav2 goal,
accounting for poor spin tracking, body sway, footprint and stop latency. When
hardware is available, inventory board/runtime/sensors and validate the read-only
connection before supervised motion and interruption tests.

The broader [navigation roadmap](../navigation.md) describes sensors, transform
ownership, mapping, collision supervision and named lab destinations. Onboard
versus external navigation compute remains undecided; retain the vendor's
onboard balance/motor control while evaluating the upper layers.

## Entry points for the next session

- [Lesson 3](../ros_learn/ros2-milestone3.md) and
  [native GUI setup](../ros_learn/native-gui.md): current user workflow.
- `ros2_ws/src/xgoduck/xgoduck_sim/README.md`:
  interface and launch contract; `sim_node.py`, `frames.py` and
  `velocity_command.py` hold the core ROS behavior.
- `robots/xgoduck/scripts/xgoduck_simulation.py`: incremental physics/policy loop.
- `robots/xgoduck/scripts/run_ros2_sim.sh` and
  `robots/xgoduck/simulation/ros2/`: container and display launchers.
- Check `git status`, current container state and the user's current display
  context before editing or restarting anything. At handoff creation, the
  existing work was committed at `28e68d9` (`milestone3`) and the working tree
  was clean before this documentation addition. This handoff does not create a
  commit. Preserve later user changes.
