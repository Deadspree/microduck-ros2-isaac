# ROS 2 lesson 3: odometry, TF and coordinate frames

For native ROS windows, start with the [local lab-desktop setup](native-gui.md#on-the-lab-machine-open-rviz-directly).
It opens RViz directly on the lab machine without VNC. The same guide also covers
remote Mac access through the jump server.
It is the preferred interface; the browser instructions below remain optional.

Milestone 3 gives ROS a description of where the simulated robot is and how its
body and joints are oriented. You can inspect it from the SSH terminal and from
the browser's new **Odometry and frames** panel.

The existing commands, policy, camera and timeout remain available. The node is
still `/sim/xgoduck/mujoco_sim`. It now publishes:

| Topic | Message | Purpose |
| --- | --- | --- |
| `/sim/xgoduck/odom` | `nav_msgs/msg/Odometry` | Planar position, orientation and measured velocity |
| `/tf` | `tf2_msgs/msg/TFMessage` | Relationships between the robot's coordinate frames |

These outputs use MuJoCo ground truth. We are validating ROS integration before
adding a noisy, sensor-based pose estimator. This does not establish odometry
for the physical robot.

## 1. Open the updated simulation

On the lab machine, run this in a graphical desktop terminal from the repository:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh local-start
```

If a previous `xgoduck-sim` container is running, stop it with the helper's `stop`
command first. If local mode is already running, continue with the inspection
shell below. For remote access, use the [Mac desktop guide](native-gui.md).

<details>
<summary>Optional older browser workflow</summary>

Use the [jump-server connection and browser tunnel from lesson 1](ros2-milestone1.md).
If the updated container is already running, open `http://localhost:8765` in your
local browser and refresh the page. The new frame panel sits below the camera.

Otherwise, from the lab repository, build the image:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh build
```

Check `docker ps --filter name=xgoduck-sim`. If a previous container is running,
stop it before starting the new one; its inspection shells will close:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

Start the simulation and leave the terminal open:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh start
```

</details>

Enter an inspection shell from another lab-machine terminal in the repository:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

All `ros2` commands below run inside that container shell.

## 2. Separate the message from the coordinate frame

A position needs a reference: 0.2 m forward from which origin, along which axis?
A **coordinate frame** provides that origin and those axes. TF carries the
translation and rotation relating one frame to another.

Odometry is a measurement message containing pose and velocity. TF is a tree of
relationships that other components can compose. They carry related information
for different consumers; publishing one does not automatically publish the other.

Our tree is:

```text
xgoduck/odom
  └─ xgoduck/base_footprint
      └─ xgoduck/base_link
          ├─ xgoduck/left_hip_yaw_link → ... → xgoduck/left_ankle_link
          ├─ xgoduck/neck_pitch_link → ... → xgoduck/head_roll_link
          └─ xgoduck/right_hip_yaw_link → ... → xgoduck/right_ankle_link
```

| Frame | Meaning |
| --- | --- |
| `xgoduck/odom` | A fixed reference aligned with the simulated world and its floor |
| `xgoduck/base_footprint` | The trunk origin projected onto the floor, with yaw but no roll or pitch |
| `xgoduck/base_link` | The actual trunk origin, including height, roll and pitch |
| Joint `_link` frames | The 14 articulated body frames from the XGO model |

The footprint is a planar reference, not a foot-contact point or support-centroid
estimate. A walking body rocks while its navigation reference remains level.
`odom → base_footprint` describes planar travel; `base_footprint → base_link`
describes body height and tilt.

Frame IDs are separate from node/topic namespaces: `/sim/xgoduck/odom` is a topic,
while `xgoduck/odom` is a frame ID inside its messages. Frame IDs have no leading
slash. The read-only startup parameter `frame_prefix` defaults to `xgoduck`.

## 3. Read an odometry message

```bash
ros2 node info /sim/xgoduck/mujoco_sim
ros2 topic echo /sim/xgoduck/odom --once
ros2 interface show nav_msgs/msg/Odometry
```

Read these fields together:

- `header.stamp`: the simulation instant described by the sample;
- `header.frame_id`: `xgoduck/odom`, the reference for the pose;
- `child_frame_id`: `xgoduck/base_footprint`, the moving frame;
- `pose.pose`: the footprint's X/Y position and yaw quaternion;
- `twist.twist`: measured velocity expressed along the footprint's axes.

The [Odometry message contract](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/nav_msgs/msg/Odometry.msg)
specifies a parent-frame pose and a child-frame twist. When the robot turns,
forward velocity is therefore not generally the same as world-X velocity.
Positions are metres, linear velocities metres per second, and angular velocities
radians per second. ROS quaternions are ordered X/Y/Z/W. The browser displays yaw
in degrees for readability.

The footprint pose has Z = 0 and no roll/pitch. Its twist has planar X/Y velocity
and yaw rate. Vertical body motion and body tilt are represented by TF instead.
Covariance arrays are zero because this source is ideal simulator truth; a
physical estimator needs uncertainty appropriate to its measurements.

This odometry comes from actual simulated state, not integration of `cmd_vel`.
A zero request can still have small measured motion as the policy balances.

## 4. Ask TF2 to compose a transform

```bash
ros2 run tf2_ros tf2_echo xgoduck/odom xgoduck/base_link \
  --ros-args -p use_sim_time:=true
```

The output gives `base_link`'s position and orientation relative to `odom`. TF2
combines the footprint and body transforms to obtain it. Stop with Ctrl+C.

Now inspect the body relative to the footprint:

```bash
ros2 run tf2_ros tf2_echo xgoduck/base_footprint xgoduck/base_link \
  --ros-args -p use_sim_time:=true
```

Expect positive body height, approximately zero X/Y translation, and small
walking/balancing rotations. Stop with Ctrl+C. Finally, request the head pose:

```bash
ros2 run tf2_ros tf2_echo xgoduck/odom xgoduck/head_roll_link \
  --ros-args -p use_sim_time:=true
```

There is no direct `odom → head_roll_link` message. TF2 follows the connected
chain through the base and neck. This is why a coherent frame tree matters for
future moving-head sensors. No sensor calibration or beak articulation is added
by these body frames.

The frame conventions follow the tree structure in
[REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst).
Each child has one parent and one TF owner. The original milestone 3 simulation
published all 16 transforms directly. With [lesson 4](ros2-milestone4.md)
installed, the launch file assigns the two base transforms to the simulator and
the 14 articulated transforms to robot_state_publisher using an XGO URDF and
measured joint states. The tree and ground-truth validation remain the same;
do not start another publisher for those same child frames.

## 5. Watch frames while moving

In native RViz, enable **XGO frames** and **Ground truth planar odometry** in the
Displays panel. The fixed frame should be `xgoduck/odom`. Select **Move Camera**
in the toolbar, then left-drag to orbit and scroll to zoom. Expand **XGO frames**
to enable frame names if useful. The axes describe body/link orientation; the
cyan arrows show odometry history. The updated configuration also includes the
**XGO robot** mesh display introduced in [lesson 4](ros2-milestone4.md).

<details>
<summary>Optional browser frame/path view</summary>

In the browser, turn **Follow robot** off to keep the odometry origin centred.
The top-down plot shows a recent path, link origins and coloured axes: X red,
Y green, Z blue. Height is projected out of this view. Enable **Frame names**,
adjust **Zoom**, or use **Clear trail** to begin another observation.

Open the expandable **Published TF tree** to inspect the parent/child pairs.
The plot composes the same transform snapshots the node publishes, delivered over
HTTP. The browser is not a ROS subscriber or RViz; the live checker below verifies
the ROS transport and TF2 composition independently.

</details>

Stop `tf2_echo` if it occupies your command shell, then try a forward arc:

```bash
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.2}}'
```

Predict which relationships should change:

1. `odom → base_footprint`: planar position and heading change.
2. `base_footprint → base_link`: height and tilt continue to move with the gait.
3. Parent/child links: joint motion changes the articulated frames.

Compare the camera, path and frames, then press Ctrl+C to stop the publisher.
The command watchdog requests zero travel while odometry and TF keep updating.
You can inspect a live pose field from another container shell with:

```bash
ros2 topic echo /sim/xgoduck/odom --field pose.pose.position
```

All odometry, TF, joint states and `/clock` samples use the same simulation
timestamps. Consumers such as TF2 should use simulation time as well. Steady
time still drives the command timeout. Restarting the simulator resets its time
and trajectory; restart CLI observers if they retain old data.

## 6. Run the live frame check

This checker uses HTTP simulator truth as an independent reference and applies
to optional browser mode. In native mode, use the ROS/TF2 inspection commands and
RViz display statuses above; the browser server is disabled there.

Stop your motion publishers. From the lab repository, outside the container shell:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-frames
```

The validator commands forward travel and an arc, then zero travel. It receives
real ROS odometry, joint-state, clock and TF messages. For aligned timestamps, it
asks TF2 to compose the pose of every model body and compares each result with
MuJoCo ground truth. It also checks planar odometry, velocity frame conventions,
the connected tree, matching timestamps and one TF publisher. It leaves zero
travel requested and prints a JSON report containing `"passed": true`.

The older checks remain available as `check` and `check-motion`. Run the motion
validators one at a time because each creates its own command publisher.

## 7. Optional RViz configuration

`xgoduck_sim/rviz/frames.rviz` is installed with the package. It displays a floor
grid, TF axes and odometry arrows with fixed frame `xgoduck/odom`. Lesson 4 adds
the mesh-based RobotModel to that same configuration.

In a desktop ROS environment with RViz installed and access to this simulation's
ROS graph, the configuration can be opened with:

```bash
rviz2 -d "$(ros2 pkg prefix xgoduck_sim)/share/xgoduck_sim/rviz/frames.rviz" \
  --ros-args -p use_sim_time:=true
```

The desktop image installs RViz and rqt. `local-start` opens their windows on the
lab desktop directly; `desktop-start` is the separate remote VNC option for Mac
access through the jump server. Follow the [native GUI guide](native-gui.md).
The original headless image retains the browser workflow for optional testing.

## Read the implementation

- `robots/xgoduck/scripts/xgoduck_simulation.py`: obtains actual body poses and
  trunk-origin velocities from MuJoCo, including the passive backlash motion.
- `xgoduck_sim/frames.py`: converts that truth into planar odometry and relative
  parent/child poses. This code is independent of ROS and has kinematic tests.
- `xgoduck_sim/sim_node.py`: creates `Odometry` messages and sends the transforms
  with `TransformBroadcaster`, using the same stamp as joint states and `/clock`.
- `xgoduck_sim/validate_frames.py`: checks the streams through ROS and TF2 while
  the simulated robot moves.

The `xgoduck_sim/` Python paths are inside `ros2_ws/src/xgoduck/xgoduck_sim/`.
This milestone establishes a usable local coordinate system. Lesson 5 now adds
simulated obstacle observations. Mapping, sensor-based localization and
autonomous navigation still need their own implementation and validation.
