# ROS 2 lesson 4: robot description and meshes in RViz

Milestone 4 adds the XGO Duck's visible geometry to RViz. MuJoCo still runs the
physics and walking policy. A new `xgoduck_description` package describes the
links and joints; the standard `robot_state_publisher` computes their transforms
from measured joint states.

The manufacturer model has **14 actuators and 15 rigid bodies**, including the
trunk. The physical robot's independent beak motor is absent from this model.
This milestone does not add beak motion or an object-grasping simulation.
The updated checkout also includes [lesson 5](ros2-milestone5.md): its virtual
LiDAR adds one fixed sensor link, obstacle geometry and range scan displays.

## 1. Rebuild and open the local desktop

On the lab machine, from a terminal on its graphical desktop, go to the repository
root. Build the updated simulation and desktop images:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh desktop-build
```

Building does not update an already running container. If `docker ps --filter
name=xgoduck-sim` shows the previous simulation, stop it before starting the new
one. Existing inspection shells will close:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
bash robots/xgoduck/scripts/run_ros2_sim.sh local-start
```

Skip `stop` if no simulation is running. RViz opens directly on the lab desktop;
VNC, a browser and SSH tunnels are unnecessary there. Remote Mac access remains
available through the [native GUI guide](native-gui.md).

Expect an **XGO robot** display alongside the floor grid, smaller TF axes and
cyan odometry arrows. The robot's shell uses a neutral material because STL
contains geometry, not the manufacturer's complete color/texture appearance.

## 2. Understand the new data path

```text
MuJoCo + walking policy
  ├─ measured joint_states ───────────────┐
  ├─ /clock                              v
  ├─ ground-truth odom          robot_state_publisher <─ URDF
  └─ base-motion TF                      ├─ articulated TF
                                         └─ robot_description
                 TF + robot_description + installed meshes
                                      |
                                      v
                                    RViz
```

The URDF answers **what is connected to what?** Joint states answer **what are
the current joint angles?** TF answers **where are the links at this instant?**
RViz's RobotModel display loads the geometry and positions it using TF. RViz
does not simulate contacts or move the robot just because it has loaded a URDF.

In another host terminal, enter the container:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

Run all following `ros2` commands in that container shell:

```bash
ros2 node list
ros2 node info /sim/xgoduck/robot_state_publisher
ros2 topic info /sim/xgoduck/joint_states --verbose
ros2 topic info /sim/xgoduck/robot_description --verbose
```

The new node consumes `/sim/xgoduck/joint_states`. It receives the URDF through
its `robot_description` parameter and republishes it on the description topic.
That topic uses **transient-local durability**, which lets a newly opened RViz
receive the description even though the publisher started earlier. Joint states
and moving transforms continue to arrive as live streams.

See the [Jazzy robot_state_publisher interface](https://raw.githubusercontent.com/ros/robot_state_publisher/jazzy/README.md)
for the upstream parameter and topic contracts.

## 3. Read a link and a joint

Open `ros2_ws/src/xgoduck/xgoduck_description/urdf/xgoduck.urdf` in your editor.
It is ordinary URDF XML, generated from the pinned XGO MJCF. For example:

```xml
<link name="left_hip_yaw_link">
  <!-- visual origin, STL geometry and material -->
</link>
<joint name="left_hip_yaw" type="revolute">
  <parent link="base_link" />
  <child link="left_hip_yaw_link" />
  <!-- joint origin, axis and visualization limit fields -->
</joint>
```

A link represents a rigid body. A joint connects a parent and child link.
The joint's `origin` gives the zero-angle mounting transform; its `axis` gives
the rotation axis in the joint frame. JointState names match URDF joint names.
Angles are radians and mesh coordinates are metres.

URDF names such as `base_link` have no robot prefix. The publisher's
`frame_prefix` parameter adds `xgoduck/` to TF frames. RViz's RobotModel has
**TF Prefix: xgoduck**, so its unprefixed link names resolve to those frames.
This frame prefix is separate from the `/sim/xgoduck` node/topic namespace.

Mesh URIs look like `package://xgoduck_description/meshes/trunk_base.stl`.
ROS package discovery resolves them in the installed description package.
The 15 files are copied from verified local upstream inputs during the build;
they are not new STL copies committed into the package source.

## 4. Why 14 effective joints represent 28 MuJoCo hinges

Each driven joint in this MJCF has a motor hinge and a passive backlash hinge.
The pair shares the same rotation axis and origin. Its output angle is:

```text
effective output angle = motor angle + passive backlash angle
```

The simulator already publishes that effective angle in JointState. The URDF
uses one revolute joint for each pair. Adding another passive joint in this URDF
while feeding it the same effective angle would count the backlash incorrectly.

This reduction is valid for the reviewed model's coincident coaxial hinges.
Tests compare every link and original STL placement against independently
compiled MuJoCo poses, including nonzero backlash and tilted base orientations.
The converter refuses changes that violate its supported joint assumptions.

The URDF is for visualization and kinematics. It has no inertia, transmission or
controller configuration. Its required effort/velocity limit fields are zero
placeholders, not physical limits for a controller. Physics and actuator limits
remain in MuJoCo and the vendor runtime.

## 5. Inspect TF ownership

The tree from lesson 3 stays the same, but its publishers now have separate roles:

| Publisher | Owned edges |
| --- | --- |
| `/sim/xgoduck/mujoco_sim` | `xgoduck/odom → xgoduck/base_footprint → xgoduck/base_link` |
| `/sim/xgoduck/robot_state_publisher` | The 14 articulated edges below `xgoduck/base_link` |

```bash
ros2 topic info /tf --verbose
ros2 param get /sim/xgoduck/mujoco_sim publish_articulated_tf
ros2 param get /sim/xgoduck/robot_state_publisher frame_prefix
ros2 run tf2_ros tf2_echo xgoduck/base_link xgoduck/left_ankle_link \
  --ros-args -p use_sim_time:=true
```

Expect two TF publishers, `publish_articulated_tf` false, and prefix `xgoduck/`.
Two publishers are correct because they own different child frames. The launch
file disables the simulator's articulated TF output to prevent duplicate owners.
Launching the simulation executable alone retains its legacy full-TF mode;
use the launch file for the complete description setup.

The original 16 edges are dynamic. With lesson 5 installed, a fixed
`base_link → lidar_link` mount is also published on `/tf_static`; it adds no motor.

## 6. Move and inspect the actual model

In RViz, select **Move Camera**, drag to orbit and scroll to zoom. Toggle
**XGO frames** to see the robot with or without axes. Expand **XGO robot** and
its link list to inspect visibility and status.

In the container shell, request a gentle arc:

```bash
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.2}}'
```

The body and legs should move together, while odometry follows actual MuJoCo
travel. Press Ctrl+C in the publishing terminal. The existing timeout requests
zero travel while the policy keeps balancing. Joint motion can therefore
continue after a zero command.

Do not start a joint_state_publisher GUI beside the simulator: it would introduce
another source of joint angles. Joint sliders are useful for a separate static
description demo, not as a replacement for measured simulation feedback here.

Try disabling **Visual Enabled** and enabling **Collision Enabled** on RobotModel.
The original lesson 4 description had only foot collision meshes. Lesson 5
adds collision meshes for all robot bodies and enables obstacle contacts in
the lab scene. RViz toggles do not alter MuJoCo's contact filtering.

## 7. Validate the result

From a host repository terminal, while native mode is running:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-description
```

This read-only ROS check sends no motion commands. It resolves all 15 installed
mesh files, receives the latched description, compares 50 measured-joint samples
with timestamped TF, and checks the owner of every child frame. Expect
`"passed": true` and an empty `duplicate_tf_children` list. A passed mesh-path
check alone does not prove GPU rendering; also inspect the RobotModel in RViz.

For an independent MuJoCo comparison from the host:

```bash
work/xgoduck/env/bin/python -m unittest discover -s tests \
  -p test_xgoduck_description.py -v
```

The existing `check-frames` integration test now checks the combined TF stream
from both nodes while walking and turning. It still requires optional browser
`start` mode for its HTTP ground-truth oracle, so do not run it in native mode.

If meshes are missing, check the package prefix and rebuild/restart the container.
If the model has TF errors, check its TF Prefix and the description publisher's
node info. Reopening RViz cannot update packages baked into an old container.

## Implementation entry points and next milestone

- `xgoduck_description/urdf/xgoduck.urdf`: readable links, joints and mesh URIs.
- `xgoduck_description/scripts/generate_description.py`: verified MJCF conversion.
- `xgoduck_sim/launch/mujoco_sim.launch.py`: supplies the description and splits TF ownership.
- `xgoduck_sim/rviz/frames.rviz`: RobotModel and description-topic QoS.
- `xgoduck_sim/xgoduck_sim/validate_description.py`: native-mode ROS check.

Those package paths are under `ros2_ws/src/xgoduck/`. The model remains 14-joint;
no independent beak, hardware odometry or autonomous navigation is added by this
description work. Continue with [milestone 5](ros2-milestone5.md) for the obstacle
world and simulated range sensing, then later localization, mapping and Nav2.
