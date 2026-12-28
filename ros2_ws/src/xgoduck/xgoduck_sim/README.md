# XGO Duck ROS 2 simulation

The simulator runs the pinned XGO walking policy in CPU MuJoCo, publishes
`sensor_msgs/msg/JointState` on `/sim/xgoduck/joint_states` at a target 50 Hz,
and publishes matching simulation time on `/clock` (best effort, depth 1).
Software rendering provides an 800×600 JPEG browser camera at a target 10 Hz.
Actual rates depend on CPU speed; physics time advances 20 ms per control tick.

Subscribe to `geometry_msgs/msg/Twist` on `/sim/xgoduck/cmd_vel`. Forward requests
are limited to 0–0.1 m/s and yaw to ±0.3 rad/s; other axes and negative forward
requests are rejected with zero travel. All six components must be finite. The
latest waiting command is kept with reliable/volatile/depth-1 QoS. After one
simulated second of startup balance, fresh commands may drive the policy.

`command_timeout_s` defaults to 0.5 and is a read-only startup parameter. The
watchdog measures steady-clock time since receipt and requests zero travel on
expiry. It is checked each control tick and does not provide a hard deadline
while the process is stalled. Balance continues at zero travel. A fall freezes
physics until restart.

`nav_msgs/msg/Odometry` on `/sim/xgoduck/odom` reports ideal MuJoCo ground truth:
pose in `xgoduck/odom`, child `xgoduck/base_footprint`, twist in that child frame,
and zero covariance. It does not integrate the requested command. `/tf` carries
`odom → base_footprint → base_link` and 14 articulated-body transforms, all with
the same simulation stamp as joint states and `/clock`. The read-only startup
parameter `frame_prefix` defaults to `xgoduck`. The single simulator node owns
these transforms; no robot_state_publisher or XGO URDF is used.

The footprint is the floor projection of the trunk origin with yaw only. The
base link preserves full body height and attitude. Link frames are named after
their policy joint with suffix `_link`. Their actual MJCF poses include backlash.
There is no hardware transport or sensor-based pose estimator.
Joint positions and velocities are motor plus passive-backlash
values in policy order. Effort is omitted. The model has 14 actuators and no
independent beak. A detected fall freezes physics and is shown in the viewer.

See the [guided SSH lesson](../../../../../docs/xgoduck/ros_learn/ros2-milestone1.md)
for observation and the [velocity lesson](../../../../../docs/xgoduck/ros_learn/ros2-milestone2.md)
for commands, timeout experiments and motion validation. The
[frame lesson](../../../../../docs/xgoduck/ros_learn/ros2-milestone3.md) explains
odometry, TF2 and the browser path/frame panel. Use the checked-in container
for ROS Jazzy / Python 3.12; the host Python 3.14 environment is independent.

For a native Jazzy installation with the simulation dependencies available to
the same Python interpreter used to build the package:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select xgoduck_sim
source install/setup.bash
ros2 launch xgoduck_sim mujoco_sim.launch.py repo_root:=/absolute/path/to/repository
```

The node is `/sim/xgoduck/mujoco_sim`. `ros2 run xgoduck_sim validate_sim` checks
live observations and the camera; `ros2 run xgoduck_sim validate_velocity` checks
forward travel, explicit stopping, a forward arc, publisher-loss stopping, bounds
and unsupported axes. `ros2 run xgoduck_sim validate_frames` compares real ROS
odometry and TF2-composed body poses with MuJoCo truth while walking and turning.
Run validators one at a time in the simulation's ROS domain with no other command
publisher. HTTP body pose/speed provide a test reference; the browser uses
HTTP snapshots of the published odometry/TF payloads, not a ROS subscription.
`rviz/frames.rviz` supplies a desktop TF/odometry view; RViz is optional and is not
installed in the headless image.

`repo_root` locates the existing XGO scripts and verified, locally downloaded
upstream sources. Those assets remain separate from the installed ROS package.
The browser serves only its page, state and camera; it does not serve repository
files. HTTP handlers do not touch MuJoCo: rendering and physics stay on the ROS
executor thread. The timer uses a steady clock so publishing `/clock` cannot
deadlock its own physics driver. All outgoing stamps come directly from MuJoCo.
