# Physical XGO Duck bridge

This package adapts the existing XGO Duck Arduino runtime's HTTP interface to
ROS 2. It starts in read-only mode. It never enables torque, changes calibration,
flashes firmware, or runs a policy on the PC.

The implementation was checked against runtime commit
[`6186a14`](https://github.com/LuwuDynamics/xgoduck_runtime_arduino/tree/6186a14d53d3c4631651c33c76942721df454c82).
The installed runtime on your robot must be identified separately. Compatibility
has not yet been verified on a physical robot.

## Discover the robot first

Identify the controller board and sensors, then use the existing runtime's
browser page to determine its address. For the inspected UNO Q runtime the page
is `http://ROBOT_IP:9527`. Do not install firmware merely to try this bridge.

From the repository root, this probe works without ROS or additional Python
packages; replace `ROBOT_IP` with the actual address:

```bash
PYTHONPATH="$PWD/ros2_ws/src/xgoduck/xgoduck_bridge" \
  python3 -m xgoduck_bridge.client http://ROBOT_IP:9527
```

The probe only reads `GET /api/status`. It prints runtime mode, detected servo
IDs, IMU readiness and battery information. Missing hardware information remains
unknown; a successful HTTP connection does not establish that walking works.

## Build and read status in ROS 2

Use an existing ROS 2 Jazzy installation on the lab PC for initial commissioning.
The robot continues to run its vendor runtime and does not need ROS installed.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select xgoduck_bridge
source install/setup.bash
ros2 run xgoduck_bridge xgoduck_bridge --ros-args \
  -p robot_url:=http://ROBOT_IP:9527
```

In another sourced terminal:

```bash
ros2 topic echo /xgoduck/runtime_status
ros2 topic echo /xgoduck/bridge_status
```

| Topic | Type | Meaning |
| --- | --- | --- |
| `xgoduck/runtime_status` | `std_msgs/msg/String` | Raw runtime JSON, published after a successful poll |
| `xgoduck/bridge_status` | `std_msgs/msg/String` | Connection state, motion setting, readiness, neutral requirement and reason for blocking |
| `xgoduck/cmd_vel` | `geometry_msgs/msg/Twist` | Optional physical travel command; ignored in read-only mode |

Polling is nominally 10 Hz. A failed poll produces a bridge diagnostic; previously
published runtime status is no longer current. These status topics are diagnostic
interfaces, not a replacement for timestamped sensor messages.

## Commission velocity forwarding

First confirm that the robot can stand, walk and stop through its vendor controls
in a supported, clear test area. Keep the vendor stop control available. Confirm
ordinary feet are fitted and roller mode is off. Use one control source at a time;
the bridge uses the runtime's existing `web` input channel and cannot distinguish
itself from another browser issuing commands on that channel.

Restart the bridge with motion forwarding explicitly enabled:

```bash
ros2 run xgoduck_bridge xgoduck_bridge --ros-args \
  -p robot_url:=http://ROBOT_IP:9527 -p enable_motion:=true
```

Enable ordinary walking through the vendor controls, then stop issuing browser,
gamepad or voice motion commands. The bridge requires `mode=policy`, active model
`xgoduck_walk.onnx`, the `web` input source, fresh feedback, enabled servos and
healthy runtime flags. `enable_motion` only permits forwarding; it does not arm
the robot. Parameters are read at startup; restart to change settings.

Send neutral first, then a brief low-speed command:

```bash
ros2 topic pub --once /xgoduck/cmd_vel geometry_msgs/msg/Twist '{}'
ros2 topic pub -r 10 --times 10 /xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.03}}'
ros2 topic pub --once /xgoduck/cmd_vel geometry_msgs/msg/Twist '{}'
```

Commands are limited to `|linear.x| <= 0.05 m/s`, `linear.y = 0` and
`|angular.z| <= 0.2 rad/s`; all other axes must be zero. Invalid values cancel
pending travel. Startup, a fault, invalid input or a command gap of 0.3 seconds
during travel requires a fresh neutral before subsequent travel. A healthy robot
can wait stationary after neutral before receiving travel. Commands are body-relative.

The bridge sends only `POST /api/command` with `{"twist": [vx, vy, wz]}`. A normal
stop requests zero travel while the onboard controller maintains balance.
Runtime responses marked `ignored` are treated as rejections.

The local timeout is checked on each poll cycle, not by a real-time watchdog.
If the PC or network disappears, zero commands cannot reach the robot. The
reviewed vendor runtime also expires manual input, but its actual stopping
behavior must be measured on the installed version before untethered operation.
This bridge is an initial commissioning adapter, not a collision avoidance or
emergency stop system. It publishes no inferred odometry, IMU messages or TF.

## Validation

Pure-Python tests run without a robot or ROS:

```bash
python3 -m unittest discover -s tests -p test_xgoduck_bridge.py -v
```

Run this command from the repository root. Physical acceptance still requires:
read-only status comparison with the vendor UI; supported neutral/forward/turn
and stop checks; publisher interruption; Wi-Fi interruption; and confirmation
that restoring connectivity does not resume old travel. Record actual stopping
time and distance. Do these checks before connecting a navigation controller.

See the [navigation roadmap](../../../../docs/xgoduck/navigation.md) for the
remaining sensor, localization and navigation work.
