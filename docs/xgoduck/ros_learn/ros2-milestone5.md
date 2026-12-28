# ROS 2 lesson 5: obstacles, simulated LiDAR and sensor frames

Milestone 5 adds a small lab-like world and a simulated 2D range scanner.
Native RViz displays the robot, the world geometry and measured scan points.
You still drive with `cmd_vel`: automatic stopping for obstacles, mapping and
Nav2 are later work.

The scanner is an **ideal virtual sensor**, not a claim about hardware installed
on your XGO. Its mount has no mass or payload effect. No sensor purchase or
physical mounting choice is implied.

## 1. Build and open the lab scene

From a graphical terminal on the lab machine, in the repository root:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh desktop-build
```

If the old container is running, stop it before opening the updated one:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
bash robots/xgoduck/scripts/run_ros2_sim.sh local-start
```

Skip `stop` when no container is running. If the updated lab scene is already
running, continue without rebuilding or restarting. Local mode opens RViz on
the lab display directly; no VNC or browser is needed.

RViz now starts with a wider view. Expect:

- **XGO robot**: the articulated robot and a small cyan virtual scanner above it.
- **Lab geometry truth**: four translucent walls, a tall box, a low box and a
  moving red box. These are simulator-truth debugging markers, not a built map.
- **Simulated lidar**: bright scan points where rays intersect the scene.
- The existing TF axes, floor grid and odometry trail.

Use Move Camera to orbit and scroll to zoom. You can hide the world markers to
look only at what the sensor actually observes.

## 2. Inspect the new topics

In another host repository terminal:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

Run `ros2` commands inside that container shell:

```bash
ros2 node info /sim/xgoduck/mujoco_sim
ros2 topic info /sim/xgoduck/scan --verbose
ros2 interface show sensor_msgs/msg/LaserScan
ros2 topic echo /sim/xgoduck/scan --once --qos-reliability best_effort
```

The simulator publishes these additional topics:

| Topic | Type | Purpose |
| --- | --- | --- |
| `/sim/xgoduck/scan` | `sensor_msgs/msg/LaserScan` | Range measurements in the scanner's frame |
| `/sim/xgoduck/scene` | `visualization_msgs/msg/MarkerArray` | Actual simulated box poses/sizes for visualization and checking |

The scan uses sensor-data QoS: best effort, volatile durability and a short
queue. A viewer should prefer fresh scans over waiting for retransmission of
old ones. A reliable subscriber cannot connect to a best-effort publisher;
the RViz configuration already selects Best Effort.

The scene markers use reliable, transient-local delivery. A late RViz can
receive the latest marker array. Markers also update as the red box moves.
Neither topic commands the robot.

## 3. Read a LaserScan message

| Field | Meaning in this simulation |
| --- | --- |
| `header.stamp` | Simulation time of the instantaneous ray acquisition |
| `header.frame_id` | `xgoduck/lidar_link` |
| `angle_min` | Approximately −π radians |
| `angle_increment` | 1° in radians |
| `angle_max` | Approximately +179°; the first direction is not duplicated |
| `ranges` | 360 distances in metres, ordered by angle |
| `range_min`, `range_max` | 0.05 m and 6 m |
| `scan_time` | 0.1 simulation seconds between scans |
| `time_increment` | Zero: all rays are acquired from the same state |
| `intensities` | Empty: no intensity model is provided |

Zero angle points along the sensor's +X axis; positive angles turn toward +Y
around +Z. See the [Jazzy LaserScan definition](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/LaserScan.msg).

An index around 180 is forward because the array starts at −π. `+inf` means
there was no return within range. `-inf` means the nearest intersection was
closer than the minimum measurable distance. These are not finite distance
measurements; consumers must handle them deliberately.

This is a snapshot scanner, without a rotating-beam delay, noise, intensity,
glass/material response or packet-loss simulation. `time_increment` is zero
instead of pretending the beams were acquired over 0.1 seconds. Actual wall-time
publication frequency depends on the simulation's real-time factor.

## 4. Understand the sensor frame

The sensor is rigidly attached 0.22 m above `base_link`, aligned with its axes:

```text
xgoduck/odom
  -> xgoduck/base_footprint
    -> xgoduck/base_link
      -> xgoduck/lidar_link       fixed mount
      -> articulated leg/head chains
```

There are still **14 actuated joints and 15 physical-model rigid bodies**.
The URDF now has one additional virtual sensor link and one fixed joint:
16 links and 15 joints total. The fixed joint is not another motor or beak joint.

```bash
ros2 run tf2_ros tf2_echo xgoduck/base_link xgoduck/lidar_link
ros2 topic echo /tf_static --once --qos-durability transient_local
```

The mounting transform should remain `[0, 0, 0.22]` with identity rotation.
robot_state_publisher owns it on `/tf_static`. It continues to own the 14 moving
joint transforms on `/tf`, while the simulator owns the two base-motion edges.
That gives 18 frames and 17 edges: 16 dynamic edges plus one static edge.

The mount is constant relative to the body, but the body's orientation changes.
The sensor therefore pitches and rolls in the world while walking. Its scan
plane is **not kept artificially horizontal**. Downward rays can hit the floor;
upward rays may pass above an obstacle.

TF lets RViz transform each sensor-frame point into `xgoduck/odom` using the
pose at the scan's timestamp. Using only the robot's latest pose, or ignoring
body tilt, would misplace the returns.

## 5. Inspect the world and its limitations

The scene is defined in `robots/xgoduck/simulation/mujoco/lab_scene.json`.
Box dimensions are full lengths in metres; the MuJoCo builder converts them to
half-sizes. The same file defines the sensor mount and scan settings.

At the initial, level robot pose, the inner wall surfaces lie approximately
1.95 m ahead/behind and 1.45 m to either side. Standing balance shifts and tilts
the body, so live values do not remain exactly those numbers.

The red box follows a prescribed sideways sinusoid. It is a kinematic obstacle,
not a person model, tracker or avoidance controller. The low green box is only
10 cm tall. At the level initial pose, the scan plane passes above it and it is
invisible to this scanner even though the world marker shows it.

This is why a single 2D laser plane does not cover every obstacle. Body motion
also changes coverage. Mounting, sensing coverage and actual payload effects
must be evaluated before choosing hardware.

The ray caster includes environment geometry and the floor, and excludes robot
geometry using explicit MuJoCo groups. This ideal self-filter omits self-occlusion;
a physical scanner and filtering pipeline require separate validation.

## 6. Walk while watching the scan

Inside the container, request a gentle arc:

```bash
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.2}}'
```

Watch the robot move and scan points stay on the visible obstacle surfaces.
Press Ctrl+C to stop publishing. The command timeout requests zero travel;
balance and scan updates continue. The red obstacle moves even when the robot
stands still.

Stop before reaching an obstacle. There is **no automatic obstacle stop** in
this milestone. Whole-body obstacle contacts are now enabled, so driving into
objects can disturb balance and trigger the existing fall/freeze behavior.

All 15 robot bodies have obstacle collision meshes. MuJoCo uses convex mesh
collision approximations. Contact masks retain the existing foot/floor contacts
and allow body/obstacle contacts without introducing robot self-collisions.
The virtual scanner has no collider. RViz's Collision Enabled toggle visualizes
the robot's collision meshes; it does not change MuJoCo's contact filters.

The original `XgoSimulation()` Python default remains `flat` for earlier
physics regressions. The ROS launch defaults to `scene:=lab`; `scene:=flat`
selects the original empty-floor world when launching manually.

## 7. Validate sensing through ROS

From a host repository terminal, with the updated lab scene running:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-scan
```

The default check is read-only. It compares at least 30 scans with an independent
analytic ray/box/floor calculation, using actual ROS scene markers and TF at the
scan timestamp. It also checks matching clock/joint/odometry samples, sensor QoS,
scan timing, installed sensor TF and movement of the red box. It works in native
mode without HTTP. Expect `"passed": true`.

To run a bounded forward/arc/stop trial while checking scans:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-scan --drive
```

This option **moves the simulated robot**. Stop other velocity publishers first.
Run it from a fresh lab scene: repeated trials accumulate travel rather than
resetting the robot, so restart the simulation before another drive trial.
It starts with zero travel, drives forward, follows an arc and then requests
zero travel. The check requires measured displacement and settling after stop.
The 0.2 mm range tolerance accommodates ROS float32 scan fields; it measures
simulation/interface consistency, not real sensor accuracy.

The description check now also verifies the fixed sensor transform:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-description
```

Host-side physics checks are:

```bash
work/xgoduck/env/bin/python -m unittest discover -s tests \
  -p test_xgoduck_lidar.py -v
```

They cover known wall ranges, tilted poses, moving obstacles, minimum-range/no-hit
behavior, actual torso/obstacle contact, unchanged robot mass/DOFs and walking.

## Source entry points and next work

- `robots/xgoduck/simulation/mujoco/lab_scene.json`: world and virtual sensor settings.
- `robots/xgoduck/scripts/xgoduck_scene.py`: contacts, obstacle motion and MuJoCo rays.
- `robots/xgoduck/scripts/xgoduck_simulation.py`: physics stepping and world snapshots.
- `ros2_ws/src/xgoduck/xgoduck_sim/xgoduck_sim/sim_node.py`: LaserScan and scene publishers.
- `xgoduck_sim/range_geometry.py` and `validate_scan.py`: independent analytic ROS check.
- `xgoduck_description/urdf/xgoduck.urdf`: fixed virtual sensor link and body geometry.

The abbreviated package paths above are under `ros2_ws/src/xgoduck/`.
Ground-truth odometry is still an integration aid. Sensor-based pose estimation,
mapping, automatic collision supervision and Nav2 remain future work.
