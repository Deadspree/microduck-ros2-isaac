# XGO Duck: physical connection and lab navigation

The target is a physical XGO Duck that travels between named lab locations and
responds to obstacles and people. The first implementation milestone is a ROS 2
connection to the existing robot runtime. The installed firmware and sensors
need a complete inventory. The user has confirmed reliable walking
through the vendor controls, and read-only HTTP/ROS status is now connected.

## Execution plan with the installed ToF sensor

The current priority is physical room mapping and autonomous exploration with
moving-obstacle avoidance. Further ROS lessons, audio interaction and cosmetic
simulation work are outside the immediate path to that goal.

The dedicated `/api/tof/status` endpoint now confirms fresh 8×8 data at a
configured 5 Hz, consistent with the vendor's VL53L5CX documentation. The separate
forward-avoidance summary is disabled; it must not be mistaken for raw sensor
availability. An initial stale cached frame was observed before fresh samples.
A USB webcam and IMU are available, but calibrated camera
frames and physical odometry have not been integrated. Network status requests
failed eight of 30 times at the motion adapter's 0.15-second timeout; on-robot
loopback requests passed 20/20. These are the starting constraints, not completed
navigation capabilities.
The [real ToF ROS interface](tof-sensor.md) now transports the grid, per-zone
validity and quality/timing diagnostics, with a native image viewer. Physical
distance accuracy, mounting geometry and acquisition-clock alignment are still
unvalidated.

### Sensor feasibility comes first

Use the existing 8×8 acquisition API and validate field of view, useful range,
actual update rate, mounting orientation and invalid/stale reading behavior.
The multizone ToF is not equivalent to the simulated 360-degree scanner; its
mapping/localization capability still needs measurement. Do not invent unobserved
free space or convert a few ranges into a fictitious full scan.

Mapping also needs measured motion. Evaluate the existing camera and IMU as
pose-estimation inputs alongside ToF, with calibrated sensor/body transforms and
timestamps. Their availability does not guarantee usable metric odometry.
If the installed sensing cannot meet coverage or localization requirements,
identify the measured shortfall before choosing additional hardware.

### Delivery order and acceptance checks

| Step | Concrete work | Evidence required to proceed |
| --- | --- | --- |
| 1. Integrate and validate real ToF | Use the confirmed raw API; publish timestamped zones/ranges with validity; reject stale cached frames; display actual readings in RViz | Known wall/box distances are plausible; stale/invalid data are distinguishable; field of view and low-object blind spots measured |
| 2. Commission physical motion and stopping | Resolve command-path latency or evaluate a robot-local bridge/guard; test short neutral/forward/turn/stop commands; stop on stale commands/sensing and faults | Measured travel, turning and stop distances; publisher/network loss cannot keep old travel active; ordinary balance remains onboard |
| 3. Establish pose and sensor geometry | Calibrate camera/ToF/IMU/body frames and timing; select and validate a measured odometry source; compensate walking/head motion | During a marked walking loop, fixed surfaces remain stationary in the reconstructed world; drift and uncertainty fit intended clearance |
| 4. Build the first room map under supervision | Record sensor/pose bags during a slow manually guided room survey; select a mapper compatible with actual data; close a loop and save the map | Coherent walls, approximately correct dimensions, repeatable localization and no reliance on requested-velocity integration |
| 5. Handle moving obstacles locally | Maintain fresh local obstacle observations with marking/clearing; add stop/slow zones and stale-sensor handling; test a moving box before controlled pedestrian crossings | Stop/wait when blocked; resume or replan when clear; moving objects do not remain permanent map obstacles; behavior is limited to validated sensing coverage |
| 6. Navigate to chosen goals | Configure Nav2 for measured gait, swept footprint and sensing limits; disable unvalidated backup/spin/sideways recoveries | Repeated point-to-point travel and cancellation work; blockage, lost localization and sensor loss produce deliberate hold behavior |
| 7. Explore and map autonomously | Add reachable-frontier selection on top of validated SLAM/navigation; observe unknown areas before entering; save the resulting room map | Duck selects its next viewpoints without joystick steering, handles blocked routes, and stops or waits for moving obstacles within validated coverage |

Steps 1 and communication diagnostics can progress in parallel. Basic local stop
behavior precedes mapping drives. The first manually guided map is an integration
checkpoint; autonomous map-building remains the final deliverable in step 7.

Keep fast obstacle-stop and stale-command enforcement on the robot where feasible,
so a delayed lab network cannot be the only stop path. Mapping and global planning
can initially run on the lab PC if latency and data throughput permit. Measure
CPU/memory effects before adding onboard processes beside the balance runtime.

People can initially be handled geometrically as moving obstacles. Camera-based
person classification is optional for that first behavior. Limited forward ToF
coverage cannot guarantee detection of someone approaching from the side/rear;
movement permissions and any required sensing changes must reflect those gaps.

**Immediate task:** use the live ToF ROS display to validate orientation and
near/far accuracy, then establish calibrated geometry and acquisition timing.
In parallel, isolate the network delay and choose a command
supervision arrangement that can pass interruption tests. Do not enable autonomous
exploration before these sensing, pose and stopping checks have passed.

## Current implementation

The [XGO CPU walking baseline](simulation.md) now provides hardware-free
standing, walking, stopping and turning trials, with pinned XGO mechanics and
released XGO weights. Turn-in-place tracking remains a known limitation.

[ROS 2 lesson 1](ros_learn/ros2-milestone1.md) adds a standing simulation node, measured
simulated joint states, a simulation clock and a live browser camera over SSH.
It runs in an isolated Jazzy container and has no hardware command path.
[ROS 2 lesson 2](ros_learn/ros2-milestone2.md) adds bounded velocity requests, a steady-clock
command watchdog and live motion/stop checks. [Lesson 3](ros_learn/ros2-milestone3.md)
publishes simulator-truth planar odometry and the articulated TF tree, with a
browser frame view and TF2 validation. A sensor-based pose estimator and
navigation remain future work.
[Lesson 4](ros_learn/ros2-milestone4.md) adds an XGO URDF and mesh display in
native RViz, with robot_state_publisher owning articulated transforms.
[Lesson 5](ros_learn/ros2-milestone5.md) adds a lab-like obstacle scene, whole-body
obstacle contacts and ideal body-mounted range sensing. Sensor-based estimation,
mapping and automatic obstacle avoidance are still pending.

The new `ros2_ws/src/xgoduck/xgoduck_bridge` package reads the vendor runtime over HTTP
and optionally forwards bounded velocity commands. Its README contains discovery,
build and commissioning instructions. Read-only probing also works without ROS.
The [physical connection guide](physical-bridge.md) uses a separate
Jazzy container on the lab host. Read-only status has been validated against the
robot; physical motion forwarding and interruption behavior remain unvalidated.

The original `microduck_control_bridge` connects to a localhost Isaac simulation.
It does not speak the physical XGO runtime protocol. The new adapter uses a
separate `xgoduck/cmd_vel` topic to keep hardware commands distinct.

## Use each project for its appropriate layer

| Project | Role in this implementation |
| --- | --- |
| [XGO hardware](https://github.com/LuwuDynamics/xgoduck_hardware) | Identify the board, mechanics, sensors and build revision |
| [XGO runtime](https://github.com/LuwuDynamics/xgoduck_runtime_arduino/tree/6186a14d53d3c4631651c33c76942721df454c82) | Keep the onboard policy and servo control; adapt its status and command API |
| [XGO RL](https://github.com/LuwuDynamics/xgoduck_rl/tree/a4c78aacd5eaa724cf246fe12d24bfe1e837fa50) | Source XGO-specific dynamics and locomotion training when needed |
| This repository | ROS 2 integration, visualization and future simulation/navigation experiments |

The reviewed XGO RL model uses different inertial properties and HLS1910 actuator
models. Existing MicroDuck USD assets and policies in this repo have not been
validated for XGO hardware. An Isaac port must carry over XGO geometry, inertia,
joint conventions, home pose, actuator behavior and observation/action processing.
Matching tensor dimensions alone does not establish policy compatibility.

## Proposed architecture

```text
Named lab goal -> Nav2 planner and local controller
                             |
                    velocity conditioning
                             |
                  Collision Monitor + motion supervisor
                             |
                    xgoduck/cmd_vel
                             |
                  ROS 2 XGO runtime adapter (PC initially)
                             |
                  XGO runtime on the robot
                             |
                  walking policy -> MCU -> servos

LiDAR / depth / visual odometry + IMU
                -> pose estimation, mapping, obstacle observations
                -> Nav2 and the motion supervisor
```

Starting navigation on a lab PC over Wi-Fi is a commissioning proposal. It avoids
changing the vendor robot software while compute needs are measured. The final
choice of onboard or external navigation remains open. Balance and motor control
should stay onboard regardless of where navigation runs.

Nav2 needs measured odometry, obstacle observations and a coherent transform tree.
Use a single owner for each transform:

- `map -> odom`: mapping or localization;
- `odom -> base_footprint`: the chosen continuous pose estimator;
- `base_footprint -> base_link`: measured body orientation and height;
- body/joint/sensor frames: robot description plus measured joint states.

`base_footprint` provides the planar navigation frame while the body rocks during
walking. A simpler `odom -> base_link` arrangement is also possible if the chosen
estimator and Nav2 configuration handle it consistently. Never substitute Isaac's
ground-truth pose or integration of requested velocity for hardware odometry.
An IMU alone cannot maintain useful horizontal position over lab-scale travel.

See Nav2's [odometry guide](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_odom/)
and [transform guide](https://ros-navigation.github.io/mkdocs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/transformation/setup_transforms/).

## Staged milestones

| Stage | Deliverable | Acceptance evidence |
| --- | --- | --- |
| 1. Identify and connect | Board/runtime/sensor inventory; read-only status; supervised ROS travel commands | Status matches vendor UI; neutral/start/stop and command/network interruption behavior recorded |
| 2. Measure motion and surroundings | Timestamped sensors, calibrated sensor frames, XGO robot description and continuous odometry | While walking and turning, measured pose agrees with reference observations and obstacle positions remain stable |
| 3. Map the lab | A saved map and repeatable localization | Relocalize at several starting positions with measured error acceptable for corridor and doorway clearance |
| 4. Navigate to one goal | Nav2 configured for measured gait limits and footprint | Repeat start-to-goal runs without contact, falls, or stale-command continuation |
| 5. Respond to changing obstacles | Live obstacle updates, stop/slow supervision and replanning | Controlled crossings and blocked paths cause stopping/waiting or a clear alternative route |
| 6. Named destinations | Saved poses such as bench, charging area and door | Repeat destinations from multiple starts; cancellation and lost-localization behavior verified |

Choose sensor hardware after inspecting the installed robot and checking payload,
power and balance. A 2D LiDAR with an appropriate odometry source can support
flat-floor mapping; depth or stereo sensing can add coverage for obstacles outside
a laser plane. Walking-induced pitch/roll and moving head joints require correct
time-varying sensor transforms. Scan matching must also tolerate the body motion.

The vendor's optional ToF feature limits forward travel. Its field of view and
missing coverage make it insufficient as the only sensor for this goal. In the
[reviewed behavior](https://github.com/LuwuDynamics/xgoduck_runtime_arduino/blob/6186a14d53d3c4631651c33c76942721df454c82/docs/forward-avoidance.md),
unavailable range data does not consistently prohibit forward travel. Autonomous
operation needs its own requirement for fresh sensing and valid localization.

## Navigation behavior to validate

Configure Nav2 for the walking capabilities measured in stage 1. Initially allow
forward travel and turning, and disable unvalidated sideways, backup and spin
recovery behaviors. Plan with the robot's full swept footprint, including feet,
head/beak and gait sway. Select speed and clearance from measured stop distances,
sensor delays and localization error rather than copying a wheeled robot config.

People can first be handled as moving obstacles; semantic person detection is
optional for basic collision avoidance. Live costmaps support route adjustment,
and [Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)
can independently request slowing or stopping. Neither guarantees avoidance of
every obstacle. Test low objects, table overhangs and glass explicitly; treat
stairs and floor edges as excluded areas until there is validated sensing for them.

A motion supervisor should block navigation on stale sensing, lost localization,
runtime faults or falls. Coordinate fall handling with the vendor runtime's
existing get-up behavior: recovery movements also require surrounding clearance.
Require deliberate resumption after faults. A zero travel command preserves the
gait controller's balance function; cutting torque has a different physical effect.

The current robot is reachable at `10.0.2.39`, with the runtime status API on
port 9527. Continue with precise runtime/firmware identification, sensor
inventory and supervised command-path commissioning. No firmware upgrade,
sensor purchase or new locomotion training was needed for the read-only bridge.
