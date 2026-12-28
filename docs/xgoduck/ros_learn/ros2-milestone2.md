# ROS 2 lesson 2: command velocity and observe stopping

Use the [native RViz/rqt desktop](native-gui.md) as the preferred GUI. The ROS
commands below work in its terminal; browser displays and HTTP-based acceptance
checks remain optional and require browser mode.

Milestone 2 adds the other direction of communication: your terminal publishes a
velocity request, and the simulation subscribes to it. The existing walking policy
converts that request into joint targets; MuJoCo calculates the resulting motion.

The node is now named `/sim/xgoduck/mujoco_sim`, reflecting that it handles walking
as well as standing. Package, launch and script names remain descriptive:
`xgoduck_sim`, `mujoco_sim.launch.py` and `run_ros2_sim.sh`.

```text
ros2 topic pub -> /sim/xgoduck/cmd_vel -> simulation subscriber
                                                |
                                         validate and limit
                                                |
                                      walking policy -> physics
                                                |
                    /sim/xgoduck/joint_states <-+
                    /clock <-------------------+
                    browser camera and state <-+
```

This milestone controls only the simulated robot. [Lesson 3](ros2-milestone3.md)
introduces odometry and TF; obstacle sensing and navigation remain later work.
HTTP body position is MuJoCo ground truth used
to inspect and test motion; it is not a substitute for hardware odometry.

## 1. Update and open the simulation

On your own computer, connect to the lab machine:

```bash
ssh -J lab-jump minh@10.0.1.204
```

In the lab repository, rebuild the image. If a previous `xgoduck-sim` container is
running, stop it before starting the new image; its inspection shells will close.

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh build
```

Check `docker ps --filter name=xgoduck-sim`. If it lists the container, run:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

Then start and leave this terminal open:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh start
```

If the updated simulation is already running, skip the rebuild/restart. On your
own computer, keep the existing browser tunnel or open it in a separate terminal:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8765:127.0.0.1:8765 minh@10.0.1.204
```

Enter the lab machine password and open `http://localhost:8765` locally. Refresh
the page after updating. It shows applied forward/yaw requests, command age in
wall seconds, simulated body X/Y and measured planar speed. The follow camera
moves with the robot, so use the position and floor grid to judge displacement.

## 2. Inspect the new subscriber and message

In another lab-machine terminal, from the repository root:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

The prompt changes to `xgoduck-ros2:...$`. Inside this container shell:

```bash
ros2 node info /sim/xgoduck/mujoco_sim
ros2 topic info /sim/xgoduck/cmd_vel --verbose
ros2 interface show geometry_msgs/msg/Twist
```

The simulation now subscribes to `/sim/xgoduck/cmd_vel` with type
`geometry_msgs/msg/Twist`. A Twist contains two three-dimensional vectors:

| Field | Meaning here | Accepted request |
| --- | --- | --- |
| `linear.x` | Forward speed along the robot's body X axis, m/s | 0 to 0.1 |
| `angular.z` | Yaw rate about the upward axis, rad/s | −0.3 to +0.3 |
| Other fields | Sideways, vertical, roll and pitch velocity | Must be zero |

Positive yaw requests a left turn when viewed from above. Supported requests
above the speed bounds are clipped. Reverse travel, unsupported axes and any
non-finite component cause a zero travel request instead. These are the first
ROS interface limits, not a claim that the policy cannot perform other behaviors.

`Twist` contains no timestamp. We measure command age from local receipt using
the steady clock. The subscription uses reliable delivery, volatile durability
and depth 1: keep the latest waiting command instead of a queue of old requests.
The first simulated second is reserved for balance; only fresh commands are
eligible after that. The physical bridge uses its own separate topic.

## 3. Publish forward velocity

Use one command publisher at a time. In the container shell:

```bash
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.0}}'
```

Unspecified vector components default to zero. This publishes the request ten
times per wall second. Watch the robot walk and its body position advance in the
browser. The applied value should read `0.08 m/s / 0.00 rad/s`, and status should
say `Velocity command active`.

The command is a desired body velocity. Measured motion can differ because the
walking policy and mechanics determine the actual response. In this milestone
there is no position controller correcting that error.

Press **Ctrl+C** to stop the publisher. After the last message becomes 0.5 steady
seconds old, the simulation requests zero travel and the robot should settle.
Status changes to `Command expired · zero travel`. Physics, balancing and joint
publications continue. The node did not stop running when its publisher stopped.

## 4. Send an explicit zero and an arc

With the previous publisher stopped, send one zero request:

```bash
ros2 topic pub --once /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist '{}'
```

Every Twist component is now zero. The command state briefly becomes
`Zero command received · balancing`; after its timeout, it becomes expired.
Both states request zero travel. A zero velocity request keeps balance control
running; it does not turn off joint torque.

Try walking along a left arc:

```bash
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.2}}'
```

Watch for heading change and leg motion, then press Ctrl+C and observe stopping.
You can use negative `angular.z` for the other direction. The released policy
tracks turn-in-place poorly in our baseline, so forward arcs are the first
turning exercise. No exact turn angle is promised by the requested yaw rate.

Do not leave a moving publisher running in one terminal while publishing zero
from another. Both messages would compete on the same topic; this milestone has
no command-source arbitration. Stop the active publisher before starting another.

## 5. Observe the command stream

From another container shell, while the single motion publisher is running:

```bash
ros2 topic echo /sim/xgoduck/cmd_vel
```

Echo is another subscriber: it sees the incoming requested values. The browser's
applied values show what remains after validation, bounds, startup and timeout
checks. Neither is the measured velocity. The browser displays measured planar
speed separately, calculated from MuJoCo's current body velocity.

To inspect the timeout configuration:

```bash
ros2 param get /sim/xgoduck/mujoco_sim command_timeout_s
ros2 param describe /sim/xgoduck/mujoco_sim command_timeout_s
```

The default is 0.5 seconds and the parameter is read-only during execution. A
native launch can select another positive value at startup with
`command_timeout_s:=0.8`. The checked-in container launch uses the default.

## 6. Why the watchdog uses steady time

The simulation's measurements use simulation time, while command expiry uses
steady elapsed time on the lab machine. If simulation runs at 0.75× real time,
0.5 wall seconds advances about 0.375 simulation seconds; the command still
expires after 0.5 steady seconds.

The watchdog is evaluated before each control step. A busy or stalled process
can delay evaluation, so this is not a hard real-time deadline. An invalid command
requests zero immediately on the next control step. A fall freezes physics and
requires a restart; no automatic recovery hides the failure.

## 7. Run the live acceptance check

Stop your command publishers first. From the lab repository **outside the
container shell**:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-motion
```

The validator publishes real ROS messages and uses MuJoCo body state as its test
reference. It requests forward travel, explicit zero, an arc, and forward travel
followed by publisher removal without a final zero message. It also exercises
speed bounds and invalid axes. It leaves the robot requesting zero travel.

The initial acceptance checks are forward progress over 0.15 m in three simulation
seconds, less than 5 cm displacement over each stop observation, final planar
speed below 0.03 m/s, and positive arc heading change over 0.1 rad. Timeout is
checked against its configured wall duration plus 0.35 s for scheduling, message
delivery and observation. These are integration criteria, not navigation accuracy
or physical stopping-distance guarantees.

The explicit-stop drift starts just before the zero request. Timeout-stop drift
starts at the first observation of an expired command; travel during the timeout
interval is additional. Allow for that interval when interpreting stopping distance.

The command prints JSON containing `"passed": true` and measured results, and
exits nonzero on failure. You can watch it in the browser. The earlier observation
check remains available with `bash robots/xgoduck/scripts/run_ros2_sim.sh check`.

## Read the implementation

1. `xgoduck_sim/sim_node.py`: the `create_subscription` call and `receive_velocity`
   callback show where ROS messages enter. The timer chooses the command and steps
   physics, then publishes measurements as before.
2. `xgoduck_sim/velocity_command.py`: validation, limits and the receipt-time
   watchdog are ordinary Python, independent of ROS or MuJoCo.
3. `robots/xgoduck/scripts/xgoduck_simulation.py`: `step(command)` passes the
   selected velocity into the existing policy. It does not move the root body
   directly or integrate the desired velocity into a fabricated pose.

The first two paths are inside `ros2_ws/src/xgoduck/xgoduck_sim/`. To stop the
simulation, use `bash robots/xgoduck/scripts/run_ros2_sim.sh stop` from the lab
repository. Continue with [lesson 3: odometry and TF](ros2-milestone3.md) so ROS
visualization can inspect the robot's motion and coordinate frames.
