# ROS 2 lesson 1: observe a standing XGO Duck over SSH

For native ROS windows, start with the [RViz/rqt desktop setup](native-gui.md).
The ROS inspection commands below apply there too. The browser-specific steps
are retained as an optional interface.

The goal is to start a real ROS 2 simulation node, see the robot in your browser,
and inspect its joint-state messages. You need no physical robot, desktop session,
GPU or ROS installation on your own computer.

The lab machine runs ROS 2 Jazzy inside Docker with Python 3.12. The host's Python
and packages stay independent. Jazzy's official binary installation targets
[Ubuntu 24.04](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html);
the container provides that environment on the lab machine.

## Understand the three parts

| Part | Familiar robot concept | Its role here |
| --- | --- | --- |
| Node | A running component | `/sim/xgoduck/mujoco_sim` advances physics and runs the walking policy with zero travel commands |
| Topic | A named data channel | `/sim/xgoduck/joint_states` carries the current joint measurements |
| Message type | The format of one sample | `sensor_msgs/msg/JointState` defines names, positions, velocities, effort and timestamp |

```text
Lab machine, inside one container

MuJoCo + XGO policy -> mujoco_sim -> /sim/xgoduck/joint_states
                              |
                              +----> /clock
                              |
                              +----> browser camera -> SSH tunnel -> your browser
```

The browser camera is a direct view of MuJoCo. It is not RViz and does not
subscribe to ROS messages. The live acceptance check separately verifies the
ROS connections and camera. In a later milestone, RViz will help inspect TF,
sensor observations and navigation data.

The simulator has **14 actuated output joints**; the physical robot's independent
beak is absent. The zero travel command still runs the policy to balance, so
small joint motions and some body drift are expected.

## 1. Build and start on the lab machine

Your connection goes through the `lab-jump` SSH alias to `minh@10.0.1.204`.
From your own computer, you can reach the lab machine in one command:

```bash
ssh -J lab-jump minh@10.0.1.204
```

`-J` selects the jump server. Authentication to `lab-jump` uses your existing
setup; enter the lab machine's password when prompted. Your usual two successive
SSH commands also work for this terminal session.

If `xgoduck-sim` is already running, continue with step 2. Check with
`docker ps --filter name=xgoduck-sim` on the lab machine.

Run from the repository root in your SSH terminal:

```bash
python3 robots/xgoduck/scripts/fetch_xgoduck.py --check
bash robots/xgoduck/scripts/run_ros2_sim.sh build
bash robots/xgoduck/scripts/run_ros2_sim.sh start
```

The first build downloads the official ROS image and installs the simulation
dependencies inside it. It then runs `colcon build --packages-select xgoduck_sim`.
`colcon` builds ROS packages; `xgoduck_sim` is our package. If sources are missing,
run `python3 robots/xgoduck/scripts/fetch_xgoduck.py` before starting.

Leave the start terminal running. Expect a log containing `XGO simulation ready`.
The container is named `xgoduck-sim`. Its copy of this repository is
mounted read-only. Its ROS graph uses domain 82 and discovery stays local to the
container; inspection terminals join that same container.

## 2. Open the browser on your own computer

In a separate terminal **on your own computer**, outside both remote SSH shells:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8765:127.0.0.1:8765 minh@10.0.1.204
```

Enter the lab machine's password when prompted. `-N` opens the tunnel without a
remote shell, so a terminal that stays open without displaying a prompt is normal.
Keep it open, then visit `http://localhost:8765` in your local browser.

```text
Your browser -> your computer:8765 -> lab-jump -> lab machine 127.0.0.1:8765
```

The first `127.0.0.1:8765` in `-L` is the listener on your own computer; the
second is the destination as reached from the lab machine. Starting this command
inside a remote shell would put the listener on that remote machine instead.
For VS Code Remote SSH connected to the lab machine, forwarding port 8765
through its Ports panel is an alternative.
The viewer should show the standing robot, advancing simulation time and 14
joint angles. Try the Side and Top camera buttons.

Docker publishes the web port only on the lab machine's loopback address; the
SSH tunnel carries it to your browser. There is no need to expose ROS ports or
run ROS locally. If local port 8765 is busy, use:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8766:127.0.0.1:8765 minh@10.0.1.204
```

Then browse `http://localhost:8766`. Stop the tunnel with Ctrl+C when finished.
If SSH reports `administratively prohibited` when accessing the viewer, the SSH
server on either hop may restrict TCP forwarding; check with the lab administrator.

## 3. Discover the node and topic

Open another lab-machine SSH terminal with
`ssh -J lab-jump minh@10.0.1.204`, go to the repository, and enter the running container:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
```

This helper sources ROS and our built package. Inside that shell:

```bash
ros2 node list
ros2 node info /sim/xgoduck/mujoco_sim
ros2 topic list -t
```

Find `/sim/xgoduck/mujoco_sim`, `/sim/xgoduck/joint_states` with type
`sensor_msgs/msg/JointState`, and `/clock` with type `rosgraph_msgs/msg/Clock`.
Standard ROS topics such as `/rosout` and `/parameter_events` are also normal.

**Notice:** `xgoduck_sim` is the installed package name; `mujoco_sim` is a running
node name. `/sim/xgoduck` is its namespace, grouping this robot's simulation data.
The current implementation also subscribes to `/sim/xgoduck/cmd_vel`;
[lesson 2](ros2-milestone2.md) explains it. Leave command publishers stopped for
this observation lesson.

## 4. Read one message and its definition

```bash
ros2 topic echo /sim/xgoduck/joint_states --once
ros2 interface show sensor_msgs/msg/JointState
ros2 topic info /sim/xgoduck/joint_states --verbose
```

Read corresponding elements together: `name[i]`, `position[i]` and `velocity[i]`
describe the same joint. Positions are radians and velocities radians per second.
They come from MuJoCo motor plus passive-backlash angles and velocities. `effort`
is empty because output-joint torque is not measured here. A future robot
description will need to use these joint names consistently.

`header.stamp` is the simulated instant of the measurement. It is not the lab
machine's calendar time. Topic info shows publishers, subscriptions and delivery
settings, called QoS.

## 5. Inspect simulation time and publication rate

```bash
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 param get /sim/xgoduck/mujoco_sim use_sim_time
ros2 topic hz /sim/xgoduck/joint_states
```

Stop `topic hz` with Ctrl+C after several seconds. The target is 50 messages per
second, with 0.02 seconds of physics per sample. Software rendering shares CPU
time, so measured rates may be lower. The browser's real-time factor is simulated
elapsed time divided by wall elapsed time: 0.8× means ten wall seconds advanced
about eight simulation seconds.

`/clock` uses best-effort delivery with depth 1, appropriate for the latest time
sample; the echo command explicitly matches it. Joint states use reliable
delivery with depth 10. We will explore QoS when connecting more components.

`use_sim_time` is true. The simulator's own driver uses a steady timer so it can
start publishing even before simulation time advances. Outgoing message stamps
are read directly from MuJoCo. Later simulation consumers will also use `/clock`.

## 6. Verify the milestone

From an SSH terminal **outside the container shell**, in the repository root:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check
```

The checker creates a real ROS subscriber and verifies advancing, matching
timestamps; 14 finite joint positions and velocities; an upright robot; a decoded
800×600 JPEG camera frame; fresh browser state; and a successful camera change.
It prints a JSON report containing `"passed": true` and exits nonzero on failure.
This is an integration check of the running system, not a mocked ROS test.

## Try these observations

1. Watch `ros2 topic echo /sim/xgoduck/joint_states --field position` for a few
   seconds. Match a joint's index with its name. Why can its value change while
   the travel command is zero? Stop echo with Ctrl+C.
2. Compare `/clock` and a joint-state timestamp. They share a time base, though
   commands run at different moments will show different samples.
3. Switch the browser camera. Joint messages should continue: camera direction
   changes the view, not the robot state.
4. Stop the simulation using the command below. The browser should report a lost
   connection. An open subscriber does not generate data after its publisher stops.

## Stop, edit and restart

From the lab repository, outside the container shell:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

Ctrl+C in the original start terminal also stops the foreground launch. The
container is removed on exit. Restarting begins at simulation time zero.

ROS package code is copied into the image, so rebuild after changing that package.
The physics helper is read from the mounted repository and needs a restart after
an edit. To review the main code, start with
`ros2_ws/src/xgoduck/xgoduck_sim/xgoduck_sim/sim_node.py`, then
`robots/xgoduck/scripts/xgoduck_simulation.py`. Launch files and Docker setup are
plumbing you can inspect after understanding the message flow.

If Docker reports permission denied, the SSH account needs authorized access to
the lab's Docker daemon. If no browser data arrives, check that the start terminal
is still running and the SSH tunnel uses the same lab host. If the robot falls,
the viewer reports it and simulation time freezes; restart to retry. No automatic
recovery hides the failure.

Completion means you can explain which node publishes the joint states, what
one message means, and why simulation time differs from wall time. Continue with
[lesson 2: velocity commands and stopping](ros2-milestone2.md) to publish requests
and observe how the robot responds.
