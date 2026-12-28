# XGO Duck walking baseline

Run the released XGO walking policy against its own mechanics in CPU MuJoCo.
This path needs neither the robot nor ROS 2, Isaac Sim, CUDA or a working GPU.
It is the first baseline for the lab-navigation project.

For getting up, sitting, kicking, rolling and skating, see the separate
[behavior policies and demos](behaviors.md).

## Set up

Use Linux, Python 3.12, `uv`, and `ffmpeg` if you want videos. From the repository
root:

```bash
./robots/xgoduck/scripts/setup_xgoduck_env.sh
python3 robots/xgoduck/scripts/fetch_xgoduck.py
python3 robots/xgoduck/scripts/fetch_xgoduck.py --check
```

The setup creates the isolated `work/xgoduck/env/`. The fetch downloads 69 files,
about 5.4 MiB, into ignored `reference/xgoduck/xgoduck_rl/` and `reference/xgoduck/xgoduck_runtime/`
directories. Every file is checked against the immutable Git object recorded in
`robots/xgoduck/sources.lock.json` in the repository root.
The `--check` command verifies the local files without network access. Modified
files are preserved and cause verification to fail.

The walking model comes from XGO RL commit `a4c78aacd5ea`; the policy and
deployment math come from XGO runtime commit `6186a14d53d3`. There are no
MicroDuck policy substitutions. The existing MicroDuck simulation is unchanged.

## Run a trial

```bash
./robots/xgoduck/scripts/run_xgoduck.sh --scenario walk \
  --output work/xgoduck/my-walk.json
```

Choose a new output filename for each trial. The report records the actual
physics trajectory, source revisions, policy checksum, software versions,
settings, and separate stability and movement checks.

| Scenario | Command after one second of standing | End of command |
| --- | --- | --- |
| `stand` | Zero velocity throughout | Remains stationary |
| `walk` | Forward 0.1 m/s | Continues until the trial ends |
| `stop` | Forward 0.1 m/s | Returns to zero at 5 s |
| `turn` | Yaw 0.3 rad/s, no forward travel | Returns to zero at 5 s |
| `arc` | Forward 0.1 m/s plus yaw 0.3 rad/s | Returns to zero at 5 s |

The default trial lasts eight seconds. A zero command keeps the walking policy
running to balance; there is no teleportation, heading correction or automatic
get-up. A fall terminates the trial and remains recorded as a failure. The runner
exit status reports falls; task-tracking outcomes are recorded separately under
`summary.assessment`.

## Record a video

On a machine with working EGL graphics:

```bash
./robots/xgoduck/scripts/run_xgoduck.sh --scenario arc \
  --output work/xgoduck/my-arc.json --video work/xgoduck/my-arc.mp4
```

For Mesa software rendering on Linux without a working NVIDIA driver:

```bash
XGODUCK_SOFTWARE_RENDER=1 ./robots/xgoduck/scripts/run_xgoduck.sh --scenario arc \
  --output work/xgoduck/my-software-arc.json \
  --video work/xgoduck/my-software-arc.mp4
```

Software rendering requires the Mesa EGL vendor file at
`/usr/share/glvnd/egl_vendor.d/50_mesa.json`. Headless JSON trials do not require
rendering. Videos are silent 25 fps recordings of the simulated states.

## View results over SSH

Development runs on the lab machine through SSH. Keep simulation and rendering
on that machine and view results in a browser on your own computer. The ROS 2
learning milestones must support this arrangement without requiring a desktop
session or local ROS installation.

For existing recordings, run this command on the lab machine from the repository
root:

```bash
python3 -m http.server 8800 --bind 127.0.0.1 --directory .
```

In a terminal on your own computer, reach the lab machine through the jump server:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8800:127.0.0.1:8800 minh@10.0.1.204
```

Enter the lab machine's password when prompted and keep this local terminal open.
The `lab-jump` alias uses your existing authentication. Run the tunnel command on
your own computer, outside both remote shells.

Open `http://localhost:8800/work/xgoduck/behaviors/gallery.html` in your local
browser after generating the behavior gallery, or browse
`http://localhost:8800/work/xgoduck/` for available videos and plots. The server
binds to the lab machine's loopback address; access travels through SSH. Stop the
server and tunnel with Ctrl+C when finished.

This serves recorded results. For a live browser camera and ROS joint-state
messages, follow [ROS 2 lesson 1 over SSH](ros_learn/ros2-milestone1.md). Its viewer uses
port 8765 and has camera controls. [Lesson 2](ros_learn/ros2-milestone2.md) adds velocity
commands and command-timeout experiments.
[Lesson 3](ros_learn/ros2-milestone3.md) adds ground-truth odometry, TF and a browser
view of the frame tree and recent path.

## Evaluate and plot

```bash
work/xgoduck/env/bin/python robots/xgoduck/scripts/evaluate_xgoduck.py \
  --output-dir work/xgoduck/my-baseline
work/xgoduck/env/bin/python robots/xgoduck/scripts/plot_xgoduck_baseline.py \
  work/xgoduck/my-baseline --output work/xgoduck/my-baseline.png
```

This runs five scenarios under nominal dynamics, zero command delay, maximum
command delay, low grip/low voltage, and high grip/high voltage. Add
`--nominal-only` to run five trials. Evaluation preserves all results, including
failures; read `summary.json` for `tracking_pass_count` and per-trial checks.
The thresholds are initial commissioning criteria, not a navigation guarantee.

The saved baseline on 2026-12-27 had **25/25 upright trials and 20/25 movement
checks passed**. The five failures were all turn-in-place trials. Nominal results:

| Trial | Measured result |
| --- | --- |
| Stand | Stayed upright for 8 s; final horizontal drift about 1.4 cm |
| Walk | Final X about 0.60 m; sideways drift about 6.1 cm |
| Stop | Maximum displacement after the stop request about 1.1 cm |
| Turn in place | About 8.5° heading change during the request, versus 68.8° requested; failed tracking |
| Walking arc | About 49.4° heading change during the request; stopped and stayed upright |

Compact results and provenance are in
`artifacts/xgoduck/baseline-20261227/summary.json`. Full traces and local videos
are kept in `work/xgoduck/`. Heading can drift even under straight commands;
these trials do not establish accurate waypoint navigation. Investigate the
turn-in-place limitation before enabling a navigation controller's spin behavior.

## What the baseline preserves

The upstream XGO walking model has a total modeled mass of 0.7909 kg, 14 actuated
joints and 14 passive backlash hinges with ±1.5° play. It does not model the
physical robot's independently driven mouth joint. Each servo maps by name;
passive hinges never enter the 14-action vector.

The adapter uses the pinned HLS1910 M6 BAM parameters, firmware gain 5, voltage
drop, motor back-EMF and load-dependent friction. Position feedback reads the
motor angle plus its backlash angle; motor-side velocity drives the electrical
model. MuJoCo's friction-constraint indices use DOF indices on the floating-base
robot. The core actuator code is imported from the pinned BAM source.

Physics runs at 200 Hz and the policy at 50 Hz. The default command lag is
15 ms; explicit trials cover 0–30 ms. Nominal supply is 7.7 V and sole friction
is 0.5. The runner verifies local inputs before each trial.

The default `runtime` profile reuses the vendor's policy adapter, home pose,
previous-action handling and leg/head action filters. `--profile export` instead
uses the ONNX home metadata and unsmoothed actions for comparison. The deployment
home differs from the exported home by about 1.7° at the knees and 2° at the ankles;
both are recorded, rather than silently treated as identical.

This is a CPU rehearsal, not full parity with the mjlab training environment.
Gravity and gyroscope observations are ideal; IMU noise, fusion, sensor latency,
terrain variation and randomized mechanics are absent. Only the feet collide
with the floor in this walking model. Do not use it yet for whole-body obstacle
collision tests. See [source attribution](../common/project/licensing.md#xgo-duck)
and the [navigation roadmap](navigation.md) for the next stages.

## Tests

```bash
python3 -m unittest discover -s tests -p test_xgoduck_sources.py -v
work/xgoduck/env/bin/python -m unittest discover -s tests -p test_xgoduck_simulation.py -v
```
