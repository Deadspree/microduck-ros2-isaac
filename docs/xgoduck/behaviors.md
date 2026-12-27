# XGO Duck behavior demos

The vendor runtime supplies **eight ONNX policies**: walking plus seven additional
skills. The demo runner plays the actual weights with XGO mechanics in CPU
MuJoCo and records the simulated states. It adds no scripted body-pose animation.

| Skill | Policy file | Demo |
| --- | --- | --- |
| Walking / balance | `xgoduck_walk.onnx` | Forward/backward travel, sidestepping and head commands |
| Get up | `xgoduck_getup.onnx` | Starts fallen, then switches to walking balance after recovery |
| Sit / stand | `xgoduck_sitstand.onnx` | Sits, holds the seated pose, then stands |
| Pickup motion | `xgoduck_pick.onnx` | Phase-conditioned head/body motion; grasp is not modeled |
| Left kick | `xgoduck_ballkick_left.onnx` | Left-foot contact with a simulated ball |
| Right kick | `xgoduck_ballkick_right.onnx` | Right-foot contact with a simulated ball |
| Roulade | `xgoduck_roulade.onnx` | A complete rolling motion followed by balance |
| Roller locomotion | `xgoduck_roller.onnx` | Forward skating using the separate four-wheel model |

All eight policies take `[1, 61]` observations and produce `[1, 14]` actions.
They are from the pinned
[vendor runtime](https://github.com/LuwuDynamics/xgoduck_runtime_arduino/tree/6186a14d53d3c4631651c33c76942721df454c82/python).
The independent beak servo is controlled separately; there is no dedicated beak
ONNX policy and no articulated beak joint in these simulation models.

## Generate the demos

First complete the [CPU simulation setup](simulation.md). Then fetch the
optional behavior bundle:

```bash
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors --check
```

`robots/xgoduck/behaviors.lock.json` adds 34 pinned files: seven policy weights, full-body
collision geometry definitions, the roller model and meshes, and reference
controller/task code. The original walking lock remains unchanged.

Render all ten demonstrations on Linux using Mesa software rendering:

```bash
XGODUCK_SOFTWARE_RENDER=1 LP_NUM_THREADS=4 \
  ./robots/xgoduck/scripts/run_xgoduck_behaviors.sh --output-dir work/xgoduck/my-behaviors
python3 robots/xgoduck/scripts/build_xgoduck_gallery.py work/xgoduck/my-behaviors
```

Open `work/xgoduck/my-behaviors/gallery.html` for the video gallery and policy-file
links. `all-behaviors.mp4` is the complete silent reel. Each clip lasts eight
seconds and displays its policy name and result. Adjacent JSON files contain the
full recorded trajectory and checks. Use a new directory for each run.

To render only one skill, add `--behavior getup`, `--behavior sitstand`,
`--behavior pick`, `--behavior kick_left`, `--behavior kick_right`,
`--behavior roulade`, or `--behavior roller`. Additional walking-policy demos are
`backward`, `sidestep`, and `head`.

Add `--no-video` for a headless physics run. The gallery builder expects video
files for every entry in `index.json` and creates new posters/reel files.
On a working GPU/EGL installation, omit `XGODUCK_SOFTWARE_RENDER=1`.

## What was checked

The demo checks distinguish the task from simply ending upright:

- Get-up starts with more than 60° of body tilt and ends upright.
- Sitting lowers the body and folds the knees before returning upright.
- Kicking requires the intended foot to contact the ball and move it forward.
- Roulade requires at least 310° of integrated pitch rotation and an upright end.
- Roller motion uses four passive wheels and makes forward progress.
- Backward/sideways motion and the head-yaw sweep are measured from actual states.

The pickup clip is explicitly **body motion only**. The model has no independent
beak joint, so the commanded opening/closing angle is recorded in JSON but cannot
be shown as a physical grasp. No object pickup is claimed.

These are nominal CPU demonstrations with ideal sensors, not hardware validation
or full reproduction of the vendor runtime. Behavior transitions are simplified;
roller braking and fall/fault supervision need separate validation. No state is
teleported after initialization. The spawn state is restored after MuJoCo
recomputes actuator constants so the get-up demo actually starts fallen.

Full-contact and roller models are used for these demos. They differ from the
foot-contact-only model used by the original walking baseline, so results should
not be compared as if only the command changed.

Run the focused checks with:

```bash
work/xgoduck/env/bin/python -m unittest discover -s tests -p test_xgoduck_behaviors.py -v
```
