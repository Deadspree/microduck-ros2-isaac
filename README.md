# MicroDuck and XGO Duck robotics workspace

[简体中文](README.zh-CN.md) · [Repository layout](docs/common/repository-layout.md)

Choose the robot you are working with. Each robot owns its scripts, model assets,
source revisions and configuration; ROS 2 packages share one workspace.

| Robot | Start here | Available workflows |
| --- | --- | --- |
| **MicroDuck** | [MicroDuck guide](robots/microduck/README.md) | ROS 2/RViz, MuJoCo policy playback, Isaac Sim and Isaac Lab training |
| **XGO Duck** | [XGO Duck guide](robots/xgoduck/README.md) | CPU MuJoCo walking and behavior demos; experimental physical-runtime bridge |

The XGO hardware has 15 motors. Its supplied simulation models have 14 actuated
joints and no independent beak articulation. The MicroDuck description and
production model include the mouth; historical simulation assets also include
a 14-joint variant. Keep model and policy configuration with the correct robot.

## Quick start: XGO Duck without hardware

Run from the repository root:

```bash
./robots/xgoduck/scripts/setup_xgoduck_env.sh
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors
./robots/xgoduck/scripts/run_xgoduck.sh --scenario walk \
  --output work/xgoduck/my-walk.json
```

See [XGO behavior demos](docs/xgoduck/behaviors.md) for videos, policy inventory
and rendering commands. Physical-robot validation remains a separate step.

## Quick start: MicroDuck in RViz

With ROS 2 Jazzy installed:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch microduck_description view_microduck.launch.py use_gui:=true
```

See the [MicroDuck guide](robots/microduck/README.md) for simulation and training.

## Where things live

- `robots/microduck/` and `robots/xgoduck/`: robot implementations and source locks.
- `ros2_ws/src/<robot>/`: ROS 2 packages, with their existing package names.
- `shared/`: robot-independent experiment utilities.
- `docs/microduck/`, `docs/xgoduck/`, `docs/common/`: tutorials and shared guidance.
- `tests/<robot>/` and `tests/shared/`: tests grouped by ownership.
- `artifacts/<robot>/`: recorded results and provenance; historical records retain their original paths and checksums.
- `reference/<robot>/` and `work/<robot>/`: ignored downloads, environments and generated results. Shared tooling caches use `work/shared/`.

Run commands directly from `robots/<robot>/scripts/` or `shared/scripts/`.
The former root `scripts/` entry points have been removed. Previous documentation
URLs redirect to the new locations when the site is built. See the
[migration notes](docs/common/repository-layout.md).

## Validation and licensing

```bash
python3 -m unittest discover -s tests -v
```

Simulation tests additionally need the relevant environment and downloaded
inputs. ROS and Isaac runtime checks need their respective installations.
Original integration code uses Apache-2.0; upstream assets retain their own
terms. Read [MicroDuck attribution](robots/microduck/NOTICE.md) or
[XGO attribution](robots/xgoduck/NOTICE.md) for the robot you use.
