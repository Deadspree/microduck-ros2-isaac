# XGO Duck

[Workspace overview](../../README.md) · [Simulation guide](../../docs/xgoduck/simulation.md)
· [Behavior demos](../../docs/xgoduck/behaviors.md) · [Lab navigation roadmap](../../docs/xgoduck/navigation.md)
· [ROS 2 lesson 1 over SSH](../../docs/xgoduck/ros_learn/ros2-milestone1.md)
· [ROS 2 velocity commands](../../docs/xgoduck/ros_learn/ros2-milestone2.md)
· [ROS 2 odometry and TF](../../docs/xgoduck/ros_learn/ros2-milestone3.md)
· [ROS 2 robot model in RViz](../../docs/xgoduck/ros_learn/ros2-milestone4.md)
· [ROS 2 obstacles and LiDAR](../../docs/xgoduck/ros_learn/ros2-milestone5.md)
· [Physical ROS connection](../../docs/xgoduck/physical-bridge.md)
· [Real ToF ROS grid](../../docs/xgoduck/tof-sensor.md)
· [Native RViz/rqt desktop](../../docs/xgoduck/ros_learn/native-gui.md)

This robot uses Luwu Dynamics' XGO mechanics, HLS1910 actuator parameters and
released ONNX policies. Its configuration is independent of MicroDuck.

| Component | Current state |
| --- | --- |
| CPU MuJoCo | Walking/balance, get-up, sit/stand, kick, roll and roller policy demos |
| Beak | Hardware motor ID 34; absent from the supplied 14-actuator simulation model |
| Isaac Sim / Isaac Lab | No XGO port implemented yet |
| Physical ROS 2 bridge | Live read-only HTTP/ROS status validated; physical velocity forwarding remains unvalidated |
| ROS 2 simulation | Velocity commands, watchdog, ground-truth odometry, robot model, lab obstacles, ideal LiDAR, body contacts and native RViz |
| Autonomous navigation | Planned; perception, localization and Nav2 integration are not implemented |

Run these commands from the **repository root**:

```bash
./robots/xgoduck/scripts/setup_xgoduck_env.sh
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors --check
./robots/xgoduck/scripts/run_xgoduck.sh --scenario walk \
  --output work/xgoduck/my-walk.json
```

To render the behavior gallery with Mesa software graphics:

```bash
XGODUCK_SOFTWARE_RENDER=1 LP_NUM_THREADS=4 \
  ./robots/xgoduck/scripts/run_xgoduck_behaviors.sh --output-dir work/xgoduck/my-behaviors
python3 robots/xgoduck/scripts/build_xgoduck_gallery.py work/xgoduck/my-behaviors
```

Open `work/xgoduck/my-behaviors/gallery.html`. The gallery links to local weights
under `reference/xgoduck/xgoduck_runtime/python/`. Pickup demonstrates body
motion only; no articulated-beak grasp is claimed.

- `scripts/`: setup, downloads, playback, evaluation and rendering commands.
- `simulation/mujoco/`: simulation entry guide and model/actuator ownership notes.
- `assets/`: local asset guidance; actual upstream geometry is downloaded, not bundled.
- `sources.lock.json`, `behaviors.lock.json`: immutable sources and file hashes.
- ROS package: [`ros2_ws/src/xgoduck/xgoduck_bridge`](../../ros2_ws/src/xgoduck/xgoduck_bridge/README.md).
- Tests: `tests/xgoduck/`; results: `artifacts/xgoduck/`; environments/results: `work/xgoduck/`.

```bash
work/xgoduck/env/bin/python -m unittest discover -s tests/xgoduck -v
```

Read [NOTICE.md](NOTICE.md) for upstream attribution and license scope.
