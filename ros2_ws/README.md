# Shared ROS 2 workspace

Packages are grouped by robot under `src/microduck/` and `src/xgoduck/`. Their
ROS package names and launch names are unchanged. Colcon recursively discovers
the packages; there are no duplicate package symlinks in `src/`.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

For the physical XGO bridge alone, use
`colcon build --symlink-install --packages-select xgoduck_bridge`.
On the lab host without native ROS, use the dedicated
[physical bridge container](../docs/xgoduck/physical-bridge.md), which
has separate topics/domain and starts with physical motion forwarding disabled.
The `xgoduck_bridge` package talks to the physical vendor runtime; `xgoduck_sim`
runs the XGO CPU simulation; the MicroDuck bridge talks to the Isaac playground.
`xgoduck_description` installs the XGO URDF and verified meshes used by the
simulation launch. Fetch the pinned XGO inputs before building that package.
See each package's README before sending commands. For SSH development without
host ROS, follow the [container-based simulation lesson](../docs/xgoduck/ros_learn/ros2-milestone1.md).
