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

For XGO alone, use `colcon build --symlink-install --packages-select xgoduck_bridge`.
The XGO package talks to the physical vendor runtime; the MicroDuck bridge talks
to the Isaac playground. See each package's README before sending commands.
