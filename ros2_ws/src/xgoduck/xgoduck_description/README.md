# XGO Duck description

This ament CMake package installs `urdf/xgoduck.urdf` and 15 verified STL meshes.
It describes 15 robot links connected by 14 revolute joints, plus one virtual
LiDAR link attached by a fixed joint (16 links, 15 joints total). There is no
independent beak articulation in the manufacturer's walking model.

The readable URDF is generated from the locked XGO backlash MJCF. Each effective
joint receives **motor angle + passive backlash angle** from the simulator. This
is exact for the reviewed coincident coaxial hinges, not a general rule for
combining arbitrary joints. Mesh files remain in the ignored upstream snapshot;
the build verifies their source-lock hashes before copying them into the install.
See `NOTICE.md` for provenance and licensing.

From the repository root, after fetching the pinned sources:

```bash
python3 ros2_ws/src/xgoduck/xgoduck_description/scripts/generate_description.py --check
```

Omit `--check` to regenerate the checked-in URDF after a deliberate source/model
change, then review the diff. A normal ROS build from `ros2_ws` uses:

```bash
colcon build --packages-up-to xgoduck_sim
```

For an unusual checkout layout, pass
`--cmake-args -DXGODUCK_REPO_ROOT=/absolute/path/to/repository`. No downloading
occurs during CMake configuration. The container launcher builds both packages.

`xgoduck_sim`'s `mujoco_sim.launch.py` supplies this URDF to
`/sim/xgoduck/robot_state_publisher`, which consumes the simulator's measured
`joint_states` and owns the 14 articulated TF edges. The simulator owns only
`odom -> base_footprint -> base_link` in this launch. URDF names are unprefixed;
the publisher adds `xgoduck/` and RViz's RobotModel uses TF Prefix `xgoduck`.
The description topic is `/sim/xgoduck/robot_description` with transient-local
durability, so RViz may start after the publisher.
The fixed `base_link -> lidar_link` mount is published on `/tf_static`. Its
position is shared with MuJoCo through `robots/xgoduck/simulation/mujoco/lab_scene.json`.
This virtual massless sensor is an integration exercise, not installed hardware.

This is a visualization/kinematics description, not a dynamics or control model.
It omits inertial/transmission data. Required URDF effort/velocity limit fields
are zero placeholders and must not be used as hardware controller limits.
Position limits include nominal motor range plus passive play; the simulated
soft constraints may transiently exceed them. All 15 robot bodies have collision
mesh elements for viewing. MuJoCo's lab contact masks enable body/obstacle and
foot/floor contacts; the scanner has no collider. Turning on Collision Enabled
in RViz does not change those filters or enable self-collision.
