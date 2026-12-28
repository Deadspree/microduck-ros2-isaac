# XGO robot description and native RViz — 2026-12-28

Milestone 4 adds `xgoduck_description`: 15 rigid links, 14 effective revolute
joints and 15 verified manufacturer STL meshes. The walking MJCF still has no
independent beak joint. Meshes are installed from pinned inputs during the build;
the tracked package contains the generated URDF, converter and notices.

The simulation launch now splits TF ownership: MuJoCo publishes the two base
motion edges; robot_state_publisher publishes the 14 articulated edges using
motor-plus-backlash JointState measurements. RViz loads the transient-local
description topic and the installed package meshes.

`validation.json` records:

- Three focused source/kinematics tests, including 30 randomized configurations
  comparing all body and original mesh poses with independently compiled MuJoCo.
- The full Python suite: 148 tests, five skipped, no failures.
- A live walking/arc/stop TF2 check: 118 snapshots, 1,770 body lookups and 494
  common timestamps. Maximum position/quaternion errors were approximately
  5.3e-12 m / 3.9e-11 between representations of the same simulated state.
- Read-only native-mode validation of 50 joint samples, 15 installed mesh paths
  and the two disjoint TF publication groups. No duplicate child/stamp pairs
  were observed. Jazzy's Python sample metadata lacks publisher GIDs, so owner
  attribution uses the live publisher graph and expected message groups.
- Actual RViz/OpenGL 4.5 mesh rendering in an isolated test display. Its capture
  was visually inspected; no lab desktop screenshot was taken. The capture is
  retained locally in ignored `work/xgoduck/description/rviz-model.png`.
- The final local lab-desktop container: RViz/OpenGL 4.5, HTTP disabled, no
  published ports, and a successful installed `check-description` command.

The motion check used the first built integration image; the final image also
contains the corrected ROS metadata handling in the read-only description
checker and final package documentation. The installed checker was validated
again in the final local GUI container. Motion/physics/URDF code did not change
between those runs. Image identities and current source hashes are recorded.

These checks establish simulation/ROS/visualization consistency. They do not
establish physical odometry accuracy, hardware readiness, obstacle avoidance or
beak/grasp capability. The URDF is not a dynamics/control model; collision
elements cover only the walking model's two feet.

The final simulation is launched with `run_ros2_sim.sh local-start`. From the
repository root, inspect it without sending motion:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-description
```

See [lesson 4](../../../docs/xgoduck/ros_learn/ros2-milestone4.md) for the guided
workflow and source entry points. Existing earlier reports remain historical.
