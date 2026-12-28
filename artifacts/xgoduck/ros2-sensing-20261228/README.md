# Lab scene, body-mounted range sensing and native RViz — 2026-12-28

Milestone 5 adds an ideal snapshot LaserScan and a lab-like MuJoCo scene with
four walls, a tall box, a low box and a sinusoidally moving kinematic box.
The virtual scanner has 360 beams, one-degree spacing, 0.05–6 m range and a
10 Hz simulation-time schedule. Per-ray time increment is zero. Its mounting
frame follows the body's full attitude 0.22 m above the trunk origin.

The URDF still has 14 actuated joints and 15 robot bodies, plus one virtual
sensor link/fixed joint. robot_state_publisher owns the fixed mount on
`/tf_static`, while the two dynamic TF publishers retain their disjoint roles.
All robot bodies have obstacle mesh contacts; original foot/floor contacts and
the robot's 0.7909 kg mass, 14 actuators and 35/34 position/velocity dimensions
are preserved. The mocap obstacle's mass is not part of robot mass.

`validation.json` records the retained evidence:

- 153 Python tests ran, five skipped, no failures. New tests include known wall
  distances, a low-object blind spot, 20 randomized tilted sensor poses with a
  moving obstacle, near/out-of-range returns, actual torso/obstacle contact and
  upright locomotion. The independent analytic oracle does not call MuJoCo rays.
- A read-only live ROS check validated 30 scans / 10,800 finite rays against
  timestamped TF and scene markers with matching joint/clock/odometry samples.
- A live forward/arc/stop trial validated 86 scans / 30,960 finite rays. The
  robot traveled about 0.346 m and changed heading by 0.133 rad, then settled
  to 0.0065 m/s. Maximum range disagreement was about 6.4e-7 m. These are
  integration results, not exact velocity tracking or real sensor accuracy.
- The fixed sensor mount and 15 installed manufacturer meshes passed the
  description validator in the final sensing implementation.
- Native RViz/OpenGL 4.5 displayed the robot, colored obstacle markers and scan
  points in an isolated test desktop. Its scene subscription was verified and
  the capture inspected. No host desktop screenshot was taken. The capture is
  retained in ignored `work/xgoduck/sensing/rviz-lab.png`.

Initial integration checks ran before the final RViz MarkerArray topic property
and package documentation were completed. The final image and source identities
are recorded separately, with final local-mode checks. The ray-casting and
physics implementation did not change between integration and final checks.

The sensor omits noise, intensity, rolling acquisition and material response;
robot geometry is deliberately self-filtered. A horizontal scan can miss the low
box. Moving geometry is prescribed, not a human or dynamic-contact model.
MuJoCo convex collision meshes and contact masks are approximations. No hardware,
mapping, pose estimator, automatic obstacle stopping or autonomous navigation is
validated here. Ground-truth odometry remains explicitly identified.

From the repository root with the updated lab scene running:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh check-scan
bash robots/xgoduck/scripts/run_ros2_sim.sh check-description
```

`check-scan --drive` moves the simulation; use a fresh scene and stop other
command publishers first. See [lesson 5](../../../docs/xgoduck/ros_learn/ros2-milestone5.md).
