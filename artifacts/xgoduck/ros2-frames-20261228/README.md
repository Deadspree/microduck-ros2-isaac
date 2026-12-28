# ROS 2 odometry and TF — 2026-12-28

The Jazzy container was built with colcon and tested on the SSH lab machine.
`validation.json` records the live frame check, observation and velocity
regressions, browser check, image identity, library versions and source hashes.
Earlier results remain unchanged as historical evidence.

The frame validator drove forward and along an arc, then requested zero travel.
It checked 119 snapshots using real ROS subscriptions and 1,785 TF2 lookups of
model-body poses. Clock, joint states, odometry and TF shared 490 observed stamps.
All 16 dynamic transforms formed the expected 17-frame tree. Reconstructed body
positions differed from MuJoCo truth by at most 1.7e-16 m and quaternion error was
at most 1.2e-15. These are consistency/roundoff measurements between representations
of the same simulated state, not physical localization accuracy.

The forward phase progressed 0.255 m in three simulation seconds. The subsequent
2.5-second arc changed heading by 0.485 rad. The robot remained upright and
settled after the zero request. Existing camera/joint-state and velocity/timeout
checks passed as well. The Python suite ran 145 tests, with 5 skipped and no
failures. Documentation built successfully.

Chromium rendered the new frame/path panel without JavaScript errors. The check
exercised follow mode, frame labels, zoom, clearing the trail and camera controls.
The browser and ROS checks used separate sessions. Their simulation timestamps
are not one continuous trial. The browser consumes HTTP snapshots of the published
payloads; the independent ROS check validates actual DDS streams and TF2 composition.

The packaged RViz configuration was parsed and checked for the expected fixed
frame and grid/TF/odometry displays. The headless image does not install RViz;
its desktop GUI was not run. The camera and browser frame plot work over the
existing port-8765 SSH tunnel. Full local checks and the screenshot are in ignored
`work/xgoduck/ros2-frames/`.

The odometry source is ideal MuJoCo ground truth with zero covariance. There is
no sensor-based pose estimator, map frame, XGO URDF or hardware validation.
Body TF includes passive backlash and is published directly from the MJCF model.
The command watchdog remains based on steady elapsed time.

Reproduce with `bash robots/xgoduck/scripts/run_ros2_sim.sh check-frames` while
the simulator is running and other command publishers are stopped. See
[lesson 3](../../../docs/xgoduck/ros_learn/ros2-milestone3.md) for the frame tree,
message explanations and TF2 CLI experiments.
