# ROS 2 simulation milestone 1 — 2026-12-27

The XGO standing simulation was built with colcon and launched in the checked-in
ROS 2 Jazzy / Ubuntu Noble container on the SSH-accessed lab machine. The host
has no native ROS installation. The renderer used CPU Mesa EGL.

`validation.json` records a successful live acceptance check with real ROS/DDS
subscriptions and HTTP requests, image/library versions, source hashes and unit
test results. The checker received 14 finite joint outputs with advancing
timestamps matching `/clock`, decoded an 800×600 JPEG, verified fresh camera
state and changed the camera view. The robot remained upright. The ROS CLI node,
topic, message, clock and parameter commands from the lesson were also exercised.

`simulation-validation.json` records a new live check after the ROS files,
executables and container were renamed by function. The original report remains
historical evidence with the filenames and hashes used for its run.

With software rendering active, the measured joint-state rate was approximately
37.5–38.5 Hz against a target of 50 Hz. The live check recorded about 0.74× real
time. This is a functional integration milestone, not a real-time performance or
hardware validation result. The complete Python suite in the XGO environment ran
134 tests with 5 skipped and no failures. The documentation build passed.

Camera images and raw local checks are in ignored `work/xgoduck/ros2-milestone1/`.
The page uses HTTP camera snapshots rather than a ROS image subscription.
No velocity subscriber, physical bridge, odometry, TF, perception or navigation
was exercised by this milestone.

Follow the [SSH lesson](../../../docs/xgoduck/ros_learn/ros2-milestone1.md) to reproduce it.
