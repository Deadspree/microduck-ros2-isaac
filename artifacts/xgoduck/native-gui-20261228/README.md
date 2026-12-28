# Native RViz desktop — 2026-12-28

The optional `xgoduck-ros2:desktop` image was built and launched with the simulator,
native RViz, Openbox, Xvfb and a password-authenticated VNC server. RViz initialized
Mesa llvmpipe OpenGL 4.5 and displayed the live TF tree and planar odometry with
Global Status OK. The configuration uses robot-scale arrows and is loaded from
the read-only checkout. VNC was published on lab loopback port 5901 only.

An isolated VNC client authenticated using the locally generated password file
and captured the real desktop. Keyboard and mouse events reached the desktop;
rqt_graph also opened and joined the ROS graph. No credentials are included in
these artifacts. Desktop captures remain in ignored `work/xgoduck/native-gui/`.

The ROS-only smoke check received 351 odometry samples, observed 0.168 m forward
displacement during a three-wall-second 0.08 m/s request, and measured 0.00193 m/s
after publisher removal and settling. TF2 resolved the body pose, RViz was present
in the ROS graph, and the HTTP server was disabled. The Python suite ran 145 tests,
with 5 skipped and no failures. Documentation built successfully.

The desktop is accessed using a standard native VNC client through the existing
SSH jump server. It does not require ROS on the client computer or expose DDS
across the SSH route. Software OpenGL does not use the unavailable lab GPU driver.
RViz currently displays axes and odometry; the full robot mesh model still needs
an XGO robot-description package. The optional browser mode remains available.

See the [native GUI guide](../../../docs/xgoduck/ros_learn/native-gui.md) for client
installation, the jump-server tunnel, private password-file location and commands.
