# Local lab-desktop RViz — 2026-12-28

`local-start` was run against the logged-in lab machine's actual Wayland/XWayland
display `:0`. Display authorization and OpenGL initialization succeeded. RViz and
the simulator joined the same ROS graph, with HTTP disabled. The container had no
published ports and ran no Xvfb, VNC server, desktop window manager or remote
terminal. No screenshot of the host desktop was taken.

The launcher passes the selected Unix display socket and an owner-only Xauthority
file, with Qt using XCB. The authority directory is mode 0700 and its file 0600;
credentials are not included in these artifacts. The local RViz rendering profile
uses 30 FPS, derived from the shared checkout configuration without changing
physics/policy rates or the lower-bandwidth remote profile.

The existing GUI image supplies dependencies. No ROS installation on the host or
new image build was needed. Shell syntax and documentation build checks passed.
The [native GUI guide](../../../docs/xgoduck/ros_learn/native-gui.md) and
[milestone 3](../../../docs/xgoduck/ros_learn/ros2-milestone3.md) now lead with the
direct local-desktop workflow.
