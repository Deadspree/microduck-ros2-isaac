# ROS 2 velocity control — 2026-12-27

The updated ROS Jazzy container was built with colcon and tested on the SSH lab
machine using the pinned XGO model, walking policy and BAM motor controller.
`validation.json` records the real ROS publisher tests, observation check, image
identity and implementation hashes. The original milestone 1 reports are retained
unchanged as historical evidence.

| Check | Measured result |
| --- | --- |
| Forward request: 0.1 m/s for 3 simulation seconds | 0.2457 m progress along the initial body heading |
| Explicit zero, observed for 3 simulation seconds | 0.0205 m displacement; final speed 0.0057 m/s |
| Forward arc: 0.1 m/s and 0.3 rad/s for 3 simulation seconds | Heading changed 0.6070 rad; no claim of exact tracking |
| Publisher removed without final zero | Expired command observed 0.4989 wall seconds after removal, with a 0.5 s receipt-time timeout |
| Settling for 3 simulation seconds after observed expiry | 0.0136 m displacement; final speed 0.0063 m/s |
| Speed bounds and unsupported axes | Requests were limited or rejected as specified |

The robot stayed upright. The observation check received advancing joint states
and matching clocks and verified the browser camera. ROS CLI inspection confirmed
the Twist subscriber and read-only timeout parameter; an attempted parameter
change was rejected. The Python suite ran 141 tests, with 5 skipped and no
failures. The documentation build passed.

The explicit-stop displacement includes command delivery and settling after the
last forward observation. The timeout settling displacement begins when expiry
was observed; it excludes movement during the timeout interval. Publisher-removal
delay can be slightly shorter than the configured timeout because the last
message arrived before removal. Body measurements are MuJoCo ground truth, not
hardware odometry. This is a functional simulation test, not validation of physical
stopping distances or a hard real-time watchdog.

Reproduce with `bash robots/xgoduck/scripts/run_ros2_sim.sh check-motion` after
starting the simulator, with other velocity publishers stopped. The
[velocity lesson](../../../docs/xgoduck/ros_learn/ros2-milestone2.md) explains the messages,
commands and timeout exercises.
