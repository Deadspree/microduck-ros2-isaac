# XGO Duck

Start here for Luwu Dynamics' XGO robot. This route uses XGO geometry, HLS1910
actuator dynamics and released XGO policies, independent of MicroDuck assets.

Use the [native RViz/rqt desktop](ros_learn/native-gui.md) for the ROS learning
workflow. At the lab machine, `local-start` opens RViz directly on its desktop.
Remote access from your Apple Silicon Mac remains available through the jump server.

1. [Run the CPU walking baseline](simulation.md).
2. [Generate behavior demos and inspect their policies](behaviors.md).
3. [Learn ROS 2: observe the simulated robot over SSH](ros_learn/ros2-milestone1.md).
4. [Learn ROS 2: command velocity and observe stopping](ros_learn/ros2-milestone2.md).
5. [Learn ROS 2: inspect odometry and coordinate frames](ros_learn/ros2-milestone3.md).
6. [Learn ROS 2: display the robot model in RViz](ros_learn/ros2-milestone4.md).
7. [Learn ROS 2: obstacles and simulated LiDAR](ros_learn/ros2-milestone5.md).
8. [Connect the physical robot to ROS in read-only mode](physical-bridge.md).
9. [Inspect the real ToF grid and validity in ROS](tof-sensor.md).
10. [Review physical integration and the lab-navigation roadmap](navigation.md).

The supplied model has 14 actuators, passive backlash hinges, and no independent
beak joint. The hardware design has 15 motors. Pickup currently demonstrates
body motion only. The experimental ROS bridge has been connected to the user's
physical robot for read-only status; motion forwarding remains unvalidated.
No XGO Isaac port or autonomous navigation stack is
implemented yet.

Commands are in `robots/xgoduck/scripts/`, source locks in `robots/xgoduck/`,
and ROS code in `ros2_ws/src/xgoduck/`. Generated outputs use `work/xgoduck/`.

For continuation context, see the
[2026-12-28 session handoff](sessions/2026-12-28-session-handoff.md).
