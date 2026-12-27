# XGO Duck

Start here for Luwu Dynamics' XGO robot. This route uses XGO geometry, HLS1910
actuator dynamics and released XGO policies, independent of MicroDuck assets.

1. [Run the CPU walking baseline](simulation.md).
2. [Generate behavior demos and inspect their policies](behaviors.md).
3. [Review physical integration and the lab-navigation roadmap](navigation.md).

The supplied model has 14 actuators, passive backlash hinges, and no independent
beak joint. The hardware design has 15 motors. Pickup currently demonstrates
body motion only. The ROS bridge is experimental and has not been tested on
the user's physical robot. No XGO Isaac port or autonomous navigation stack is
implemented yet.

Commands are in `robots/xgoduck/scripts/`, source locks in `robots/xgoduck/`,
and ROS code in `ros2_ws/src/xgoduck/`. Generated outputs use `work/xgoduck/`.
