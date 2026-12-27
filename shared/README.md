# Shared utilities

This directory contains robot-independent infrastructure only.
`shared/scripts/run_before_deadline.py` bounds experiment processes by wall-clock time.

Robot joint orders, home poses, actuator settings and policy processing belong
to `robots/<robot>/`. The XGO vendor runtime is loaded under a private XGO module
namespace so it cannot collide with MicroDuck's recovery/controller modules.
