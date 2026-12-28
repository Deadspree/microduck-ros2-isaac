# Repository layout

Choose the robot first, then the simulator or task. Each robot owns its joint
mapping, home pose, actuator settings, model assets and source revisions.

```text
robots/
  microduck/
    README.md
    scripts/
    simulation/{mujoco,isaac_lab}/
    assets/
    upstream.lock
    NOTICE.md
  xgoduck/
    README.md
    scripts/
    simulation/mujoco/
    assets/
    sources.lock.json
    behaviors.lock.json
    NOTICE.md
ros2_ws/src/{microduck,xgoduck}/
shared/
docs/{microduck,xgoduck,common}/
docs/zh/{microduck,common}/
tests/{microduck,xgoduck,shared}/
artifacts/{microduck,xgoduck}/
reference/{microduck,xgoduck}/       # ignored downloads
work/{microduck,xgoduck,shared}/     # ignored environments and outputs
```

Simulation commands stay together in each robot's `scripts/` directory, including
their Python helpers, to preserve local imports. `simulation/mujoco/` explains
the entry points and source model ownership. MicroDuck's native Isaac Lab Python
package is in `robots/microduck/simulation/isaac_lab/`. XGO has no Isaac port yet.

## ROS 2

There is one colcon workspace. Packages are grouped under `src/microduck/` and
`src/xgoduck/`, while package and launch names remain unchanged. Do not copy or
symlink the same package into both groups: colcon should discover it once.

Use descriptive `snake_case` names for ROS files and executables. Name launch
files after the simulator or application, such as `isaac_playground.launch.py`
and `mujoco_sim.launch.py`, and node modules by role, such as `bridge_node.py`
and `sim_node.py`. Keep lesson and milestone labels in documentation rather than
ROS filenames, executable names or runtime identifiers.

The MicroDuck bridge controls the Isaac playground; the XGO bridge adapts the
physical vendor runtime. They have different protocols and command topics.

## Commands and local data

Run commands directly from `robots/microduck/scripts/`, `robots/xgoduck/scripts/`
or `shared/scripts/`. The old root `scripts/` directory and its forwarding layer
have been removed. Update saved commands and external imports to the owning
robot's path.

The documentation build writes redirects for previous tutorial URLs. Source
pages live only in their canonical robot/common directories, avoiding duplicate
tutorial trees. English and Chinese MicroDuck routes retain matching commands.

Existing local XGO downloads and its Python environment were moved into the new
namespaces. Ignored aliases preserve older generated gallery links and virtual
environment shebangs. Fresh setups use the new paths directly. Videos already
in `work/xgoduck/` stay there.

Recorded JSON results are historical evidence. Their embedded filenames and
script hashes are not rewritten to pretend they ran under the new layout.
New runs record canonical locations. Regenerate results when comparing current
script fingerprints to an older experiment.

## Checks

Run from the repository root:

```bash
python3 -m unittest discover -s tests -v
work/xgoduck/env/bin/python -m unittest discover -s tests/xgoduck -v
python3 robots/xgoduck/scripts/fetch_xgoduck.py --behaviors --check
```

The XGO environment enables its physics tests. MicroDuck, ROS and Isaac runtime
checks additionally need their own downloaded inputs and installed software.
