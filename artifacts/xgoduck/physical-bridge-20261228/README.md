# Physical XGO Duck read-only ROS connection — 2026-12-28

The physical robot was reached at `10.0.2.39`. SSH succeeded with account
`arduino`; no credentials are included in these artifacts. Read-only system
inspection reported ARM64 Debian 13.2 and device-tree model `Arduino SA,Imola`.
The existing runtime listens on HTTP port 9527. Its precise installed firmware
and source revision have not yet been identified.

The new `xgoduck-ros2:bridge` image runs the existing adapter separately from the
simulation. The `xgoduck-bridge` container uses ROS domain 83 and a read-only
launch; the simulator remains in its original container/domain 82. The helper
offers build, probe, read-only start, shell and stop commands. It does not offer
physical motion enabling.

The node now enforces startup-only parameters with read-only descriptors and
uses a steady polling timer. Read-only requests allow a one-second default
timeout and nominal 2 Hz polling; motion mode retains the existing 0.15-second
default timeout capped at 0.25 seconds and nominal 10 Hz polling. The longer
read-only allowance cannot be used when motion is enabled.

`validation.json` records:

- 154 Python tests run, five skipped, no failures; all 13 focused bridge tests
  passed, including the new read-only/motion timeout separation check.
- Actual ROS subscriptions received 13 runtime and 13 bridge diagnostics, all
  connected, with `enable_motion=false`, wall time and read-only startup parameters.
- All 15 expected servo IDs were present; the IMU and runtime reported ready.
  The battery reported 8.0 V. Runtime mode stayed `shadow`, torque stayed disabled
  and reported MCU servo writes stayed zero throughout the observation window.
- No inferred odometry, TF, clock or joint-state topic was published by the
  hardware bridge. These remain separate from simulation truth.
- A 30-request read-only network check using the motion default timeout of
  0.15 seconds succeeded 22 times and failed eight times. A loopback comparison
  executed on the robot succeeded 20/20 with maximum response about 34 ms.

The comparison points to network/Wi-Fi latency rather than the runtime API as
the likely delay source. It does not identify the exact network fault or establish
a deterministic bound. Socket timeouts are not end-to-end real-time deadlines.
The longer read-only profile permits status inspection; physical velocity
forwarding has not passed communication commissioning and was not enabled.

The user confirmed reliable standing/walking/stopping with vendor controls.
No ROS velocity command, torque command, calibration change, firmware install,
robot service restart or network configuration change was performed. A complete
board/sensor inventory and runtime identification remain pending. Network timing,
then supervised neutral/forward/stop and interruption testing, are the next steps.

See the [physical bridge guide](../../../docs/xgoduck/physical-bridge.md).
Detailed raw status was saved only under ignored owner-only local storage;
these compact artifacts contain selected telemetry and validation evidence.
