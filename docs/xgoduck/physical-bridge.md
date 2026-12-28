# Connect ROS 2 to the physical XGO Duck

The first physical connection is read-only: the lab machine polls the existing
robot runtime and publishes its status into ROS. The onboard vendor runtime
continues to run inference, servo feedback and balance/motor control.

The current robot was reached at `10.0.2.39`; its SSH account is `arduino`.
SSH identified ARM64 Debian 13 and device-tree model `Arduino SA,Imola`.
The HTTP runtime is available at `http://10.0.2.39:9527`. This is a recorded local
address, not a guarantee that DHCP will assign the same address later.

No firmware, calibration, servo configuration or robot service was changed to
make this connection. ROS and its bridge run on the lab machine in Docker.
The precise installed firmware/source revision remains to be identified.

The [DRADUCK developer guide](https://robotic.dragon.biz/guide/draduck-developer-guide/#%E3%82%BD%E3%83%BC%E3%82%B9%E3%82%B3%E3%83%BC%E3%83%89%E3%81%A8%E8%B3%87%E6%96%99)
identifies the Japanese physical runtime reference as
[`heminghaoa/xgoduck_runtime_arduino`, branch `luwu-ai-i18n`](https://github.com/heminghaoa/xgoduck_runtime_arduino/tree/luwu-ai-i18n).
Use that fork and the deployed app for physical sensor/API investigation. The
existing Luwu source locks remain the simulation's reviewed inputs; a guide
review is not a firmware update or proof of an installed commit match.

## 1. Understand the two connections

```text
Lab terminal -- SSH --> robot Linux shell       administration/inspection

Robot runtime -- HTTP status --> lab ROS bridge --> ROS status topics
```

SSH is useful for inspecting the robot, but the bridge does not use SSH or the
login password. It communicates directly with the runtime's HTTP API.

To inspect the robot manually from a lab terminal:

```bash
ssh arduino@10.0.2.39
```

Use the account's password when SSH prompts. Keep credentials out of source files
and generated reports. Exit this shell to return to the lab machine before
running the following repository commands.

## 2. Read status before starting ROS

From the repository root on the lab machine:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh probe http://10.0.2.39:9527
```

This sends only `GET /api/status`. Initial observations were:

| Field | Observed value |
| --- | --- |
| Runtime mode | `shadow`: inference running, torque disabled |
| Active model | `xgoduck_walk.onnx` |
| Servo IDs | 10–14, 20–24, 30–34: all 15 present |
| IMU / robot readiness | Reported ready |
| Battery | Approximately 8.0 V; low-battery flag false |
| Forward avoidance feature | Disabled; its summary alone does not establish raw ToF availability |

These are live runtime reports, not independently calibrated sensor readings.
The user has separately confirmed reliable standing, walking and stopping with
the manufacturer's controls.

### Camera and ToF inventory

Read-only SSH inspection also identified a **Depstech USB webcam** using the
`uvcvideo` driver. `/dev/video0` has Video Capture capability; `/dev/video1`
provides its metadata. `/dev/video2` and `/dev/video3` are Qualcomm codec devices,
not additional cameras. Frame capture, image quality and calibration have not
yet been validated, and the bridge publishes no camera Image/CameraInfo topic.

The runtime's `obstacle_avoidance` summary reports `enabled=false`,
`available=false`, `front_distance_mm=null`, and zero valid front zones. This
describes the disabled forward limiter, not the complete sensor stream. The
developer guide identifies **`GET /api/tof/status`** as the dedicated interface:

```bash
curl -s http://10.0.2.39:9527/api/tof/status | python3 -m json.tool
```

The linked [ToF documentation](https://github.com/heminghaoa/xgoduck_runtime_arduino/blob/luwu-ai-i18n/docs/tof.md)
identifies a SparkFun VL53L5CX on UNO Q Qwiic / STM32 Wire1, address `0x29`,
using 8×8 zones at 5 Hz. The actual endpoint reports the matching grid/rate,
address and device/revision `0xf0 / 0x02`. A twelve-read check returned one
initial stale cached sample followed by eleven fresh samples, with advancing
frame sequence and 22–29 valid zones. Therefore raw sensor acquisition works;
the earlier unavailable summary did not justify treating the ToF as absent.

Reject samples with `fresh=false` and preserve per-zone validity/target status.
Old raw arrays can remain populated while the usable `grid_mm` is entirely null.
The first stale-after-idle response and sustained polling behavior still need
validation. Near/far distance accuracy, physical mounting orientation and
geometry projection are untested; a valid status code does not prove accuracy.
No active I2C scan, sensor restart or configuration change was performed.
The [ToF ROS integration](tof-sensor.md) now publishes the range grid, validity,
quality diagnostics and a native color viewer. It does not yet supply calibrated
3D geometry or synchronized hardware timestamps.

The fork also documents a [forward slowdown/stop feature](https://github.com/heminghaoa/xgoduck_runtime_arduino/blob/luwu-ai-i18n/docs/forward-avoidance.md).
It is currently disabled on this robot, is not a mapper/planner, and its documented
unavailable-data behavior is insufficient for unattended navigation. Verify
deployed behavior and add appropriate stale-sensing supervision before motion.

### Microphone, speaker output and auxiliary light

ALSA and PipeWire detect the webcam's **Depstech microphone** as capture device
`hw:CARD=MIC,DEV=0`. They also detect a separate **Generalplus USB Audio Device**
as playback device `hw:CARD=Device,DEV=0`; its analog-stereo sink was selected
as the default output when inspected. The board's built-in audio interfaces are
also registered. Device names are preferable to fixed card numbers, which can
change after reconnecting USB hardware.

The installed app's `tools/device-test/server.py` implements auxiliary camera
light control for USB ID `0c45:636b`, matching the actual Depstech webcam. For
this specific camera, that implementation maps its binary V4L2 `gain` control
to the light switch. A read returned `gain: 0`, which the vendor implementation
interprets as off. This mapping is device-specific, not a general interpretation
of camera gain. Standard board status LEDs are separate devices.

These checks establish device registration and the software-reported light
state. No microphone recording, speaker playback, camera stream or light toggle
was performed; audible/optical operation remains untested. The current ROS bridge
does not expose audio topics or a light-control service.

## 3. Build and start the read-only bridge

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh build
bash robots/xgoduck/scripts/run_ros2_bridge.sh start http://10.0.2.39:9527
bash robots/xgoduck/scripts/run_ros2_bridge.sh shell
```

If `xgoduck-bridge` is already running, open its shell without starting a second
instance. After a code rebuild, stop the previous bridge with the helper's
`stop` command before starting a replacement. Closing an inspection shell does
not stop the background container.

The helper starts `runtime_bridge.launch.py`, which hardcodes
`enable_motion=false`. It provides no option to enable physical motion.

| Item | Simulation | Physical bridge |
| --- | --- | --- |
| Container | `xgoduck-sim` | `xgoduck-bridge` |
| ROS domain | 82 | 83 |
| Main topic prefix | `/sim/xgoduck/` | `/xgoduck/` |
| Time | MuJoCo `/clock` | Wall time; steady polling timer |
| GUI | RViz robot/world/scan view | CLI status initially |

The simulation can keep running. The separate domains and containers prevent
its commands and ground-truth data from being mistaken for physical telemetry.
Use the bridge container shell to inspect physical topics. No Docker ports are
published and no host ROS installation is needed.

## 4. Inspect the physical ROS node

Inside the bridge container shell:

```bash
ros2 node info /xgoduck_bridge
ros2 topic echo /xgoduck/bridge_status --once
ros2 topic echo /xgoduck/runtime_status --once
ros2 param get /xgoduck_bridge enable_motion
ros2 param describe /xgoduck_bridge enable_motion
ros2 param get /xgoduck_bridge http_timeout_s
```

`runtime_status` is a String containing the runtime's JSON status. It exposes
what the device reports without inventing ROS sensor units, joint mappings or
coordinate frames. `bridge_status` describes the connection and command gate.

While the robot is disarmed, expect:

```json
{
  "connected": true,
  "motion_enabled": false,
  "runtime_motion_ready": false,
  "needs_neutral": true,
  "problem": "Runtime is not ready: mode must be 'policy'"
}
```

That readiness reason is expected in `shadow` mode. It does not mean the status
connection failed. Do not enable torque merely to change that diagnostic.

The node has a `/xgoduck/cmd_vel` subscription, but ignores it in read-only mode.
Its connection parameters are read-only after startup. Restarting with the
read-only launch preserves that mode; `ros2 param set` cannot arm the adapter.

## 5. Understand timing and the remaining motion test

Read-only polling targets 2 Hz with a one-second HTTP request timeout. Initial
Wi-Fi reads varied from about 0.014 to 0.64 seconds, so the former 0.15-second
probe timeout was too short for some replies. A failed read updates bridge
diagnostics; a previously printed runtime message is no longer current.

The separate opt-in motion mode retains a 0.15-second default HTTP timeout,
capped at 0.25 seconds, and nominal 10 Hz polling. Increasing read-only timeout
does not weaken those motion limits. Poll scheduling uses a steady clock, so
pausing simulation time cannot freeze command-age checks. These are software
checks, not a hard real-time stop guarantee.

The measured short-timeout check succeeded on 22 of 30 network requests and
failed on eight. A comparison made directly on the robot's loopback interface
succeeded on all 20 requests, with a maximum response of about 34 ms. This
points to the Wi-Fi/network path as the likely delay source. The connection is
adequate for the read-only status demonstration, but the current motion
configuration has not passed its communication-timing check. Do not simply
increase motion timeouts to hide this result; investigate the link or evaluate
a wired connection before physical ROS motion commissioning.

Physical ROS motion has not been validated by the read-only connection. The next
commissioning step is to evaluate command-path latency and then perform a brief
supervised neutral/forward/stop test with the robot on clear floor, ordinary
feet fitted and the vendor stop control available. The operator should enable
ordinary walking through vendor controls; the bridge does not arm the robot.
Publisher/network interruption and deliberate resumption also need testing
before navigation commands are connected.

The bridge currently publishes no physical JointState, odometry, IMU message or
TF. The simulated LiDAR and ground-truth odometry from lesson 5 remain simulation
data. Physical sensor integration and mapping need their own verified sources.

## Source entry points

- `ros2_ws/src/xgoduck/xgoduck_bridge/`: HTTP client, ROS node and read-only launch.
- `robots/xgoduck/hardware/ros2/`: dedicated Jazzy image and entrypoint.
- `robots/xgoduck/scripts/run_ros2_bridge.sh`: build, probe, start, shell and stop.
- `tests/xgoduck/test_xgoduck_bridge.py`: command gates, transport and node-cycle tests.

The package README contains the existing opt-in velocity interface and its
commissioning requirements. The [navigation roadmap](navigation.md) explains
the remaining physical sensor, localization and navigation layers.
