# Real ToF grid in ROS

The physical VL53L5CX supplies 8×8 zone ranges through the existing DRADUCK
`/api/tof/status` API. This integration publishes those measurements and their
validity without changing firmware, sensor settings or motor state.

## Start the updated bridge

On the lab machine, from the repository root:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh build
```

If the old hardware bridge is running, stop it before starting the updated image:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh stop
bash robots/xgoduck/scripts/run_ros2_bridge.sh start http://10.0.2.39:9527
```

If the updated bridge is already running, continue without restarting. The
simulation remains in its separate container/domain. The hardware launch keeps
motion forwarding disabled and now starts `/xgoduck/tof` as a separate process.
When launching manually, `publish_tof:=false` disables the optional sensor node.

## Open the native grid viewer

Build the viewer image once; it reuses the already-built lab simulation desktop
image `xgoduck-ros2:desktop` for its ROS/Qt dependencies:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh viewer-build
bash robots/xgoduck/scripts/run_ros2_bridge.sh viewer
```

Run `viewer` from a terminal on the lab's graphical desktop. A native
**rqt_image_view** window opens directly there. It connects to
`/xgoduck/tof/visualization` in hardware ROS domain 83, using the bridge container's
network namespace. No VNC or browser is involved.
Resize or maximize the window to enlarge the grid. The helper also shares the
bridge's IPC namespace so the local ROS participants can exchange image data.

The display shows 64 cells enlarged to 256×256 pixels:

- Red: nearer valid ranges.
- Green/intermediate colors: intermediate ranges.
- Blue: farther ranges, saturated at the display maximum (default 2 m).
- Dark gray: invalid or stale cells. Black lines only separate cells visually.

The color maximum affects appearance only; valid raw ranges beyond 2 m are
preserved. To inspect exact millimetre values, use the JSON status grid below.
Close the window to stop the viewer; the read-only bridge keeps running.

## Inspect actual ROS data

From another host terminal:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh shell
```

Inside that container shell:

```bash
ros2 node info /xgoduck/tof
ros2 topic info /xgoduck/tof/range_image --verbose
ros2 topic echo /xgoduck/tof/status --once --qos-durability transient_local
```

| Topic | Representation |
| --- | --- |
| `/xgoduck/tof/range_image` | 8×8 float32 ranges, encoding `32FC1`, metres |
| `/xgoduck/tof/validity` | 8×8 mask, `mono8`: 255 valid, 0 invalid |
| `/xgoduck/tof/visualization` | Enlarged RGB color grid |
| `/xgoduck/tof/status` | JSON source sequence/time, age estimates, quality arrays, grid in mm and errors |

Image topics use best-effort sensor QoS; status uses reliable transient-local
delivery. All three images from a publication share a timestamp and frame ID.
Rows preserve native sensor order; columns reverse within each row to match
the vendor's `grid_mm`. Physical up/left still needs verification for this mount.

The unlocated frame label is `xgoduck/tof_optical_frame`. No sensor-to-body TF,
CameraInfo, fabricated intrinsics or 3D point cloud is published at this stage.
These are per-zone ranges, not a claim that the sensor reports calibrated axial
Z-depth suitable for direct use by RGB-D mapping packages.

## Validity and stale data

A zone is valid only when the runtime marks the frame fresh, it has a detected
target, its distance is positive, target status is 5 or 9, and the matching
vendor grid cell is valid. Other range cells are **NaN**, never zero-distance
obstacles or evidence of free space. Companion quality/validity must be preserved.

The node polls at a target 5 Hz without changing the sensor's existing settings.
Network latency can reduce the actual rate. A separate HTTP worker prevents a
slow request from blocking ROS invalidation. The ROS timer checks every 0.2 s;
the default usable age is 0.6 s, conservatively counting reported age plus HTTP
round-trip and elapsed host time. This is not a hard real-time deadline.
Cached copies cannot extend the same source frame's lifetime. HTTP failures,
invalid packets and expired frames clear the image to NaN/gray. A regressed
source counter is rejected; inspect a robot reset and restart the publisher.
If the entire publisher exits, downstream consumers still need their own timeout.

The runtime can initially return an old cached frame. A gray first image can be
correct; check `reason`, `source_seq`, `valid_zones` and `http_roundtrip_ms` as
fresh samples arrive. Never treat a populated old raw array as current sensing.

## Timestamp limits

The API gives an MCU sample counter and reported age, not a synchronized ROS
acquisition timestamp. Image headers therefore contain an **estimate**: the
HTTP exchange midpoint minus reported age. Duplicate frames retain their
original estimate. Invalid clearing images use current host time and an all-zero
validity mask. Timing details remain available in `/xgoduck/tof/status`.

Network asymmetry, clock alignment and sensor integration timing remain
uncalibrated. This interface is useful for sensor visualization and recording;
motion-compensated mapping still requires timestamp and extrinsic validation.

## Validate and take the next physical measurements

From a host repository terminal, with the bridge running:

```bash
bash robots/xgoduck/scripts/run_ros2_bridge.sh check-tof
```

The check sends no commands. It requires at least 15 unique usable source frames
and verifies image shapes, encodings, units, masks, quality codes and diagnostic
agreement. It does not establish physical distance accuracy.

Next, keep the robot stationary and compare the grid with a flat target at
measured distances and positions. Verify left/right and up/down by moving the
target through the sensor's view. Record invalid zones and body/ground returns.
These measurements lead to calibrated geometry and pose-aware mapping; they
are separate from successful transport of 64 numbers.

Source code is in `ros2_ws/src/xgoduck/xgoduck_bridge/xgoduck_bridge/`:
`tof.py` validates snapshots; `tof_node.py` handles polling/publication;
`validate_tof.py` checks live ROS output. See the
[physical bridge guide](physical-bridge.md) and [navigation plan](navigation.md).

## Recorded validation

The 2026-12-28 run passed 162 Python tests with five skips and no failures.
A blocked local HTTP test cleared expired images while its next request was
still waiting. The final physical ROS check verified 15 unique usable frames
and seven invalid images; its largest usable HTTP round trip was about 136 ms.
The native grid was visually checked in an isolated display, then opened on the
lab desktop. No host desktop screenshot was taken and the checks sent no motion
commands. The robot's final runtime state reported torque disabled.
Machine-readable evidence and source hashes are in
`artifacts/xgoduck/physical-tof-20261228/validation.json`.
