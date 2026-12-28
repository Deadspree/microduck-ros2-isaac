# Native RViz on the lab desktop or your remote Mac

Native RViz is now the preferred interface for the ROS learning workflow.
MuJoCo runs the physics; RViz shows the actual ROS odometry and TF streams.
When sitting at the lab machine, use local mode below. Remote access from your
Mac is a separate option further down this guide.

## On the lab machine: open RViz directly

Run these commands in a normal terminal on the **lab machine's graphical desktop**.
The container uses that desktop's X11/XWayland display, including on the current
Wayland session. No VNC, SSH tunnel or browser is needed.

From the repository root, if `docker ps --filter name=xgoduck-sim` lists a previous
simulation, stop it first:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

Start the simulator and a native RViz window on the physical desktop:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh local-start
```

The image `xgoduck-ros2:desktop` must already exist; build it with `desktop-build`
if this is a fresh installation. Local mode reuses those ROS/GUI dependencies
inside Docker. ROS does not need to be installed on the lab host.

`local-start` shares the current display socket and an owner-only Xauthority
credential file with the container. It checks display access before launching.
It starts no virtual display, VNC service or HTTP viewer. The container runs in
the background, and RViz uses a 30 FPS local rendering profile without changing
the physics or policy rates. The shared RViz configuration is still the file in
the checkout; the local FPS override is generated in the container's `/tmp`.

The usual helpers now target the physical desktop:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh shell
# Run ros2 inspection/command tools inside that shell.
```

From a separate lab repository terminal, `run_ros2_sim.sh graph` opens rqt_graph
on the physical desktop, and `run_ros2_sim.sh rviz` reopens RViz if it was closed.
Closing RViz leaves the simulation running; use `run_ros2_sim.sh stop` to stop it.

If `DISPLAY` is unset or display authorization fails, run the launcher from the
logged-in lab desktop's terminal. Do not run it inside a container or an old SSH
shell. On the current Wayland desktop, `DISPLAY` refers to XWayland and
`XAUTHORITY` identifies the session's display credential.

## From your Mac: remote desktop through the jump server

A standard native VNC client on your Apple Silicon Mac (M5) displays RViz's desktop on
the lab machine. No custom browser viewer or ROS network bridge is involved.

```text
Lab container: MuJoCo -> ROS topics -> RViz / rqt windows
                                            |
                              native desktop connection
                                            |
                         SSH through lab-jump
                                            |
                             Screen Sharing on your Mac
```

RViz runs beside the simulator so ROS discovery stays within the same container.
The desktop uses Mesa software OpenGL and does not require the lab GPU driver.
The SSH connection transports desktop updates, keyboard and mouse events.
macOS includes the [Screen Sharing application](https://support.apple.com/guide/mac-help/share-the-screen-of-another-mac-mh14066/mac)
with VNC support. No ROS, Linux VM,
Docker, Rosetta or OpenGL setup is needed on your Mac for this remote-desktop
workflow; the lab machine runs the ROS applications and renders their windows.

## 1. Prepare the lab image

From your own computer:

```bash
ssh -J lab-jump minh@10.0.1.204
```

On the lab machine, go to the repository root and build the desktop image:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh desktop-build
```

This builds the existing simulation image, then adds RViz, rqt_graph, a small
window manager, a virtual X display and a VNC server inside Docker. It does not
install desktop services on the host. Subsequent builds reuse cached layers.

## 2. Start native mode on the lab machine

If `docker ps --filter name=xgoduck-sim` lists the old container, stop it:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh stop
```

Start the desktop in the background:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh desktop-start
```

The command returns a container ID. Closing this startup shell does not stop the
desktop. The separate SSH port-forwarding connection below must remain open.

If the native desktop is already running, proceed to step 3. The same container
name, `xgoduck-sim`, is used for both modes so they cannot accidentally run
duplicate simulation nodes. Native mode starts the simulator with
`web_enabled:=false`: no HTTP server or MuJoCo camera rendering is required.
RViz and a ROS terminal open on its desktop automatically.

The first start generates a separate VNC password in an ignored local file with
owner-only permissions. In another SSH terminal on the lab machine, read it with:

```bash
cat /home/minh/Works/microduck-ros2-isaac/work/xgoduck/desktop/vnc-password
```

Use that value in your desktop client. It is different from your lab login
password. The helper reuses it across restarts; keep it out of Git and chat.

## 3. Use the native client on your Mac

Your local machine is an Apple Silicon M5 Mac. Use the built-in **Screen Sharing**
application. There is no Ubuntu `apt` installation step on your Mac.

The SSH and `open` commands below run in Terminal **on your Mac**, outside the
jump-server, lab-machine and container shells.

## 4. Forward the desktop connection through the jump server

In another terminal on **your own computer**:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:5901:127.0.0.1:5901 minh@10.0.1.204
```

Authenticate to the lab machine as usual and leave this terminal open. Docker
publishes VNC only on the lab machine's loopback address. SSH carries it to your
computer. This uses the same SSH route as before but carries a standard desktop
protocol instead of a web application.

Once the SSH tunnel is open, run this in another **Mac Terminal**:

```bash
open 'vnc://127.0.0.1:5901'
```

Alternatively, use Finder → Go → Connect to Server (Command+K) and enter that
same VNC address. Choose the VNC/password connection if prompted and enter the
VNC password from step 2, rather than your Mac or lab account password. Our VNC
server uses password authentication without a username. You should see the
native RViz window and a Linux ROS terminal inside the Mac client window.

If local port 5901 is busy, forward `15901:127.0.0.1:5901` instead and connect
to `vnc://127.0.0.1:15901`. The [TigerVNC native viewer](https://tigervnc.org/)
also provides a universal Mac binary if a separate client is preferred. On a
Linux client, Remmina with its VNC plugin is an alternative; this is not required
for your Mac.

Keyboard shortcuts inside the remote Linux applications use Linux conventions:
for example, Control+C stops a ROS command in the remote terminal.

## 5. Use the real ROS applications

RViz loads `ros2_ws/src/xgoduck/xgoduck_sim/rviz/frames.rviz` from the read-only
repository mount, with fixed frame
`xgoduck/odom` and simulation time enabled. It shows a floor grid, TF axes and
odometry arrows. Use its Displays panel to inspect statuses, toggle displays and
enable frame names. Drag in the 3D view to orbit the camera and scroll to zoom.
Select **Move Camera** in the RViz toolbar for camera navigation. The configuration
also includes Interact, Select, Focus Camera and Measure, matching the MicroDuck
RViz tools. Moving the view changes the camera; velocity commands move the robot.
After editing this configuration in the checkout, reopen RViz with the helper;
configuration-only changes do not require rebuilding the desktop image.

The configuration now includes **XGO robot**, a RobotModel display backed by
`xgoduck_description` and measured joint states. If upgrading from lesson 3,
rebuild with `desktop-build` and restart the container before reopening RViz.
[Lesson 4](ros2-milestone4.md) explains mesh loading and the separate base/link
TF publishers. The independent beak is still absent from the simulation model.
With [lesson 5](ros2-milestone5.md), the same configuration also shows the lab
geometry and body-mounted range scan, starting with a wider camera view.

In the terminal on that desktop, try:

```bash
ros2 node list
ros2 topic echo /sim/xgoduck/odom --once
ros2 topic pub --rate 10 /sim/xgoduck/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}, angular: {z: 0.2}}'
```

Watch the odometry and frames in RViz, then press Ctrl+C in the publishing
terminal. The existing steady-clock timeout requests zero travel.

For the native ROS node/topic graph, run from a lab repository terminal:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh graph
```

The rqt_graph window appears on the same desktop. Its filters can hide inactive
or leaf topics. You can also open it directly in the desktop's terminal with
`ros2 run rqt_graph rqt_graph`.

If you close RViz, reopen it from the lab repository with:

```bash
bash robots/xgoduck/scripts/run_ros2_sim.sh rviz
```

The normal inspection shell remains available with `run_ros2_sim.sh shell`.
Its GUI commands open windows on the native desktop automatically.

## Stop and troubleshoot

The desktop supports full keyboard and mouse control. If you can only watch it,
look in the Mac Screen Sharing **View** menu for **Switch to Control Mode** or
**Request Control Mode**, if offered. If it offers **Switch to Observe Mode**,
control is already selected. Apple describes these modes in its
[Screen Sharing guide](https://support.apple.com/guide/mac-help/share-the-screen-of-another-mac-mh14066/mac).
Click the remote Linux terminal and type `pwd` to test general desktop input.
Use Control+C to interrupt commands in that terminal.

If terminal input works but the RViz 3D view does not move, select **Move Camera**
in the toolbar, then left-drag to orbit or scroll to zoom. Reload the checkout's
`frames.rviz` from RViz's File menu if an older configuration has no camera tool.

Closing the Mac Screen Sharing connection leaves the desktop running. To stop the container, use
`bash robots/xgoduck/scripts/run_ros2_sim.sh stop` on the lab machine.
Stop the SSH tunnel separately with Ctrl+C.

### Slow or frozen display

On your Mac, choose **View → Adaptive Quality** in Screen Sharing, if available.
Apple recommends that setting for slower connections. Close duplicate viewer
windows/connections so the same desktop is not streamed repeatedly.

The desktop defaults to 1280×900 pixels and RViz to 10 frames per second to
reduce traffic. These settings do not change the physics or policy update rates.
The VNC server prioritizes input and disables long idle/backoff sleeps.

If everything freezes, close the viewer, stop the old SSH tunnel with Ctrl+C,
and open a fresh tunnel before reconnecting. Optional SSH keepalives detect a
dead route; they do not improve bandwidth:

```bash
ssh -J lab-jump -N -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:5901:127.0.0.1:5901 minh@10.0.1.204
```

Compare typing in an ordinary SSH shell with typing in the remote desktop. If
only the desktop lags, display traffic/rendering is implicated. If both lag,
investigate the Mac-to-jump-server-to-lab route. Server-local checks cannot
measure that entire path.

If the desktop opens without RViz, inspect its application log:

```bash
docker exec xgoduck-sim tail -n 40 /tmp/xgoduck-rviz.log
docker exec xgoduck-sim tail -n 40 /tmp/xgoduck-simulation.log
```

The native image has `glxinfo -B` for OpenGL diagnostics. The browser-based
validators use HTTP and apply to the optional browser mode, not native mode.
Use the ROS CLI, RViz statuses and TF2 commands in native mode; unit tests of
the physics and frame conversions are independent of either GUI.

Plain SSH X11 forwarding with `ssh -Y` is another display transport, but RViz's
OpenGL support and responsiveness depend on that setup. The native desktop keeps
OpenGL rendering on the lab machine; no local ROS installation or cross-machine
DDS configuration is needed.
