#!/usr/bin/env bash
# A standard X11 desktop: real RViz/rqt windows, no browser or ROS network bridge.
set -euo pipefail
umask 077
mkdir -p "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR"
if [[ ! -s /run/xgoduck-vnc-password ]]; then
    echo 'Missing VNC password file; use run_ros2_sim.sh desktop-start.' >&2
    exit 1
fi
tigervncpasswd -f < /run/xgoduck-vnc-password > /tmp/xgoduck-vnc-auth
touch "$XAUTHORITY"
desktop_cookie=$(python -c 'import secrets; print(secrets.token_hex(16))')
xauth -f "$XAUTHORITY" add "$DISPLAY" . "$desktop_cookie"
unset desktop_cookie

children=()
cleanup() {
    trap - EXIT INT TERM
    if ((${#children[@]})); then
        kill "${children[@]}" 2>/dev/null || true
        wait "${children[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 0' INT TERM
Xvfb "$DISPLAY" -screen 0 1280x900x24 -nolisten tcp -auth "$XAUTHORITY" > /tmp/xgoduck-xserver.log 2>&1 &
children+=("$!")
for attempt in {1..100}; do
    if xdpyinfo >/dev/null 2>&1; then break; fi
    sleep .1
done
xdpyinfo >/dev/null
openbox --sm-disable > /tmp/xgoduck-window-manager.log 2>&1 &
children+=("$!")
x11vnc -display "$DISPLAY" -auth "$XAUTHORITY" -rfbauth /tmp/xgoduck-vnc-auth \
    -rfbport 5900 -listen 0.0.0.0 -input KMBC -input_eagerly -nonap -nowait_bog \
    -wait 20 -defer 20 -forever -shared -noxdamage -quiet \
    > /tmp/xgoduck-vnc.log 2>&1 &
children+=("$!")
ros2 launch xgoduck_sim mujoco_sim.launch.py web_enabled:=false > /tmp/xgoduck-simulation.log 2>&1 &
children+=("$!")
core_children=("${children[@]}")
rviz2 -d /workspace/ros2_ws/src/xgoduck/xgoduck_sim/rviz/frames.rviz \
    --ros-args -p use_sim_time:=true > /tmp/xgoduck-rviz.log 2>&1 &
children+=("$!")
xterm -title 'XGO ROS 2 terminal' -fa Monospace -fs 10 -geometry 100x7+20+760 \
    -e env 'PS1=xgoduck-ros2:\w\$ ' /bin/bash --noprofile --norc > /tmp/xgoduck-terminal.log 2>&1 &
children+=("$!")
echo 'Native RViz desktop starting. Connect your VNC client through SSH to lab localhost:5901.'
echo 'Application logs are in /tmp/xgoduck-{rviz,simulation,vnc}.log inside this container.'
# Closing RViz leaves the desktop and simulation available for reopening it.
wait -n "${core_children[@]}"
