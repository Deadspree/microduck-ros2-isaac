#!/usr/bin/env bash
# Share the host's display; no virtual X server, VNC, window manager or web UI.
set -euo pipefail
mkdir -p "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR"
xdpyinfo >/dev/null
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
ros2 launch xgoduck_sim mujoco_sim.launch.py web_enabled:=false > /tmp/xgoduck-simulation.log 2>&1 &
simulation_pid=$!
children+=("$simulation_pid")
/bin/bash /workspace/robots/xgoduck/simulation/ros2/launch_rviz.sh > /tmp/xgoduck-rviz.log 2>&1 &
children+=("$!")
echo "RViz is opening on the local lab display $DISPLAY. Logs: /tmp/xgoduck-{rviz,simulation}.log"
# Keep the simulation available if the user closes and reopens RViz.
wait "$simulation_pid"
