#!/usr/bin/env bash
# One container for the simulation and the terminals used to inspect its graph.
set -euo pipefail
project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
image=xgoduck-ros2:sim
container=xgoduck-sim
case "${1:-help}" in
    build)
        python3 "$project_dir/robots/xgoduck/scripts/fetch_xgoduck.py" --check
        docker build -t "$image" \
            -f "$project_dir/robots/xgoduck/simulation/ros2/Dockerfile" "$project_dir"
        ;;
    desktop-build)
        bash "$project_dir/robots/xgoduck/scripts/run_ros2_sim.sh" build
        docker build -t xgoduck-ros2:desktop \
            -f "$project_dir/robots/xgoduck/simulation/ros2/desktop.Dockerfile" "$project_dir"
        ;;
    desktop-start)
        python3 "$project_dir/robots/xgoduck/scripts/fetch_xgoduck.py" --check
        password_file="$project_dir/work/xgoduck/desktop/vnc-password"
        python3 - "$password_file" <<'PY'
import os
from pathlib import Path
import secrets
import string
import sys
p = Path(sys.argv[1])
p.parent.mkdir(parents=True, exist_ok=True)
try:
    fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
except FileExistsError:
    pass
else:
    with os.fdopen(fd, 'w') as f:
        f.write(''.join(secrets.choice(string.ascii_letters + string.digits) for _ in range(8)) + '\n')
PY
        echo "VNC password is stored locally in $password_file (read it in your SSH terminal)."
        exec docker run --detach --rm --init --name "$container" \
            --user "$(id -u):$(id -g)" -e HOME=/tmp \
            --mount "type=bind,source=$project_dir,target=/workspace,readonly" \
            --mount "type=bind,source=$password_file,target=/run/xgoduck-vnc-password,readonly" \
            --publish 127.0.0.1:5901:5900 xgoduck-ros2:desktop
        ;;
    local-start)
        if [[ ! ${DISPLAY:-} =~ ^(:|unix:)([0-9]+)(\.[0-9]+)?$ ]]; then
            echo 'Run local-start from a terminal on the lab desktop with a local DISPLAY (for example :0).' >&2
            exit 1
        fi
        display_socket="/tmp/.X11-unix/X${BASH_REMATCH[2]}"
        if [[ ! -S "$display_socket" ]]; then
            echo "Local display socket is unavailable: $display_socket" >&2
            exit 1
        fi
        if ! command -v xauth >/dev/null; then
            echo 'The lab desktop needs xauth to share its display credential with Docker.' >&2
            exit 1
        fi
        if docker container inspect "$container" >/dev/null 2>&1; then
            echo 'Stop the existing simulation first: bash robots/xgoduck/scripts/run_ros2_sim.sh stop' >&2
            exit 1
        fi
        python3 "$project_dir/robots/xgoduck/scripts/fetch_xgoduck.py" --check
        auth_dir="$project_dir/work/xgoduck/local-display"
        mkdir -p "$auth_dir"
        chmod 700 "$auth_dir"
        auth_file=$(mktemp "$auth_dir/Xauthority.XXXXXX")
        chmod 600 "$auth_file"
        # FamilyWild lets the same credential work with Docker's hostname.
        # The credential remains in an owner-only file, never command output.
        if ! xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth_file" nmerge -; then
            rm -f "$auth_file"
            exit 1
        fi
        if [[ ! -s "$auth_file" ]]; then
            rm -f "$auth_file"
            echo 'No Xauthority credential found. Run from the logged-in lab desktop terminal.' >&2
            exit 1
        fi
        local_args=(
            --user "$(id -u):$(id -g)" -e HOME=/tmp
            --env "DISPLAY=$DISPLAY" --env XAUTHORITY=/tmp/xgoduck-host-display-auth
            --env QT_QPA_PLATFORM=xcb
            --env "XGODUCK_RVIZ_FPS=${XGODUCK_RVIZ_FPS:-30}"
            --mount "type=bind,source=$display_socket,target=$display_socket,readonly"
            --mount "type=bind,source=$auth_file,target=/tmp/xgoduck-host-display-auth,readonly"
            --mount "type=bind,source=$project_dir,target=/workspace,readonly"
        )
        if ! docker run --rm "${local_args[@]}" xgoduck-ros2:desktop xdpyinfo >/dev/null; then
            rm -f "$auth_file"
            echo 'Docker could not connect to the local display; check DISPLAY and XAUTHORITY in this desktop session.' >&2
            exit 1
        fi
        echo "Opening RViz directly on the lab desktop ($DISPLAY)."
        if ! docker run --detach --rm --init --name "$container" \
            "${local_args[@]}" xgoduck-ros2:desktop \
            /bin/bash /workspace/robots/xgoduck/simulation/ros2/local_entrypoint.sh; then
            rm -f "$auth_file"
            exit 1
        fi
        ;;
    start)
        python3 "$project_dir/robots/xgoduck/scripts/fetch_xgoduck.py" --check
        exec docker run --rm --init --name "$container" \
            --user "$(id -u):$(id -g)" -e HOME=/tmp \
            --mount "type=bind,source=$project_dir,target=/workspace,readonly" \
            --publish 127.0.0.1:8765:8765 "$image"
        ;;
    shell)
        exec docker exec -it "$container" /bin/bash /xgoduck_entrypoint.sh \
            env 'PS1=xgoduck-ros2:\w\$ ' bash --noprofile --norc
        ;;
    rviz)
        exec docker exec --detach "$container" /bin/bash /xgoduck_entrypoint.sh \
            /bin/bash -c 'exec /bin/bash /workspace/robots/xgoduck/simulation/ros2/launch_rviz.sh >> /tmp/xgoduck-rviz.log 2>&1'
        ;;
    graph)
        exec docker exec --detach "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run rqt_graph rqt_graph
        ;;
    check)
        shift
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_sim validate_sim "$@"
        ;;
    check-motion)
        shift
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_sim validate_velocity "$@"
        ;;
    check-frames)
        shift
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_sim validate_frames "$@"
        ;;
    check-description)
        shift
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_sim validate_description "$@"
        ;;
    check-scan)
        shift
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_sim validate_scan "$@"
        ;;
    stop)
        exec docker stop -t 10 "$container"
        ;;
    *)
        echo 'Usage: bash robots/xgoduck/scripts/run_ros2_sim.sh {build|start|desktop-build|desktop-start|local-start|shell|rviz|graph|check|check-motion|check-frames|check-description|check-scan|stop}'
        ;;
esac
