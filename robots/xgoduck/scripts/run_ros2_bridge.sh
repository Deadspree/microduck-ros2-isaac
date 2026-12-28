#!/usr/bin/env bash
# Read-only physical commissioning; this helper never enables motion forwarding.
set -euo pipefail
project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
image=xgoduck-ros2:bridge
container=xgoduck-bridge
case "${1:-help}" in
    build)
        exec docker build -t "$image" -f "$project_dir/robots/xgoduck/hardware/ros2/Dockerfile" "$project_dir"
        ;;
    probe)
        if [[ $# != 2 ]]; then echo 'Usage: run_ros2_bridge.sh probe http://ROBOT_IP:9527' >&2; exit 1; fi
        export PYTHONPATH="$project_dir/ros2_ws/src/xgoduck/xgoduck_bridge${PYTHONPATH:+:$PYTHONPATH}"
        exec python3 -m xgoduck_bridge.client "$2"
        ;;
    viewer-build)
        exec docker build -t xgoduck-ros2:tof-viewer \
            -f "$project_dir/robots/xgoduck/hardware/ros2/desktop.Dockerfile" "$project_dir"
        ;;
    viewer)
        docker container inspect "$container" >/dev/null
        if docker container inspect xgoduck-tof-viewer >/dev/null 2>&1; then
            echo 'The ToF viewer is already running; close its window before reopening it.'
            exit 0
        fi
        if [[ ! ${DISPLAY:-} =~ ^(:|unix:)([0-9]+)(\.[0-9]+)?$ ]]; then
            echo 'Run viewer from a terminal on the lab graphical desktop with a local DISPLAY.' >&2
            exit 1
        fi
        display_socket="/tmp/.X11-unix/X${BASH_REMATCH[2]}"
        [[ -S "$display_socket" ]] || { echo "Missing display socket: $display_socket" >&2; exit 1; }
        command -v xauth >/dev/null
        auth_dir="$project_dir/work/xgoduck/hardware/local-display"
        mkdir -p "$auth_dir"
        chmod 700 "$auth_dir"
        auth_file=$(mktemp "$auth_dir/Xauthority.XXXXXX")
        chmod 600 "$auth_file"
        if ! xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth_file" nmerge -; then
            rm -f "$auth_file"; exit 1
        fi
        if [[ ! -s "$auth_file" ]]; then
            rm -f "$auth_file"
            echo 'No display credential found; run from the logged-in lab desktop terminal.' >&2
            exit 1
        fi
        viewer_args=(
            --user "$(id -u):$(id -g)" --env HOME=/tmp
            --network "container:$container" --ipc "container:$container" --env ROS_DOMAIN_ID=83
            --env "DISPLAY=$DISPLAY" --env XAUTHORITY=/tmp/host-display-auth
            --env QT_QPA_PLATFORM=xcb
            --mount "type=bind,source=$display_socket,target=$display_socket,readonly"
            --mount "type=bind,source=$auth_file,target=/tmp/host-display-auth,readonly"
        )
        if ! docker run --rm "${viewer_args[@]}" xgoduck-ros2:tof-viewer xdpyinfo >/dev/null; then
            rm -f "$auth_file"; exit 1
        fi
        if ! docker run --detach --rm --init --name xgoduck-tof-viewer \
            "${viewer_args[@]}" xgoduck-ros2:tof-viewer; then
            rm -f "$auth_file"; exit 1
        fi
        ;;
    start)
        if [[ $# != 2 ]]; then echo 'Usage: run_ros2_bridge.sh start http://ROBOT_IP:9527' >&2; exit 1; fi
        # Validate the origin and read its status before starting continuous polling.
        bash "$project_dir/robots/xgoduck/scripts/run_ros2_bridge.sh" probe "$2"
        exec docker run --detach --rm --init --ipc=shareable --name "$container" \
            --user "$(id -u):$(id -g)" -e HOME=/tmp "$image" \
            ros2 launch xgoduck_bridge runtime_bridge.launch.py "robot_url:=$2"
        ;;
    shell)
        exec docker exec -it "$container" /bin/bash /xgoduck_entrypoint.sh \
            env 'PS1=xgoduck-bridge:\w\$ ' bash --noprofile --norc
        ;;
    stop)
        if docker container inspect xgoduck-tof-viewer >/dev/null 2>&1; then
            docker stop -t 10 xgoduck-tof-viewer
        fi
        exec docker stop -t 10 "$container"
        ;;
    check-tof)
        exec docker exec "$container" /bin/bash /xgoduck_entrypoint.sh \
            ros2 run xgoduck_bridge validate_tof
        ;;
    *)
        echo 'Usage: bash robots/xgoduck/scripts/run_ros2_bridge.sh {build|probe URL|start URL|shell|check-tof|viewer-build|viewer|stop}'
        ;;
esac
