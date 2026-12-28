#!/usr/bin/env bash
set -euo pipefail
config=/workspace/ros2_ws/src/xgoduck/xgoduck_sim/rviz/frames.rviz
if [[ -n ${XGODUCK_RVIZ_FPS:-} ]]; then
    python - "$config" /tmp/xgoduck-local.rviz "$XGODUCK_RVIZ_FPS" <<'PY'
from pathlib import Path
import sys
import yaml
source, destination, rate = sys.argv[1:]
fps = int(rate)
if not 1 <= fps <= 60:
    raise ValueError('XGODUCK_RVIZ_FPS must be between 1 and 60')
config = yaml.safe_load(Path(source).read_text())
config['Visualization Manager']['Global Options']['Frame Rate'] = fps
Path(destination).write_text(yaml.safe_dump(config, sort_keys=False))
PY
    config=/tmp/xgoduck-local.rviz
fi
exec rviz2 -d "$config" --ros-args -p use_sim_time:=true
