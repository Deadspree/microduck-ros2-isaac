#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export MESA_SHADER_CACHE_DIR="${MESA_SHADER_CACHE_DIR:-$project_dir/work/xgoduck/cache/mesa}"
if [[ ${XGODUCK_SOFTWARE_RENDER:-0} == 1 ]]; then
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
fi
exec "$project_dir/work/xgoduck/env/bin/python" "$project_dir/robots/xgoduck/scripts/run_xgoduck_behaviors.py" "$@"
