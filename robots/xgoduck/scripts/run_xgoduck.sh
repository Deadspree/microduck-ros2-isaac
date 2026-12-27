#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
python_exe="$project_dir/work/xgoduck/env/bin/python"
if [[ ! -x "$python_exe" ]]; then
    echo 'Run ./robots/xgoduck/scripts/setup_xgoduck_env.sh first.' >&2
    exit 1
fi
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export MESA_SHADER_CACHE_DIR="${MESA_SHADER_CACHE_DIR:-$project_dir/work/xgoduck/cache/mesa}"
if [[ ${XGODUCK_SOFTWARE_RENDER:-0} == 1 ]]; then
    mesa_vendor=/usr/share/glvnd/egl_vendor.d/50_mesa.json
    if [[ ! -f "$mesa_vendor" ]]; then
        echo "Mesa EGL vendor is missing: $mesa_vendor" >&2
        exit 1
    fi
    export __EGL_VENDOR_LIBRARY_FILENAMES="$mesa_vendor"
fi
exec "$python_exe" "$project_dir/robots/xgoduck/scripts/run_xgoduck_baseline.py" "$@"
