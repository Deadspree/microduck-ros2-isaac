#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
export UV_CACHE_DIR="${UV_CACHE_DIR:-$project_dir/work/shared/uv-cache}"
python_exe="$project_dir/work/xgoduck/env/bin/python"
if [[ ! -x "$python_exe" ]]; then
    uv venv "$project_dir/work/xgoduck/env" --python 3.12
fi
uv pip install --python "$python_exe" \
    'mujoco==3.10.0' 'onnxruntime==1.24.4' 'numpy==2.4.1' \
    'scipy==1.17.0' 'colorama==0.4.6' 'matplotlib==3.10.9'
"$python_exe" -c 'import mujoco, onnxruntime; print("MuJoCo", mujoco.__version__, "ONNX Runtime", onnxruntime.__version__)'
