#!/usr/bin/env bash
set -euo pipefail
runtime_env="$1"
fp_repo="$2"
session_dir="$3"
mode="${4:-run}"
test -x "$runtime_env/bin/python" || { echo 'FP Python environment not found'; exit 2; }
test -f "$fp_repo/estimater.py" || { echo 'FoundationPose repository not found'; exit 2; }
export PATH="$runtime_env/bin:$PATH"
export CUDA_HOME="$runtime_env"
export CPATH="$runtime_env/include:${CPATH:-}"
for include_dir in "$runtime_env"/lib/python3.11/site-packages/nvidia/*/include; do
    export CPATH="$include_dir:$CPATH"
done
export LIBRARY_PATH="/usr/lib/wsl/lib:$runtime_env/lib:${LIBRARY_PATH:-}"
export LD_LIBRARY_PATH="$runtime_env/lib:/usr/lib/wsl/lib:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 MKL_NUM_THREADS=4 MAX_JOBS=2
export CC=/usr/bin/gcc CXX=/usr/bin/g++
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
cd "$fp_repo"
exec "$runtime_env/bin/python" "$script_dir/fp_backend.py" "$session_dir" "$fp_repo" "$mode"
