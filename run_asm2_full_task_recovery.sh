#!/usr/bin/env bash
# Fixed runtime for the paired reward candidate. No timeout or auto-restart.
# `run` still requires the new study-bound approval file checked by Python.
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$project_dir/docker/isaac-runtime/launch.sh"
recovery_image=sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e
recovery_overlay=.agents/runs/n1-r9-normal-entry/native-actor-episode-v1/runtime-site
if [[ ! -f "$project_dir/$recovery_overlay/mujoco/libmujoco.so.3.12.0" ]]; then
  echo "Pinned MuJoCo 3.12.0 overlay is missing; stop without building a model." >&2
  exit 2
fi
recovery_module=rm27_asm2.full_task_recovery_experiment
if [[ ${1:-} == offline ]]; then
  recovery_module=rm27_asm2.full_task_recovery_diagnostics
  shift
elif [[ ${1:-} == approach-offline ]]; then
  recovery_module=rm27_asm2.full_task_approach_diagnostics
  shift
fi
exec "${docker_command[@]}" run --rm --init --network none --gpus all \
  --user "$(id -u):$(id -g)" --ulimit core=0 \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
  --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
  --env "PYTHONPATH=/workspace/src:/workspace:/workspace/$recovery_overlay" \
  --mount "type=bind,src=$project_dir,dst=/workspace" --workdir /workspace \
  --entrypoint /isaac-sim/python.sh "$recovery_image" -m "$recovery_module" "$@"
