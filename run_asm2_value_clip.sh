#!/usr/bin/env bash
# Existing fixed CPU runtime; this experiment has its own frozen budget.
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$project_dir/docker/isaac-runtime/launch.sh"
exec "${docker_command[@]}" run --rm --init --network none \
  --name rm27-v3-value-clip \
  --user "$(id -u):$(id -g)" --ulimit core=0 \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
  --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
  --env "PYTHONPATH=/workspace/src:/workspace:/workspace/.agents/runs/n1-r9-normal-entry/native-actor-episode-v1/runtime-site" \
  --mount "type=bind,src=$project_dir,dst=/workspace" --workdir /workspace \
  --entrypoint /isaac-sim/python.sh \
  sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e \
  -m rm27_asm2.value_clip_experiment "$@"
