#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130
mkdir -p "$project_dir/$output_relative"
mkdir -p "$project_dir/$output_relative/tmp"
python_entry='set -e
export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim/apps
source /isaac-sim/setup_python_env.sh
export RESOURCE_NAME=IsaacSim LD_PRELOAD=/isaac-sim/kit/libcarb.so
exec /isaac-sim/kit/python/bin/python3 "$@"'
exec docker run --rm --init --network none --cpus 1 --name rm27-recovery-local \
 --user "$(id -u):$(id -g)" --ulimit core=0 \
 --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
 --env "TMPDIR=/workspace/$output_relative/tmp" \
 --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
 --env "PYTHONPATH=/workspace/vendor/python:/workspace/src:/workspace" \
 --mount "type=bind,src=$project_dir,dst=/workspace,readonly" \
 --mount "type=bind,src=$project_dir/$output_relative,dst=/workspace/$output_relative" \
 --workdir /workspace --entrypoint /bin/bash \
 sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e \
 -c "$python_entry" rm27-python "$@"
