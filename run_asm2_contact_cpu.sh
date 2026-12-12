#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=${RM27_CONTACT_OUTPUT_RELATIVE:-.agents/runs/contact-s0-sweep}
cpu_limit=${RM27_CONTACT_CPUS:-1}
if [[ ${1:-} == --cpus ]]; then
  cpu_limit=${2:?Expected a Docker CPU quota}
  shift 2
fi
container_name=${RM27_CONTACT_CONTAINER_NAME:-rm27-contact-cpu}
mkdir -p "$project_dir/$output_relative"

python_entry='set -e
export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim
source /isaac-sim/setup_python_env.sh
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
exec /isaac-sim/kit/python/bin/python3 "$@"'

exec docker run --rm --init --network none --cpus "$cpu_limit" --name "$container_name" \
  --user "$(id -u):$(id -g)" --ulimit core=0 \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
  --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
  --env MUJOCO_GL=disable --env PYTHONHASHSEED=0 \
  --env TMPDIR=/dev/shm \
  --env RM27_CONTACT_CPUS="$cpu_limit" \
  --env RM27_CONTACT_CONTROLLER="${RM27_CONTACT_CONTROLLER:-}" \
  --env RM27_CONTACT_BASELINE_OUTPUT="${RM27_CONTACT_BASELINE_OUTPUT:-}" \
  --env PYTHONPATH=/workspace/.agents/runtime-site:/workspace/src:/workspace \
  --mount "type=bind,src=$project_dir,dst=/workspace,readonly" \
  --mount "type=bind,src=$project_dir/$output_relative,dst=/workspace/$output_relative" \
  --workdir /workspace --entrypoint /bin/bash \
  sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e \
  -c "$python_entry" rm27-python "$@"
