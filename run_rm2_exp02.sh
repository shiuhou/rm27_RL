#!/usr/bin/env bash
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$project_dir/docker/isaac-runtime/launch.sh"
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp02
mkdir -p "$project_dir/$output_relative/cache/kit" "$project_dir/$output_relative/cache/user" "$project_dir/$output_relative/cache/home" "$project_dir/$output_relative/tmp"
exec timeout --signal=TERM --kill-after=20s 2100s "${docker_command[@]}" run --rm --gpus all --network none \
  --name rm27-rm2-exp02 --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env "HOME=/sf/$output_relative/cache/home" --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
  --env "TMPDIR=/sf/$output_relative/tmp" \
  --env PYTHONPATH=/sf/src:/sf --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$project_dir/$output_relative,dst=/sf/$output_relative" \
  --mount "type=bind,src=$project_dir/$output_relative/cache/kit,dst=/isaac-sim/kit/cache" \
  --workdir /sf --entrypoint /isaac-sim/python.sh "$image" -m rm27_asm2.rm2_training \
  --experiment-id rm2-exp02 --output "$output_relative" "$@"
