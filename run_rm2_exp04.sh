#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp04
output_dir=$project_dir/$output_relative
mkdir -p "$output_dir/cache/kit" "$output_dir/cache/user" "$output_dir/cache/home" "$output_dir/tmp"

image=sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e

echo "[rm2-exp04] CUDA tensor and IsaacFlight smoke"
docker run --rm --gpus all --network none --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env "HOME=/sf/$output_relative/cache/home" --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 --env "TMPDIR=/sf/$output_relative/tmp" \
  --env PYTHONPATH=/sf/vendor/python:/sf/src:/sf --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$output_dir,dst=/sf/$output_relative" \
  --mount "type=bind,src=$output_dir/cache/kit,dst=/isaac-sim/kit/cache" \
  --workdir /sf --entrypoint /bin/bash "$image" -c \
  'set -e; export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim/apps; \
   source /isaac-sim/setup_python_env.sh; export RESOURCE_NAME=IsaacSim LD_PRELOAD=/isaac-sim/kit/libcarb.so; \
   exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp04 --smoke --plant-smoke \
   --experiment-id rm2-exp04 --output "$0"' "$output_relative"

echo "[rm2-exp04] 32-update critic warm-up plus bounded CUDA PPO"
timeout --signal=TERM --kill-after=20s 2100s docker run --rm --gpus all --network none \
  --name rm27-rm2-exp04-ppo --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env "HOME=/sf/$output_relative/cache/home" --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 --env "TMPDIR=/sf/$output_relative/tmp" \
  --env PYTHONPATH=/sf/vendor/python:/sf/src:/sf --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$output_dir,dst=/sf/$output_relative" \
  --mount "type=bind,src=$output_dir/cache/kit,dst=/isaac-sim/kit/cache" \
  --workdir /sf --entrypoint /bin/bash "$image" -c \
  'set -e; export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim/apps; \
   source /isaac-sim/setup_python_env.sh; export RESOURCE_NAME=IsaacSim LD_PRELOAD=/isaac-sim/kit/libcarb.so; \
   exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp04 \
   --experiment-id rm2-exp04 --output "$0" --critic-warmup-updates 32 --updates 192 \
   --envs 128 --rollout-steps 64 --epochs 2 --minibatches 8 --learning-rate 5e-5 \
   --actor-learning-rate 1e-5 --clip 0.10 --initial-std 0.16 --bc-anchor-weight 0.15 \
   --freeze-log-std-updates 64 --checkpoint-every 32 --max-minutes 30' "$output_relative"

echo "[rm2-exp04] Periodic 81-case live MuJoCo selection"
candidate_args=(--candidate "bc=$output_relative/../rm2-exp03b/candidate_v2_bc.pt")
for checkpoint in "$output_dir"/actor_checkpoint_*.pt; do
  [[ -f "$checkpoint" ]] || continue
  label=$(basename "$checkpoint" .pt)
  candidate_args+=(--candidate "$label=$output_relative/$label.pt")
done
bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.rm2_exp04_eval \
  --output "$output_relative/evaluations" "${candidate_args[@]}"

winner_path=$(python3 - "$output_dir/evaluations/selection.json" <<'PY'
import json,sys
obj=json.load(open(sys.argv[1]))
label=obj['winner_label']
print(obj['candidate_summaries'][label]['candidate_path'])
PY
)

echo "[rm2-exp04] Full matched Step-A regression replay for $winner_path"
cold_root=/home/dsa-cli/.codex/worktrees/rl-recovery-research/RM27_Agile_Flight_RL_Project
regression_dir=$output_dir/regression-audit
mkdir -p "$regression_dir"
docker run --rm --network none --cpus 1 --user "$(id -u):$(id -g)" --ulimit core=0 \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
  --env PYTHONPATH=/workspace/vendor/python:/workspace/src:/workspace \
  --mount "type=bind,src=$project_dir,dst=/workspace,readonly" \
  --mount "type=bind,src=$regression_dir,dst=/workspace/$output_relative/regression-audit" \
  --mount "type=bind,src=$cold_root,dst=/cold,readonly" \
  --workdir /workspace --entrypoint /bin/bash "$image" -c \
  'exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp04_regression \
   --candidate "$0" --cold-root /cold/.agents/runs/recovery-local-20261130 \
   --output "$1"' \
  "/workspace/$winner_path" "/workspace/$output_relative/regression-audit"

echo "[rm2-exp04] Completed. No checkpoint adoption is performed."
