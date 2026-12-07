#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp05
output_dir=$project_dir/$output_relative
image=sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e

mkdir -p "$output_dir/cache/kit" "$output_dir/cache/user" "$output_dir/cache/home" "$output_dir/tmp"

run_isaac() {
  local name=$1
  shift
  docker run --rm --gpus all --network none --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
    --name "$name" --user "$(id -u):$(id -g)" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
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
     exec /isaac-sim/kit/python/bin/python3 "$@"' rm27-python "$@"
}

echo "[rm2-exp05] CUDA tensor and IsaacFlight smoke"
run_isaac rm27-rm2-exp05-smoke -m rm27_asm2.rm2_exp05 --smoke --plant-smoke \
  --experiment-id rm2-exp05 --output "$output_relative"

echo "[rm2-exp05] Stage 1 high-velocity and feasible-overturn BC plus DAgger"
run_isaac rm27-rm2-exp05-stage1 \
  -m rm27_asm2.rm2_exp05 --stage1 --output "$output_relative" \
  --new-teacher-episodes 200 --dagger-episodes 32 --bc-epochs 35 \
  --dagger-epochs 18 --batch-size 32 --device cuda:0

echo "[rm2-exp05] Corrected Stage 1 live MuJoCo gate"
stage1_eval=$output_relative/evaluations/stage1
mkdir -p "$output_dir/evaluations"
bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.rm2_exp05_eval \
  --output "$stage1_eval" --candidate "stage1=$output_relative/candidate_v2_bc.pt"

python3 - "$output_dir/evaluations/stage1/selection.json" "$output_dir/stage1_gate.json" <<'PY'
import json
import sys

selection_path, gate_path = sys.argv[1:]
selection = json.load(open(selection_path))
live = selection["candidate_summaries"]["stage1"]
gates = live["by_gate"]
synthetic = gates["live_synthetic_grid"]["classifications"]
faessler = gates["live_faessler_r15"]["classifications"]
counts = live["classifications"]
result = {
    "experiment_id": "rm2-exp05",
    "stage": "stage1_hard_gate",
    "synthetic_pass": synthetic["PASS"],
    "synthetic_denominator": gates["live_synthetic_grid"]["cases"],
    "faessler_pass": faessler["PASS"],
    "faessler_denominator": gates["live_faessler_r15"]["cases"],
    "required_synthetic_pass": 23,
    "required_faessler_pass": 21,
    "classification_counts": counts,
    "allocation_veto": live["allocation_veto"],
    "motor_saturation_recorded": live["motor_saturation_recorded"],
    "candidate_path": live["candidate_path"],
    "candidate_sha256": live["candidate_sha256"],
}
result["passed"] = (
    result["synthetic_pass"] >= result["required_synthetic_pass"] and
    result["faessler_pass"] >= result["required_faessler_pass"] and
    counts["INVALID"] == 0 and counts["SURVIVAL_UNKNOWN"] == 0 and
    result["allocation_veto"] is False
)
json.dump(result, open(gate_path, "w"), indent=2)
open(gate_path, "a").write("\n")
print(json.dumps(result, indent=2))
if not result["passed"]:
    raise SystemExit("R-M2 rm2-exp05 Stage 1 gate failed. GPU PPO is intentionally skipped.")
PY

echo "[rm2-exp05] 32-update critic warm-up plus bounded CUDA PPO"
run_isaac rm27-rm2-exp05-ppo \
  -m rm27_asm2.rm2_exp05 --experiment-id rm2-exp05 --output "$output_relative" \
  --bc-checkpoint "$output_relative/candidate_v2_bc.pt" --critic-warmup-updates 32 \
  --updates 192 --envs 128 --rollout-steps 64 --epochs 2 --minibatches 8 \
  --learning-rate 5e-5 --actor-learning-rate 1e-5 --clip 0.10 --initial-std 0.16 \
  --bc-anchor-weight 0.045 --freeze-log-std-updates 64 --checkpoint-every 32 \
  --max-minutes 30

echo "[rm2-exp05] Periodic 81-case live MuJoCo selection"
candidate_args=(--candidate "stage1=$output_relative/candidate_v2_bc.pt")
for checkpoint in "$output_dir"/actor_checkpoint_*.pt; do
  [[ -f "$checkpoint" ]] || continue
  label=$(basename "$checkpoint" .pt)
  candidate_args+=(--candidate "$label=$output_relative/$label.pt")
done
bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.rm2_exp05_eval \
  --output "$output_relative/evaluations" "${candidate_args[@]}"

winner_path=$(python3 - "$output_dir/evaluations/selection.json" <<'PY'
import json
import sys
obj = json.load(open(sys.argv[1]))
label = obj["winner_label"]
print(obj["candidate_summaries"][label]["candidate_path"])
PY
)

echo "[rm2-exp05] Full matched 913-case regression replay for $winner_path"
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
  'exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp05_regression \
   --candidate "$0" --cold-root /cold/.agents/runs/recovery-local-20261130 \
   --output "$1"' \
  "/workspace/$winner_path" "/workspace/$output_relative/regression-audit"

echo "[rm2-exp05] Completed. No checkpoint adoption is performed."
