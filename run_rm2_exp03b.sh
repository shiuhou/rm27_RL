#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b
source_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp03
eval_relative=.agents/runs/recovery-local-20261130/rm2-matched-evaluation/rm2-exp03b-stage1
mkdir -p "$project_dir/$output_relative" "$project_dir/$eval_relative"

bc_epochs=${RM2_EXP03B_BC_EPOCHS:-35}
dagger_epochs=${RM2_EXP03B_DAGGER_EPOCHS:-18}
dagger_episodes=${RM2_EXP03B_DAGGER_EPISODES:-32}

echo "[rm2-exp03b] CUDA full-sequence BC and DAgger"
mkdir -p "$project_dir/$output_relative/cache/kit" "$project_dir/$output_relative/cache/user" \
  "$project_dir/$output_relative/cache/home" "$project_dir/$output_relative/tmp"
timeout --signal=TERM --kill-after=20s 2100s docker run --rm --gpus all --network none \
  --name rm27-rm2-exp03b-stage1 --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env "HOME=/sf/$output_relative/cache/home" \
  --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 --env "TMPDIR=/sf/$output_relative/tmp" \
  --env PYTHONPATH=/sf/vendor/python:/sf/src:/sf --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$project_dir/$output_relative,dst=/sf/$output_relative" \
  --workdir /sf --entrypoint /bin/bash \
  sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e \
  -c 'set -e; export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim/apps; \
      source /isaac-sim/setup_python_env.sh; export RESOURCE_NAME=IsaacSim LD_PRELOAD=/isaac-sim/kit/libcarb.so; \
      exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp03 \
      --stage1b --output "$0" --source-output "$1" --device cuda:0 --batch-size 32 \
      --bc-epochs "$2" --dagger-epochs "$3" --dagger-episodes "$4"' \
  "$output_relative" "$source_relative" "$bc_epochs" "$dagger_epochs" "$dagger_episodes"

echo "[rm2-exp03b] Stage 1 corrected live MuJoCo gate"
bash "$project_dir/run_asm2_local_recovery.sh" \
  ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py" \
  --live-candidate --candidate-path "$output_relative/candidate_v2_bc.pt" \
  --output-label rm2-exp03b-stage1

summary_path="$project_dir/$eval_relative/summary.json"
gate_path="$project_dir/$output_relative/stage1_gate.json"
python3 - "$summary_path" "$gate_path" <<'PY'
import json
import sys

summary_path, gate_path = sys.argv[1:]
summary = json.load(open(summary_path))
live = summary.get("live_candidate", summary)
gates = live["by_gate"]
synthetic = gates["live_synthetic_grid"]["classifications"]
faessler = gates["live_faessler_r15"]["classifications"]
result = {
    "experiment_id": "rm2-exp03b",
    "stage": "stage1_hard_gate",
    "synthetic_pass": synthetic["PASS"], "synthetic_denominator": gates["live_synthetic_grid"]["cases"],
    "faessler_pass": faessler["PASS"], "faessler_denominator": gates["live_faessler_r15"]["cases"],
    "required_synthetic_pass": 20, "required_faessler_pass": 18,
    "classification_counts": live["classifications"],
    "allocation_veto": live["allocation_veto"],
    "motor_saturation_recorded": live["motor_saturation_recorded"],
    "candidate_path": live["candidate_path"], "candidate_sha256": live["candidate_sha256"],
}
result["passed"] = (result["synthetic_pass"] >= result["required_synthetic_pass"] and
                     result["faessler_pass"] >= result["required_faessler_pass"] and
                     result["classification_counts"]["INVALID"] == 0 and
                     result["classification_counts"]["SURVIVAL_UNKNOWN"] == 0)
json.dump(result, open(gate_path, "w"), indent=2)
open(gate_path, "a").write("\n")
print(json.dumps(result, indent=2))
if not result["passed"]:
    raise SystemExit("R-M2 rm2-exp03b Stage 1 gate failed. GPU PPO is intentionally skipped.")
PY

echo "[rm2-exp03b] Critic warm-up and conservative CUDA PPO"
source "$project_dir/docker/isaac-runtime/launch.sh"
mkdir -p "$project_dir/$output_relative/cache/kit" "$project_dir/$output_relative/cache/user" \
  "$project_dir/$output_relative/cache/home" "$project_dir/$output_relative/tmp"
timeout --signal=TERM --kill-after=20s 2100s "${docker_command[@]}" run --rm --gpus all --network none \
  --name rm27-rm2-exp03b-ppo --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env "HOME=/sf/$output_relative/cache/home" \
  --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 --env "TMPDIR=/sf/$output_relative/tmp" \
  --env PYTHONPATH=/sf/src:/sf --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 \
  --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$project_dir/$output_relative,dst=/sf/$output_relative" \
  --mount "type=bind,src=$project_dir/$output_relative/cache/kit,dst=/isaac-sim/kit/cache" \
  --workdir /sf --entrypoint /isaac-sim/python.sh "$image" -m rm27_asm2.rm2_training \
  --experiment-id rm2-exp03b --output "$output_relative" \
  --init-checkpoint "$output_relative/candidate_v2_bc.pt" \
  --critic-warmup-updates 32 --freeze-log-std-updates 32 --updates 256 \
  --envs 128 --rollout-steps 64 --epochs 2 --minibatches 8 \
  --learning-rate 1e-4 --actor-learning-rate 3e-5 --initial-std 0.18 \
  --checkpoint-every 32 --max-minutes 30

echo "[rm2-exp03b] Live MuJoCo evaluation of final and best-survival checkpoints"
bash "$project_dir/run_asm2_local_recovery.sh" \
  ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py" \
  --live-candidate --candidate-path "$output_relative/candidate_v2.pt" \
  --output-label rm2-exp03b-final
bash "$project_dir/run_asm2_local_recovery.sh" \
  ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py" \
  --live-candidate --candidate-path "$output_relative/checkpoint_best_survival.pt" \
  --output-label rm2-exp03b-best-survival
