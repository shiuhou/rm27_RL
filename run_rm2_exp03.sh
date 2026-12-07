#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp03
eval_relative=.agents/runs/recovery-local-20261130/rm2-matched-evaluation/rm2-exp03-stage1
mkdir -p "$project_dir/$output_relative" "$project_dir/$eval_relative"

episodes=${RM2_EXP03_EPISODES:-200}
dagger_episodes=${RM2_EXP03_DAGGER_EPISODES:-32}
epochs=${RM2_EXP03_EPOCHS:-2}

echo "[rm2-exp03] Stage 1 multi-axis teacher and DAgger collection"
bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.rm2_exp03 \
  --output "$output_relative" --episodes "$episodes" \
  --dagger-episodes "$dagger_episodes" --epochs "$epochs"

echo "[rm2-exp03] Stage 1 corrected live MuJoCo evaluation"
bash "$project_dir/run_asm2_local_recovery.sh" \
  ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py" \
  --live-candidate --candidate-path "$output_relative/candidate_v2_bc.pt" \
  --output-label rm2-exp03-stage1

summary_path="$project_dir/$eval_relative/summary.json"
gate_path="$project_dir/$output_relative/stage1_gate.json"
python3 - "$summary_path" "$gate_path" <<'PY'
import json
import sys

summary_path, gate_path = sys.argv[1:]
summary = json.load(open(summary_path))
live = summary.get("live_candidate", summary)
gates = live.get("by_gate", {})
synthetic = gates.get("live_synthetic_grid", {}).get("classifications", {})
faessler = gates.get("live_faessler_r15", {}).get("classifications", {})
result = {
    "experiment_id": "rm2-exp03",
    "stage": "stage1_hard_gate",
    "synthetic_pass": synthetic.get("PASS", 0),
    "synthetic_denominator": gates.get("live_synthetic_grid", {}).get("cases", 0),
    "faessler_pass": faessler.get("PASS", 0),
    "faessler_denominator": gates.get("live_faessler_r15", {}).get("cases", 0),
    "required_synthetic_pass": 18,
    "required_faessler_pass": 15,
}
result["passed"] = (result["synthetic_pass"] >= result["required_synthetic_pass"] and
                     result["faessler_pass"] >= result["required_faessler_pass"])
json.dump(result, open(gate_path, "w"), indent=2)
open(gate_path, "a").write("\n")
print(json.dumps(result, indent=2))
if not result["passed"]:
    raise SystemExit("R-M2 rm2-exp03 Stage 1 gate failed. GPU PPO is intentionally skipped.")
PY

echo "[rm2-exp03] Stage 2 critic warm-up and conservative GPU PPO"
source "$project_dir/docker/isaac-runtime/launch.sh"
mkdir -p "$project_dir/$output_relative/cache/kit" "$project_dir/$output_relative/cache/user" \
  "$project_dir/$output_relative/cache/home" "$project_dir/$output_relative/tmp"
exec timeout --signal=TERM --kill-after=20s 2100s "${docker_command[@]}" run --rm --gpus all --network none \
  --name rm27-rm2-exp03 --shm-size=2g --memory=48g --cpus=16 --ulimit core=0 --init \
  --user "$(id -u):$(id -g)" --env "HOME=/sf/$output_relative/cache/home" \
  --env "XDG_CACHE_HOME=/sf/$output_relative/cache/user" --env ACCEPT_EULA=Y --env PRIVACY_CONSENT=N \
  --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
  --env "TMPDIR=/sf/$output_relative/tmp" --env PYTHONPATH=/sf/src:/sf \
  --env OMP_NUM_THREADS=4 --env OPENBLAS_NUM_THREADS=1 --env NVIDIA_DRIVER_CAPABILITIES=all \
  --tmpfs "/isaac-sim/kit/data:uid=$(id -u),gid=$(id -g),mode=0700" \
  --tmpfs "/isaac-sim/kit/logs:uid=$(id -u),gid=$(id -g),mode=0700" \
  --mount "type=bind,src=$project_dir,dst=/sf,readonly" \
  --mount "type=bind,src=$project_dir/$output_relative,dst=/sf/$output_relative" \
  --mount "type=bind,src=$project_dir/$output_relative/cache/kit,dst=/isaac-sim/kit/cache" \
  --workdir /sf --entrypoint /isaac-sim/python.sh "$image" -m rm27_asm2.rm2_training \
  --experiment-id rm2-exp03 --output "$output_relative" \
  --init-checkpoint "$output_relative/candidate_v2_bc.pt" \
  --critic-warmup-updates 32 --updates 256 --envs 128 --rollout-steps 64 \
  --epochs 2 --minibatches 8 --learning-rate 1e-4 --actor-learning-rate 3e-5 \
  --initial-std 0.18 --checkpoint-every 32 --max-minutes 30
