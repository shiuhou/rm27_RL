#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_relative=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp06
output_dir=$project_dir/$output_relative
image=sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e
if [[ -e "$output_dir/candidate_v2_bc.pt" ]]; then
  echo "Existing exp06 checkpoint at $output_dir" >&2
  exit 1
fi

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

echo "[rm2-exp06] CUDA and IsaacFlight smoke"
run_isaac rm27-rm2-exp06-smoke -m rm27_asm2.rm2_exp06 --smoke --plant-smoke \
  --experiment-id rm2-exp06 --output "$output_relative"

echo "[rm2-exp06] Stage 1 ultra-low-clearance BC and DAgger"
run_isaac rm27-rm2-exp06-stage1 \
  -m rm27_asm2.rm2_exp06 --stage1 --output "$output_relative" \
  --new-teacher-episodes 240 --dagger-episodes 32 --bc-epochs 35 \
  --dagger-epochs 18 --batch-size 32 --device cuda:0

if [[ ! -f "$output_dir/candidate_v2_bc.pt" ]]; then
  echo "Stage 1 did not produce candidate_v2_bc.pt" >&2
  exit 1
fi

echo "[rm2-exp06] 81-case live gate against exp05 BC"
bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.rm2_exp06_eval \
  --output "$output_relative/evaluations" \
  --candidate "exp05=.agents/runs/recovery-local-20261130/rm2_training/rm2-exp05/candidate_v2_bc.pt" \
  --candidate "exp06=$output_relative/candidate_v2_bc.pt"

python3 - "$output_dir/evaluations/selection.json" "$output_dir/stage1_gate.json" <<'PY'
import csv
import json
import sys
from pathlib import Path
selection_path, gate_path = sys.argv[1:]
selection = json.load(open(selection_path))
exp05 = selection["candidate_summaries"]["exp05"]
exp06 = selection["candidate_summaries"]["exp06"]
exp05_rows = list(csv.DictReader((Path(selection_path).parent / "exp05/scores.csv").open(newline="")))
exp06_rows = list(csv.DictReader((Path(selection_path).parent / "exp06/scores.csv").open(newline="")))
old = {(row["gate"], row["case_id"]): row["status"] for row in exp05_rows}
new = {(row["gate"], row["case_id"]): row["status"] for row in exp06_rows}
regressions = [key for key in old if old[key] == "PASS" and new.get(key) == "FAIL"]
r1 = exp06["by_gate"]["live_rm1_0.375m"]["classifications"]
faessler = exp06["by_gate"]["live_faessler_r15"]["classifications"]
synthetic = exp06["by_gate"]["live_synthetic_grid"]["classifications"]
result = {
    "experiment_id": "rm2-exp06",
    "stage": "stage1_hard_gate",
    "baseline_experiment": "rm2-exp05",
    "baseline_pass": exp05["classifications"]["PASS"],
    "candidate_pass": exp06["classifications"]["PASS"],
    "candidate_classification_counts": exp06["classifications"],
    "faessler_pass": faessler["PASS"], "faessler_denominator": 45,
    "synthetic_pass": synthetic["PASS"], "synthetic_denominator": 24,
    "rm1_pass": r1["PASS"], "rm1_denominator": 12,
    "candidate_vs_exp05_pass_to_fail": len(regressions),
    "candidate_vs_exp05_regressions": regressions,
    "allocation_veto": exp06["allocation_veto"],
    "motor_saturation_recorded": exp06["motor_saturation_recorded"],
    "candidate_path": exp06["candidate_path"],
    "candidate_sha256": exp06["candidate_sha256"],
}
result["passed"] = (
    result["candidate_pass"] >= 58 and
    result["faessler_pass"] >= 24 and
    result["synthetic_pass"] >= 23 and
    result["rm1_pass"] >= 12 and
    result["candidate_vs_exp05_pass_to_fail"] == 0 and
    result["allocation_veto"] is False and
    result["candidate_classification_counts"]["INVALID"] == 0 and
    result["candidate_classification_counts"]["SURVIVAL_UNKNOWN"] == 0
)
json.dump(result, open(gate_path, "w"), indent=2)
open(gate_path, "a").write("\n")
print(json.dumps(result, indent=2))

PY

echo "[rm2-exp06] Full matched 913-case regression replay"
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
  'exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.rm2_exp06_regression \
   --candidate "$0" --cold-root /cold/.agents/runs/recovery-local-20261130 \
   --output "$1"' \
  "/workspace/$output_relative/candidate_v2_bc.pt" "/workspace/$output_relative/regression-audit"

echo "[rm2-exp06] Completed. No PPO or checkpoint adoption was performed."
