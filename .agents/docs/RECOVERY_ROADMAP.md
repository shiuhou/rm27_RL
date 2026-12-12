# RM27 Recovery Line — ROADMAP

**Version:** 1.0  
**Date:** 2026-12-07  
**Workspace:** `/home/dsa-cli/ceo_pj/RM27_recovery_line` (branch `feat/recovery`)  
**Current Adopted Baseline:** `adopted/candidate.pt` (SHA-256 `da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b`)

---

## 1. Milestone Summary

| ID | Milestone | Status | Exit Gate / Evidence |
|---|---|---|---|
| **R-M0** | Clean Isolated Workspace & Frozen Baseline | **PASS** (2026-12-05) | `feat/recovery` branched from clean `6dd5623c`; `11/11` Recovery unit tests pass; baseline `92/92` free-flight, `453/714` opened passive-impact, `54/96` unseen `W` holdout, `23/24` synthetic grid (`generalized-capability/report.md`). |
| **R-M1** | Coupled Clearance Boundary & Asymmetric Actuator History Diagnostics | **PASS** (2026-12-05) | `rm1_diagnostics/report.md`: 31 frozen-Actor native cases, `+6 rad/s` sampled bracket `(0.3125, 0.375] m`, `-6 rad/s` five-point pass, boundary follow-up at `0.3125 m`, zero allocator veto, zero training. |
| **R-M2** | Targeted Recovery Envelope Expansion | **QUALIFICATION_FAILED** (2026-12-07) | rm2-exp09 scored 60/81 and 292/913, with 23 regressions against adopted v1. |
| **R-M3** | Near-Surface 27.5° Post-Contact Boundary Alignment | **NOT_STARTED** | Measure and cover actual post-contact state envelope produced by `RM27_contact_line` (`state13`, `actual/held motors`, `prev_ctbr`). |
| **R-M4** | Estimator Noise, Latency & Model Perturbation | **NOT_STARTED** | Replace simulator GT inputs with realistic IMU/VIO error, delay, and motor/mass perturbation sweeps. |
| **R-M5** | Continuous Contact → Recovery Integration | **NOT_STARTED** | Joint end-to-end closed-loop rollout connecting `RM27_contact_line` and `RM27_recovery_line` on the shared 142 g ASM2 model. |

---

## 2. Current Active Guidance (2026-12-05)

依據 [generalized-capability/report.md](../runs/recovery-local-20261130/generalized-capability/report.md) 的結論：
- **暫不重新訓練，不擴大隨機採樣。**
- 先執行 **R-M1** 的兩個小規模邊界診斷，把「物理高度限制」與「控制時序／非對稱馬達延遲缺口」分清楚，再決定是否需要針對性改進或訓練。
- 原冷存檔的 `5.6 GB` 歷史軌跡（`incident-recovery/`、`residual-v1/`）保留於 `/home/dsa-cli/.codex/worktrees/rl-recovery-research/RM27_Agile_Flight_RL_Project/.agents/runs/recovery-local-20261130/`，不重複搬運；需要對照歷史 trace 時唯讀讀取即可。

### R-M1 supervisor-review supplement

`CONFIRMED`：`rm1_diagnostics/b-supplement/` corrected the original held-lag no-op and tested a real 5 ms first-command delay, actual-spread ±0.05/±0.15 N, and motor tau ×0.75/×1.25 at `0.375 m / +6 rad/s / 45° / 0.5 m/s`. The supplement scored `PASS 9 / FAIL 1 / SURVIVAL_UNKNOWN 0 / INVALID 0`. The only failure was `tau ×1.25` with `GROUND_TOUCH` at 0.434 s. No allocator veto occurred.

### Collision / overturn comparison

`CONFIRMED`：`collision-overturn-study/report.md` records 180 native cases comparing frozen Actor and SO(3)/PD at ±2/±6/±10 rad/s. Frozen Actor counts are `6/30`, `4/30`, and `0/30`. SO(3)/PD counts are `3/30`, `6/30`, and `6/30`. Motor clipping was retained and separately measured. `INFERENCE`：register targeted R-M2 high-angular-rate/interface work, with no training started by this study.

### Faessler-style physical-upper-bound follow-up

`CONFIRMED`：`collision-overturn-study/faessler-upper-bound/report.md` records 135 deterministic native cases with corrected inverted-recovery collective, shortest-path quaternion error, and authority-specific ±6/±10/±15 allocation. PASS counts are `15/45`, `21/45`, and `23/45`, with motor saturation retained and `allocation_veto=False` throughout. `INFERENCE`：the sampled physical reference supported R-M2 interface and policy registration before the bounded `rm2-exp01` run.

### R-M2 `rm2-exp01` architecture candidate

`CONFIRMED`：在固定 seed `20261205`、單張 RTX 4090、20 分鐘上限內完成 256 個 PPO updates、1,048,576 transitions，耗時 `252.05575968598714 s`。候選 checkpoint 位於 `rm2_training/rm2-exp01/candidate_v2.pt`，SHA-256 `7152712154a19eeb8cd151991364b05df87dc1cdc01cb8d8f7edd9aaf299293d`。使用 `rm27.recovery_interface/2`、±15 rad/s、hover-anchored full-thrust v2，未修改 frozen v1 權重或門檻。

`CONFIRMED`：獨立 MuJoCo filterexact + CAD-support live matched run 完成 81 個 bounded cases，Faessler ±15 `0/45`、synthetic grid `0/24`、R-M1 0.375 m `0/12`，合計 `PASS 0 / FAIL 81 / SURVIVAL_UNKNOWN 0 / INVALID 0`。每列保存 `cad_hull_clearance_m`、`com_height_above_floor_m`、`motor_saturation_ratio` 與 `allocation_veto=False`。92/714/96 的 free-flight、development、unseen-W 分母仍為分開的歷史 baseline gate，本次 bounded live run 未宣稱重跑這些分母。

`INFERENCE`：`rm2-exp01` 目前不能取代 adopted baseline，也不能支持自動採用或 R-M2 policy qualification。完整 receipt、trace、候選 metadata 與註冊資訊見 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp01/` 與 `.agents/runs/recovery-local-20261130/rm2-matched-evaluation/`。

### R-M2 `rm2-exp02` diagnose-fix and two-stage run

`CONFIRMED`：修正 `.agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py` 的 CAD clearance 旋轉矩陣列向，加入 tilted-pose MuJoCo/Scipy regression test。`RecoveryV2Env` 改為每個 env 最長 600 control steps，僅在 CAD clearance 低於零或 horizon 時 reset，並在 PPO rollout chunk 間保存 hidden state、episode-start mask、previous CTBR 與 episode statistics。reward 加入 alive、upright/stabilization 與 inverted-thrust penalty。

`CONFIRMED`：Stage 1 以 deterministic Faessler controller 收集 64 個 MuJoCo episodes、27,375 transitions，覆蓋 upright/low-clearance、mid-tilt、90–180° overturn 與 asymmetric history。BC checkpoint SHA `20d9674443ea994bbcea57cac73127326ca4e4b038f37d80948cfb1352d41af6`，中間 matched evaluation 為 `1/81 PASS`。

`CONFIRMED`：Stage 2 從 BC 初始化，在 128 envs、learning rate `1e-4` 下完成 512 PPO updates、4,194,304 transitions、`917.1832959220046 s`。候選 SHA `4127046c30a7ad2eb78f13d19e14a307d562c6c524203f255f558f7eddf0f2ef`。最終 81-case live evaluation 為 `PASS 0 / FAIL 81 / SURVIVAL_UNKNOWN 0 / INVALID 0`，每案 `allocation_veto=False` 並記錄 motor saturation。

`INFERENCE`：BC warm-start 在 bounded fast gate 取得一個通過案例，PPO fine-tuning 後的候選回到 `0/81 PASS`。兩個 checkpoint 都維持 architecture candidate，未啟動 auto-adoption。完整 demonstrations、training metadata、checkpoint、receipt 與 trace 位於 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp02/` 及 matched-evaluation 的 `rm2-exp02-bc-corrected/`、`rm2-exp02-final-corrected/`。

### R-M2 `rm2-exp03` diagnose-fix and strict Stage-1 gate

`CONFIRMED`：修正 matched runner 對 22D synthetic integration trace 的欄位解碼，使用 `states[0, 1:14]` 作為 `state13`，並載入 `[14:18]` / `[18:22]` 的 actual/held motor history。新增測試確認 `down_0.2_0.75` 初始姿態為 `qw ~= 1`、零傾角。PPO rollout 現在在 per-env reset 前保存 post-transition critic observation，truncated transition 的 `next_values` 不再取自新 episode。

`CONFIRMED`：Stage 1 完成 200 個多軸教師 episodes，保留 170 個 PASS teacher episodes，執行兩輪各 32 episodes 的 closed-loop DAgger。修正後 81-case live gate 為 synthetic `20/24`、Faessler ±15 `10/45`、R-M1 `1/12`，沒有 `SURVIVAL_UNKNOWN` 或 `INVALID`，且全數 `allocation_veto=False`。

`CONFIRMED`：synthetic gate 達到 `18/24` 要求，Faessler gate 未達 `15/45` 要求。因此 GPU PPO 與 critic warm-up 依註冊規則 **SKIPPED_GATE_FAILURE**。BC checkpoint SHA-256 為 `d028a86c29aa266e777f3b126c1dde2634b6a1c97752aef0abfbfa6e82b8eedd`，仍標記為 architecture candidate，未自動採用。

### R-M2 `rm2-exp03b` full-sequence BC and bounded PPO

`CONFIRMED`：`src/rm27_asm2/rm2_exp03.py` now preserves one actor and optimizer across initial BC and both DAgger rounds. CUDA Stage 1 trains complete 600-step recurrent traces with batch size 32 and valid padding masks. It uses 170 preserved PASS teacher episodes plus 64 DAgger episodes, for 234 episodes and 137,292 transitions. The Stage-1 actor `candidate_v2_bc.pt` has SHA-256 `c8cb9da852da828ad48feebee3977763cac43b8ad5d33012a052d11a1efdf214`.

`CONFIRMED`：The corrected live MuJoCo Stage-1 gate passed synthetic `23/24` and Faessler ±15 `20/45`, with R-M1 `10/12`. The 81 rows contain `SURVIVAL_UNKNOWN=0`, `INVALID=0`, and `allocation_veto=False`.

`CONFIRMED`：Stage 2 initialized from the BC actor and completed 32 critic-only warm-up updates followed by 256 PPO updates on one RTX 4090. It used 128 environments, 64-step rollouts, actor learning rate `3e-5`, initial standard deviation `0.18`, and 2,359,296 transitions in `512.6984845219995 s`. The final candidate SHA-256 is `2affc7eeaf005085cf4f22370099651438d8bc0bf27b3ed6e2e95520fe9c5e8a`.

`CONFIRMED`：The final candidate scored `33/81 PASS`, split as Faessler ±15 `0/45`, synthetic `21/24`, and R-M1 `12/12`. The best-survival actor-only checkpoint SHA-256 is `05704f45468b2c08ce3758efda88786b10dffc09924ca40b7797841463f8262b`, with an independent live result of `55/81 PASS`, split as Faessler ±15 `20/45`, synthetic `23/24`, and R-M1 `12/12`. Both evaluations have zero `SURVIVAL_UNKNOWN`, zero `INVALID`, recorded motor saturation, and `allocation_veto=False`.

`INFERENCE`：The best-survival result is the stronger bounded checkpoint comparison, while the final PPO result regressed on the Faessler subset. Neither checkpoint qualifies for adoption. The full registration is `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b/registration.json`, with per-case live receipts and traces in the three `rm2-exp03b-*` matched-evaluation directories. The frozen adopted checkpoint SHA-256 remains `da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b`, and `RM27_contact_line` was not modified.

### R-M2 `rm2-exp04` drift-controlled PPO and matched evaluation

`CONFIRMED`：`rm2-exp04` initialized from the preserved `rm2-exp03b/candidate_v2_bc.pt` (`c8cb9da852da828ad48feebee3977763cac43b8ad5d33012a052d11a1efdf214`) and used a frozen-BC Gaussian KL anchor (`0.15`), actor learning rate `1e-5`, PPO clip `0.10`, initial standard deviation `0.16`, and log-standard-deviation freezing through critic warm-up and the first 64 actor updates. Large overturns above `110°` were sampled over `1.2–2.4 m` clearance, with explicit `180°/2.0 m` and `150°/+6 rad/s/2.0 m` witnesses. The run used seed `20261208`, 128 environments, and one RTX 4090.

`CONFIRMED`：The bounded run completed 32 critic-only updates plus 192 actor updates, 1,835,008 transitions, and `436.58466951700393 s` wall-clock with finite metrics. The final `candidate_v2.pt` SHA-256 is `0170c6ff9d6688fa33b376f4beccca36e967d2fc5f071af8254b32b7f5faa254`. All live rows retained physical rotor clipping, motor saturation recording, and `allocation_veto=False`.

`CONFIRMED`：Periodic live MuJoCo selection chose `actor_checkpoint_0128.pt`, SHA-256 `eb591d23567099978f4b043cc6259bba99259459898c8f8eaa70178e1cd17e31`, with `56/81` PASS. The separate gates were Faessler ±15 `21/45`, synthetic `23/24`, and R-M1 `12/12`, with zero `SURVIVAL_UNKNOWN` and zero `INVALID`. The deterministic ±15 Faessler reference remains `23/45`.

`CONFIRMED`：The selected actor still failed the exact `180°/2.0 m` witness at minimum `cad_hull_clearance_m=-0.0159411612 m` and the `150°/+6 rad/s/2.0 m` witness at `-0.0050626125 m`, both `GROUND_TOUCH`. The exp04 traces improved those deficits by approximately `7.2 mm` and `2.6 mm` relative to the exp03b best-survival traces, but neither case reached `PASS`.

`CONFIRMED`：The matched Step-A replay covered 913 cases. The selected actor scored `323 PASS / 590 FAIL / 0 SURVIVAL_UNKNOWN / 0 INVALID`, compared with adopted v1 `208/913` and exp03b best-survival `285/913`. It produced 153 adopted-v1 `FAIL → PASS` rescues and 38 regressions, plus 62 exp03b `FAIL → PASS` rescues and 24 regressions. Detailed scores, comparisons, per-case receipts, and traces are under `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp04/regression-audit/`.

`INFERENCE`：`rm2-exp04` remains an unadopted architecture candidate. It mitigated late-training drift on the selected checkpoint and improved the Faessler gate by one case over exp03b best-survival, while the named 180° and 150° boundary witnesses remain failures. No automatic adoption, commit, or push was performed.

### R-M2 `rm2-exp05` high-velocity and feasible-overturn architecture candidate

`CONFIRMED`：`rm2-exp05` expanded Stage-1 BC/DAgger and Stage-2 PPO resets with high linear-velocity disturbances up to `±2.5 m/s`, downward velocity to `-1.5 m/s`, and feasible `140–180°` overturns at `1.3–2.3 m` clearance. It used `rm27.recovery_interface/2`, ±15 rad/s, seed `20261209`, one RTX 4090, 32 critic-only updates, and 192 actor updates with the exp04 KL-anchored pipeline. The preserved exp03b BC source is `c8cb9da852da828ad48feebee3977763cac43b8ad5d33012a052d11a1efdf214`. All recorded training metrics were finite.

`CONFIRMED`：Stage 1 retained 168 of 200 new teacher episodes, combined them with 170 preserved PASS source episodes and two 32-episode DAgger rounds, and trained 402 episodes with 232,178 transitions. `candidate_v2_bc.pt` has SHA-256 `4714f21fcf0062900dc54a71c2b217cc8744c054c8a9b187fea956aeda0b2f96`. Its independent 81-case live gate scored `58/81 PASS`, split into Faessler `24/45`, synthetic `23/24`, and R-M1 `11/12`.

`CONFIRMED`：The bounded PPO stage completed 224 total updates and 1,835,008 transitions in `494.4759474340244 s`. The final PPO candidate has SHA-256 `c7b26c80e740c5c671d00e515932b6cb4b090a4327dd6ce895e6df9ece6961e1`. Periodic live evaluation selected the Stage-1 BC actor by the registered first-max ordering. `actor_checkpoint_0032` tied it at `24/45` Faessler and `58/81` total PASS, while later checkpoints were lower. All 81-case rows recorded motor saturation, `allocation_veto=False`, `SURVIVAL_UNKNOWN=0`, and `INVALID=0`.

`CONFIRMED`：The selected checkpoint was replayed on 913 cases per policy with separate denominators for native FlightSuite `25`, top-level incident-recovery `120`, top-level large-disturbance-free-flight `96`, and seven replayable nested contact suites at `96` each. It scored `352 PASS / 561 FAIL / 0 SURVIVAL_UNKNOWN / 0 INVALID`. Adopted v1 scored `208/913`, exp03b `285/913`, and exp04 `323/913`. Relative to adopted v1, exp05 produced 148 rescues and 4 regressions. The two target top-level disturbance suites each had 4 rescues and 2 regressions, so the zero-regression target was not achieved.

`INFERENCE`：`rm2-exp05` remains an unadopted architecture candidate. Its expanded Stage-1 data improved the matched aggregate over all previous candidates in this audit, while the explicit zero-regression target still requires further work. The full registration, checkpoint hashes, live gate, per-case receipts/traces, and comparison-by-suite table are under `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp05/`. No automatic adoption, commit, or push was performed.

### R-M2 rm2-exp06

CONFIRMED · 039268c6a81d445a8bcc883108d6d5be5591d18f0c6cb6e2b628d77202b6dbfe · Faessler 23/45，Synthetic 22/24，R-M1 1/12。913 案相對 adopted 救回 179 案、退化 8 案。[完整紀錄](../runs/recovery-local-20261130/rm2_training/rm2-exp06/report.md)

### R-M2 rm2-exp07

CONFIRMED · 2026-12-07 · QUALIFICATION_FAILED

已選 actor_0072 SHA-256 `cebf8d7eacad731f9f7a00e1a0ff25a8fa93f2b3405628fb9907b950245ec38f`。Faessler 23/45、Synthetic 24/24、R-M1 12/12，共 59/81。末次 checkpoint 降至 34/81。913 案取得 164 PASS、749 FAIL、0 SURVIVAL_UNKNOWN、0 INVALID，相對 adopted 85 例退化、41 例救回。暖身批次正規化損失下降，固定首批 bootstrap 目標的 raw MSE 上升。[逐案結果與暖身診斷](../runs/recovery-local-20261130/rm2_training/rm2-exp07/report.md)

### R-M2 rm2-exp08

CONFIRMED · 2026-12-07 · exp08 選出 actor_0112，SHA-256 `bddde32e0996f2df1e8bd93347680a0caed809d285ddcfdf067182ec1639a703`。81 案 61 PASS，913 案 298 PASS、520 例 TIME 未回穩、95 例觸地。相對 adopted 18 例退化、108 例救回。28/28 測試通過。 [實驗與逐套結果](../runs/recovery-local-20261130/rm2_training/rm2-exp08/report.md)

### R-M2 rm2-exp09

2026-12-09 · CONFIRMED · exp09 完成獨立評估，未達採用條件。actor_0128 為 60/81（24/45、24/24、12/12），歷史回放 292/913。相對 adopted 退化 23 案。exp08 的 108 案救回保留 93、流失 15，另新增 14 案。原 9 個退化 ID 僅 P5_0.36 轉 PASS。[評估報告](../runs/recovery-local-20261130/rm2_training/rm2-exp09/report.md)

### Simulator-only radio Recovery mode (2026-12-09)

`CONFIRMED`：新增 RadioMaster/SDL 校準、手動位置目標控制、撥桿 Recovery 接手／人工退出入口，沿用 142 g ASM2 原生 plant 與 exp08 未採用候選。39 項測試通過；有界無畫面測試完成 600 控制拍，含擾動、接手、退出，無觸地或數值故障。`NOT_RUN`：本機未接 RadioMaster、沒有 DISPLAY，實際遙控器與 GUI 操作尚待驗證；未進行訓練、策略採用或真機操作。見 [操作說明](RECOVERY_RADIO.md)。本項不改變 R-M2 資格判定或 R-M3 狀態。

### R-M3 Contact → Recovery fixed-handover replay (2026-12-09)

`CONFIRMED`：新增 `rm3_handover.py` 與 R-M3 source adapter，消費唯讀複製的 `rm27_asm2_handover_v1`。5 個 Contact NPZ 中 3 個 dynamic handover case 可重播，adopted v1 與 exp08 v2 各為 `3/3 PASS`，飽和比例 0、`allocation_veto=False`。2 個 frame-0 stationary case 因沒有 predecessor CTBR 記為 `MISSING_SOURCE_TRACE / NOT_RUN`。固定 replay 6 條 trace 可獨立重算且 hash 重跑一致。

`BLOCKED`：Contact source audit 為 `BLOCKED_MISSING_SOURCE_PACKAGE`，尚缺 runtime lease、epoch、ACK、estimator timing 和完整 post-impact source package。因此本結果只支持 fixed-handover diagnostic，不支持 Contact → Recovery runtime qualification，也不啟動新的 RL 訓練。見 [R-M3 report](../runs/recovery-local-20261130/rm3-contact-recovery/report.md) 與 [plan](../plans/plan_recovery_03_rm3.md)。
