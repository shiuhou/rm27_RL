# RM27 Recovery Line Handoff

## 工作區

- 路徑 `/home/dsa-cli/ceo_pj/RM27_recovery_line`
- 分支 `feat/recovery`
- 禁止 commit、push、修改 `RM27_contact_line`，或修改凍結 `adopted/candidate.pt`
- 凍結 adopted SHA-256 `da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b`

## 最近完成的工作

`rm2-exp08` 已完成 RTX 4090 訓練與獨立 MuJoCo 評估。它從 exp03b BC checkpoint 啟動，使用 256 envs、40 次 Critic-only warm-up、128 次 Actor updates、2,064,384 transitions。固定 `ValueNorm1.denormalize` 後，Critic 的 raw value 與 pre-reset bootstrap 才進入 GAE。KL anchor 從 `0.045` 降至正值下限 `0.018`，當下指令前 `cad_hull_clearance_m < 0.45` 時遮罩 KL。直立且淨空高於 `0.25 m` 時使用全程 settling reward。

Recovery unit tests 為 `28/28 PASS`。`exp08` 的 checkpoint 選擇與逐案資料位於 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/`。

## exp08 結果

81-case gate 的最高 checkpoint 是 `actor_0112.pt`，SHA-256 `bddde32e0996f2df1e8bd93347680a0caed809d285ddcfdf067182ec1639a703`。

| Gate | Result |
|---|---:|
| Faessler ±15 | 25/45 |
| Synthetic | 24/24 |
| R-M1 0.375 m | 12/12 |
| Total | 61/81 |

913-case audit 對 `actor_0112.pt` 得到 `298 PASS / 615 FAIL / 0 SURVIVAL_UNKNOWN / 0 INVALID`。相對 adopted v1 有 `108 FAIL -> PASS` rescues 與 `18 PASS -> FAIL` regressions。520 個 TIME failures 未在 3 秒末段穩定，95 個案例觸地。`motor_1.2` 通過，最低 CAD clearance `+67.828 mm`。`P5_0.36` 失敗，最低 CAD clearance `-0.869 mm`。

9 個 adopted PASS -> exp08 FAIL 的 case IDs 是 `P5_0.36`、`P8_0.64`、`P8_1.0`、`Q4_0.55`、`Q4_0.8`、`Q4_1.0`、`Q4_1.2`、`Q8_0.55`、`Q8_0.8`。每個 ID 同時出現在 incident-recovery 與 large-disturbance-free-flight，因此共有 18 個逐案退化列。

## 目前判定

`rm2-exp08` 仍是未採用的 architecture candidate。它改善了 exp07 的空中 TIME failures，並維持 `24/24` Synthetic 與 `12/12` R-M1，但沒有達到對 adopted v1 零退化。R-M2 尚未定案，R-M3 不應直接開始。

## 建議接續工作

先做零訓練 trace diagnosis，暫不開始 exp09 或新增 PPO。

1. 對 adopted、exp05、exp08 的相同 case trace 比較前 `1.5 s` 的 CTBR、actual/held motor thrust、tilt、vertical velocity、CAD clearance。
2. 優先檢查 `Q4_0.8`、`Q4_1.2`、`P8_0.64`。已知 `Q4_0.8` 在 exp08 約 `1.33 s` 觸地，`Q4_1.2` 保持淨空但末段速度約 `1.12 m/s`。
3. 使用新的連續狀態抽樣做小型診斷，保留上述 9 個 case 作固定回歸對照。不要把這些 held-out benchmark coordinates 加入訓練資料。
4. 只有在診斷確認單一可修正原因後，才註冊下一個 architecture candidate。

## 重要檔案

- 訓練報告 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/report.md`
- 選模結果 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/selection.json`
- 913 audit `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/regression-audit/`
- 81-case traces `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/evaluations/`
- settling 分析 `.agents/runs/recovery-local-20261130/rm2_training/rm2-exp08/settling.json`
- trainer `src/rm27_asm2/rm2_training.py`
- continuous reset/reward `src/rm27_asm2/rm2_experiment.py`
- matched selector/audit `src/rm27_asm2/rm2_evaluation.py`
- 測試 `tests/test_asm2_recovery_v2.py`
- 進度計畫 `.agents/plans/plan_recovery_02_rm2.md`
- 路線圖 `.agents/docs/RECOVERY_ROADMAP.md`

## 驗證命令

```bash
bash ./run_asm2_local_recovery.sh -m unittest \
  tests.test_asm2_local_recovery \
  tests.test_asm2_recovery_envelope \
  tests.test_asm2_recovery_v2 -v
```

不要把 `selection.json` 的 gate 勝率當成正式採用。正式判定仍以獨立 MuJoCo 逐案回放、分套件分母、`PASS / FAIL / SURVIVAL_UNKNOWN / INVALID` 與 adopted regressions 為準。
