# RM27 Recovery Line — SPEC

**Version:** 1.0  
**Date:** 2026-12-05  
**Workspace:** `/home/dsa-cli/ceo_pj/RM27_recovery_line` (branch `feat/recovery`)  
**Status:** Active isolated Recovery specification. Shares 142 g ASM2 dynamics/actuation and future handover contract with `RM27_contact_line`; task definitions, experiments, and documents remain independent until integration.

---

## 1. Purpose & Problem Statement

本文件定義 **Recovery 線**的研究需求、評估語義與硬性約束；架構見 [RECOVERY_DESIGN.md](RECOVERY_DESIGN.md)，階段狀態見 [RECOVERY_ROADMAP.md](RECOVERY_ROADMAP.md)，目前執行計劃見 [plan_recovery_01.md](../plans/plan_recovery_01.md)。

**研究問題：**  
在 142 g ASM2 剛體與致動器動力學約束下，當無人機處於受擾動、近面退離或接觸後狀態（含大傾角、高角速度、下墜速度、低淨空與非對稱致動器歷史）時，閉環恢復策略能否在有限時間內避免觸地／碰板／越界，並穩定回到可控自由飛行？

## 2. Scope & Separation from Contact Line

### 2.1 In Scope
- 受擾動自由飛行救機（大傾角、角速度、下墜、陣風、被動落物撞擊後恢復）。
- 近 27.5° 研究接觸面退離與擾動敏感度驗證（`local_recovery.py`、`recovery_envelope.py`）。
- 恢復能力邊界量測（包含可達性區分：物理限制 vs 控制策略／時序失敗）與非對稱致動器歷史覆蓋。
- 為未來與 `RM27_contact_line` 對接，量測並定義「可恢復碰後狀態包線」。

### 2.2 Out of Scope (for current phase)
- 取代或修改 Contact 任務定義與接觸前控制（由 `RM27_contact_line` 負責）。
- 預先強制單一「Contact + Recovery Single Policy」。
- 未經實測依據的任意 Domain Randomization、修改實體 CAD／馬達上限或放寬評分門檻。
- 真機飛行測試或 PX4 實機控制改動（需另行明確安全授權）。

## 3. Shared Physical Baseline & Non-Regression Anchor

- **機體與動力學（與 Contact 線共用）：** 142 g ASM2（`configs/rm27_asm2_flight.json`、`assets/asm2/`、`src/rm27_asm2/flight.py`），`allocate_ctbr` 混控器與一階 `filterexact` 馬達動態（`τ = 0.04 s`、`max_rotor_thrust_N = 1.103625 N`）。
- **目前採用基線（`CONFIRMED`）：** 凍結 TorchScript Actor `da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b`（[adopted/candidate.pt](../runs/recovery-local-20261130/adopted/candidate.pt)）。
- **非回撤原則：** 任何新候選或規則修改，不得犧牲已驗證的 `92/92` 自由飛行／陣風回歸、已開封 `453/714` 回穩點與 `54/96` 未見 `W` 來源回穩點；若有取捨必須明示列帳，不可暗中換分母。

## 4. Acceptance Criteria (Frozen Profiles)

### 4.1 自由飛行／大擾動恢復（`generalized-capability` / `incident-recovery`）
- **模擬與時限：** MuJoCo 原生動力學（`dt = 1 ms` 或 `0.5 ms`、`control_dt = 5 ms`），評估窗 `3.0 s`。
- **硬失敗排除：** 全程無 CAD 殼體觸地／碰面（`GROUND_TOUCH`）、無分配器拒絕（`ALLOCATION_VETO`）、無數值異常或越界。
- **回穩判據：** 評估窗最後連續 **0.5 s** 全程滿足：
  - `tilt <= 25.0 deg`
  - `||omega|| <= 1.0 rad/s`
  - `||v|| <= 1.0 m/s`

### 4.2 近面退離恢復（`synthetic-local-retreat-v1`）
- **模擬與時限：** `0.1 ms` 原生物理步 / `5 ms` 控制步，固定 `3.0 s` 時限與空域邊界，目標退離點 `[-0.1451317910180196, 0.0, 0.3574045555966139] m`。
- **硬條件與回穩判據：** 全程在允許空域內完成 `3.0 s`，且最後連續 **0.5 s** 同時滿足無任何碰撞接觸（`~(signed_contact | loaded_contact)`）、`tilt <= 25.0 deg`、`||omega|| <= 1.0 rad/s`、`||v|| <= 1.0 m/s`。
- **分母規則：** 合成退離測試與被動落物來源、自由飛行回歸分開記帳；接觸成功不以此資料推論。

### 4.3 統一結果分類與術語對齊（防止語義衝突）

所有 Recovery 評估（`assess_local`、`synthetic-grid/score.py`、`generalized-capability/assess.py`）必須明確區分「任務驗收失敗」與「提前終止後存活未知」：

| 結果分類 | 含義 | 對應事件例子 |
|---|---|---|
| **`PASS`** | 完整跑完 `3.0 s`，無硬失敗且末段連續 `0.5 s` 滿足無接觸與回穩門檻 | `AIRBORNE` + 末段穩定 |
| **`FAIL`** | 明確物理／任務失敗 | `GROUND_TOUCH`（CAD 殼體觸地）、`AIRSPACE_EXIT`、飛滿 `3.0 s` 但末段未穩（`UNSTABLE`） |
| **`SURVIVAL_UNKNOWN`** | 因控制或模擬提前終止，後續是否墜毀未知，不得記為 `PASS` 也不得混同 `TOUCH` | `ALLOCATION_VETO`（分配器飽和拒絕）、非完整時長截斷 |
| **`INVALID`** | 數值 `NaN/Inf`、時鐘或檔案錯誤；補跑同一案例且不從分母隱藏 | `NONFINITE_STATE`、`DATA_ERROR` |

**淨空術語統一：** `cad_hull_clearance_m` 專指依機體 CAD 頂點算出的最小淨空；`com_height_above_floor_m` 專指質心 `z - floor_z`，兩者在報表與圖表中不得混稱。

## 5. Contact → Recovery Interface Contract (Target Alignment)

未來兩線對接時，交接邊界需完整傳遞物理與控制器內部狀態：
- 13D 剛體狀態 `(p, q_wxyz, v_world, omega_body)`
- 4 顆實際馬達推力 `actual_motors_N` 與保持目標 `held_targets_N`
- 前一已接受 CTBR 指令 `predecessor_ctbr` `[T, p, q, r]`
- 循環策略初始 hidden state（冷啟動為零，或熱交接延續）

Recovery 線應向 Contact 線輸出可驗證的「可恢復邊界」（傾角、角速度、下落速度、淨空與非對稱馬達餘量），而非僅靠單點成功或平均通過率。
