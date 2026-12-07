# RM27 Recovery Line — DESIGN

**Version:** 1.0  
**Date:** 2026-12-05  
**Scope:** System architecture, interfaces, and module ownership inside `RM27_recovery_line`.

---

## 1. Architecture Overview

```text
Initial / Disturbed State (state13, actual/held motors, prev_ctbr, floor/surface)
   │
   ▼
49D Observation Builder (45D goal-relative state + 4D normalized prev accepted CTBR)
   │
   ▼
Recurrent Policy (TorchScript ForecastActor, adopted da3456c8... or candidate)
   │  49D obs -> [full + parent + 160ms zero-load projection + 80ms yaw blend]
   │  raw [p, q, r, T]
   ▼
CTBR Decoder & Allocator (decode_action -> allocate_ctbr, ±2 rad/s, 0.5–1.5x hover)
   │  4 rotor target thrusts (N)
   ▼
Native MuJoCo Plant (142 g ASM2, filterexact lag τ=0.04s, CAD hull clearance)
   │
   ▼
Independent Scorer (PASS / FAIL / SURVIVAL_UNKNOWN / INVALID)
```

## 2. Module Ownership in `RM27_recovery_line`

| 模組 | 職責 | 備註 |
|---|---|---|
| `src/rm27_asm2/flight.py` | 142 g ASM2 質量、慣量、馬達配置、`allocate_ctbr` | 與 `RM27_contact_line` 共用物理基準 |
| `src/rm27_asm2/flight_native.py` | 自由飛行 MuJoCo 原生世界與馬達整合 | 用於 `synthetic-grid` 等自由飛行救機評估 |
| `src/rm27_asm2/recurrent_full_task.py` | 49D `actor_input`、`decode_action`、`RecurrentActor` (45D LN+MLP + 128 GRU) | 定義輸入邊界與時間因果性檢查 |
| `src/rm27_asm2/local_recovery.py` | 近 27.5° 面合成退離（`touching`/`clear_1mm`）、`assess_local` 獨立評分 | `synthetic-local-retreat-v1` |
| `src/rm27_asm2/recovery_envelope.py` | 移植接觸後實測擾動向量（`velocity`, `body_rate`, `orientation`, `actuator`, `coupled`） | `residual-v1` 敏感度測試 |
| `src/rm27_asm2/entry_feasibility.py` / `native_full_task.py` / `normal_entry.py` | 完整 46D 狀態快照與原生接觸植物接口 | 供近面退離與未來接觸後綴接續 |
| `.agents/runs/recovery-local-20261130/generalized-capability/` | 凍結 Actor 跨來源能力盤點、合成邊界網格與獨立評分器 | `assess.py`、`synthetic-grid/{run,score}.py` |
| `.agents/runs/recovery-local-20261130/adopted/` | 目前已採用的凍結 TorchScript Actor 與採用收據 | `candidate.pt` (`da3456c8...`)、`decision.json` |

## 3. Observation, Action & Checkpoint Details

- **Observation (49D):**
  - `[0:45]`: 45D `native_observation45`（前 30D 為當前 `goal - COM` 重複 10 次，後 15D 為速度、旋轉矩陣、角速度等）。
  - `[45:49]`: 上一拍**已接受** CTBR 正規化值 `[p/2, q/2, r/2, 2*(T/T_hover - 1)]`（不可用未來命令或 pending request）。
- **Action Interface:**
  - 策略輸出 4D raw Gaussian 經 `tanh` 解碼為 `[T, p, q, r]`：`T = T_hover * (1 + 0.5 * tanh(a3))`，`rates = 2.0 * tanh(a[:3])`。
  - 經 `allocate_ctbr` 分配至 4 顆馬達 `[0, 1.103625] N`；超出可分配範圍將觸發 `ALLOCATION_VETO` 失敗。
- **Adopted Checkpoint (`da3456c8...`) — `ForecastActor` 複合架構：**
  - 為自包含 TorchScript `RecursiveScriptModule`（72,403 bytes），評估時以 `torch.jit.load(..., map_location='cpu').eval()` 載入並維持純閉環控制（無未來指令或外部切換）。
  - 內部並非單純單層 `128-GRU`，而是由 **`ForecastActor`** 封裝：
    1. 前饋/循環學生模型 `self.actor`（含底層父模型 `self.actor.parent`，兩者皆為 49D/128-GRU 結構），分別輸出 `full` 與 `nominal`。
    2. **開局 160 ms 無載荷推力投影判別（`self.projection`）**：在 `start` 時比較 `full` 與 `nominal` 的 160 ms 投影高度，將啟用旗標鎖存於 `hidden[:, 11]`（`memory0[:, 11]`）。
    3. **早期 80 ms 偏航混合（`tick < 16`）**：以 `hidden[:, 9]` 追蹤控制步數；前 16 拍（80 ms）若 `full` 與 `nominal` 偏航不同，啟用時以 `0.75` 混合（`atanh(tanh(nominal) + 0.75*(tanh(full)-tanh(nominal)))`），否則該拍偏航退回 `nominal`；第 16 拍起直接使用 `full`。
- **淨空指標區分（P2 術語對齊）：**
  - **`cad_hull_clearance_m`**：使用 `.agents/runs/recovery-local-20261130/cad-support.npz` 中的 `vertices_body_m` 逐拍計算的機體外殼最低點離地／離板淨空（`synthetic-grid/score.py` 採用）。
  - **`com_height_above_floor_m`**：僅用質心 `z - floor_z` 近似（`generalized-capability/assess.py` 歷史欄位 `clearance_m` 實為此值，後續需更名對齊，不得當作 CAD 機殼淨空）。

## 4. Separation & Merge Discipline

- 本線所有新 Recovery 實驗、測試與檔案僅修改 Recovery 專屬模組與 `RECOVERY_*.md` / `plan_recovery_01.md`。
- 不直接修改 `SPEC.md`、`DESIGN.md`、`ROADMAP.md` 或 Contact 線的 `contact_environment.py`，確保日後與 `RM27_contact_line` 合併時零衝突。
