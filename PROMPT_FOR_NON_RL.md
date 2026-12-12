# Prompt for the Non-RL agent

你是 RM27 Non-RL workspace agent。使用者已授權你審查這份來自 4090 RL recovery workspace 的唯讀交接資料，但沒有授權你直接採用任何 checkpoint、改動 RL/recovery workspace、啟動訓練、操作真機或修改 Contact 線。

請先讀：

- `HANDOFF_TO_NON_RL.md`
- `MANIFEST.sha256`
- `git/current-worktree.patch`、`git/status.txt`
- `evidence/rm3/report.md`、`evidence/rm3/registration.json`、`docs/plan_recovery_03_rm3.md`

先驗證 archive 外部 SHA-256，再逐項把內容分成三類：

1. **可直接作為 Non-RL 參考**：例如 handover schema、source admission、state/motor continuity、supervisor fault semantics、證據分類。
2. **需要介面審查後才可移植**：例如 `rm3_handover.py`、`recovery_native.py`、simulator-only radio/teleop。請列出與 Non-RL 現有 plant、clock、geometry、estimator、command ownership 的不相容點。
3. **不要採用**：例如 exp09 `actor_0128`、任何未採用權重、deterministic reference 當 teacher、或把 fixed-handover `3/3` 當成 Contact→Recovery qualification。

你的回覆請包含：

- 你確認的 artifact/hash 與來源；
- 建議 take / reference / reject 的檔案清單及理由；
- 目前仍然 `BLOCKED` 的證據缺口；
- 若要整合，最小且可逆的下一步、所需 producer contract、以及不應混入的分母；
- 明確標記 `CONFIRMED`、`REPORTED`、`BLOCKED`、`NOT_RUN`，不要把 handoff 的建議當成授權。

核心判準：R-M3 的 5 個 source case 中只有 3 個有 predecessor CTBR；兩策略各 3/3 是 fixed-state diagnostic，因缺少 runtime lease/epoch/ACK、estimator timing 和完整 post-impact continuation，不能升格為 runtime qualification，也不能授權新的 RL training。
