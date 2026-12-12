# AGENTS.md — RM27 Agile Flight RL

## 專案定位

本專案負責 RM27 新一代四旋翼的 **Contact-Constrained Agile Surface Interception** 研究與工程實作。目標不是單純提高 PPO reward，而是建立一套能在實際新機型上驗證、可追溯、可逐步部署的敏捷接觸控制系統。

專案物件統一稱為「研究接觸面」，命名與研究用途以 SPEC §1 的使用者確認為準。外部資料與封存模型的舊欄位名僅作相容性識別；閱讀時依該欄位的實際物理意義解釋。

本工作區為 **4090 RL** 專案。若收到指定 5060／Non-RL 工作區或與本工作區職責衝突的執行任務，先停止並提醒使用者確認，不跨工作區代執行；已明確授權的正式共用資料唯讀取得不在此限。

本文件是 Agent 的工作規範。需求以 `.agents/docs/SPEC.md` 為準，架構以 `.agents/docs/DESIGN.md` 為準，階段狀態以 `.agents/docs/ROADMAP.md` 為準，當前工作以 `.agents/plans/` 中明確標記為 Active 的 plan 為準。

同時遵循根目錄 [engineering.md](engineering.md) 的工程規則。既有 `simpleflight_lab/`、`configs/`、`upstream/`、`.agents/runs/` 及舊測試保留原位；`src/rm27_asm2/` 為新機型實作入口，其程式存在不表示模型或任務能力已驗收完成。

## 文件權責與更新規則

| 文件 | 權責 | 何時更新 |
|---|---|---|
| `engineering.md` | 通用工程方法、責任分層與驗證／交付原則 | 工程方法改變 |
| `SPEC.md` | 研究目標、需求、約束、驗收原則 | 目標、範圍、硬性約束或驗收定義改變 |
| `DESIGN.md` | 系統架構、模組責任、資料流、技術決策 | 架構、接口、演算法方案或模組分工改變 |
| `ROADMAP.md` | Milestone、依賴、優先級、階段狀態 | 階段狀態、里程碑、依賴或優先級改變 |
| `plan_*.md` | 當前具體工作、步驟、結果、阻塞 | 任務進度或實驗結果改變 |
| `AGENTS.md` | Agent 長期工作規則 | 工作規則改變 |
| [倉庫治理索引](.agents/docs/REPOSITORY_STEWARDSHIP.md) | Steward 的審查基準、發現與資產保留決定；只讀交接亦可從 `rm27_steward` 的 `steward://rm27/handoff` 讀取 | 接續巡檢、交付邊界或保留理由改變 |
| 既有主題文檔／筆記 | 可重用的方法、程式理解、負結果及適用範圍 | 形成有證據支持、可跨任務使用的知識 |
| `handoff_to_chatgpt.md` | 給外部 ChatGPT 閱讀的最新任務結果摘要 | 每次任務交付前完整覆寫 |

不要把短期任務細節塞進 SPEC，也不要只改 PLAN 而遺漏已改變的正式需求或架構。

採納通用模板時保留本倉既有路徑：工程方法續用根目錄 `engineering.md`，主題記錄優先沿用 `.agents/docs/` 既有文檔，活動研究續用 `.agents/plans/plan_new_airframe_phase0_01.md`。按實際責任合併內容；模板中的目錄、元件名稱及來源引用須核對本倉事實，模板本身不代表已實作、驗收通過或新任務授權。

## 給 ChatGPT 的單檔交接

使用者明確要求在本倉庫根目錄維護 `handoff_to_chatgpt.md`。每次完成本倉庫任務、回覆最終結果前，將最新結果完整覆寫至此檔；不追加歷史、不建立編號副本。此為使用者指定的額外匯出文件，適用於工程規則中不另建 handoff 文件的例外。

- 讀者是無法直接存取本機檔案的 ChatGPT。正文須自足，直接寫出任務目標與範圍、實際修改、關鍵結果與分母、驗證方式及其狀態、限制／阻塞、下一個最小工作及授權邊界；不能只提供路徑或要求讀者另讀本機報告。
- 附上必要的專案／工作區身份、日期、Git／release／artifact 身份及可追溯來源。區分本輪實際執行、沿用歷史 receipt、推論及未驗證事項；未執行不記 PASS，BLOCKED 不寫成任務 FAIL。不得包含憑證或秘密。
- 原有報告、證據、SPEC／DESIGN／ROADMAP 和唯一活動 PLAN 仍按原規則維護。此檔只匯出摘要，不替代權威文件、不成為第二份活動計劃，也不覆寫歷史 artifacts。
- 記錄已用與尚未批准的資源／操作；交接摘要及其下一步建議不構成訓練、評估、硬體或發布授權。最終回覆附此檔連結，方便使用者直接轉交。

## 工作原則

1. **先確認現況，再修改。** 開始工作時檢查相關 repository、branch、working tree、submodule pin、現有程式與文件；不得假設路徑、檔案或實作存在。
2. **只檢查與本任務相關的內容。** 已有有效證據且未受本次變更影響的測試，不要無理由重跑。
3. **Working implementation first。** 在明確範圍內自主完成實作、測試與驗證，不要每完成一個小檢查就停下來等批准。
4. **遇到真正的決策點才詢問。** 若選擇會改變研究目標、正式判定、機體幾何、物理假設、安全邊界或不可逆資產，先提出簡短選項與證據；普通工程細節可自行決定並記錄。
5. **不虛構完成狀態。** 區分程式存在、測試通過、模擬器驗證、獨立評估、真機驗證。
6. **不以 reward 代替任務成功。** 所有 RL 成功率以獨立 evaluator 的正式判定為準。
7. **不混合不同任務的分母。** Basic flight、agile manoeuvre、contact、vision robustness、recovery 必須分開報告。
8. **保留失敗證據。** 不刪除或覆蓋歷史 checkpoint、log、replay、scorer、舊模型及失敗實驗。
9. **不把 deterministic witness 算作 RL 成功。** Witness 可用於 feasibility、baseline、reset-state curriculum；除非另有明確研究比較，不向主 policy 提供 teacher actions，也不把完整 witness trajectory 當作 tracking reference。
10. **不任意縮小 Handover Set。** 其範圍必須與實際導航/Tracking 可提供的狀態相符，並以獨立測試證明可達。
11. **不預先杜撰門檻。** 接觸角度、速度、重合率、衝量、成功率等數值，必須由正式規則、CAD 幾何、物理測試或預先註冊的實驗依據決定。
12. **新舊模型分開管理。** 舊 Ver2 + 球形 fixture 的結果只能標記為歷史任務結果，不得重新命名成新機型全底殼接觸成果。
13. **先量測再 randomize。** Domain Randomization 的範圍要有物理依據；不得用任意大範圍 randomization 掩蓋未知模型。
14. **保留獨立驗證。** Isaac training result 不自動等於 MuJoCo qualification；新接觸模型必須重新建立 simulator conformance evidence。
15. **安全預設。** 不操作真機、不解鎖、不發送 motor/flight-control commands、不更改 PX4 firmware，除非使用者另行明確授權並定義安全程序。

## Bounded Autonomous Research Engineering

Operate autonomously within the approved objective, scope and resource budget.

When encountering a blocker:

1. Stop the invalid experiment, not necessarily the engineering work.
2. Form a testable hypothesis and attempt the smallest justified correction.
3. Validate against frozen baselines, acceptance criteria and negative controls.
4. Continue only when evidence supports the change. Otherwise revert and investigate a distinct hypothesis.
5. Bound exploration by the task's diagnostic budget. Avoid repeating unsuccessful approaches or expanding scope without justification.

**Escalate when:**

- Multiple justified attempts fail to establish progress.
- The evidence contradicts the current research assumptions.
- The solution requires changing objectives, acceptance criteria, protected assets or substantially increasing resource budgets.

Never weaken evaluation criteria, conceal failures, or substitute apparent progress for independently verified results.

**Principle: Autonomy in execution, discipline in experimentation, human oversight for strategic decisions.**

## 每輪訓練前的研究變更說明

使用者已大致理解 Actor／Critic／PPO、transition 和 reward 的基本運作。每輪新訓練前，優先用「前輪具體失敗證據 → 待驗機制假設 → 實際程式／配置差分 → 預期行為改變 → 採用或回退判準」解說。列出相關檔案與函式、reward公式、係數／單位／啟用條件的舊新值、Actor/Critic/PPO與reset是否變動；區分學習尺度、動作／物理限制和成功門檻。說明數值來自原設定、論文原理或本案預登記選擇，不能把手選係數說成最佳值。清楚交代已驗證的接線與未驗證的能力；只有使用者另問時才重講基礎教程。沿既有主題文件和唯一PLAN記錄，不新增平行實驗報告。此溝通要求不新增授權程序，也不擴大訓練預算。

## 證據標記

在文件、報告、表格和實驗記錄中使用以下標記：

- `CONFIRMED`：由目前可用的直接證據確認。
- `REPORTED`：歷史報告有記錄，但本次未重新獨立重現。
- `INFERENCE`：根據已知證據作出的推論。
- `HYPOTHESIS`：待實驗驗證的假設。
- `UNKNOWN`：目前沒有足夠資料。
- `NOT_RUN`：尚未執行。
- `BLOCKED`：因明確依賴項未完成而不能繼續。

同時標明證據來源、日期、模型版本、commit 或 artifact identifier（若有）。

## 實驗規範

每個正式實驗至少記錄：

- Experiment ID、日期、目的與假設。
- Airframe/model version。
- Simulator、physics configuration、control rate。
- Policy architecture、observation、action、reward。
- Reset distribution / seed。
- Training transitions、wall-clock、硬體資源。
- Checkpoint hash。
- 獨立 evaluation suite、分母、成功數及失敗原因。
- Replay、CSV/JSON、W&B run（如適用）。
- 與 baseline 的 matched comparison。
- 結論、限制及下一步。

一次實驗應回答一個主要問題。若同時改變多個因素，必須明確標記為 architecture candidate，不得聲稱因果已隔離。

## 執行節奏

- 優先完成當前 Active PLAN，不要擅自擴大範圍。
- 每次更新以「做了什麼、結果如何、下一步」簡短回報。
- 只有遇到實質阻塞、風險或需要使用者決策時才中斷。
- 不自動追加訓練預算。
- 不 commit、push、改動其他 repository 或 submodule，除非使用者明確要求。
- 完成階段後更新 PLAN、ROADMAP；若正式需求或架構改變，再同步更新 SPEC / DESIGN。

## 當前狀態與實驗身份

目前研究狀態只在 [ROADMAP 的 Current status](.agents/docs/ROADMAP.md#current-status) 維護；執行進度與交接續用 `plan_new_airframe_phase0_01.md` 的 §0。本文件不複製容易過期的 RUNNING／NOT_AUTHORIZED 狀態。實際額度、開始與結束以對應 study 的授權、ledger 和 completed receipt 核對，文件中的歷史提案或結案額度不構成新授權。

工程整理前讀取目前 study 的 `source_pins` 及既有保護清單。凍結範圍可能包含啟動腳本、測試及文檔，不能因只改格式而忽略身份。觀測工具獨立讀取保存紀錄，輸出寫到自己的目錄；不得為了監看而改動 learner、reward、reset、scorer 或啟動新 rollout。W&B 同步狀態不等於訓練進程存活，development 固定評估不升格為獨立 held-out 資格。

舊 Ver2 + 9 mm sphere 保留為 `LEGACY_EVIDENCE`；ASM2 的物理參數來源與未量測項以 SPEC／DESIGN 為準。新增訓練、評估、硬體與發布仍遵守本次有效的明確授權，不由一般倉庫整理擴張。
