# planB.md — Plan B｜Recovery-aware Optimal Control

> 研究主線：5060 Non-RL。以模型式控制、約束與可解釋驗證為基礎，獨立於 A；聚焦於普通飛行穩定性、擾動恢復、原有歷史接觸資料的離線分析。

## 0. 文件身份、依據與執行權限

| 欄位 | 內容 |
|---|---|
| 文件日期 | 2026-11-28 |
| 狀態 | **PROPOSAL / NOT APPROVED / NOT RUN**；研究計劃，不是 Repo 的活動 PLAN |
| 技術狀態基準 | 2026-11-17／18 交接；另核對 2026-11-28 Space 現況頁的交接回報 |
| 研究範圍 | 固定實驗平台的接觸研究背景、飛行穩定性、受控擾動恢復、仿真與離線驗證；不包含現場競賽部署、實機試飛或實驗執行授權 |
| 決策 | A、B 為獨立研究線，共用評估；C 為待批准的獨立候選，不能自動替換 A/B 或互作 Teacher |

### 0.1 本次實際依據

- [Notion 主報告｜RM27 無人機敏捷接觸與恢復：深度研究與技術選型](https://app.notion.com/p/42612e53b51181c5946ce1a35fe520b1)：A/B/C 配置、優先級、失敗假設與 Roadmap。
- [Deep Research 原報告附錄](https://app.notion.com/p/42612e53b51181ddb352f256fae1f0d2)：歷史研究原文；以主報告的校訂說明為準。
- [RM27 Space｜RL、Non-RL 與恢復研究](https://chatgpt.com/space/page_0a564a87a108819181a5e0f450e3283b)：本次重新讀取正文，11/17 技術基準。
- [RM27 Space｜目前狀態與協作](https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf)：本次重新讀取正文，包含 11/28 最新交接回報。
- [RM27 Space｜研究計劃與最新補充](https://chatgpt.com/space/page_8f4a4b5fa2d48191b65f6b7f406bbcb4)：本次重新讀取正文，包含 N01／N02 過時前提的校訂。
- N01《RM27 N1/R9 — Autonomous Handover & Agile Contact Research》、N02《RM27 微型無人機自主敏捷接觸與恢復研究計劃書》、`Read sources.txt`、研究文獻 32 篇索引及本對話的研究總結。

本次核對了上述 Space 正文及核心論文的公開摘要／部分官方 README，**沒有**連線檢查兩機 live working tree、最新 checkpoint、實機、Vault 或原始 telemetry，沒有重跑訓練及仿真。先前啟動的另一次 Deep Research 沒有可核對的三份成品，本文件是基於可讀來源重新編製的研究提案，而非宣稱匯出該次成品。論文未完成 paper-to-code reproduction 的部分不得標 PASS。

### 0.2 新舊狀態的邊界

11/28 Space 現況頁記錄總倉公開合併 `40ebadf`（11/26）、RL 倉公開合併 `f6e4a56`（11/18），另收到兩機工作副本交接；這些屬文件與公開版本回報，不代表目前主機 HEAD、部署狀態或實驗驗收。最新交接將返航入塢、舊精準降落與多機排程延後；本提案不重啟其範圍。

142 g ASM2 是研究模型，約 145 g 是歷史實體機回報，不可混用。固定平台名義 27.5° 的角度基準、法線與正式幾何尚需核對。歷史 45D observation 中的位置重複十次不是時間歷史。R8/R9 Earlier 負結果是自主接觸能力拓展失敗，並非已完成的碰後恢復訓練失敗。原 Deep Research 的「接觸保持」不是正式任務成功語義。

## 1. 共同研究契約（A/B/C 均適用）

### 1.1 研究問題與成功的分層

原專案研究完整流程為導航、交接、指定接觸、分離與穩定恢復；本文件只規劃受控研究、仿真／離線評估及安全的自由飛行穩定性研究。首觸、分離、恢復、完整任務各自記錄；任何局部性能、solver success、loss、reward、SITL 或軟體測試均不能冒充完整任務或實機驗收。

歷史研究 scorer 所記錄的 0.95 m/s 速度 gate、5 mm **estimated recovery clearance**、8 cm separation、1 s stable hold，及禁止接觸、飛行包絡等條件，保留原版本與適用時段。它們不是官方賽事規則、碰撞物理極限，也不是本提案授權的新實驗目標。5 mm 不是接觸點誤差；1 s 不等於任意短時間姿態穩定。已發生的正式 FAIL 不得因事後恢復而改寫。

### 1.2 共用證據與 Scenario 身份

| 對齊項 | 驗收方法 |
|---|---|
| 模型／場景 | 記錄 model/profile/geometry/physics identity、版本與 hash；簡化 collider 和 detailed native 不默認等價 |
| State | frame、quaternion convention、單位、stamp、clock/epoch、來源、估測品質及有效性均需版本化 |
| Control | 記錄實際接口語義、控制權、控制器狀態、指令歷史及延遲；禁止把仿真真值當部署資料 |
| 評估 | 記錄原 scorer hash、事件定義、分母、所有 fail/abort/NOT_RUN；獨立 evaluator，不改測試迎合算法 |
| Dataset | 按原始 trajectory／source family 分 train/dev/heldout；相鄰 frame 不得跨 split；重播不增加獨立分母 |
| 資源 | 凍結 seed、run budget、wall-clock、checkpoint cadence 和評估次數；數值須從實際 Repo 及使用者批准取得 |

固定交接比較和完整導航評估在歷史資料中分開保存；本提案的新增實驗限定在隔離仿真中的非接觸穩定性、通用擾動恢復與離線分析，不設計競賽目標接近或撞擊機動。任何完整任務能力的聲稱仍需原始評估證據，本文件不提供該能力的實現或部署指令。

### 1.3 Evidence-to-Implementation 工作規則

需求與驗收 → 讀取 Repo／Vault → 官方資料／論文核對 → Evidence Map → Baseline／假設 → 對照設計 → 批准 → 隔離實作／測試 → Diff／Handoff → 更新知識。

- 讀取適用 AGENTS.md、SPEC、DESIGN、ROADMAP、活動 PLAN §0；先保護 dirty worktree，不覆蓋既有修改。
- 實際執行前核對 repo/HEAD/dirty、submodule/source-lock、model/scorer、run/ckpt/normalizer、原始日誌；若不符，記為 BLOCKED 或 UNKNOWN，不自行修正版本鎖。
- 建立每篇論文的 Evidence Card：原問題、機體與資料、方法、觀測與動作、實驗和消融、限制、原件連結及 Repo commit；區分 paper-reported、locally reproduced、hypothesis。
- 新架構、接口改動、共享資料、訓練預算、實機與不可逆變更必須先批准；本文件無任何執行授權。
- 實驗需保存原始失敗、負結果、未跑項及既有成功 witness；不得降低標準或新增容易案例來製造成功。

### 1.4 共用結果表與停止規則

建議沿用既有 manifest/ledger，不額外建立重複管理系統。最少保存 run ID、事件日期及時區、repo/commit/dirty、model/scorer、seed/source family、配置變更、訓練/評估預算、狀態來源、結果分項、fail reason、原 log/telemetry/trace、Diff 與驗證命令。報告 numerator/denominator、seed 分組和不確定性；樣本少時不宣稱統計顯著。

對照採相同資料身份與相同預算，開發資料選模型，heldout 不反覆調參。停止條件：原始資料不完整、不同模型或 scorer 無法對齊、GT 洩漏、驗收被改動、候選違反安全限制、預算用完、未達預登記效果或基線能力退化。保留原始 FAIL/NOT_RUN/BLOCKED，提出可反證原因而非直接擴大 sweep。

## 2. 為什麼採用 B：證據與研究命題

| 歷史證據 | 結果 | 限制 |
|---|---|---|
| ASM2 GT recovery-aware | 名義完整 witness | GT 診斷不能作實機能力 |
| R3 synthetic estimated state | 兩條完整 witness，hold 約 1.005 s | IMU event=None；分離依 reference 排程 |
| R2 留出 | solver-event + GT 在同一 state 各 1/12；IMU 檢出 10/12 | 檢出時已發生首控前禁碰；非充分恢復證據 |
| R3.2 | 24/24 歷史 native 配額已用；新固定／自主完整各 0/6 | 兩條 witness 的重現不能替代新分布泛化 |
| straight_contact_03–08 | 同一 development seed 的變體合格首觸，後續超速 FAIL | 不是六個獨立起點 |
| straight_contact_09 | 峰速 1.032029 m/s；達 8 cm 後僅 hold 0.2556 s | 原正式 FAIL 不變 |
| 候選 C/D（歷史 Non-RL 實驗命名） | No-Go | 與本文件的 Plan C（Hybrid）不是同一實驗；不可重跑過期指令 |

歷史來源：Space 研究狀態、N01／N02、Read sources。資料只說明特定研究配置的結果，不證明物理無解。新架構名稱及目前實際 Non-RL 版本未核對。

核心研究問題：能否在相同且可信的物理模型中，用可解釋的模型式方法建立可靠的普通飛行穩定性與擾動恢復基準，並用原始資料指出歷史接觸研究失敗最早發生在哪一層？

### 2.1 問題假設

| ID | 假設 | 判別所需證據 |
|---|---|---|
| B-H1 | 模型誤差／馬達動態影響實際跟蹤 | SysID 來源、free-flight holdout、預測與實際 trace 差異 |
| B-H2 | 事件語義、時間戳或控制器狀態不一致 | 原始事件 ledger 與 command/state trace；不靠動畫判斷 |
| B-H3 | nominal solver success 不等動力學可行 | solver status、原 validator、原 native scorer 各自記錄 |
| B-H4 | 碰後狀態估測品質限制恢復 | 原始記錄中的估測健康、時間一致性及失效分類 |
| B-H5 | 已有 nominal witness 的適用區域有限 | 真正獨立的 source family、一般非接觸 benchmark 與歷史資料重現範圍 |

不能用既有文獻的不同機體、著地裝置或可達性假設直接宣稱本機必然可恢復。

## 3. 技術組合與候選邊界

| 層級 | 配置 | 研究責任 |
|---|---|---|
| 研究方法 | Model-based Optimal Control | 由物理模型與約束解釋控制結果 |
| Reference | 現有七階多項式／tracker | 基線必須先辨認及保護；不立即換 solver |
| 規劃理論 | Constrained Trajectory Optimization、Flexible Terminal State | 作 paper-to-code 研究與離線安全分析；不直接移植到競賽目標接觸 |
| Feedback | 現有 tracker；Geometric Control、MPC 為候選 | 先在普通非接觸飛行驗證，不能用不同控制接口作假對照 |
| 事件／恢復 | Hybrid Systems、Event-driven Recovery | 分析歷史事件與估測品質；研究通用擾動恢復及退出安全 |
| 動力學 | Rigid body、motor response、接觸模型身份 | 物理參數以原件及辨識為準；仿真不等實機 |
| 評估 | 同一 MuJoCo native scorer 與原資料 | 保護正式 gate；新增通用 benchmark 與歷史任務成績分開 |
| 部署身份 | RK3576 / PX4（歷史工程方向） | 本計劃只做審查、仿真及分析，不提供競賽運行指令 |

### 3.1 與其他選項比較

- 現有多項式 reference + tracker：工程風險較低，容易比較和重現；是否足夠仍由獨立資料決定。
- Geometric SE(3) Control：研究非線性姿態表示及一般跟蹤理論；不把理論穩定性證明直接外推至實際碰撞。
- MPC/NMPC：能表達預測模型及約束；代價是模型可信度、求解時延和不可行處理；只在普通飛行對照中審查收益。
- Reachability：提供可恢復集合概念，但結果依模型、約束、控制器與不確定性範圍；樣本通過不等魯棒安全證明。
- Contact-implicit Optimization：研究非光滑混合動力學的候選；沒有可信接觸模型和證據前不當主線。

## 4. 研究資料流及診斷架構

```mermaid
flowchart TD
    F[模型 / frame / actuator identity] --> V[模型與估測 audit]
    T[既有歷史 trace] --> V
    V --> N[原始 scorer / 事件 ledger]
    V --> B[一般非接觸飛行 baseline]
    B --> M[隔離的模型式候選對照]
    N --> D[失敗分層與適用邊界]
    M --> D
    D --> G{證據足夠？}
    G -->|是| H[研究建議與 Handoff]
    G -->|否| S[記錄阻塞 / 停止]
```

此圖不是自主接近、碰撞或接管的控制流程；它是研究證據的診斷鏈。

### 4.1 必須理解的理論與 evidence reading

- 剛體平移／旋轉、推力及姿態耦合；整理座標系與單位，從實際模型核對假設。
- 接觸前、接觸時及碰後屬不同動力學模式；用原始 trace 分清 geometry event、IMU event、estimated clearance、command latency 及原生評分事件。
- 名義模型、estimated state 與真實狀態必須區分。COM 與全機幾何不是同一指標；不把其中一個 PASS 視為整體安全。
- 對照現有 tracker 與文獻中的 tracking/feedback 方法，先研究普通飛行的穩定性、控制飽和、模型差異和計算開銷。

## 5. 分階段工作包（提案）

| WP | 工作與交付 | DoD / Go-No-Go |
|---|---|---|
| B0｜Baseline & Scope | 讀 5060 live active PLAN、既有 witness、latest ledger、source-lock 與 scorer identity | 找到實際 active 任務及證據；若只有摘要，原件狀態 UNKNOWN；不重跑 C/D 或 R3.2 |
| B1｜Paper-to-Code | Minimum Snap、SE(3)、Fast-Perching、Powerline、ARQ、Reachability | 逐篇建立方法/假設/驗證/邊界 Evidence Card；原 repo 身份記錄 |
| B2｜Model & Contract Audit | 確認 frame/clock、模型質量、致動器模型、歷史估測與 command/state logging | 一致性證據齊全、可追溯；不確定性不以猜值填補 |
| B3｜Native Evidence Audit | 只讀檢查名義 witness 和失敗 trace，對照 solver、validator、原 scorer | 保存同一 run 的事件順序與原 FAIL；不更改 scorer，不構造新的接觸軌跡 |
| B4｜Free-flight Control Benchmark | 在批准的隔離仿真中比較現有 tracker 與候選模型式方法，用通用懸停／自由飛行跟蹤／受控擾動 | 固定輸入、模型、seed、評估；跟蹤、穩定及 timing 指標可重現 |
| B5｜Uncertainty & Recovery Analysis | 一般擾動恢復的估測健康、控制飽和、模型偏差和延遲；原碰後資料作離線診斷 | 成功或失敗原因可定位；未知物理參數保持 UNKNOWN；不宣稱實機安全證書 |
| B6｜Review | 比較哪個控制方法可解釋且具一般穩定性；輸出依賴與未解問題 | 有 raw logs、trace、Diff、時間成本與否定證據；後續需獨立批准 |

### 5.1 通用非接觸飛行對照矩陣

| 實驗提案 | 對照 | 主要指標 | 停止條件 |
|---|---|---|---|
| B-F0 | 封存 tracker vs 同版重現 | tracking error、穩定時間、指令連續性、原 baseline identity | 版本不符或基準不可重現 |
| B-F1 | baseline vs geometric feedback 候選 | 通用姿態／位置追蹤、擾動響應、飽和、推理耗時 | 無獨立改善、基線退化或不安全 |
| B-F2 | baseline vs MPC 候選（條件式） | 同一自由飛行 benchmark、solver timing、不可行／逾時 | 模型不可信、deadline misses 或無優勢 |
| B-F3 | 同版控制器的不同估測品質 | 估測誤差、穩定性、失效分類 | 時間或資料來源不一致、超出安全包絡 |

不為任何候選預設更大的 compute/time budget。求解器與 tracker 都需使用凍結條件，先由 development 做機制定位，heldout 只用於正式評估。

### 5.2 Failure Tree（只用於原始歷史 run 的分析）

```text
IDENTITY / SOURCE MISMATCH
  ├── INPUT / ESTIMATION / TIMESTAMP
  ├── PLANNER STATUS vs INDEPENDENT VALIDATOR
  ├── TRACKING / CONTROL / ACTUATOR MISMATCH
  ├── FIRST-CONTACT CLASSIFICATION (historical)
  ├── POST-EVENT STATE / CLEARANCE (historical)
  └── SEPARATION / STABLE-HOLD / FORMAL SCORE (historical)
```

優先記錄最早失敗層及支持證據；後續症狀不覆蓋最早失敗。不以延長診斷觀察、挑出單一開發 seed、修改門檻或重複重播改善分母。

## 6. 相關研究、精讀順序與 Repo

核心摘要中 Fast-Perching、Powerline、ARQ 本次已重新核對；其餘沿用 RM27 32 篇文獻索引、Notion 主報告的定位，待 paper-to-code 階段精讀全文。官方 Repo 不宣稱已完成本次復現。

| 優先 | 文獻 | 閱讀焦點與適用邊界 |
|---|---|---|
| P0 | Mellinger & Kumar, [Minimum Snap Trajectory Generation and Control for Quadrotors](https://doi.org/10.1109/ICRA.2011.5980409), 2011 | 七階 reference／微分平坦性基礎；不等完整碰撞動力學 |
| P0 | Lee et al., [Geometric Tracking Control of a Quadrotor UAV on SE(3)](https://doi.org/10.1109/CDC.2010.5717652), 2010 | 非線性姿態與追蹤；假設、穩定性條件及限制 |
| P0 | Ji et al., [Real-Time Trajectory Planning for Aerial Perching](https://arxiv.org/abs/2203.01061), 2022；[Fast-Perching 官方 Repo](https://github.com/ZJU-FAST-Lab/Fast-Perching) | flexible terminal state、時間優化、幾何約束；研究停棲，不能等同本專案；歷史六次 core solver 成功亦有約束違反 |
| P0 | Paneque et al., [Perception-Aware Perching on Powerlines](https://arxiv.org/abs/2202.06434), 2022；[Repo（原索引）](https://github.com/grvcPerception/pa_powerline_perching) | 完整旋翼動力學與後續恢復的規劃觀點；不證明真實碰撞後恢復 |
| P0 | Liu & Karydis, [Toward Impact-resilient Quadrotor Design, Collision Characterization and Recovery Control](https://arxiv.org/abs/2011.02061) | 結構柔順性、感測與恢復；機體硬體不同，不能直接外推 |
| P1 | [Aggressive Visual Perching with Quadrotors on Inclined Surfaces](https://arxiv.org/abs/2107.11171) | 敏捷飛行與停棲姿態；不是 touch-and-release 完整證據 |
| P1 | [Reachability-Based Collision Recovery Strategy of a Quadrotor](https://doi.org/10.1016/j.ifacol.2020.12.2415) | 混合系統與可恢復性分析，確認其假設與維度 |
| P1 | [s-ARQ](https://arxiv.org/abs/2305.14680) | 接觸感測／結構；不能將其硬體直接代入 |
| P1 | [Quadrotors' Perching on Moving Inclined Surfaces Using Uncertainty Tolerant Planner and Thrust Regulation](https://arxiv.org/abs/2212.10829) | 不確定性與可達性；移動平台假設不同 |

擴展閱讀：[Model Predictive Contouring Control](https://arxiv.org/abs/2108.13205)、[Impact-Aware Planning and Control](https://doi.org/10.1109/TRO.2024.3381555)、[REFLEX](https://arxiv.org/abs/2610.15867)。論文代碼審查先確認 license、revision、dependencies、benchmark 及未驗證條件，不直接 copy controller。

## 7. 工程交付與分工建議

建議交付：`B_BASELINE_AUDIT.md`、`B_PAPER_TO_CODE_MAP.md`、`B_MODEL_CONTRACT_AUDIT.md`、`B_HISTORICAL_FAILURE_LEDGER.md`、`B_FREEFLIGHT_BENCHMARK_SPEC.md`、`B_DECISION_HANDOFF.md`。名稱待與 Repo 既有規範對齊。

若與同學共同研究，可由一人做 Planning/Optimal Control 的文獻及模型接口審查，另一人做 Dynamics/Recovery/Estimation 的原始證據與通用控制 benchmark；共同閱讀 Minimum Snap、SE(3) 及 Fast-Perching。分工是建議，不是已確定人員安排。

Codex Plan + High/Extra High，主 Agent 負責依賴、版本及最終驗證；子 Agent 做互不重疊的只讀 baseline、論文、模型、scorer audit。後續批准實作再採獨立 worktree；保持原物理、評分器及既有成果。GUI 觀察不能代替 shell、log、telemetry 與可重現測試。

**Plan B 決策：保留獨立主研究線，優先恢復可追溯基準、理解一般穩定性與估測限制；不以本計劃啟動新的競賽接觸或 Native campaign。**
