# planA.md — Plan A｜Physics-aware Deep Reinforcement Learning

> 研究主線：4090 RL。保留 PPO/MLP 基線；研究時序觀測、階段條件、部分可觀測性及受控擾動恢復。A 不依賴 B 當 Teacher。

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

## 2. 為什麼採用 A：證據與核心研究問題

### 2.1 歷史證據（未重跑）

| 項目 | 歷史結果 | 證據限制 |
|---|---|---|
| Phase 4 / Fixed A | 30/30 qualified terminal | 局部首觸，不含完整恢復 |
| Terminal-set | 7/12 可行序列連接 | 兩個原始 source families；非自主 policy 成功率 |
| R6/R6.1 | Earlier 0/36；connection search 0/20 | 不等物理不可達 |
| R7 | 兩臂 earlier 0/36；braking 32/36 vs 16/36 | 輔助分類準確率不是控制能力 |
| R8 | BC 0/3 qualified、全 forbidden；fresh earlier 0/36 | BC loss 下降未改善閉環；Scientific No-Go |
| R9 | earlier/fresh 0/36、braking 25/36、terminal 30/30 | 11/15 文件回報；原始 freeze/ckpt 待核 |
| R9.1 | corrective pilot 0/9；refit/PPO NOT_RUN | 不是真實人工飛行 pilot |

來源：Space 研究狀態頁、11/17–18 交接及 N01。R8 transient 3/36 僅同一 anchor 的變體，不能當三個獨立成功起點；不重跑歷史 No-Go 來湊數。

### 2.2 研究假設與判別證據

| ID | 待驗證假設 | 可支持或否定的證據 |
|---|---|---|
| A-H1 | 重複 observation 遺失真正時序資訊 | 實際資料流 audit、歷史欄位時間戳、一般擾動恢復對照 |
| A-H2 | 部分可觀測性比模型容量更關鍵 | 相同架構下比較當前估測、有效 History；部署可用性 audit |
| A-H3 | 階段間控制目標存在互相干擾 | 在通用非接觸穩定與擾動恢復 benchmark 比較分項能力；保留退化指標 |
| A-H4 | 仿真與感測動態的偏差限制泛化 | 估測誤差／延遲、動力學辨識 holdout、跨引擎差異報告 |
| A-H5 | PPO 本身不是唯一瓶頸 | 基線、資料、觀測一致後才討論替代算法；不能先由算法流行度決策 |

## 3. 技術組合與選型

| 技術層級 | 基線／候選 | 選擇理由與限制 |
|---|---|---|
| 範式 | Deep RL | 已有 PPO 工程資產；不預設一定比傳統控制強 |
| 算法 | PPO；SAC/TD3 為條件式替代 | PPO 熟悉且可保護 baseline；替代算法需相同資料/評估與預算對照 |
| 網絡 | 現有 MLP；History MLP、GRU 為候選 | 低維觀測與板端資源；先驗證實際是否需要 memory |
| Actor/Critic | 現有架構；Asymmetric Actor-Critic 為候選 | Actor 不得依賴真值；Critic 的 privileged data 只限訓練 |
| Optimizer | 沿用已核對 baseline；Adam 為研究候選 | 原報告未證實當前設定；不指定無來源的超參數 |
| Action interface | 保留既有 CTBR 語義作文件核對 | 不自行改動接口、限幅或執行頻率 |
| 資料 | 仿真 Online / On-policy；封存原始資料作離線分析 | 保護訓練與評估隔離；不把少量成功重播當完整分布 |
| 訓練策略 | state-conditioned curriculum、phase-conditioned learning 為候選 | 舊 curriculum / BC 正面效果未證明；不可原樣重跑 |
| 泛化 | SysID、依證據的 Domain Randomization | 未辨識參數不冒充實測範圍 |
| 研究環境 | 歷史 Isaac training；MuJoCo native evaluation | 保持模型／碰撞及 scorer identity；不宣稱跨引擎已等價 |

### 3.1 為何暫不優先 IRL、GAIL、BC、Offline RL、Transformer

BC 的優點是能學到動作分布，但 R8 已說明監督損失不是閉環性能。IRL/GAIL 的價值取決於專家分布與 reward 可識別性，不能僅因 PPO 失敗就推論適合。Offline RL 需要可追溯的狀態／行動／回饋資料及足夠覆蓋；歷史少數序列不能自動滿足。Transformer/Diffusion/VLA 可能增加時序表示能力，但沒有證據說現行低維研究必須採用這類模型，故先保留最小可辨識對照。

## 4. 研究架構與資料流（概念）

```mermaid
flowchart TD
    D[已封存仿真資料 / 受控非接觸測試] --> O[Observation audit]
    O --> M[現有 MLP baseline]
    O --> H[History / GRU 候選]
    M --> E[同一獨立穩定性 evaluator]
    H --> E
    C[Critic-only 特權資料檢查] -.-> O
    E --> L[原始 ledger 與失敗分類]
    L --> G{機制證據是否足夠}
    G -->|否| S[停止或重新定位假設]
    G -->|是| R[另行審查後續方案]
```

此圖表示研究資料流而非飛控接線。歷史 CTBR、Isaac、MuJoCo 與 RK3576/PX4 是需核對的接口／環境身份，不是本文件的新部署方案。

### 4.1 Observation 與時序語義審查

1. 列出現有 Actor/Critic 每一欄的 source、frame、unit、stamp、有效性、normalizer 及重複方式。
2. 確認 45D 歷史報告與目前 source 是否相同；若已修正，記錄 commit 及其真正含義，不重做既有工作。
3. 比較真實 history 與「當前狀態複製」的資料內容；缺歷史、過期、重置、時鐘跳變以明確標誌記錄。
4. 對 GRU 另審查 hidden state 生命週期、序列批次和 reset semantics；不假設它天然優於 MLP。
5. Critic 的模擬特權資料不可流入 Actor、部署 normalizer 或測試資料生成的洩漏路徑。

## 5. 分階段工作包與 Gate（提案）

| WP | 工作與交付 | DoD / Go-No-Go |
|---|---|---|
| A0｜Baseline Recovery | 核對 live Repo/active PLAN、R8/R9/R9.1 原 freeze、checkpoint、normalizer、evaluator；產出 identity ledger | 找得到原件且版本可對照；否則 BLOCKED，不能將較舊基線冒充現行 |
| A1｜Paper-to-Code | 讀 PPO、SimpleFlight、PerchRL、REFLEX 等；比對上游 input、資料、評估範圍 | Evidence Card 齊全；未知 code release 明列；不直接移植設定 |
| A2｜Observation Audit | 現行資料流、真歷史、GT isolation、估測 source-age、控制器狀態記錄 | 能證明每欄來源及部署可用性；無 oracle 洩漏；不要求新增 GPU 實驗 |
| A3｜Non-contact Baseline Benchmark | 在批准的隔離仿真範圍，建立普通位置追蹤、懸停、受控擾動等通用基準 | 固定資料/seed/預算；可重現；對照指標與 raw trace 齊全 |
| A4｜Learning Mechanism Screen | 分別審查 History、phase conditioning、asymmetry；一次只驗證一個因子 | 獨立 holdout 有改善且原基線不退化；否則 No-Go 或 Unknown |
| A5｜Architecture Selection | 若 A4 有時序證據，才比較 GRU 與 matched MLP；若無，保留 MLP | 報告參數量、推理時間、記憶體、跨 seed 結果及失敗；不自動升級 |
| A6｜Recovery Safety Research | 僅以一般仿真擾動與既有碰後記錄研究姿態穩定、估測可信度；不構造新的競賽接觸機動 | 分清仿真診斷、原任務證據與恢復能力；保持 failsafe 的獨立性 |
| A7｜Review & Handoff | 分析可復現性、風險、保留或否決；更新 Vault/Space 的候選知識 | 實際 Diff、log、manifest、狀態與不確定性清楚；後續需另行批准 |

### 5.1 建議對照矩陣（只用於通用安全飛行 benchmark）

| 對照 | 唯一主要變量 | 不變項 | 決策 |
|---|---|---|---|
| A-M0 vs A-M1 | 當前觀測 vs 有效時間歷史 | 原算法、評估與 budget、資料 split | 時序資訊是否必要 |
| A-M1 vs A-M2 | MLP vs GRU（僅 A-M1 有證據後） | 可用觀測相同；容量與計算成本另報 | recurrent architecture 是否值得 |
| A-P0 vs A-P1 | 通用穩定性／擾動恢復任務的階段條件表示 | 觀測來源、算法及預算相同 | 階段條件有無降低互相干擾 |
| A-C0 vs A-C1 | 對稱 vs 訓練限定的 privileged critic（條件式） | actor-visible 資料相同；無 GT leak | 是否提升通用穩定性與泛化 |

每一項都要先確定研究問題、最低有意義改善、可接受退化幅度與 seed/budget；目前均未批准數值。只在 matched identity 及 holdout 未洩漏時可用歷史 control；否則重新提交最小對照提案。不要同時改 reward、reset、architecture、observation 與 physics。

### 5.2 觀察指標與停止規則

- 通用穩定性：姿態／速度／位置誤差、擾動後 settle time、超出實驗包絡及控制指令連續性；明確分項與單位。
- 模型訓練：policy/value loss、KL、entropy、非有限值及 across-seed variation 作診斷；不作任務成功代理。
- 泛化：按 source family 分組，記錄不同估測品質、動力學不確定性和 sensor validity 的結果，不重新稱已看過資料為 fresh heldout。
- Stop：只改善訓練 loss、未改善獨立 benchmark；基線退化；GT leak；資料不一致；超 budget；或出現新增不安全行為。回到原因分類，不盲目延長 PPO。

## 6. 相關研究與必讀論文

以下核心摘要本次重新核對；官方 Repo 只列已識別入口，不宣稱已編譯或深入審查。

| 優先 | 文獻 / Repo | 閱讀焦點與證據邊界 |
|---|---|---|
| P0 | Schulman et al., [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347), 2017 | surrogate objective、採樣及更新；benchmark 表現不保證 RM27 或碰撞恢復 |
| P0 | Chen et al., [What Matters in Learning A Zero-Shot Sim-to-Real RL Policy for Quadrotor Control?](https://arxiv.org/abs/2412.11764); [SimpleFlight 官方 Repo](https://github.com/thu-uav/SimpleFlight) | 飛行控制的 SysID、輸入、訓練與 CTBR 工程；非完整指定接觸研究 |
| P0 | Lu et al., [PerchRL](https://arxiv.org/abs/2606.03441), 2026 | state pretraining → vision finetuning、時序與視野限制；移動平台停棲不等固定平台分離，公開程式可用性待核 |
| P0 | Kooi & Babuška, [Inclined Quadrotor Landing using Deep RL](https://arxiv.org/abs/2103.09043), IROS 2021 | PPO、curriculum、傾斜降落實驗；與本專案 native score 不同 |
| P0 | Hermeler et al., [REFLEX](https://arxiv.org/abs/2610.15867), 2026 | recurrent proprioception、估測恢復與控制權交還；軟機體研究，不是本機驗收。本次 arXiv 開頁失敗，核對公開摘要 |
| P1 | Zhao et al., [Agile Fall Recovery](https://arxiv.org/abs/2606.16513), 2026 | 部分可觀測性、recurrent asymmetric actor-critic；雙向推力限制不可移植 |

補充閱讀（沿用原文獻索引，未於本次重核全文）：[Learning to Fly in Seconds](https://arxiv.org/abs/2311.13081)、[Benchmark Comparison of Learned Control Policies](https://arxiv.org/abs/2202.10796)、[DATT](https://arxiv.org/abs/2310.09053)、[GAIL](https://arxiv.org/abs/1606.03476)、[DAgger](https://proceedings.mlr.press/v15/ross11a.html)。先完成基礎與資料審查，後讀替代方法。

## 7. 交付與 Codex 協作建議

建議交付（檔名提案，先對應現有 Repo 規範，不另造重複 PLAN）：`A_BASELINE_AUDIT.md`、`A_OBSERVATION_EVIDENCE.md`、`A_PAPER_TO_CODE_MAP.md`、`A_BENCHMARK_SPEC.md`、`A_EXPERIMENT_LEDGER`、`A_DECISION_HANDOFF.md`。

研究主 Agent 使用 Codex Plan + High/Extra High 進行實際 Repo 的只讀審查，子 Agent 分開做論文／Observation／歷史 artifact／evaluator audit；不重疊修改、不將資料搬移到其他主機。若後續獲批准並行實作，使用獨立 worktree，先凍結 shared/base，主 Agent 整合 Diff 與測試。先驗證基線和資料，再決定 GPU 預算；不因本文件自行啟動訓練或真機。

**Plan A 決策：保留為獨立主研究線；目前只建議審查與受控基準研究，A4 以後的所有實驗均為待批准。**
