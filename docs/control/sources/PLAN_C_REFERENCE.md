# planC.md — Plan C｜Hybrid Learning-based Control

> 獨立候選（尚未批准）。研究模型式控制、Residual Policy、Residual Dynamics 與 Differentiable Learning 的一般機制及通用安全飛行適用性；不默認合併 A/B，不自動使用 B 為 A 的 Teacher。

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

## 2. 為什麼需要 C，又為什麼現在不能直接啟動

A 具有局部 PPO 能力，但歷史 R8/R9 沒有建立廣泛自主接觸能力；B 具有名義及合成估測 witness，但新固定／自主留出完整結果均為 0/6。兩類證據說明需要更好地理解物理模型、觀測與控制器的責任，卻不能證明融合後必然有效。

C 的科學假設：在普通安全飛行基準中，若基礎控制器和模型已具有可重現的能力，學習未建模的部分或利用可信模型梯度，是否能在不損害基線的前提下改善泛化、穩定性或樣本效率？

### 2.1 先決條件

| Gate | 要求 | 不滿足時 |
|---|---|---|
| C-ENTRY-G0 | 使用者批准獨立研究範圍、資料權限、budget、repo/branch/interface 責任 | C BLOCKED，不建新活動 PLAN |
| C-ENTRY-G1 | 基礎控制器在擬研究的**非接觸**工作區域具有可信基線 | 不開始 residual policy 訓練；可以先讀文獻 |
| C-ENTRY-G2 | 有原始模型、可追溯的自由飛行資料、獨立 holdout 與 evaluator | 不從少量成功重播推論泛化 |
| C-ENTRY-G3 | 若涉及可微分模型，驗證模型與梯度的有效域 | 梯度檢查失敗即停止該候選 |
| C-ENTRY-G4 | A/B 保持獨立；任何共享 Teacher、蒸餾或接口變更另獲批准 | 不合併、不修改保護基線 |

三個候選分支不應同時導入：C-R（Residual Policy）、C-D（Residual Dynamics）、C-G（Differentiable Learning）。它們可能交叉，但問題與證據不同。

## 3. 三種候選機制的正確區分

| 分支 | 學習什麼 | 基本方式 | 主要前提／風險 |
|---|---|---|---|
| C-R｜Residual Policy | 對原控制器的補償行為 | 學習＋傳統控制的組合 | 基線失效時，殘差可能放大問題；不能以 residual 存在作安全保證 |
| C-D｜Residual Dynamics | 名義動力學的預測誤差 | 監督學習／系統辨識 | 需要可信資料、真實時間語義；不能用同資料訓練與驗證 |
| C-G｜Differentiable Learning | 透過模型梯度優化參數或策略 | 可微分仿真、BPTT 等 | 需要準確梯度與有效域；接觸、摩擦及模式切換可能非光滑 |

### 3.1 技術選型

| 層級 | 候選 | 理由 |
|---|---|---|
| 學習範式 | RL、Supervised Dynamics Learning、梯度式優化 | 按機制分開比較，不混作單一算法 |
| 基礎控制器 | 已獨立驗證的 model-based baseline | 未驗證候選不得替換正式控制器 |
| 模型架構 | 小型 MLP 優先；GRU 在有時間資訊證據後研究 | 低維資料、可解釋成本；不先引入 Transformer |
| 資料 | 封存的普通飛行與擾動資料；隔離仿真 benchmark | 記錄實際輸入、時間、物理／估測來源與 split |
| 訓練策略 | baseline + 單一學習機制；離線或隔離仿真 | 原 baseline frozen；不允許在線實機自改控制策略 |
| 驗證 | 獨立 heldout、模型誤差與通用穩定性指標 | 降低以 loss/reward 取代能力的風險 |
| 泛化 | 依 SysID 的不確定性與資料分布分析 | 不編造參數範圍、不以 domain randomization 作安全證書 |

## 4. 研究架構（候選的證據鏈）

```mermaid
flowchart TD
    A[批准範圍與已驗證一般飛行 baseline] --> B[共同自由飛行 dataset / benchmark]
    B --> R[C-R Residual Policy 機制審查]
    B --> D[C-D Residual Dynamics 離線模型驗證]
    B --> G[C-G Differentiable Learning 梯度驗證]
    R --> E[獨立 evaluator / matched budget]
    D --> E
    G --> E
    E --> Q{有獨立收益且無退化？}
    Q -->|否| S[No-Go / 保留負結果]
    Q -->|是| P[提出獨立候選研究決策]
```

### 4.1 Residual Policy：方法與問題

原報告以基礎控制加學習修正解釋殘差學習。它並不等於 Residual Dynamics，也不等於已有控制器安全證明。原文中的數學式屬一般研究概念。對 C-R，本計劃只提出非接觸飛行及通用擾動恢復的候選比較；若無可信 base controller，不開始訓練。

需審查：原控制器的工作區域、學習補償與基線責任、資料來源、fail-safe 獨立性、推理成本與候選停用後能否恢復原基線。對照中不要同時修改原控制器和 learned component，以免失去因果可解釋性。

### 4.2 Residual Dynamics：方法與問題

核心問題不是直接學控制動作，而是辨認名義模型和觀測資料之間的預測差異。先做離線、普通自由飛行資料的 model validation，分開單步預測、多步預測及 OOD；不能以降低訓練誤差聲稱控制性能提高。

資料至少需要來源身份、時間、狀態估測／參考值、實際命令及缺失標誌；只有在這些欄位的含義與時間一致後，才可設計資料集。模型結果仍要與原始非學習 baseline 比較，不能因 learned model 看起來較好直接替換實機模型。

### 4.3 Differentiable Learning：方法與問題

可微分仿真利用模型的梯度來學習參數或策略，和 PPO 估計策略梯度的方式不同。它仍可能是 RL 或其他優化方法的一部分。Flightning 的實驗是研究 quadrotor 控制與視覺特徵的先例；不代表已解決 RM27 接觸模型的梯度。

在普通自由飛行子問題中核對：model validity、數值梯度與 autodiff 一致性、時間積分、梯度有限性及對擾動的預測誤差。接觸模式切換、摩擦及碰撞有非光滑性；不把近似梯度當物理真值，不在本計劃內構造可微分競賽接觸優化器。

## 5. 分階段研究與決策 Gate

| WP | 工作與交付 | DoD / Go-No-Go |
|---|---|---|
| C0｜Admission | 讀 A/B 現況、使用者批准與 C scope；凍結 base、interface、dataset、owner | C-ENTRY-G0 至 G2 通過；未批准保持 BLOCKED |
| C1｜Paper-to-Code | Johannink、Flightning、Ren et al.、SimpleFlight、Song et al. | 分清 residual policy vs dynamics vs differentiable；不把論文模型直接移植 |
| C2｜Baseline & Data Audit | 在普通非接觸工作區域辨認既有基準；確認資料、物理身份與 heldout | 基準可重現、無資料洩漏、原 controller frozen |
| C3｜Dynamics Feasibility | 離線名義模型 vs residual model 對照，分析單步／多步預測與外部分布 | 僅在獨立 holdout 有收益且數值合理時繼續；否則 stop |
| C4｜Differentiable Feasibility | 對通用自由飛行模型作梯度與數值一致性檢查，研究樣本效率 | 梯度與模型有效域有獨立證據；碰撞仍非可證明有效域 |
| C5｜Residual Policy Feasibility | 只有基礎控制器在該區域可靠時，提出隔離仿真的普通飛行／擾動恢復對照 | 相同 base、資料、預算及 evaluator；不接受基線退化或新增不安全行為 |
| C6｜Selection | 比較每個獨立分支的收益、代價、失敗及部署風險 | 可否決全部；不要求必然產生 Hybrid 系統 |
| C7｜Handoff | 提交證據地圖、原始 log、Diff、失敗、成本及後續提案 | 不改 A/B 主線；任何下一階段執行須批准 |

### 5.1 對照矩陣（非接觸仿真及離線模型）

| ID | Control | Candidate | 唯一主要差異 / 判斷 |
|---|---|---|---|
| C-EXP-D0 | 名義模型 | 離線 residual dynamics | 預測誤差、heldout／OOD、物理合理性；非控制成功率 |
| C-EXP-G0 | 固定名義模型及原數值方法 | 可微分模型的梯度檢查 | 一致性、數值穩定性、耗時與模型有效域 |
| C-EXP-G1 | 一般自由飛行學習 baseline | 經驗證的 differentiable-learning 候選 | 只在 C-EXP-G0 通過後比較樣本／時間效率及通用穩定性 |
| C-EXP-R0 | frozen feedback controller | 同一 baseline + 孤立 residual 候選 | 只在 C-ENTRY-G1及相關批准滿足後評估通用穩定性；不改 base |

註：`C-ENTRY-*` 為入場 Gate；`C-EXP-*` 為對照實驗 ID。每輪先指定 matched budget、最小有意義改善、原有安全限制、seed/heldout 與停止規則。不要在同輪把三種候選機制堆疊。

### 5.2 指標與風險治理

- Model prediction：誤差分布、長時滾動偏差、非有限值、對未見資料的校準；模型誤差不等控制誤差。
- Differentiability：梯度數值對照、積分一致性與計算成本；近似梯度在有效域外不能採用。
- Control：一般非接觸 tracking、穩定性、擾動後恢復、限制違反、計算時間與 baseline retention。
- 不接受只改善 training loss、只在 development 改善、改變基線或 evaluator 才有收益、出現安全退化，或在接觸非光滑性未驗證時宣稱梯度可靠。
- 不允許實機在線探索、主動逼近執行器飽和、直接部署候選或自動替換 A/B。失敗時停用候選並保留原基線；此處是研究決策原則，不是實機操作指令。

## 6. 相關研究與精讀重點

| 優先 | 文獻 | 主要研究證據及限制 |
|---|---|---|
| P0 | Johannink et al., [Residual Reinforcement Learning for Robot Control](https://arxiv.org/abs/1812.03201), 2018/2019 | 已知 feedback 與學習殘差的概念；實驗是機械臂裝配，不是四旋翼完整接觸任務 |
| P0 | Heeg, Song & Scaramuzza, [Learning Quadrotor Control From Visual Features Using Differentiable Simulation](https://arxiv.org/abs/2410.15979)（原索引 Flightning） | 可微分 surrogate dynamics、控制學習與樣本效率；不等接觸模型已具有效梯度 |
| P0 | Ren et al., [Learning Agile Quadrotor Flight in the Real World](https://arxiv.org/abs/2602.10111), 2026 | online residual dynamics 與短視野梯度式學習；閱讀方法，不移植在線實機探索流程 |
| P0 | Chen et al., [SimpleFlight](https://arxiv.org/abs/2412.11764); [官方 Repo](https://github.com/thu-uav/SimpleFlight) | SysID、仿真到真機、PPO 工程與一般飛行基準 |
| P1 | Song et al., [Learning Quadruped Locomotion Using Differentiable Simulation](https://proceedings.mlr.press/v270/song25a.html) | 可微分仿真在四足學習中的方法證據，不直接外推四旋翼碰撞 |
| P1 | [ProxFly](https://arxiv.org/abs/2409.13193) | 原文獻索引的 residual／近距離氣動研究；待核對全文 |
| P1 | [DATT](https://arxiv.org/abs/2310.09053) | 原索引的自適應跟蹤參考；待核全文與上游 code |

前四篇原始公開摘要本次重新核對，SimpleFlight 官方 repo 已確認；其餘條目沿用原索引，未聲稱已精讀全文或驗證 repo。Flightning、Ren 等官方 code/release/license/revision 尚待 C1 核對，不猜造 repository URL。

## 7. 與 A、B 的依賴及協作

```mermaid
flowchart LR
    A[Plan A：獨立 RL] --> E[共用證據 / 評估身份]
    B[Plan B：獨立 Non-RL] --> E
    E -.-> G{C 另行批准？}
    G -->|否| S[保持候選未執行]
    G -->|是| C[Plan C 隔離研究]
    C --> R[提交獨立結果及決策]
```

不要求 A/B 共用算法、teacher、checkpoint 或修改同一檔案。C 如需使用任何 A/B 資產，先列明來源、read-only/frozen identity、資料權限、接口變更及驗收，另獲批准。保持 A/B 的獨立科學對照，不能用 hybrid 的局部結果回填 A/B 成績。

## 8. 交付與資源建議

建議交付：`C_ADMISSION_SPEC.md`、`C_PAPER_TO_CODE_MAP.md`、`C_BASELINE_DATA_AUDIT.md`、`C_DYNAMICS_FEASIBILITY.md`、`C_GRADIENT_VALIDATION.md`、`C_RESIDUAL_BENCHMARK_SPEC.md`、`C_DECISION_HANDOFF.md`。實際命名先核對既有 engineering docs。

Codex Plan + High/Extra High 用於審查，不指定第三台主機、訓練轉移或新依賴安裝。若批准 C 且有獨立可並行工作，主 Agent 定義 base/interface，子 Agent 各做論文、模型／梯度、資料／驗證的只讀審查；實作放隔離 worktree。若無足夠資源或可靠 baseline，保持 NOT_RUN，不搶占 A/B 主線算力。

**Plan C 決策：有研究價值，但先決條件尚未證實，保持 PROPOSAL / BLOCKED PENDING APPROVAL。不能把三種先進方法堆疊成必然有效的實施方案。**
