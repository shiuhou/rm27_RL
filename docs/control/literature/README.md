# RM27｜文獻深讀與手冊索引

版本：2026-11-28，整合包 v3。此頁為閱讀導航，不是新的文獻結論、實驗規格或活動 PLAN。

[返回控制知識入口](../README.md) · [返回主手冊](../FLIGHT_CONTACT_RECOVERY_GUIDE.md) · [返回主手冊 §21](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s21) · [36 篇文獻深讀報告（原文）](RM27-literature-deep-read-v2.md)

## 三種文件的角色

| 層級 | 入口 | 責任 |
|---|---|---|
| 物理與控制知識 | [主手冊](../FLIGHT_CONTACT_RECOVERY_GUIDE.md) | 教學推導、術語、方法層級、歷史工程證據的邊界 |
| 文獻證據 | [逐篇深讀 v2](RM27-literature-deep-read-v2.md) | 保留論文版本、資料與量測、圖表、消融、失敗及未取得的證據 |
| 研究提案 | [Plan A](../sources/PLAN_A_REFERENCE.md)／[Plan B](../sources/PLAN_B_REFERENCE.md)／[Plan C](../sources/PLAN_C_REFERENCE.md) | 各自的研究問題、假設與待批准範圍；不是活動 PLAN |

文獻報告為本次使用者上傳的原文字節副本；不在此頁複製其完整分析，也不把報告作者所述的原件核查當作本次重新逐篇讀論文。主手冊 v2 的原論文、程式、Repo 和 Space 核查紀錄仍具有原日期與範圍。v3 僅整合資料和索引。

## 按主手冊概念查文獻

以下按文獻報告原 A–F 分類導航。這是概念與證據類型的對照，不是控制器選型、目標接觸實施流程或遷移優先級。每篇的具體方法和實驗條件以原文報告為準。

| 文獻報告分類 | 報告編號 | 主手冊相關閱讀入口 | 比較證據時注意 |
|---|---|---|---|
| A：停棲、軌跡生成與控制 | #1–8 | [§4 動力學](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s4)、[§5 姿態與控制抽象](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s5)、[§18 文獻](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s18) | 規劃時間、追蹤精度、估測精度、附著結果不能混用 |
| B：碰撞、防護、估測與恢復 | #9–14 | [§3 狀態語義](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s3)、[§8 碰撞物理](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s8)、[§13 歷史證據](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s13) | 機械吸能、偵測、姿態穩定與估測恢復是不同證據 |
| C：模型式控制、辨識與視覺 | #15–17 | [§4 動力學](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s4)、[§15 來源](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s15)、[§16 未知事項](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s16) | 模型假設、估測來源與閉環結果需分開 |
| D：強化學習、感知與飛行 | #18–27 | [§12 RL／Non-RL](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s12)、[§19 研究方案](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s19) | 分清觀測、動作抽象、資料分布、訓練及部署證據 |
| E：可微模擬與世界模型 | #28–32 | [§19 研究方案](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s19)、[§15 證據來源](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s15) | 代理模型、梯度、模擬樣本和實際量測不是同一物件 |
| F：四篇補充 | #33–36 | [§10 可恢復性的概念](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s10)、[§13 證據](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s13)、[§18 文獻](../FLIGHT_CONTACT_RECOVERY_GUIDE.md#s18) | 保留任務、具身、接觸模式、數值求解及驗證邊界 |

## 36 篇逐篇定位

在 [報告原文](RM27-literature-deep-read-v2.md) 中以原編號或標題查閱。行號以本包保留的原始檔為準（1-based；不含本索引）。原報告未加錨點，避免修改原文字節；直接搜尋原標題或跳轉行號即可。

| 原編號 | 原文條目標題 | 原文行號 | 核查範圍特別註記 |
|---:|---|---:|---|
| 1 | Mao 等：Aggressive Visual Perching with Quadrotors on Inclined Surfaces（IROS 2021） | 30–36 | 原報告列為正文／PDF 核查；細節見原文 |
| 2 | Mao 等：Robust Active Visual Perching with Quadrotors on Inclined Surfaces（T-RO 2023） | 38–44 | 原報告列為正文／PDF 核查；細節見原文 |
| 3 | Ji 等：Real-Time Trajectory Planning for Aerial Perching（IROS 2022） | 46–52 | 原報告列為正文／PDF 核查；細節見原文 |
| 4 | Liu 等：Perching on Moving Inclined Surfaces using Uncertainty Tolerant Planner and Thrust Regulation（2022 預印本） | 54–60 | 數字綁定 arXiv v1 |
| 5 | Gao 等：Adaptive Tracking and Perching for Quadrotor in Dynamic Scenarios（T-RO） | 62–70 | 原報告列為正文／PDF 核查；細節見原文 |
| 6 | Mellinger、Kumar：Minimum Snap Trajectory Generation and Control for Quadrotors（ICRA 2011） | 72–78 | 六頁原文鏡像 |
| 7 | Lee、Leok、McClamroch：Geometric Tracking Control of a Quadrotor UAV on SE(3)（CDC 2010） | 80–86 | 原報告列為正文／PDF 核查；細節見原文 |
| 8 | Romero 等：Model Predictive Contouring Control for Time-Optimal Quadrotor Flight（T-RO 2022） | 88–94 | 原報告列為正文／PDF 核查；細節見原文 |
| 9 | Reachability-Based Collision Recovery Strategy of a Quadrotor | 98–104 | 原報告列為正文／PDF 核查；細節見原文 |
| 10 | Toward Impact-resilient Quadrotor Design, Collision Characterization and Recovery Control to Sustain Flight after Collisions | 106–112 | 原報告列為正文／PDF 核查；細節見原文 |
| 11 | Automatic Re-Initialization and Failure Recovery for Aggressive Flight with a Monocular Vision-Based Quadrotor | 114–120 | 原報告列為正文／PDF 核查；細節見原文 |
| 12 | Impact-Aware Planning and Control for Aerial Robots With Suspended Payloads | 122–128 | 原始摘要／作者補充，全文未取得 |
| 13 | Bumper Drone: Elastic Morphology Design for Aerial Physical Interaction | 130–136 | 原報告列為正文／PDF 核查；細節見原文 |
| 14 | REFLEX: A Learned On-Board Reflex for Robust Autonomous Collision Recovery of Soft Quadrotors | 138–144 | 原報告列為正文／PDF 核查；細節見原文 |
| 15 | Robust Optimal Agile Flight of Quadrotors（Wang 等，IEEE T-RO 2026） | 148–156 | 原始摘要／作者專案，全文未取得 |
| 16 | Dynamical Model Learning and Inversion for Aggressive Quadrotor Flight（Spitzer，CMU 博士論文） | 158–168 | 原報告列為正文／PDF 核查；細節見原文 |
| 17 | Visual Servoing of Quadrotor Micro-Air Vehicle Using Color-Based Tracking Algorithm（Azrad 等，2010） | 170–178 | 原報告列為正文／PDF 核查；細節見原文 |
| 18 | PerchRL: Vision-Based Agile Perching on Inclined Platforms under Rapid and Irregular Motion | 182–189 | 原報告列為正文／PDF 核查；細節見原文 |
| 19 | Reinforcement Learning Trajectory Generation and Control for Aggressive Perching on Vertical Walls with Quadrotors | 191–198 | 原報告列為正文／PDF 核查；細節見原文 |
| 20 | Inclined Quadrotor Landing using Deep Reinforcement Learning | 200–207 | 原報告列為正文／PDF 核查；細節見原文 |
| 21 | A Benchmark Comparison of Learned Control Policies for Agile Quadrotor Flight | 209–216 | 原報告列為正文／PDF 核查；細節見原文 |
| 22 | Learning to Fly in Seconds | 218–225 | 原報告列為正文／PDF 核查；細節見原文 |
| 23 | SimpleFlight：What Matters in Learning A Zero-Shot Sim-to-Real RL Policy for Quadrotor Control? A Comprehensive Study | 227–235 | 原報告列為正文／PDF 核查；細節見原文 |
| 24 | Dynamics-Invariant Quadrotor Control using Scale-Aware Deep Reinforcement Learning | 237–245 | 原報告列為正文／PDF 核查；細節見原文 |
| 25 | ProxFly：Robust Control for Close Proximity Quadcopter Flight via Residual Reinforcement Learning | 247–255 | 原報告列為正文／PDF 核查；細節見原文 |
| 26 | DATT：Deep Adaptive Trajectory Tracking for Quadrotor Control | 257–265 | 原報告列為正文／PDF 核查；細節見原文 |
| 27 | Whole-Body Control Through Narrow Gaps From Pixels To Action | 267–275 | 原報告列為正文／PDF 核查；細節見原文 |
| 28 | Flightning：Learning Quadrotor Control From Visual Features Using Differentiable Simulation | 279–287 | 原報告列為正文／PDF 核查；細節見原文 |
| 29 | Learning Vision-Based Agile Flight via Differentiable Physics | 289–297 | 作者預印本；未逐頁核對 Nature 正式版 |
| 30 | Learning Agile Quadrotor Flight in the Real World | 299–307 | 原報告列為正文／PDF 核查；細節見原文 |
| 31 | SuperMimic：Scaling Humanoid Whole-Body Control with One Differentiable World Model | 309–325 | 原報告列為正文／PDF 核查；細節見原文 |
| 32 | DiffDreamer：Coupling World Models with Differentiable Simulation for Agile Quadrotor Control | 327–335 | 原報告列為正文／PDF 核查；細節見原文 |
| 33 | Perception-Aware Perching on Powerlines with Multirotors（Paneque 等） | 339–352 | 原報告列為正文／PDF 核查；細節見原文 |
| 34 | Contact-Prioritized Planning of Impact-Resilient Aerial Robots with an Integrated Compliant Arm（s-ARQ） | 354–362 | 原報告列為正文／PDF 核查；細節見原文 |
| 35 | HybridRoA：Computation of Regions of Attraction for Hybrid Limit Cycles Using Reachability（Choi 等，RA-L 2022） | 364–372 | 按原索引縮寫與作者來源定位 |
| 36 | IDTO：Inverse Dynamics Trajectory Optimization for Contact-Implicit Model Predictive Control（Kurtz 等） | 374–384 | 按原索引縮寫與作者來源定位 |

## 重要證據校訂（來自新報告）

請先讀原報告開頭的「先讀這幾處有實質變化的核對」及末尾「跨篇判讀：六種證據不能互相代替」。這些段落比單一成功率或摘要更重要：

- #4：戶外試驗是不同方法的小樣本組合，不將總試次當單一方法的分母。
- #18：Hard-I／II 即使成功比例相同，感知、接觸與附著失敗的構成仍不同。
- #22：連續誤差較低的消融組也可能有較多失敗；須確認平均值的納入條件。
- #23：原表註腳有未解釋的分母不一致，不能自行補出缺少的試次。
- #33：到位後撤離的展示與實際碰撞、附著失敗後復飛不同。
- #31：篩選後的訓練動作庫覆蓋不等於未見動作或實機零失敗。

以上為原報告的閱讀提示，不新增定量比較或合併成功率。#12 與 #15 的全文仍是待補件；#29 只在需要正式版圖表精確引用時另核對。這些均保留原報告狀態，不由文件整合升格為 paper-to-code 復現或實驗 PASS。

## 維護方式

新文獻或校訂優先放在文獻目錄，保留原編號、版本及來源；涉及現行工程事實，仍回到 Repo、原始 run、配置及共同契約。主手冊只維護理論導讀及指向對應證據的連結。原研究計劃快照維持其原文件、日期和批准狀態，不因新報告收錄就改動內容。
