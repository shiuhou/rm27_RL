# RM27 Agile Flight RL — SPEC

**Version:** 1.2

**Date:** 2026-12-03 Asia/Shanghai

**Status:** Native full-task recurrent PPO pilot COMPLETE / Scientific No-Go (PLAN §34.24): 98,304 decisions, 27 new Native evaluations, final 0/7 qualified contacts and 0/7 clean full tasks. Physics/scorer and historical baselines preserved. Model-feasible witnesses exist; navigation-ready learned capability is not established.
**Research direction:** Contact-Constrained Agile Surface Interception

---

## 1. Purpose

本文件定義 RM27 Agile Flight RL 的研究目標、任務範圍、核心需求、硬性約束及驗收原則。它是本專案的需求基準；具體架構見 `DESIGN.md`，階段與依賴見 `ROADMAP.md`。

本專案不是單純追求較高 PPO reward，而是研究如何讓微型四旋翼在受限室內環境中，透過 closed-loop learning 完成物理可行、可驗證的敏捷接觸機動。

**研究物件名稱（2026-12-02，使用者確認）。** 本專案的目標物統一稱為「研究接觸面」（research contact surface），承載感測功能的部分稱為「接觸感測模組」。研究內容為 142 g 微型四旋翼的接近、制動、受控接觸、分離與穩定恢復。來源場地和競賽文件按原版本引用，其感測用語依本節理解。

## 2. Research Problem

### 2.1 Working problem statement

**Can a resource-constrained quadrotor learn a closed-loop agile manoeuvre that coordinates translation, large attitude rotation, terminal braking and controlled physical contact with a designated surface, from a validated navigation handover state, under realistic actuator and contact dynamics?**

2026-11-18 對齊的完整研究問題：在導航實際可達、且具有物理可行性證據的一組帶速進場狀態中，RL 能覆蓋多大的狀態範圍，完成 **qualified first contact → safe separation → stable recovery**？與 Non-RL 使用相同 scenario／模型身份及驗收語義比較。物理可行性與控制器能力均以有限實證表達，不宣稱已認證 reachable set。既有 first-contact 結果維持原任務語義。

中文暫定名稱：**接觸約束敏捷表面攔截**（Contact-Constrained Agile Surface Interception）。

「Perching」是重要先行研究類別。既有 RL benchmark 的 terminal event 是合格首次物理接觸；完整研究任務還要求分離與穩定恢復，不要求在表面持續附著或停留。

**2026-12-02 America/New_York／使用者確認的研究路線。** Contact為當前優先，方法不得綁定現有Cubic Residual、GRU、PPO或未來Single Policy架構。保留現有RM27模型／成功與負結果作凍結證據，先重審資料、觀測、reward與閉環能力，再規劃獨立停棲／對接平台的模仿學習、Direct RL及模型式控制比較；Residual保留對照。不同平台／附著機構／任務的結果分開，不把新benchmark成功當ASM2接觸或真機資格。PX4、板載與實際感測整合不作每個算法實驗的前置條件，但部署資格仍需相應驗證。Recovery可獨立推進；同一策略整合是後續研究，不作本階段Contact候選的硬門檻。本次要求為方法重審及下一實驗方案，不自動批准新平台幾何、訓練額度、硬體或發布；既有獨立scorer及歷史判準不因路線重整而改寫。

### 2.2 Mission context

整體任務預期由以下模組協作：

1. 從原生機庫起飛。
2. Green-light detection / target tracking。
3. VIO / localization 提供自身狀態。
4. Conventional navigation 將飛機送入可驗證的 handover region。
5. Agile policy 自主完成 translation、attitude rotation、braking 和 underside contact。
6. 同一 Agile policy 在連續 episode 中完成脫離與穩定自由飛行，然後交回導航；估計器恢復和控制權管理是獨立工程責任。此為新目標，非現有能力。
7. 後續重新搜尋或繼續任務。

本 SPEC 聚焦第 4–6 項中的 Agile Flight RL 與其接口；不代表上述整個 mission loop 已實現。

## 3. Research Scope

### 3.1 In scope

Phase 1B 已完成隔離自由飛行基準。Phase 2 以 ASM2 的 15 個接觸 patch 與 frozen 2027 target 建立獨立接觸判定、比較 simulator contact dynamics、驗證簡化 GPU proxy，並重現 deterministic contact witness。詳細碰撞資產為驗證參考。此階段授權限 simulation engineering。

Phase 3 驗證既有位置控制器實際到達的模擬 handover states，並以連續原生物理 rollout 判定接觸。接管狀態與 terminal reset samples 分別保存。Held-out navigation recipes 保持完整分母，包含未通過的接觸嘗試。

- 新機型的飛行動力學建模與驗證。
- Direct-CTBR 等候選 action interface 的評估。
- State-based agile contact policy。
- Navigation-to-policy handover contract。
- Witness-based reset curriculum。
- 完整底部外殼接觸幾何與獨立接觸評分。
- Isaac / MuJoCo 的接觸事件一致性驗證。
- PPO baseline 與公平的 TD3 challenger comparison。
- 後續 vision-based policy adaptation 的接口設計。
- 與 PX4 rate-control / actuator chain 的部署兼容性研究。
- 同一 Actor 的 contact-to-recovery 研究，以及與導航控制權、估計器恢復的接口。

### 3.2 Out of scope for the initial contact-learning phase

- 直接以 RL 取代全部 navigation / target detection。
- 第一版歷史 contact-only policy 不追改為 recovery policy；新的完整任務另用版本與評估分母（§4.3）。
- 未經驗證的 raw-RGB end-to-end policy。
- 真機接觸或真機碰撞測試。
- 為提高成功率而修改正式比賽規則或獨立 scorer。
- 把舊球形 fixture 的成功率當成新底殼任務的成功率。

## 4. Target System Architecture

預期高層流程：

`Perception / VIO / Tracking → Moving Navigation → Handover → One Agile Policy (alignment / contact / separation / recovery) → Navigation`

Navigation 負責提供可行的接管狀態；Agile Policy 必須在接管後自主決定如何完成敏捷機動。Handover Set 不可只為了讓 RL 容易成功而任意縮小，必須由實際導航能力、定位誤差、延遲及安全空間共同決定。

### 4.1 視覺導航與 RL 分工確認（2026-11-15）

來源：使用者本輪目標對齊。`CONFIRMED` 指需求已確認，不代表能力已驗證。

- 使用者側實作視覺導航，以綠燈為識別物，控制飛機朝目標方向及指定高度持續接近，可以減速，不在固定距離懸停等接管。
- 本 RL 專案負責給出有驗證依據的進場要求：飛多近、飛多高、飛到什麼相對位置，以及速度、姿態、角速度和執行器狀態的允許範圍。導航主動配合這個範圍；本專案不替使用者開發導航或 MPC。
- 最終目標是 RL 在接近途中根據即時狀態選擇接管時機。N1/R9-A/B 先使用事前凍結的 fixed-handover slices 評估控制能力，暫不新增 discrete handover policy。若一直未接管，導航在安全退出餘量耗盡前退出，重新進場；不得強制在最後一刻交給 RL。
- 完整任務目標為自主接管、居中對齊、合法底面觸板，以及觸板後脫離並恢復穩定可控飛行。量化 gate、恢復實作及與本地 evaluator 的相容性依 §4.2 辦理，不由附件敘述直接更改本地 scorer。
- 既有首次接觸 scorer 與歷史任務結果保持原義；首次接觸合格不代表恢復成功，也不代表官方撞擊計分合格。初期 contact-only 研究與完整任務目標分開驗收。
- 0.65 m 靜止懸停、固定進場路徑、先向外繞均不是本次任務要求。接管範圍不得由單一孤立成功狀態或幾何相似性直接宣稱有效。

2026-11-15 對齊當時僅授權文件整理；2026-11-18 後續 R9-A 的 CPU consumer 授權依 §4.2 辦理，仍無新訓練、native rollout、硬體操作或導航實作授權。接口與候選算法見 [DESIGN §6.4](DESIGN.md#64-視覺導航至-rl-接管接口2026-11-15)。

### 4.2 N1/R9 共用研究邊界（2026-11-18）

- **共用的權威輸入**為 5060 正式發布的 G0 Target/State、Navigation-to-Handover、Physics/Evaluation 契約及 Scenario Set 的格式與版本身份。4090 僅做 consumer 與本地適配，不另外定義同名契約、手填 schema 或重建 scenario generator。本次取得發布 commit `9ea80518259173c15882ae8a3ab6059eb2643336` 的 80 個檔案，保留於 `upstream/rm27_g0/9ea8051/`；契約為 `0.1.0-draft / PROPOSED`、snapshot 為 `rm27.handover/1`、scenario manifest 為 version `1`。來源、逐檔 SHA-256 與 producer receipts 見 `.agents/runs/n1-r9-a/acquisition.json`；接收方產生的 inventory 不冒稱 producer 正式 release checksum manifest。
- 此發布版本只有 3 筆 legacy navigation diagnostic records、1 個 `dev` source family、**0 個 admitted recorded scenarios**，不是可直接評估 RL 的完整 dataset。另取得的 producer closure receipt 描述 3 筆 `RECORDED_SIM_ESTIMATED`、單一 admitted dev family，但明示 `published=false`；該未發布 fixture 與 remote dirty code 不匯入、不混入已釘選資料。producer 未提供 committed standalone checksum/test receipt 時，保留原 receipt 與其版本差異，不聲稱交付完整。
- 共同比較需要核對 frame、unit、quaternion convention、綠燈到板面標定、機體／碰撞／執行器／scorer hashes、控制與物理時序、scenario/source/split 身份。5060 路徑與 Git revision 是發布方 provenance，必須與 4090 本地路徑及實際 hashes 分開。
- **維持獨立**：RL observation encoder、action decoder、PPO objective、Actor/Critic、normalizer、optimizer、reset sampler 及 training pipeline。共用 snapshot 不等於共用 Actor 輸入，更不授權移植 Non-RL planner 或 teacher actions。
- runtime observation 只可使用發布契約中可取得的估測／歷史欄位；simulator GT 僅供恢復物理初態、驗證及診斷。既有 45D Actor 使用模擬真值的歷史評估不重新命名為 estimated-runtime conformance。缺少可用欄位時記錄 blocker，不以 GT 補齊。
- 已發布 protocol 的接管輸出是 `REFERENCE_TRAJECTORY`；其 Snapshot、ACK、lease 與 authority conformance 不代表 Direct-CTBR runtime authority。資料重放僅為離線逐筆重放，不代表 plant state restore 或新 native rollout。G0 D1 的 3522 與本地 RL 3521 proxy 等模型身份須另行比對，不能以同名 ASM2 推導相容。
- split 按獨立 navigation source trajectory／family 凍結，相關 frames 不跨 train/dev/heldout；既有 R8/R9 fresh suite 已被使用，不能重新當成未見盲測集。Scenario 需含完整物理／執行器狀態與控制歷史，runtime view 和 diagnostic GT 分離。
- Fixed-handover capability 與自主選擇接管的 E2E 評估分開。前者所有預定合法 slices 都入分母，不能由 selector 挑易例；後者所有合法 navigation attempts 入分母，另報 acceptance、abort、conditional success。
- 完整任務獨立記錄 first-contact、forbidden contacts、separation、stable recovery、飛行包線和 timing。附件引用的 8 cm 分離、1 s hold、0.95 m/s speed、5 mm clearance 為來源報告 gate；其量測對象、事件、窗口和版本須由正式 G0 release 核對，**不自動成為本機新門檻**。沒有 full-task evaluator 時，full-task 欄位為未評估，不能由 contact-only PASS 推導。
- 同軸、居中、相向面接觸為 nominal 設計目標，並非經證明的全域最優策略；接觸點速度、衝量作用線與 COM 必須使用一致座標。官方撞擊計分與研究工程資格持續分開。

R9-A目前已驗證範圍為consumer、離線loader/schema/provenance/observation-isolation/replay CPU tests與fixed-handover protocol準備。後續plant step、native campaign及PPO須同時具備有效使用者授權、明確預算／停止條件及相關資料／相容性gates；時限內研究決策授權不使gates自動通過，也不啟用歷史剩餘預算。硬體另行批准。最終驗證與缺項以 `.agents/runs/n1-r9-a/` 原始輸出為準。若任務內容指向其他 host 或 Non-RL component，應先停止並提醒使用者，不在 5060 執行該工作。R9-A/B 的階段與 gates 見 [ROADMAP §2.1](ROADMAP.md#21-n1r9-研究路線2026-11-18)。

**Target-r1增量狀態（2026-11-18）：** 新具名revision `e3274c608956`已交付但未push。三筆真實錄製的模擬估測45D投影已有receipt；本輪只增加3次非致動Fixed A推理及代數allocator分析，沒有runtime trust升級。0 eligible／0 evaluated，所有contact／separation／recovery／full-task為NOT_EVALUATED。Physical branch、CTBR接管、model/scoring、source independence各自gate不因Actor能輸出而放行。R9-B UNSELECTED／NOT_AUTHORIZED；同三筆的branch-complete交付是下一工作，具體設計見DESIGN §6.5。

**Branch evidence增量（2026-11-18）：** workspace SHA `fab30dd23f37…`未提交snapshot補齊原始physical boundary／actuator timing，仍非完整process checkpoint。本批只作封存區間解析、analytic actuator一致性與原shadow對照；不建立simulator。Physical boundary evidence PASS不等於source-model replay、cross-model Fixed A rollout或CTBR權限PASS。下一提案限定原compiled model的3×5ms錄製命令重放，取得原模型／新manifest前不執行；單family不作獨立泛化。

**原MJB重放狀態（2026-11-18）：** 已授權且完成3×5ms／150 native steps；全63D restore及終態逐位元一致，沒有容許放寬。此PASS限定同來源模型與固定錄製motor commands。不能升級為Actor閉迴路、runtime CTBR或完整任務資格；本地CTBR allocator與原命令映射仍未證一致，下一步只做同資料離線語義核對。

**並行學習研究範圍（2026-11-19）：** 使用者允許不等跨機接口，先用原凍結ASM2／FixedA／R8/R9證據作learning diagnosis與候選研究。此不解除shared G0 runtime gates，也不把舊nativeGT評估當導航估測相容。新訓練仍須具體候選、CPU preflight與獨立批准預算。此段原為C1提案背景；C1已實際完成、Scientific No-Go（末節及獨立報告）。本輪新方向見§4.3，不沿用其已關閉預算。

### 4.3 正常帶速進場與寬鬆恢復 v0（2026-11-19）

**2026-12-02 使用者重申／CONFIRMED：本contact session只驗接觸。** 從正常入口至獨立判定器確認合格接觸，即為本分項成功終點；不得再以合格後的body受載、越界、分離或恢復否決接觸成功。接觸幾何／對齊／實際受載等判準仍沿既有scorer，不因縮短任務而放寬，也不新增「精確中心重合」或停留時間數值。恢復線與未來同Actor完整整合另有分母。舊study的全尾段與clean數據保留歷史身份，不當本session必要成功條件。

2026-11-25 最新討論：第一階段優先接觸，恢復分開練，後續再驗同趟串接。指定機腹先接觸是品質偏好；其他部位先碰、之後機腹有效接觸也算接觸成功，品質較低。機腹先碰後擦、貼板和滑動可接受。落地結束當次空中恢復，保留先前接觸分項。恢復要求在空中且速度可控，偏好板前方、可辨識綠燈的區域。實際辨識及空域邊界尚待量測，第二次接觸尚非本輪驗收。約 5 ms 貼板起點排除能力分母。這是新需求，舊評分維持歷史身份。

**需求 CONFIRMED；有界物理 pilot USER_PAUSED，能力尚未成立。** RL 研究側先從任務、機體動力學與控制限制提出正常飛行的候選進場範圍，導航再配合。無需使用者先提供完整狀態組合，也不要求導航先替 RL 完成敏捷旋轉。第一族為大致居中、平穩帶速接近，變化距離、重力高度、速度與小量橫向偏移；大角度側入另議。歷史 earlier frames、0.65 m 法線懸停、Fixed A 已旋轉的成功點皆不定義此範圍。

「舒服」依序比較：任務與空間限制、跨起點完成能力和容許偏差、調整時間／控制餘量、可分離恢復與導航退出餘量，最後才是快。搜尋區間不是已驗證容差；最終須提供耦合的位置／高度／速度建議及限制，不能把各單變量最大值拼成一個可用盒子。

**觸後容許：** 滑動、再次觸板或短暫機身接觸本身不否決恢復；記錄接觸部件、載荷、衝量、滑動距離和姿態瞬變，不把歷史 contact-only 的首次事件終止或瞬時姿態門檻直接當成新的恢復終止規則。沒有結構損傷模型時，「不炸機」僅能以模擬器仍有效、回到可控自由飛行描述，結構存活為 UNKNOWN。

初始研究恢復指標版本 `permissive-recovery-v0`：最後連續 **0.5 s** 無 signed contact **且無載荷接觸**，傾角 ≤ **25°**、body-rate norm ≤ **1 rad/s**、COM speed ≤ **1 m/s**，全程在許可空域內。25°沿用正常飛行控制器設定，其餘是事前選定的初始研究值，非官方／硬體安全門檻。滑動／再接觸使窗口重新計時；停在板上、接觸後曾短暫穩定但終態又失控都不通過。返回正常自由飛行即可，不要求回原點、定點懸停或立即再次接近。改門檻必須換版本，保留舊結果。

**資格分開：** 原 native first-contact scorer 與 15 patches 定義完全不變；額外報告 recovery，以及 `qualified_contact_and_recovery`。首次 forbidden 而後來飛回來，可報 recovery PASS，但不能報 qualified full-task PASS。居中程度、滑動、控制飽和及恢復時間先報連續量，不增加未有依據的傷害 veto。Runtime 交回導航、結構完整性、官方撞擊計分另行驗證。

離線第一工作包已完成。2026-11-19 使用者「批」明確授權凍結的有界 native pilot：最多 **2,048 optimizer integrations、16 preludes、16 native validations；0 PPO、0 policy inference、0 replay reruns**，不補案例、不延長。authorization.json 連結原 design／execution manifests；不覆寫其 freeze-time 未批准狀態。原 C1 已結案 No-Go，沒有可沿用額度。局部 synthetic 設計不冒稱 G0 資料，也不等待 5060 才能做本地規劃。跨 simulator 長時碰後 conformance 與訓練仍需獨立批准。規格值及候選來源見 [本地設計 config](../../configs/rm27_asm2_normal_entry.json)，技術流程見 DESIGN §6.7／§11。

**短期開發目標（2026-11-19）：** 在事前凍結的正常帶速候選中，找到至少一個由原生驗證重現的「qualified first contact＋末尾穩定自由飛行」模型可行例，交付可查看的完整軌跡與接觸／馬達記錄。所有其他候選與敏感度結果同時保留。這是有限樣本的任務可行性milestone，非RL成功、導航可用包線或泛化；不因找到一例就自動開始PPO。continuous adapter／objective與execution freeze已完成，15項新增CPU／封存資料測試PASS；批准後的 native 執行與結果以唯一 PLAN §34.15 及 pilot-v0 receipt 為準。

**短期目標最新證據（PLAN §34.17，2026-11-19）：** 使用者明確要求符合正常帶速情境的完整模型可行例。獨立有界反推已找到一條level、zero-rate、水平接近初態的qualified first-contact＋permissive-recovery-v0軌跡，並以凍結完整CTBR開環重放exact。初速1.638m/s是該例的動力學結果，不是推薦導航速度；一例不建立容差或舒服區域。觸後機身曾受載，結構存活／無損傷／實飛資格未證明。原pilot保留USER_PAUSED，沒有新增RL訓練或修改首次scorer／恢復門檻；此目標完成僅指模型可行例交付供使用者檢視。

**同入口安全修正增量（PLAN §34.19，2026-11-19）：** 在同一完整入口與control limits下，僅將規劃終端法向速目標.18→.03m/s，新的前綴實現其餘末端state／motor匹配。唯一詳細候選首次QUALIFIED、全3s body signed／loaded均0、permissive recovery PASS；完整命令獨立重放exact。此單例支持模型內修正，不建立導航容差、RL能力或硬體安全。原§34.17 body載荷負結果保留，不改既有scorer／恢復門檻；195free＋1candidate＋1reproduction預算已關閉。

**完整安全開發判定／CPU準備（PLAN §34.21，2026-11-20）：** 使用者批准實作完整任務RL離線計劃：新版本49D／128-GRU單Actor，原45D語義、Direct-CTBR尺度與原first-contact scorer保留，首次接觸不結束完整episode。新增本地`safe_full_task`要求完整3s、無hard failure／allocation saturation、原首觸QUALIFIED、原permissive-recovery-v0 PASS及全程零body loaded；body signed另列，舊恢復允許body transient的原結果保留。此為模型開發判定，非官方impact或硬體存活標準。Actor無phase／contact GT／reference／teacher actions／固定PD切換；CPU準備不授權physics、訓練或更改G0。真實估測Actor輸入與simulation-development投影明確分開，沒有以後者建立runtime資格。詳見DESIGN §6.7；訓練reward、reset/history、選checkpoint及完整backend conformance仍須凍結與驗證。

**§34.24 完整任務 pilot 已結案（2026-11-20 UTC）：** 使用者批准的 Native-only 單 seed 試驗完成 98,304 decisions／1,536 PPO updates／27 新評估；四個正常入口 checkpoints 均 qualified 0/7、safe full task 0/7。843 完整隨機訓練 episodes 中 326 合格首觸、0 恢復／完整任務；原 first-contact scorer 與完整安全 gate 不變。Engineering GO／此 frozen learning package Scientific No-Go，不採用為 learned baseline，不發布導航入口包線；原 braking／terminal retention NOT_EVALUATED。全部額度關閉，後續訓練／評估未批准。其後 14-case frozen-mean late-start 配對已另獲批准並完成，clean/recovery 仍為0/7；後續learning未選且未授權。詳見[完整結果](ASM2_NATIVE_FULL_TASK_PILOT.md)。

**§34.24 late-mean 配對最新結果（2026-11-21）：** 使用者另明確批准14新Native後已完成14/14，0PPO。CP0/final同7個.595s完整cold resets，兩者qualified7/7、recovery／cleanfulltask0/7；bodyloading0/7→7/7，clean新增／喪失／共同成功0。首觸[5.0,5.1]ms／2acceptedcommands／1prior motor update，無學得進場證據。Final最早bodyloading+96.4–96.9ms，CP0crop+613.6–613.7ms；全部來源／還原一致，9新CPU tests PASS。冷啟晚集合的mean後半段未完成已直接測得，非僅由stochastic training推論；不延伸為warmhistory／導航／泛化結論。原pilot No-Go及全部額度關閉，舊14例「未批准」文字為已被本次批准/完成取代的提案快照。後續learning未選／未授權，停止。逐例證據見[Native pilot報告](ASM2_NATIVE_FULL_TASK_PILOT.md)與唯一PLAN§34.24。

## 5. Contact Objective

### 5.1 Intended physical contact

物理目標是原有機身底部朝向研究接觸面的接觸，不再使用舊任務的人工 9 mm 球形 fixture。當前 ASM2 工程合法部位維持指定 15 個 front/rear patches，其餘 body 維持 forbidden；full-underside 幾何研究意圖不代表整個底殼均已獲准接觸。

使用者已提供 142 g ASM2 STEP / USD / MJCF collision package。保留其 14 個 `contact_front`、1 個 `contact_rear` 及其餘 `body` colliders 的語意與個別身分。現有 provisional first-contact 工程契約已實作；任何共用 G0 模型／判定相容性差異均需明確處理，不在研究計劃對齊中修改物理、幾何、接觸偏移或 scorer。

### 5.2 Geometric intent

目標是底部外殼與研究接觸面形成有效接觸，且接觸區域盡可能對齊及重合。

**2026-11-21 使用者確認的品質偏好。** 假設兩趟飛行都在有效板面內用底面輕觸、順利分離、穩定飛走，其餘任務條件均滿足，正中與偏左 2 cm 都算成功，正中品質較高。2 cm 是討論用例。此決定只確定居中品質的排序。實作前仍須指定機體中心基準和量測時刻。鄰近底殼可容許的部位、載荷和持續時間待議。歷史首觸契約和 pilot 評分仍按原版本解讀。

此處的輕觸／居中偏好描述工程接觸與恢復，不提供官方有效接觸判定證據；後者另依 §5.5 的事件與裁判模組條件評估。

若兩個面均使用各自物體的 outward normal，理想面對面關係為：

\[
\mathbf n_d \cdot \mathbf n_t \rightarrow -1
\]

此式只表達理想方向關係，不代表已設定數值容差。若底殼為曲面或多平面結構，應使用 local surface normal / contact patch，而不是強行以單一全域平面代表。

### 5.3 Contact admissible set

新任務的有效接觸集合至少需要考慮：

- 合法底部區域是否發生真實物理接觸。
- 首次接觸部件是否符合允許條件。
- 接觸位置及投影重合程度。
- 接觸面局部法線與目標表面法線的關係。
- Normal / tangential relative velocity。
- Contact impulse、penetration 及 rebound。
- Body angular rate。
- 是否有 forbidden contact。
- 是否違反安全空間或機體限制。

`configs/rm27_asm2_contact.json` 凍結 Phase 2 的 provisional engineering thresholds。正式比賽判定及硬體驗收門檻仍為 TBD，依規則、機械結構及實測另行確認。

### 5.4 Independent qualification

Proximity、低 reward、接近目標或 deterministic witness 成功均不能代替正式接觸評分。

RL 成功必須由獨立 event-based scorer 判定，並報告完整分母及拒絕原因。

### 5.5 官方接觸事件判定與工程接觸資格

**CONFIRMED／指定版本原文：** 《RoboMaster 2027 机甲大师超级对抗赛比赛规则手册 V1.0.0（20261015）》§5.1.1、表5-1，印刷第64頁（PDF第65頁）。沿用 G3.1.1 已取得的官方中文PDF及官方索引，不重取資料或重跑實驗。[官方文件列表](https://bbs.robomaster.com/wiki/20204847/1969149) · [來源與本地工程判據對照](ASM2_G311_CONTACT_ORDER.md#three-representations)。本次確認限定該版本，未查核後續公告。

任意位置的接觸力高於 `α N` 開始一個衝擊事件，所有位置均低於 `α N` 結束。接觸時間為整個事件的持續時間；面累積量對事件內超過門檻的有效區域及時間積分，區域可不連續。接觸時間與面累積量均須符合規則範圍。以下以本專案記號 `C := ∬ F dt dS` 表示原文的面累積衝量。

| 官方條件 | V1.0.0 可確認內容 | 現況 |
|---|---|---|
| 局部門檻 α | 原文使用 α N，沒有給數值 | 數值 UNKNOWN |
| 合格接觸時間範圍 | 明列 `[待定]` | TBD |
| 合格面累積衝量範圍 | 明列 `[待定]` | TBD |
| F、面積權重及模組映射 | 原文稱 F 為接觸力，未定義感測空間離散／量綱校準 | UNKNOWN |

保留原文含義，不能自行將 F 定義成壓力、把 `α N` 改成壓力門檻，或令每個 solver point 代表固定面積。若 F 是面力密度（N/m²），面積與時間積分才得到機械衝量 N·s；若 F 已是總力或單元力（N），面積權重與離散求和需要另定義。因此 `C≈FST` 只能在 F 與 S 的量測語義明確後使用，不能推導「固定總力下接觸面積越大必定得分越高」。CAD投影面積、幾何重合面積和solver點數也不等於官方有效受力面積。

評估分開記錄三層結果：

1. **工程接觸資格：** 指定機腹部位、目標範圍、姿態、速度及現有受載等工程判據；歷史 Native `QUALIFIED` 保留原意。
2. **官方有效衝擊：** 正式接觸感測模組語義下的完整事件、時間及面累積量條件。現有資料不足，校準／判定能力為 **BLOCKED**，歷史案例官方得分為 **NOT_EVALUATED**。
3. **接觸與恢復：** 依具名工程profile記錄接觸、分離、自由飛行恢復及機身載荷；完整比賽任務還須結合第2層，不由工程full-task PASS推導官方得分。

現有MuJoCo records提供離散接觸點力／衝量，沒有裁判感測單元、壓力場、有效面積或空間權重。可作工程力學與安全診斷，不能直接算出官方C。既有 `normal_impulse_min_N_s` 不是官方α或C下限，body-loaded>0也不是官方事件觸發門檻。峰值力、低速輕觸或恢復成功皆不足以證明得分；柔順／延長接觸的效益須同時考慮局部觸發、事件時間及恢復餘量，不能單獨最大化面積、持續時間或速度。

取得正式數值、模組量測定義／校準和適用資料後，再提出有版本身份的獨立接觸判定驗證。此缺項限定官方接觸判定資格；工程接觸／恢復研究仍依具名profile與各自授權執行。當前不更改physics、geometry、reward、scorer、歷史判決或數值門檻，不授權新訓練、接觸實驗或硬體工作。

## 6. Learning Requirements

### 6.1 Policy autonomy

主研究 policy 應在執行期間自主選擇 closed-loop actions。

主方案不得依賴：
- Teacher-action replay。
- Behavior cloning 作為必要前提。
- 完整預設 flight trajectory tracking。
- Runtime deterministic planner 直接接管 policy 的全部動作。

Deterministic planner / witness 可以用於 feasibility analysis、baseline 及 reset-state curriculum。這不等於提供 teacher actions。

### 6.2 Handover and curriculum

訓練應由可驗證的 feasible terminal / approach states 逐步擴展到實際導航可提供的 handover distribution。

建議使用 witness-based reverse curriculum，但只有在真正計算並驗證 reachability set 後，才可稱為正式 backward reachability analysis。

Stationary-hover starts 仍是重要的完整任務能力測試與後期擴展目標，不應被永久排除。

### 6.3 Algorithm

N1/R9 的歷史基線仍為 PPO + Direct-CTBR；C1 retention-gated continuation 已完成 No-Go。新完整任務候選為 recurrent PPO、單一 Direct-CTBR Actor（DESIGN §6.7），已完成隔離CPU張量、封存分項與detailed MuJoCo Actor-driven episode工程接線（PLAN §34.23）；未訓練Actor的一例工程飛行失敗不作學習方法結論，單次 Native PPO pilot 已完成 Scientific No-Go（§34.24），任何後續訓練未批准。它改變任務、記憶和觀測版本，不冒稱對 C1 的單變量實驗。歷史 R9 regularizer 不重跑；以下算法是歷史候選清單，不啟動 sweep。

- PPO：保留為第一個主要 baseline，因已有 RM27 basic-flight 和 terminal-braking 資產。
- TD3：作為主要 off-policy challenger。
- SAC：可在有明確研究問題時加入次要比較。
- Model-based planner / MPC：保留作 feasibility、benchmark 和對照。
- Residual RL / differentiable learning：依據後續證據再決定，不預先納入第一輪必要實作。

不得在任務、Observation、Action、Reward 和 reset distribution 不一致時宣稱演算法比較公平。

### 6.4 M2.0 獨立停棲／對接方法比較規格（2026-12-03）

M2.0 的版本化規格見 [`CONTACT_METHOD_BENCHMARK_M2.md`](CONTACT_METHOD_BENCHMARK_M2.md) 及 [`rm27_m2_method_benchmark_v1.json`](../../configs/rm27_m2_method_benchmark_v1.json)，身份為 `rm27-m2-independent-docking-v1`、狀態 `SPECIFIED_NOT_RUN`。它建立獨立的非黏附有限矩形平台，沿用 ASM2 飛行動力學只為隔離方法因素；結果不得升格為 ASM2、PX4 或真機資格。

三個方法共用 22D 平台相對觀測、normalized CTBR、rate controller、allocator、馬達延遲、剛體／碰撞後端和接觸契約。平台尺寸、接觸速度／對齊等數值是本 benchmark 的預先登記研究選擇，不是硬體損傷或部署安全界線。其他部件先碰只記錄事件與品質；合格指定接觸是本 M2 episode 終點，Recovery 不進 M2 分母。

資料以完整進場 recipe 分割為 15 train、12 development、12 一次性 test；test 含未見的三因素組合及 ±15° 平台傾角。A 為多 recipe BC／IL，B 為 fresh Direct RL（第一個 reference 為 PPO，不含 BC 初始化或 teacher action），C 為同一觀測／動作限制下的 receding-horizon model-based controller。教師搜尋、物理步數、更新／推理、CPU／GPU wall 和 solver 成本均分開記錄。先做每方法 1 seed、2048 decisions 的成本／接口 pilot；正式 3 seeds ceiling 只有在 pilot 通過後才可另行批准。這些上限不構成訓練或仿真授權。

## 7. Physical Model Requirements

新機型正式訓練前，應建立 Frozen Plant v0，至少包含：

- Total mass。
- Center of mass。
- Full inertia tensor。
- Rotor positions / axes。
- Thrust and torque characteristics。
- Motor / ESC response and lag。
- Mixer / allocation and saturation。
- Low-level rate-controller response。
- Control and physics update rates。
- Contact-relevant geometry and material assumptions。

CAD estimates、manufacturer specifications、bench measurements 和 inferred parameters 必須分開標記。

先進行 system identification，再按量測不確定性決定 selective domain randomization。

## 8. Simulation Requirements

目前主要候選環境：

- Training candidate: Isaac Lab 2.1.0 / Isaac Sim 4.5。
- Independent physics/evaluation reference: MuJoCo。

舊模型的 Isaac PGS + 1 µm contact offset fixture validation 只適用於已測試的舊場景，不代表新底殼模型已通過驗證。

新模型必須建立自己的 contact conformance suite，至少比較：
- First-contact time / component / location。
- Surface normal。
- Contact impulse。
- Penetration。
- Multiple-contact pattern。
- Rebound / friction response。

## 9. Evaluation and Evidence

分開建立以下 benchmark：

1. Basic Flight Benchmark。
2. Agile Manoeuvre Benchmark。
3. Physical Contact Benchmark。
4. Handover Robustness Benchmark。
5. Vision Robustness Benchmark。
6. Collision Recovery Benchmark。

每個評估必須記錄：
- Evaluation distribution、seed、分母。
- Qualified success count / rate。
- Contact kinematics and geometry。
- First contact component。
- Forbidden contacts。
- Safety exits / timeout。
- Mixer saturation / action limits。
- Manoeuvre time。
- Checkpoint hash、model version、simulator version。
- Replay、CSV/JSON、W&B run（若有）。

必要時報告 binomial confidence interval。單次 20/20 不得直接宣稱普遍可靠或真機泛化。

## 10. Sim-to-Real Requirements

進入真機前至少完成：
- 新機型 mass / inertia / thrust / motor-response characterization。
- CTBR-to-PX4 rate-loop interface validation。
- Free-flight sim-to-sim checks。
- Observation timing / latency characterization。
- Policy inference runtime profiling。
- Safety supervisor / failsafe design。
- 由低風險自由飛行逐步進入近距離非接觸測試。

真機接觸需另行制定安全測試方案及授權，不包含在目前研究授權內。

## 11. Historical Evidence and Reuse

歷史結果只可在原任務定義下引用：

- SimpleFlight Direct-CTBR basic flight：保留作 control baseline。
- RM27 old Ver2 Hover / Track：保留作舊模型 flight baseline。
- Old sphere-contact PPO terminal-braking 20/20 moving frontier：保留作 terminal-skill evidence。
- Old sphere-contact stationary-hover contact 0/19、handover 0/57：保留作失敗證據。
- Deterministic stationary-hover witnesses：保留作舊模型 feasibility evidence。
- Old sphere scorer / contact assets：保留為 legacy，不作新底殼任務正式 scorer。

所有歷史 checkpoint、scene、scorer、W&B run、replay 及失敗結果不得覆蓋。

## 12. Non-functional Constraints

- 可重現、可追溯。
- 不因新模型開發而破壞舊研究資產。
- 訓練與獨立評估分離。
- 不把未驗證的 simulator result 標記為物理真實。
- 先做最小必要驗證，避免冗餘診斷。
- 不自動追加訓練預算。
- 不 commit / push，除非另行授權。

## 13. Current Status

| Item | Status |
|---|---|
| Research direction | Normal moving-entry feasibility and continuous contact/recovery first; fixed-handover capability precedes selector. §4.3 / ROADMAP §2.2 |
| Complete new-airframe CAD | ASM2 STEP RECEIVED; focused collision/mass review completed; full design freeze pending |
| New-airframe mass / inertia | User-reported measured 142 g; full inertia and rotor centers CAD_ESTIMATE; actuator calibration pending |
| New full-underside geometry | Existing ASM2 legal 15-patch engineering contract retained; no geometry changes authorized |
| New simulation model | Provisional isolated ASM2 flight baseline verified in Isaac and native MuJoCo; detailed collision candidate preserved |
| New contact scorer | ASM2 provisional first-contact contract implemented for native MuJoCo |
| New handover set | Finite navigation-reached sample set verified in native simulation |
| Learned baseline | Phase 4 checkpoint-186368.pt retained; Fixed A is continuation reference |
| Historical R8 / R9 / R9.1 | Completed No-Go under their original definitions; evidence preserved |
| Initial G0 acquisition identity (historical; subsequent revisions in §4.2) | 9ea80518259173c15882ae8a3ab6059eb2643336; 0.1.0-draft / PROPOSED; 80 published files pinned locally; acquisition provenance retained |
| Initial G0 dataset snapshot (historical; not latest release status) | BLOCKED: published 3 diagnostic records, 1 dev family, 0 admitted recorded scenarios; unpublished closure is separate evidence |
| R9-A initial consumer receipt (historical; increments in §4.2) | Offline PASS, 33 official + 22 local CPU tests; overall R9-A BLOCKED; receipt .agents/runs/n1-r9-a/results.json; no Actor or plant changes |
| New contact RL training | NOT_AUTHORIZED; historical training budgets closed |
| Legacy evidence preservation | REQUIRED |

## 14. Change Control

下列變更需要更新本 SPEC：
- 任務目標或 RL 接管範圍改變。
- 正式接觸定義或判定規則改變。
- 真機部署邊界改變。
- 核心安全約束改變。
- 新研究方向取代目前主目標。

單純實作步驟或實驗進度變化只更新 PLAN / ROADMAP。

### R8 bounded demonstration-assisted authorization — historical, closed

R8 explicitly permits supervised action learning from the seven saved, native-qualified optimized-prefix/Fixed A connections, followed by ordinary PPO. This is demonstration-assisted learning, not a claim of pure model-free learning. Source/phase, future actions and full actuator state remain provenance/verification metadata, never Actor inputs. Independent evaluation must generate every action through the learned45-D Direct-CTBR Actor, with no planned prefix, handover or teacher switching. Frozen first-contact qualification and protected baselines are unchanged.

**N1/R9-B-C1 historical execution authorization (closed; completion follows):** 使用者後續明確批准§34.11配對開發試驗；先前PROPOSED/NOT_AUTHORIZED敘述為歷史提案狀態。完整learner transaction與monotonic budget CPU preflight已通過；新run `.agents/runs/n1-r9-b-c1/`按原門檻執行，不等待5060、不代表shared-runtime/full-mission或泛化通過。結果尚待完成。

**N1/R9-B-C1 completed:** [Controlled result](ASM2_R9_B_C1_RETENTION_GATED_PPO.md). 兩次真實reject/restore保留34/36braking，但無earlier新anchor；不把transaction PASS當研究成功。完整五份learner回退與monotonic consumed budget已驗證；原PPO/reward/Actor/plant/scorer未改。總196608transitions與612native已完成並停止，任何後續訓練或評估另須批准。先前AUTHORIZED/RUNNING段落為執行歷史，非現行未完任務。
