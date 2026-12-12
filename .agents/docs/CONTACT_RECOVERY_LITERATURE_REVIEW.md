# RM27 帶速接觸、分離與恢復的文獻核查

2026-11-21 America/New_York。依使用者提供的研究草稿，查核其中的作者、年份、控制流程、成功定義和分母，另搜尋能挑戰「接觸後續飛缺少實證」的原始研究。候選來源的細節與固定版本接續前一輪筆記。此為可追溯的定向文獻核查，搜尋範圍涵蓋附件指名的研究與相關分支。 [上輪候選深讀](CONTACT_RECOVERY_CANDIDATE_REVIEW.md)

## 修訂後的研究結論

**計畫性帶速接觸後續飛、主動脫離後恢復跟蹤，以及接觸後回到懸停，都有真機先例。** XPLORER 與 DART 展示有意接觸牆面的飛行路徑，Arza 等展示穿越時以機臂接觸開口邊緣並回到懸停，Elios 3 巡檢則展示對齊、接觸、主動脫開及離板控制。這些實驗使用的接觸介面及終點各異，沒有一項在同一組試驗中驗證 RM27 的正常帶速入口、指定底片的合格首觸、主動分離和同一 Actor 的全程控制與恢復判定。這是本輪已核資料所支持的研究缺口。 [XPLORER §V-D](https://arxiv.org/pdf/2305.17217v6) · [DART §V](https://arxiv.org/pdf/2504.18780v1) · [Arza 等 §III-B](https://arxiv.org/pdf/2611.09272v2) · [Elios 3 §III–IV](https://arxiv.org/pdf/2603.04642v1)

## 與 RM27 最接近的實驗

| 研究與接觸機制 | 接觸前、接觸後及證據 | 量測邊界與原文 |
|---|---|---|
| **XPLORER，Patnaik 等，2025**。可變形四旋翼以帶彈簧的機臂接觸牆面 | 故意利用碰撞減速或改變運動。牆面案例的撞前速度為 **2 m/s**，利用碰撞的路徑報告安定時間 **5.292 s**，與無碰撞路徑 **8.995 s** 比較。牆緣案例以 **1.75 m/s** 接觸，續飛至牆後航點，安定時間 **3.631 s**。接觸力估計改寫位置參考，低層 P–PID 跟蹤 | 牆面比較含 6 次碰撞與 3 次無碰撞試驗。另 60 次為反彈資料集，牆緣續飛案例未報獨立成功率分母。機臂接觸與 RM27 底片接觸的受力位置不同。§IV-B、§V-D、Fig. 8。[原文](https://arxiv.org/pdf/2305.17217v6) |
| **Arza 等，2026**。被動折疊機臂接觸窄開口邊緣 | 路徑從水平飛行開始，15 × 20 cm 開口案例最後半公尺平均前向 **2.07 m/s**。接觸使機臂折疊，穿越後機臂回彈並由機載 NMPC 恢復。峰值傾斜 **94°**，穿越後 **2.2 s** 內回到 **10°** 以下，參考軌跡以懸停結束 | 另在 20 cm 開口測 **5 種進場角，各 20 次**。30° 有 1 次機臂脫位，35° 有 3 次機臂脫位及 1 次跌高事件，依表分項記錄。速度是前向 COM 速度，接觸方式是機臂擠壓穿越。§III-B、Fig. 7、Table III。[v2](https://arxiv.org/pdf/2611.09272v2) · [官方程式](https://github.com/ntnu-arl/soft-quadrotor-optimization/tree/3b5956f4cadfe4e9303756ed8c5754bdd645169d) |
| **DART，Kumar、Patnaik、Zhang，ICRA 2025**。雙剛性機臂與碰撞模型 | 在飛行中選擇碰撞前速度與機臂剛性模式。雙碰撞實驗先撞木牆、再以鎖定剛性撞壓克力牆，恢復控制器產生後續航點。正文用 drop tests 辨識接觸模型，再用真機碰撞驗證 | 壓克力模型校核每種剛性 3 次。雙碰撞系列的 5 次中，木牆切向力有 2 次明顯差異，屬材料和摩擦模型的重要限制。模型校核和整段完成採各自分母。§IV-C、§V、Figs. 9–10。[原文](https://arxiv.org/pdf/2504.18780v1) · [DOI](https://doi.org/10.1109/ICRA55743.2025.11128035) |
| **Elios 3 超音波巡檢，Veenstra 等，ICUAS 2026**。磁吸探頭和柔順接觸控制 | 從離目標約 **1–2 m** 對齊並慢速接近，用估測接觸力觸發量測，約 **2 N** 持續接觸。完成後控制器命令後退、側移和約 **60°** 偏航來脫開探頭，釋放後約 **1 s** 恢復軌跡跟蹤 | 報告 **3 趟**自主巡檢及各趟誤差。0.5 m/s 是規劃上限，正文未報首觸點法向速度。成功主要由穩定接觸與持續有效的超音波讀值描述。§III-B、§IV-A、Fig. 6、Table II。[原文](https://arxiv.org/pdf/2603.04642v1) · [DOI](https://doi.org/10.1109/ICUAS69441.2026.11598572) |
| **Bredenbeck 等，2025**。張拉整體護架與分散式二值觸覺 | 以碰撞前速度、角速度和觸點更新碰後估測，再穩定並改寫路徑向量場。Fig. 7 畫出 **5 次、2.3–3.7 m/s** 的真機碰撞恢復軌跡。另有 Fig. 8 橢圓航線撞上障礙、穩定、繞行並回到航線的展示 | Fig. 7 的五條軌跡與 Fig. 8 為不同用途的證據。使用動捕輔助估測與地面控制，接觸部位是護架。官方索引下有模擬、路徑重規劃、作圖與飛控子模組。§5、§6.2、Figs. 7–8。[全文](https://mdpi-res.com/d_attachment/drones/drones-09-00758/article_deploy/drones-09-00758-v2.pdf) · [原始碼索引](https://github.com/BioMorphic-Intelligence-Lab/colliding-drone/tree/33dfe2aed4c6ca6c75cee6b59aa960faa74d0d03) |
| **Hsiao 等，2023**。Crazyflie 膠墊與推力剝離 | 真機分四階段接觸、施加預載、省電停附、以差動推力剝離起飛。Fig. 8 顯示同一趟內在濕木面兩次停附並再起飛。牆面方法以機載近距效應輔助接觸，起飛用動捕 | 停附和剝離依靠黏附介面。作者量測重複附著脫離和續航，未提供 RM27 型的帶速接管分布或持續穩定窗。Figs. 4–5、8。[全文](https://www.nature.com/articles/s44172-023-00087-y) |
| **SLAP，2026**。前置 slapband 和微棘爪，真機 HITL | 有意接近樹幹，終端規劃法向速量級 **0.1 m/s**，人員確認目標及開始，系統接著規劃和接觸。滑落時由 IMU 偵測並命令回到離樹 **1 m** 的懸停點 | 成功附著至少 10 s 為 **15/20**。另外 **2/2** 人為弱化抓附試驗展示滑落後恢復，兩組各自解讀。恢復觸發來自抓附失敗。§III-C、§V-B。[原文](https://arxiv.org/html/2601.00238) |
| **Zha 與 Mueller，ICRA 2021**。張拉整體護架的四旋翼 | 採樣規劃器將碰撞當成狀態跳變，真機跟蹤利用碰撞的軌跡並到達終點。作者指出簡化恢復係數模型遺漏碰撞力矩，造成觸後追蹤偏差 | §V 提供含碰撞和避碰軌跡各一個展示；缺跨進場分布的成功率與目標底片判定。§V、Figs. 7–8。[原文](https://arxiv.org/pdf/2011.04091v1) |

兩個看似全鏈的引文有不同實驗邊界。Paneque 等以 100 Hz NMPC 追蹤到達線材停棲姿態並接續退出軌跡，原文明說實驗關注到位機動，假設底部末端執行器，成功展示是到位後安全續飛，未驗證物理抓附／釋放。Lu 等的 *Online Search-Based Collision-Inclusive Motion Planning and Control* 雖有 10 次實體對照試驗，使用的是全向輪式平台。 [Paneque §V–VI](https://rpg.ifi.uzh.ch/docs/RAL22_Paneque.pdf) · [Lu 等 §VII-F](https://arxiv.org/pdf/2209.13684)

## 附件中的進場與停靠證據

| 來源 | 原文報告的控制與成功事件 | 對附件的修訂 |
|---|---|---|
| **Gao 等，IEEE T-RO 2024，2023 online** | Mavic 3 先追蹤，收到停棲命令後由機載多項式／MINCO 優化和既有飛控完成停靠。終端設定板面法向與接近速度，切向速度為優化變數。SUV **8.3 m/s**、飛機峰值約 **10 m/s**，最終平面誤差 **10.7 cm**。另一後廂案例 **3.5 m/s／60°** | Mavic 3 底部與板面使用 Velcro。車速、飛機峰值和相對首觸速度分別記錄。表 VII、VIII 給場景誤差，成功率分母未列。§V-D、§VIII、Figs. 18、21。[原文](https://arxiv.org/pdf/2312.11866v2) · [DOI](https://doi.org/10.1109/TRO.2023.3335670) |
| **PerchRL，2026 v3** | 狀態預訓練、標記姿態歷史微調、TCN 與 PPO CTBR。模擬以接觸時的切向距離／速度及法線對齊三項判定。真機磁吸斜板 Hard-I／II 各 **7/10**，報表法向 **−0.53／−0.61 m/s**、切向 **0.17／0.24 m/s** 為各情境均值，負號表示接近 | 模擬時飛機初始水平速度僅 ±0.1 m/s，平台可動到 5 m/s。Eq. (9) 的數值容差未在正文公開。另一 Crazyflie 靜態 90° 展示採 Velcro。原文標註將發布程式，這次未核實可固定版本。§III、Table I–II。[原文](https://arxiv.org/pdf/2606.03441v3) |
| **Pi 等，2021 預印本** | Actor–Critic 以 V-trace 和 hinge loss 學習軌跡，傳統控制器跟蹤，近牆切換姿態調節。作者報 **50/50 模擬試驗**，以到達停棲位置與接近 90° pitch 描述 | 真機列為後續工作，柔性爪和 PPO 無本文實驗根據。§II-C、§V、Table I。[原文](https://arxiv.org/pdf/2103.03011v1) |
| **Fast-Perching，Ji 等，IROS 2022** | 公開庫對應 *Real-Time Trajectory Planning for Aerial Perching*。聯合時空多項式規劃，磁鐵提供正壓，黏附材料提供摩擦。移動平台 **0.6 m/s**，規劃重算 **10 Hz**。末端法向期望 **0.3 m/s**，切向速度隨優化最小化 | 原文先講零切向的理想情形，實際方法放寬成可行的優化變數。重複試驗分母未列，真機終點是附著。§III–V。[原文](https://arxiv.org/pdf/2203.01061v2) · [固定 README](https://github.com/ZJU-FAST-Lab/Fast-Perching/tree/d4c0a7e66d9fa9939171b01b96fb4a4fb7cb577b) |

Gao 與 Ji 的末端約束是可借用的進場規劃對照。目標速度要先轉成同一座標與量測對象。Gao 的平面誤差可與 RM27 板內落點品質作概念對照，RM27 的 0.6 mm 應保留作註冊板的法向允差。 [Gao Eq. 43–49](https://arxiv.org/pdf/2312.11866v2) · [RM27 首觸判定](../../src/rm27_asm2/contact_task.py)

## 三個新增源碼深讀

作者程式的取得、固定 commit、閱讀範圍與執行證據已整理在[研究設計 §5.4](design_baseonresearch.md#54-原始碼取得與結論的證據範圍)。Kooi、Goldschmid、FlightNing 有本機 Git 副本並已讀所述入口；PerchRL／REFLEX 的 reward 來自論文原式，作者完整訓練實作目前未取得。

### Kooi 與 Babuška，IROS 2021

`main.py` 建立 50 Hz 的 Crazyflie 2D 環境及 PPO。觀測為世界 X/Z 位置、速度及 pitch，兩個動作為 PWM 和命令 pitch，模型用一階 pitch 追蹤。訓練從縮小的零速起點盒開始，再按回合和步數擴大起點、縮小目標容差、加入目標傾角與平台幾何。現版固定板角 `−π/7`，平台重疊用幾何檢查，COM 進多邊形時將水平速度設零。 [訓練入口](https://github.com/Jacobkooi/InclinedDroneLander/blob/a301375eecc7687e4d6547c5e1bbfc2087d50389/main.py#L20) · [環境與重置](https://github.com/Jacobkooi/InclinedDroneLander/blob/a301375eecc7687e4d6547c5e1bbfc2087d50389/Environments/crazyflie.py#L82)

成功在五維目標區觸發，判定不含物理接觸必需條件。最終距離參數 0.1 m 指各世界 X/Z 誤差，`0.025 rad` 約 1.43° 指平面 pitch 誤差。現碼速度容差 `min(10d,1.5)` 在 `d=.1` 為每軸 **1.0 m/s**，論文末端容差向量列 **1.5 m/s**，與同文公式有落差。真機以另一位置策略到指定起點，再切入傾斜降落，共三起點各十次，**26/30 真機、28/30 模擬**。 [目標判定實碼](https://github.com/Jacobkooi/InclinedDroneLander/blob/a301375eecc7687e4d6547c5e1bbfc2087d50389/Reward/rewardfuncs.py#L8) · [原文 §IV–V、Table I](https://arxiv.org/pdf/2103.09043) · [DOI](https://doi.org/10.1109/IROS51168.2021.9636096)

### Goldschmid 與 Ahmad，Autonomous Robots 2024

訓練腳本建立 `landing_simulation-v0`，用離散 Double Q-learning 調整 pitch setpoint。部署時同一維策略平行控制 X 和 Y，yaw 與下沉速度交 PID。起點為零線速及零角速，先學較粗的相對位置／速度格點，再轉移 Q 表以縮到更精細的目標。訓練的成功類別檢查較細級別的停留與終點格點，測試另使用 touchdown、高度和平台平面範圍。接觸回呼鎖存非空 `ContactsState`，沒有底片或載荷分項。公開 README 說明 touchdown 停馬達控制器未實作。 [固定源碼](https://github.com/robot-perception-group/rl_multi_rotor_landing/tree/f9684f5a2d506934230c32dc590a0bf3cad66d5c) · [訓練](https://github.com/robot-perception-group/rl_multi_rotor_landing/blob/f9684f5a2d506934230c32dc590a0bf3cad66d5c/rl_multi_rotor_landing_sim/src/training_q_learning/src/training_q_learning/custom_q_learning.py#L340) · [README](https://github.com/robot-perception-group/rl_multi_rotor_landing/blob/f9684f5a2d506934230c32dc590a0bf3cad66d5c/README.md#L328)

真機 RL 原表為靜態 **96%／23 趟**、平台 0.2 m/s **68%／25 趟**、0.4 m/s **79%／28 趟**。100% 出現在部分每情境每 agent 150 次的模擬結果，以及真機靜態 PI 的 25 趟。PI 和 RL 的實驗越界失敗口徑不同。 [原文 Table 11](https://link.springer.com/article/10.1007/s10514-024-10162-8#Tab11) · [Table 12](https://link.springer.com/article/10.1007/s10514-024-10162-8#Tab12)

### FlightNing，Heeg、Song、Scaramuzza，ICRA 2025

公開 notebook 分別進入 BPTT 與 PPO。BPTT 前向跑含內層控制器和馬達滯後的模型，`jax.custom_jvp` 用簡化動力學給反向導數。公開 state 與 vision 策略訓練例的 roll/pitch 初態為各 ±18°，視覺前訓練範圍較大。WorldBox 越界按 collision 欄位直接終止，邊界罰則停止梯度，觸面動力學及恢復階段未實作。源碼保留命令延遲佇列，與論文所列觀測維度有版次差異。 [BPTT](https://github.com/uzh-rpg/rpg_flightning/blob/a5d5619fc39aee06a28f230ed2770b1fce2cfb6b/flightning/algos/bptt.py#L76) · [反向模型](https://github.com/uzh-rpg/rpg_flightning/blob/a5d5619fc39aee06a28f230ed2770b1fce2cfb6b/flightning/objects/quadrotor_obj.py#L239) · [邊界實碼](https://github.com/uzh-rpg/rpg_flightning/blob/a5d5619fc39aee06a28f230ed2770b1fce2cfb6b/flightning/envs/hovering_state_env.py#L194)

Titan RTX 上的 state 收斂時間是 BPTT **23 s**、PPO **2 min 15 s**，視覺特徵 **9 min 11 s**、**32 min 06 s**，另報約 1 min 30 s 視覺預訓練。這些量的是訓練牆鐘。實體手拋恢復採 motion capture 生成虛擬視覺特徵再給策略，證據屬具真機動力學的 HITL。 [原文 v3 §III–IV、Figs. 4–7](https://arxiv.org/html/2410.15979v3) · [DOI](https://doi.org/10.1109/ICRA55743.2025.11128641)

## 恢復與訓練方法的證據邊界

- **Zhao 等，Agile Fall Recovery，2026** 從地面任意靜置姿態起飛，包含倒置與地面接觸。GRU PPO 給 CTBR，由 200 Hz INDI 與可反轉馬達執行，policy 50 Hz。模擬每組 5,000 回合，作者報 95.04%。真機每情境 10 趟，名義 10/10、風 8/10、附載 8/10。模擬成功取末端高度與水平位置誤差，另外的恢復時間才用兩項位置誤差持續 0.5 s。官方匿名碼連結在本次取得 HTTP 401，結果依論文核查。 [原文 §III–V](https://arxiv.org/html/2606.16513v1)
- **REFLEX** 從 47 次真碰撞的 1,306 個觸後量測狀態建立訓練分布，撞擊本身未模擬。約 5 m/s 的真機整合結果為 19/22，stock PX4 為 1/14。外部幾何觸發與外部估測輔助仍參與完整實驗，三次失敗發生在交回 OFFBOARD 後。此研究提供接觸事件互斥、估測重初始化及交回評估的具體參照。 [REFLEX 原文](https://arxiv.org/html/2610.15867v1) · [先前源碼與文獻筆記](CONTACT_RECOVERY_CANDIDATE_REVIEW.md)
- **safe_rl_agilicious 與 RAYA** 沿用上一輪固定版本核查。safe_rl 的 README 自述 2026，正式文獻身份仍未核實。自由飛行 PPO 的分母依回合長度與回報，CBF 可鬆弛，求解失敗走限幅 RL 命令。RAYA 是在 MPC 內用有限時域經驗餘量重新調權，結構性保證針對最佳化問題。公開選定版本的 `K=1` 狀態列落在當前 `x0`。論文有一次 motor-loss 試驗接地並恢復，整體硬體 10/10 為原任務完成次數。 [前輪固定版本核查](CONTACT_RECOVERY_CANDIDATE_REVIEW.md) · [RAYA](https://arxiv.org/abs/2609.21690v1)
- **反向課程** 的明確原始來源是 Florensa 等 CoRL 2017。按當前策略成功率挑戰適中的起點，用 Brownian 探索擴展並回放舊起點，前提包括可重置、已知目標與從目標可探索到起點。RM27 接觸後完整狀態與致動記憶需另驗。 [原論文 §3](https://arxiv.org/abs/1707.05300v3)
- **示例重置** 可引用 DeepMimic §6.1 的 reference state initialization 作相鄰證據。原研究同時使用模仿獎勵與參考動作。附件的 **SCOUT2026** 缺作者、完整標題或識別碼，arXiv、Crossref 及 GitHub 的同名查找未能核對到所述來源，故保留 UNKNOWN。 [DeepMimic §6.1](https://arxiv.org/html/1804.02717)

## 對 RM27 的評估意義

**量測對象決定能否比較。** 本地 `0.02–0.35 m/s` 是沿各 solver contact normal 的接觸點接近速度，切向上限為 `0.25 m/s`。接觸點速度包含 `v_COM + ω × r`。`0.6 mm` 是接觸點到註冊板面的法向允差，預留了 0.4 mm proxy 位移。`8°` 同時檢查機體 +Z、註冊板法線與局部接觸法線三組夾角。現行 `1e−7 N·s` 是確認受壓載荷的下限。以車速、板內落點、單軸 pitch 或穩態探頭推力直接對應這些值，會混淆不同物理量。 [接觸配置](../../configs/rm27_asm2_contact.json) · [點速](../../src/rm27_asm2/contacts.py) · [首觸判定](../../src/rm27_asm2/contact_task.py)

**先辨識後半段能力，再比較課程。** 已封存的正常入口評估四個 checkpoint 各 **0/7** 合格首觸。晚起點同一批 7 個冷啟動場景，CP0 與 final 各 **7/7** 合格首觸、**0/7** 恢復，機身受載由 **0/7** 增至 **7/7**。已有低法向速的非 RL 模型例做到合格首觸、全程零機身受載和穩定自由飛行。據此提出一個待驗假設：在相同起點與致動記憶下，用合格首觸後的完整恢復決定是否擴展到更早起點，並保留各來源獨立分母。既有 63 個 reset 已涵蓋七條相關軌跡及九個時點，重複採用按步數向前推進的課程不足以回答這個假設。 [封存試驗](ASM2_NATIVE_FULL_TASK_PILOT.md)

**可比的非 RL 基準需要完整前綴與退出。** 進場段可取 Gao／Ji 的終端條件思路，續飛段可對照 XPLORER、DART、Arza、Elios 3 的各自控制切換。若與 RM27 Actor 比較，兩臂要用相同入口、致動、板面、空域及全程判定，把沒有接觸、發生禁止受載和未恢復都留在對應分母。對鄰殼輕擦的實測需求可按部位、受壓衝量、持續時間、姿態和離板餘量記錄。文獻中的黏附力、地面失控閾值、硬體容許載荷都缺少可直接換算成本機安全上限的證據。 官方接觸判定另由 SPEC §5.5 定義。現行模擬紀錄可分析逐點機械衝量，正式接觸判定須再確認接觸感測模組的量測、空間權重與規則門檻。 [RM27 SPEC §4.3、§5](SPEC.md)

## 查核與限制

本次查詢使用 arXiv、Crossref、OpenAlex、作者／機構原文與公開 GitHub。關鍵搜尋採 `collision-inclusive multicopter motion planning`、`ricochet`、`aerial contact detach / takeoff`、`contact-mediated gap traversal`、`autonomous contact inspection` 與附件原名，並由 Fast-Perching 的引文追到 Paneque。本輪原文中的實驗結果均為作者報告。Kooi、Goldschmid、FlightNing 核查了固定版本的控制入口、重置與終止邏輯。Fast-Perching、Arza 等及 Bredenbeck 等的源碼連結完成身份核對，詳細行為依論文。文獻查不到硬體容限時保留 UNKNOWN。本地連結、八個固定版本源碼行號、表格形狀及空白檢查通過。實機、模擬與訓練複現為 NOT_RUN。 [前輪報告](CONTACT_RECOVERY_CANDIDATE_REVIEW.md)

## 2026-11-25 · 設計 reward 與 PPO 前的八篇共讀

選文依本案問題，涵蓋學習信號、更新、時間邊界、實作對照、統計及三種飛行證據。CONFIRMED 表示本輪查閱原文。論文實驗數值為作者 REPORTED，本輪未複現。

| 原文 | 作者回答的問題及本案適用範圍 |
|---|---|
| [Schulman 等，GAE，ICLR 2016](https://arxiv.org/abs/1506.02438) | 以逐步衰減的權重加總 TD 殘差。延後 k 拍的殘差對此拍 advantage 的直接權重為 (γλ)^k。價值估計也會傳遞後續結果，因此不能把這個權重直接當成學不到的時間界線。 |
| [Schulman 等，PPO，2017](https://arxiv.org/abs/1707.06347) | 對舊策略收集的樣本做多輪更新，clip 移除機率比在有利方向超過範圍後的額外目標收益。實際 KL 仍需量測。 |
| [Pardo 等，Time Limits in RL，ICML 2018](https://arxiv.org/abs/1712.00378) | 真正有限時域需要足夠的時間資訊。持續任務因採樣時間截斷時，價值目標應從截斷前最後的有效狀態 bootstrap。 |
| [Engstrom 等，Implementation Matters，ICLR 2020](https://arxiv.org/abs/2005.12729) | 在連續控制基準拆解 reward scaling、初始化與學習率排程等實作選擇。若回報定義及更新尺度一起改，因果歸屬便受限。 |
| [Agarwal 等，Statistical Precipice，NeurIPS 2021](https://arxiv.org/abs/2108.13264) | 跨任務少量訓練 runs 的排名有大幅不確定性。文中用分層 bootstrap 與四分位均值描述整組任務。RM27 七個同族開發例應逐例配對，重訓變異另計。 |
| [Hwangbo 等，Control of a Quadrotor with Reinforcement Learning，2017](https://arxiv.org/abs/1707.05110) | 模擬訓練並以真機手拋測恢復，討論動捕延遲及致動模型。已有初始運動下的自由飛行恢復可單獨驗證，接觸引入的致動歷史及再觸風險仍需另取證。 |
| [Pi 等，RL Trajectory Generation and Control for Aggressive Perching，2021](https://arxiv.org/abs/2103.03011v1) | 50 次模擬，RL 生成軌跡，底層跟蹤，近牆切換姿態控制。Table I 的到位／姿態統計對應整個混合控制系統。 |
| [PerchRL，2026，v3](https://arxiv.org/html/2606.03441v3) | 先用狀態訓練再用視覺歷史微調。Table II 真機 Hard-I、Hard-II 磁吸停棲各 7/10，失敗分感知、接觸、磁吸。接觸當下的局部量可借鑑，吸附速度統計只適用於該介面。 |

M0 以同一獨立判定器核對成功、錯誤部位及合格首觸後失穩等已知案例。M1 提供模型可行軌跡及同條件的對照，逐項交代真值與控制權限。M2 用確有控制時間的局部案例，要求從頭訓練後相對初始政策出現可歸因的行為改善。M3 以同一策略、全程無重置，在凍結開發組逐例檢查首觸、主動分離、恢復和乾淨全程。M4 分別以獨立訓練及獨立導航來源量化重現性與泛化。M5 依目標模型、估測延遲與硬體條件逐層驗證。此處 M0–M5 沿用共讀討論的教學編號，正式計畫續依活動 PLAN §0。
