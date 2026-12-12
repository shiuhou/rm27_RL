# TrajPlanARPL 源碼與論文深讀

日期：2026-11-21 America/New_York。範圍：使用者指定第一優先的 NYU ARPL 公開規劃庫，以及該庫 README 引用的兩篇論文；對照本機 RM27 現有判據與封存結果。其他候選倉庫與 Zhao 等 2026 工作本輪未核實。

本機：4090 RL 工作區 `/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project`，分支 `codex/asm2-research-update`，HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`，含既有未提交工作。只新增閱讀筆記、更新唯一 PLAN 與覆寫交接；沒有修改 policy、reward、scorer、模型或正式規格，沒有新模擬、訓練或推理。

## 1. 可直接用於決策的結論

**CONFIRMED／靜態與原文：這個規劃器確有接觸終端條件，但不能由它推出 RM27 必須強制零切向速度，也不能用它證成接觸後分離／恢復。**

| 問題 | 本輪結論 |
|---|---|
| 是純導航／視野規劃嗎？ | 否。初次 perching 規劃把末端速度、加速度寫入 QP 硬等式。姿態藉加速度與重力決定推力方向。 |
| 是否一般強制觸板切向速度為零？ | 否。源碼沒有依板法線投影速度的通用條件；條件分支寫入非零速度。論文亦明確討論非零終端速度和魔鬼氈所需動量。 |
| 所有執行分支都保持同一條件嗎？ | 否。公開 `replan()` 在求解前無條件 `setFullStop()`，覆寫末端速度、加速度、jerk、snap。 |
| 可直接複用為 RM27 接觸控制器嗎？ | 尚不可。存在初始化、包絡取樣與發布終點問題；未編譯／執行，不能宣稱公開碼重現論文。 |
| 包含衝量映射、主動離板或恢復驗收嗎？ | 在所審公開實作與兩篇論文的本任務展示中未找到。附著與時間到後的 `HOVER` 名稱不構成恢復證據。 |
| RM27 現在缺的是首觸速度門檻嗎？ | 現有 scorer 已有接觸點法向／切向速度門檻。仍需研究如何學會滿足它們，並保留首觸後可恢復的狀態與致動餘量。 |

這次單一倉庫深讀不能證明「全球文獻沒有完整流程」。較準確表述是：**本輪核實的 NYU 兩篇工作未提供正常進場→接觸→主動分離→穩定自由飛行的完整驗證。**

## 2. 來源身份與書目修正

- 公開庫：[TrajPlanARPL](https://github.com/arplaboratory/TrajPlanARPL)，`main` 於本輪取得的完整 commit 為 `0a5da582498e34377dd58550029d8fcc93c36e24`，該 commit 日期為 2023-02-01。下列源碼連結皆固定到此版本。
- [README 引用](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/README.md#L35-L49)：Mao, Nogar, Kroninger, Loianno，**Robust Active Visual Perching with Quadrotors on Inclined Surfaces**，IEEE Transactions on Robotics **39(3):1836–1852, 2023**，[DOI](https://doi.org/10.1109/TRO.2023.3238911)。arXiv 初稿 2022 不表示 IROS 2022。本輪原文採 [arXiv 2204.02458v4](https://arxiv.org/html/2204.02458v4)／[PDF](https://arxiv.org/pdf/2204.02458v4)，PDF SHA-256 `223421c30f0a7b3179c8ed8227897422969df29b82d5385ceccae592d1b69a18`；頁碼以下指 PDF 頁碼。稿內頁首仍寫 2022，正式出版書目以 DOI／README 為準。
- 同庫另引用 Mao, Li, Nogar, Kroninger, Loianno，**Aggressive Visual Perching with Quadrotors on Inclined Surfaces**，IROS **2021**, pp. 5242–5248，[arXiv 2107.11171](https://arxiv.org/html/2107.11171)。

**CONFIRMED／論文原文，未重現實驗：** Robust 論文 §VI-A、PDF p.8 使用 Qualcomm Snapdragon 平台、機腹魔鬼氈、機載 VIO／IMU 與前視 AprilTag。Vicon 提供比較／ground truth，部分實驗使用它定位；論文也展示純機載感測與計算的 perching。原比較表的「DJI M600」「需外部定位」不適合作為此篇的概括。兩篇所述控制包含 nonlinear geometric tracking controller，不能把這個 polynomial-QP 規劃庫直接稱為 NMPC。

## 3. 實際呼叫鏈與終端條件

### 3.1 入口與硬等式

入口為 `perch.launch → perch_config.yaml → traj_manager → initialPlan(3,target) → calcPerchCond(target) → solve()`。不是候選清單猜測的 `TrajS1.cpp`／`traj_param.cpp`；實際核心是 `TrajBase.cpp`、`QPpolyTraj.cpp` 與 `ros_replanner_utils.cpp`。

- [launch](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/launch/perch.launch#L1-L5) 載入 perching 設定。
- [manager](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/traj_manager.cpp#L72-L82) 由 `target_pose` 啟用 perching；[初次規劃](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/ros_replanner_utils.cpp#L88-L111) 設條件後求解。
- [Waypoint setters](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/Waypoint.cpp#L215-L234) 同時啟用導數約束；[QP 終端行](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/QPpolyTraj.cpp#L717-L738) 將有效末端導數寫入 `A c = b`。不是 reward shaping 或僅供顯示的目標。

初次 perching 傳 `solve(3)`；manager 的重規劃呼叫傳 `solve(4)`。因此不能把這個公開版本每條路徑都描述為相同 minimum-snap 實作。

### 3.2 速度：沒有通用零切向條件

[TrajBase.cpp:272–290](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/TrajBase.cpp#L272-L290) 先計算 `impV.norm()`；若小於 `1e-3`，賦值 `(1,0,-3,0)`，再設定末 waypoint 速度。當由目標第三列向量算出的傾角小於 `0.5 rad`，才另改為零速度。

四維 waypoint 表示位置與 yaw，見 [odom constructor](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/Waypoint.cpp#L14-L35)。沒有把 `impV` 隨 `H` 旋轉到目標座標、扣除移動板速度，或約束實體接觸點 `v_COM + ω×r`。

**反例算術，非實際 rollout：** [90° YAML](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/config/perch_config.yaml#L5-L25) 給 `n=(-1,0,0)`。**若進入上述 fallback 分支**，`v=(1,0,-3)`，則 `n·v=-1 m/s`、`||(I−nnᵀ)v||=3 m/s`。這已否定「此函式一般強制零切向速度」。

但不能稱 `(1,0,-3,0)` 為每次必定使用的預設值：[header](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/include/traj_gen/trajectory/TrajBase.h#L49-L53) 的 `Eigen::Vector4d impV` 未初始化，所審 constructors 亦未設定，首次操作即取 norm。這是公開版本的初始化缺口，實際取值／求解行為 **UNKNOWN／NOT_RUN**。

### 3.3 姿態：加速度間接決定推力軸

[TrajBase.cpp:283–312](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/TrajBase.cpp#L283-L312) 使用目標第三列 `n` 計算

\[
\theta=\operatorname{atan2}(\sqrt{n_x^2+n_y^2},n_z),\quad f=4\sin\theta,
\]
\[
a_f=(f n_x,\ f n_y,\ f\max(n_z,0)-9.81).
\]

對 `n_z≥0` 且 `f>0`，有 `a_f+g e_z=f n`；在 flatness／geometric tracking 的模型假設下，對應推力軸對準板法線。這不是直接 quaternion 誤差門檻，也不保證實際撞板時的機身角度。

`setJerk(0)`／`setSnap(0)` 在 [313–314 行](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/TrajBase.cpp#L312-L314) 被註解，不能從此推出終端三軸角速度為零。水平 `θ=0` 時本式 `f=0`，也不能用退化的零推力向量推導姿態對準。

### 3.4 初次規劃與重規劃並不等價

[replan:246–252](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/ros_replanner_utils.cpp#L246-L252) 在 perching 分支呼叫 `calcPerchCond(Target)`，但 [306–307 行](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/ros_replanner_utils.cpp#L304-L311) 隨後無條件呼叫 `trajectory->setFullStop()` 才 `solve()`。

[setFullStop 定義](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/Waypoint.cpp#L262-L271) 把末端 v/a/jerk/snap 全部設零並啟用約束。因此即使看見觸板設定函式存在，也不能說實際重規劃保留了傾斜接觸加速度。此為 **CONFIRMED／靜態控制流**；是否為公開整理時留下的問題、論文實驗是否使用其他版本，均 **UNKNOWN**。

### 3.5 接觸前包絡與發布器的限制

[TrajBase.cpp:316–347](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/TrajBase.cpp#L316-L347) 加入終段加速度不等式，實際 mask 只啟用 y/z；x 雖計上下界但未啟用。局部 `waypoint_ineq_const` 沒設定 `timeOffset`，該欄位在 [struct](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/include/traj_gen/trajectory/Waypoint.h#L8-L13) 無預設值，而 [QP 生成器](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/QPpolyTraj.cpp#L596-L647) 依它決定行數與每 10 ms 取樣。不能聲稱公開碼可靠實現論文所選的碰前時間包絡。

另 [發布器](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/pub_sub/poscmd_publisher.cpp#L89-L99) 將總時長向下截成 10 ms 倍數，[callback](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/pub_sub/poscmd_publisher.cpp#L20-L52) 在該時間評估，並強制 yaw/yaw_dot 為零。解析軌跡末端等式不自動等於最後發布指令。

## 4. 論文支持什麼、源碼缺少什麼

**CONFIRMED／論文原文，未重現：** Robust 論文 [§V-B](https://arxiv.org/html/2204.02458v4#S5.SS2)、PDF p.6：Eq.(11) 從 `a+g e3` 求 `b3`，Eq.(12) 要求 `a(tf)=α s3−g e3`，使 `b3=s3`。Eq.(13) 由參考姿態導數產生角速度，不是 `Ω(tf)=0` 的硬條件。Eq.(14) 對碰前離散時刻限制加速度，目的是提前完成大部分旋轉，減少前端反彈及槳碰板。

[§VI-A](https://arxiv.org/html/2204.02458v4#S6.SS1)、PDF p.8 選 `q=0.1`、`dt=0.01 s`、`tk=0.15 s`、`α=4 m/s²`，並最小化 snap。此處文字設定 `v_S3=-2 m/s`、`v_S1=0.3 m/s`，且明說後者由零提高是為提供魔鬼氈附著所需前向動量。

**軸名存在原文內部不一致。** Eq.(12) 用 `s3` 作板法線；§V-B 的另一段卻稱 `S1` 法向、`S3` 切向；[Fig.11](https://arxiv.org/html/2204.02458v4#S6.F11)、PDF p.11 caption 又把速度寫成 `v_s1=-2`、`v_s3=0.3`。本輪保留這個差異，不自行替作者修正再移植數字。可確定的是作者指定非零終端速度，沒有一般要求全部切向速度為零。

2021 前作 [§IV-C.1](https://arxiv.org/html/2107.11171) 的 Eq.(13) 則寫 `v_min ≤ xdot(tf)·s3 ≤ v_max`；§V-A 使用 **0.4–0.6 m/s** 的法向速度區間。這是特定 perching 機構的設計，不是 RM27 的速度建議。該文 §V 的成功定義為機體附著並保持在目標上，沒有把主動飛離列入成功。

公開碼對照論文至少缺少／無法確認：可靠初始化的終端速度設定與座標映射、一致保留的重規劃末端條件、明確設定的碰前取樣時間窗，以及與實際機體／控制器相符的接觸點幾何和致動限制。所審碼沒有接觸衝量映射、基於載荷的分離控制或恢復 evaluator；時間到進 `HOVER` 只是持有 `finalState`（[發布器:23–25、63–83](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/pub_sub/poscmd_publisher.cpp#L23-L83)），不能算「恢復成功」。

## 5. 與 RM27 現有契約的對照

以下為 **CONFIRMED／本機代碼與配置**，本輪沒有更動。

| 指標 | 本機實際含義與來源 |
|---|---|
| `0.02–0.35 m/s` | 各首觸點沿自身 solver contact normal 的接近速度，非單純 COM 或註冊板法向速度。`src/rm27_asm2/contact_task.py:96–113,182–184`。 |
| 接觸點切向速度 | 目前上限 `0.25 m/s`。`contacts.py:13–14,30–34` 已用 `v_COM+ω_world×(p−COM)`；靜止目標情境未扣移動板速度。外部碼的導航位置速度不能直接替代它。 |
| `0.6 mm` | 接觸點到**註冊板平面**的法向誤差；不是板內落點或中心精度。`contact_task.py:179–181`；`configs/rm27_asm2_contact.json:38,42` 明寫含 0.4 mm 來源 proxy 位移。 |
| `8°` | 同時檢查機體 +Z 與板法向、solver normal 與板法向、solver normal 與機體 +Z，非單一面法線角度。`contact_task.py:107–109,185–187`。 |
| 衝量 | `1e-7 N·s` 是原首觸 pair 的受壓載荷**下限**，另限 1 ms 等待；不是防損傷衝量上限。`contact_task.py:193–198`、contact config:39–40。 |
| 恢復 | `permissive-recovery-v0`：最後連續 0.5 s 無 signed／loaded contact、傾角≤25°、body-rate norm≤1 rad/s、COM speed≤1 m/s，且全程在允許空域。不是定點懸停要求。見 SPEC §4.3、`normal_entry.py:146–210`。 |
| 完整 pilot | 還要求合格首觸、完整 horizon、無 hard failure／allocation saturation、全程零 body loaded；signed body touch 分開報告。`native_full_task.py:287–307`。 |

這些為 provisional simulation engineering profile，非已獲文獻背書的比賽／硬體標準。直接加入 `v_n=0` 會與當前法向速度下限衝突；直接加入 `v_t=0` 也不能由這兩篇工作推得是必要條件。使用者已確認有效板內正中與偏左 2 cm、其餘均合格時皆成功，正中品質較高（SPEC §5.2）；不能把 0.6 mm 誤讀為需要毫米級居中的依據。

## 6. 對兩個失敗現象的判讀與可用建議

**REPORTED／本輪重讀封存結果，未重新積分：** [本機完整任務報告](ASM2_NATIVE_FULL_TASK_PILOT.md) 記錄四個正常入口 checkpoints 各 qualified／recovery／clean full task **0/7**。最終 7 例觸板前即因 speed limit 終止。另批 late mean pair 的 CP0/final 各 **7/7** qualified、**0/7** recovery／clean；body loaded cases **0/7→7/7**。首觸距 reset 僅 **5.0–5.1 ms**，且 CP0 也能首觸，不能當學會進場的證據。843 個 stochastic training episodes 的 326 次合格首觸、0 恢復是另一分母，不能混為 checkpoint 成功率。

因此「正常入口沒有首觸」不只憑稀疏回饋就能解釋；「晚觸無恢復」也不能直接確診為不會加油門。既有保存分析支持低 collective／離板支撐流失與多軸旋轉、後底片接觸耦合的 **HYPOTHESIS**，尚未隔離單一控制或 PPO 學習原因。

低法向速度 witness 的規劃目標由 `.18→.03 m/s`，保存結果為合格首觸、全 3 s 零 body signed／loaded、末段穩定自由飛行 **1.9733 s**。它使用最佳化 CTBR 前綴與固定時刻切換 PD/reference，是模型物理參照，非 RL 成功，也不能單例推導普適速度門檻。

可轉用的設計原則是：**在接觸座標中明確定義首觸允許集合，並研究這些首觸狀態是否仍能分離恢復；約束狀態須包含接觸點速度、姿態／角速度、actual／held motors 與控制時序。** 論文的接觸前姿態包絡可作控制器／reset curriculum 的比較思路；本輪沒有證明應採哪組新數值、哪個 reward 或課程。

RM27 已有 witness reverse curriculum，上一輪 63 resets 為 7 條相關來源×9 個觸前時刻，不是尚未引入此方法。可檢驗增量是現有 DESIGN §6.7.1 已記錄的「近板固定集合先同時合格＋恢復，再增加更早起點」能力門檻；其效果 **NOT_RUN**。觸後 reset 還需保存接觸事件帳本、完整馬達／物理狀態與明確 Actor 記憶語義，不能只截 pose 重新開始。

SPEC §6.1 保持同一自主 policy 的研究主線；witness 可用於 feasibility、baseline、reset states。把完整 teacher actions／軌跡追蹤或 planner 接管全部動作，會改變此主線，不能由本輪閱讀自動採用「混合 RL＋規劃」架構。

## 7. 驗證、限制與下一個最小工作

- **CONFIRMED：** 固定上游 commit；由入口追至 waypoint setters、QP 等式、重規劃覆寫和發布器；直接讀論文與本機 scorer，另作 90° fallback 投影算術核對。
- **CONFIRMED：** 本輪修改限此筆記、唯一 PLAN、root handoff；本輪開始固定的 194 個本機實作／配置／測試／正式文件雜湊全部保持。21 個固定版本源碼連結的檔案及行號有效，本地引用、空白檢查與 fallback 投影算術通過；另由獨立閱讀複核未發現實質修正項。
- **NOT_RUN：** 上游 ROS 編譯／QP 執行、上游或 RM27 新物理 rollout、policy inference、PPO、硬體、其餘候選倉庫。靜態讀碼不是實驗重現，外部論文實機結果亦未獨立重現。
- **UNKNOWN：** 公開碼與作者實驗版本的逐項對應、移植到 RM27 的效果、硬體受載／損傷上限，以及完整文獻中是否存在其他全流程證據。

下一個最小工作是沿現有任務設計，釐清指定底片與鄰近底殼共同接觸的容許部位／載荷／時序，再用封存正負案例檢查成功與品質排序。這個文獻結果提供比較依據，未選定新 reward／learning，也不取代既有未執行的 collective-only 辨別提案。所有新 Native／訓練預算仍關閉；本輪沒有啟動。
