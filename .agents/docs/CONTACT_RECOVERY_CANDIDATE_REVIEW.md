# RM27：接觸、恢復與控制介入候選深讀

日期：2026-11-21 America/New_York。任務：深讀使用者指定四倉庫，並優先核對 REFLEX 論文，回答各自能提供什麼實作、成功定義和 RM27 可用要素。本輪是研究交付，沒有選定或執行新 learning package。

本機為 4090 RL 工作區 `/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project`，分支 `codex/asm2-research-update`，HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`，含既有 WIP。TrajPlanARPL 的上一輪深讀沿用原報告並重新確認上游 HEAD 相同；本輪新增 SAR、safe_rl、RAYA 與 REFLEX 的原文／源碼／保存數值檢查。

`CONFIRMED/static`＝直接核對程式控制流／定義；`REPORTED`＝作者論文或保存的歷史結果，本輪未獨立重現；`INFERENCE/HYPOTHESIS`＝本輪解讀或待驗設計；`UNKNOWN/NOT_RUN`＝來源缺項或未執行。不同標記不能互換。

## 1. 決策摘要

**五項來源分別覆蓋接觸前觸發、自由飛行恢復、恢復餘量下的控制讓位、接觸終端規劃、碰撞後系統恢復。沒有一項在本輪證據中直接完成 RM27「正常帶速進場→自主對齊→指定底片首觸→分離→無機身受載且穩定自由飛行」的整套驗收。**

| 候選 | 實際控制問題 | 最有價值的可借鑑部分 | 關鍵限制 |
|---|---|---|---|
| sar_simulation | SAC 決定何時觸發及一次俯仰角加速度，之後翻轉／被動附著 | 首觸事件帳本、接觸動量、幾何 reward 的物理解釋 | 觸發後不再逐拍 Actor；腳碰板即 ball joint；無主動離板或恢復 |
| safe_rl_agilicious | 單一 feedforward PPO 從任意姿態／速度回到位置目標；部署可加 CBF | 符號不變姿態代價、遠近雙尺度 shaping、命令歷史與馬達延遲、真實進入主程式的 reset 擴張 | 自由飛行模型；成功依 episode return；課程並非硬能力 gate；CBF 可鬆弛且失敗時回 clipped RL |
| RAYA | 經驗恢復 margin＋有界 scheduler＋MPC | 在選動作前保留恢復餘量，暫時降低追蹤優先級，殘差／飽和歷史與遲滯 | 非 WAIT/TAKEOVER policy；缺完整 learning pipeline；公開 K=1 state row 位於當前 x0；硬體輸出另經 PID |
| TrajPlanARPL | polynomial-QP 的接觸終端軌跡 | 終端速度／推力方向的明確條件，碰前姿態包絡 | 初次規劃與 replan 條件不同；非零切向速度並非一般禁止；沒有觸後恢復 |
| REFLEX，優先論文 | 碰撞後 recurrent PPO 短期穩定＋估測重初始化＋可信度檢查後交回 PX4 | 真機來源的恢復 reset、asymmetric critic、訊號可信度與 handback 的獨立驗證 | 訓練不模擬撞擊本身；實驗外部觸發／輔助估測；軟機架與較大退避空間；公開碼／原始資料未取得 |

對 RM27 最直接的研究收益是**把合格首觸與後續可恢復性聯合分析**。現有 GRU／前命令／CTBR 已具備部分機制；僅換成「recurrent PPO」或再提出「reverse curriculum」不足以解釋或改善既有失敗。

## 2. 固定版本與文獻身份

| 來源 | 本輪固定版本 | 文獻／證據身份 |
|---|---|---|
| SAR | `37c025c331c510d7f5bf382a91c7305bd2e2c4eb`，2024-08-08 | Habas 等 ICRA2022 前作；主要 DRL 文讀 [arXiv2209.11043v2](https://arxiv.org/html/2209.11043v2)，2023-04-25版本。不是 Jung／NeurIPS2021 |
| safe_rl | `2a13f0f8d3842f4e5851a89e5a245b89b4a279bd`，2026-10-01 | README 自述 Esen/Yuan/Ryll, “Safe Reinforcement Learning with Control Barrier Functions for Quadrotor Recovery”, 2026；無取得可核全文／DOI／venue／arXiv |
| RAYA | `93f26c6dbbd0e12879705883af110722fc53d096`，2026-09-21 | Mahajan, Chen, Dümbgen, Plancher, [arXiv2609.21690v1](https://arxiv.org/abs/2609.21690v1)，2026-09-18 preprint；未核實正式接受 |
| TrajPlanARPL | `0a5da582498e34377dd58550029d8fcc93c36e24`，2023-02-01 | Mao 等 IROS2021 與 Robust Active Visual Perching，T-RO2023；沿用 [上一輪完整深讀](TRAJPLANARPL_SOURCE_REVIEW.md) |
| REFLEX | [arXiv2610.15867v1](https://arxiv.org/html/2610.15867v1)，2026-10-11 | Hermeler, Girardi, Maquignaz, Leutenegger, Mintchev；稿件註明 submitted to ICRA2027，不寫成已接受 |

取得 PDF 的 SHA-256：

- SAR v2：`23362a028916bd30c8738518b76f3c525c515ff6ca1ec5749e6421cd33bcfd40`。
- RAYA v1：`f4100e93d40145d7629d5d51b0ce41680a33189bda5628df90e479fad2d205c6`。
- REFLEX v1：`44b99fff83f24c51da104ee53d8a56eaf14be735205ea1c0856ef5cbd950a071`。

以下源碼連結固定到上述 commits；論文數字與目前 HEAD 行為分開解讀。

## 3. sar_simulation：觸發式帶速附著，接觸後 Actor 不再控制

### 3.1 真正入口與控制鏈

**CONFIRMED/static。** README 的 Deep RL example 仍指向互動 playground，末尾某舊訓練路徑已不存在。實際可達 3D 鏈是 `DeepRL/Bash_Files/IM_3D/... → T2_Policy_FineTuning.py → JSON ENV_Type=SAR_Sim_DeepRL → RL_Manager → SAC → SAR_Sim_DeepRL → SAR_Sim_Interface → controller cmd8 → Sticky_Leg_Plugin → DataConverter → Gym reward/done`。另有 T1 從零訓練入口；不能從檔名的 S2D 或資料夾的 3D 猜真實分支。

[T2 環境選擇](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/T2_Policy_FineTuning.py#L62)、[SAC 建構](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/RL_Manager.py#L64)。Actor MLP `[10,10,10]`，critic `[64,64,64]`，γ=.999、LR=.0015；非 PPO、非 recurrent。manager 還有 entropy callback，不能視為完全無修改的基礎 SAC。

名義 Gazebo physics 1 kHz，觸發前每 10 ticks 取一次 Actor action，即 **100 Hz**。觀測為 4D：`Tau_CR`、板內速度／距離的 `Theta_x`、collision-radius 修正的板距離、板角；使用解析 state 推得的光流／time-to-contact，不是 image encoder。[四維觀測](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_env/SAR_Sim_Interface.py#L98)、[解析光流](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_control/src/Shared_Lib.c#L851)。這些速度不是 RM27 接觸點 `v_COM+ω×r`。

動作 2D：第一維 **>.5** 觸發，第二維選角加速度，常見配置為 `[-90,0] rad/s²`。觸發後 `_finishSim` 一次送出動作並運行到 episode 結束，沒有後續 Actor 推理。固定俯仰力矩／混控持續，倒置或 impact flags 會停馬達。[step／觸發分支](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L273)、[觸發後流程](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L412)、[翻轉混控與停馬達](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_control/src/Controller_GTC.c#L455)。

### 3.2 Reset 與 reward：論文不能代替 HEAD

目前 reset 先移除 joints、水平／零速重置、settle，再注入帶速軌跡；初始 `Tau_CR≈.5±.05 s`，另有 launch 餘量。飛行速度與相對角採樣／CSV fine-tune 會進實際環境；導航加速與自主對準並非由 Actor 學完整流程。Fine-tune 逐 CSV 跑兩輪後回到隨機模式；不是反向展開起點的課程。HEAD 質量與慣量 DR 的 std 乘數均為 **0**；資料夾名 DR1.3 不能當啟用證據。[DR 標準差](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L101)、[reset 與起始條件](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L136)。

HEAD 觸發前每步 reward=0；觸發後總評分為

`R=(.4 Rdist+.1 Rtau+Rtx+RLT+RGM+2 Rphi+2 Rlegs)/7.5`。

七項依序為最低足端距離、觸發 Tau、足端板內誤差、線動量轉擺動的幾何方向、重力擺動方向、可用撞擊姿態、附著腳數。`Rtau=1` 對所有 `Tau<.15 s`，之後以 `exp[-2.5(Tau−.15)]` 衰減，**不是** `.15–.25 s` 成功 band；`Rlegs` 在≥3腳為1、2腳為.5、0/1腳為0，body contact扣.25。`Rphi` 是依腿幾何分段的姿態函數，不能簡化成單一角度 hard gate。[七項 reward 完整實作](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L490)。

**REPORTED／原文。** [論文 §II-B/C/D](https://arxiv.org/html/2209.11043v2#S2.SS2)，PDF p.3–4，則是 3D 觀測、`r=.05 rd+.1 rτ+.2 rθ+.65 rlegs`，只在觸發時歸因；moment `0–8 N·mm`，速度 `1.5–3.5 m/s`、飛行角 `30–90°`，非零 mass/inertia DR。作者約 3000 episodes 收斂、各速度／角條件 30 次測試是原文結果，不能貼成此 2024 HEAD 的重現 receipt。

### 3.3 接觸、附著、結束其實量什麼

3D 確有 Gazebo 接觸／腿幾何／馬達模型；另有獨立 2D 手寫 flight→rotation→contact-swing 模型，不能混報。[接觸 callback](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_data_converter/src/Gazebo_Funcs.cpp#L64) 依 collider 名稱鎖存 body／首個前後腿接觸組，沒有 RM27 的點速、角度、載荷合格 gate。

Sticky plugin 在啟用時，腳一碰另一 link 就建立 **ball joint**；沒有速度／受載條件或自然剝離失效模型。只有 reset 的 sticky-off 服務移除 joint。[joint 附著實作](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_gazebo/plugins/src/Sticky_Leg_Plugin.cpp#L25)。所以它的末段是鎖附＋重力擺動，不是非黏附底殼觸板後飛離。

`Pad_Connections≥3` 可被評估標為 `4_Leg_NBC`，3腳也在「4腳」類名內；首觸後 1.5 s timeout 是模擬結束計時，沒有連續穩定附著窗口。`terminated/truncated` 不是成功 flag。[腳數評估分類](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/RL_Manager.py#L327)、[結束條件](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L443)。

[論文 §III-B](https://arxiv.org/html/2209.11043v2#S3.SS2)，PDF p.5–6，報告 Crazyflie2.1＋升級馬達＋魔鬼氈腳尖，Vicon100Hz生成觀測，預定帶速接近後自主觸發，無實機續訓。實機附著是作者結果，沒有自主分離恢復證據。

可重訓程式存在，但 git 追蹤的 `.zip/.pkl/.pt/.pth/.onnx` checkpoint為0；僅找到一個 C network header，未附 SB3 learner／replay／seed／artifact lineage。T2 載模型失敗還會繼續新訓練，不能把啟動 fine-tune 當成功恢復 checkpoint。

**RM27 價值：** 接觸事件／部位／載荷與任務成功須分開；動量與接觸幾何可提供 reward 解釋。其停止 Actor、停馬達、鎖腳的後半段與 RM27 目標不同，沒有可直接搬的 recovery controller。

## 4. safe_rl_agilicious：真有倒置自由飛行恢復，成功口徑需重建

### 4.1 PPO 與狀態／馬達歷史

**CONFIRMED/static。** `train.py → train_core._make_env → vendored Flightmare → decimation/reward/DR/history wrappers → SB3 PPO(MlpPolicy)` 為真入口，Flightmare 是同 commit 的普通 git tree。[主訓練接線](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/train.py#L443)、[PPO 建構](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/train.py#L732)。

基底13D為 goal−position、quaternion、世界線速、機體角速；預設加5拍×4命令成 **33D**，保存的 latency run 用10拍成 **53D**。是 feedforward MLP＋固定歷史，沒有 GRU。4動作為**單馬達推力**，非 CTBR；馬達有約33ms一階 omega lag，延遲 ring buffer 在另一保存 run 可啟用。Actor 不直接觀測 actual rotor state／queue。[命令歷史](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/env_wrapper.py#L443)、[13D觀測與4馬達動作](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/flightmare/flightlib/src/envs/quadrotor_env/quadrotor_env.cpp#L107)、[motor lag](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/flightmare/flightlib/src/objects/quadrotor.cpp#L166)。

reset 預設把 actual motors 和命令歷史清零；這不是 RM27 觸後 warm-start 可直接採用的初態。時間窗 truncation 又可能保持物理飛行卻清零 outer history，必須分清真正 reset 與 episode 計數窗口。

### 4.2 倒置、速度、課程

姿態 reset 為 `normalize([1+U(−1,1),U,U,U])`，包含大傾角但非 SO(3) 均勻；初期即有全姿態隨機，不是角度逐步擴張課程。初始每軸線速±4m/s、角速±5rad/s，之後擴成每軸±8m/s、±10rad/s；後者不是 norm 上限。[reset 採樣](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/flightmare/flightlib/src/envs/quadrotor_env/quadrotor_env.cpp#L57)、[課程擴張](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/configs/curriculum.yaml#L23)。

有明確 `q=[0,1,0,0]` 的180° roll scenario，含零速與非零 v/ω；`compare_fair` 會實際 setQuadState，所以不是只有小擾動飛行。[精確倒置案例](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/configs/scenarious.yaml#L214)、[scenario 注入](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/compare_core.py#L286)。保存圖不附倒置專屬原始分母，不能說已驗證倒置成功率。

預設 active stages為 base→位置→速度→mass DR→motorτ DR→擾動。command-delay DR stage 在目前 curriculum被註解，另有保存 latency run啟用；不能混稱同一次設定。每 stage可訓最多50M；連續3次eval成功率≥80%會提前停，但 runner只看程序正常退出／輸出目錄，**預算耗盡未達80%仍會進下一 stage**。[成功率調參與提前停](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/train.py#L654)、[runner 進階判斷](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/run_curriculum.py#L384)。

### 4.3 Reward 與成功並非同一件事

啟用 custom wrapper 後，C++簡單 reward被覆寫。令 `D` 為加權位置／速度／角速／action／action-change平方誤差，姿態項用 `Σwq·[1−(q·qgoal)²]`，得到 quaternion 符號不變性；

`r=.6/(1+.05D)+.4/(1+D)+.05·v·e_p/max(||e_p||,ε)`。

遠、近兩個尺度讓偏離目標很遠時仍有梯度；同一 Actor 沒有切 expert。ground crash z≤.02m或距離>30m會終止，crash reward−10，倒置本身不終止。[雙尺度 reward](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/custom_reward_wrapper.py#L223)、[姿態代價](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/custom_reward_wrapper.py#L332)。

main 的成功為 **`episode_length==env.max_episode_steps 且 return>1860`**，目前及所查保存config的長度為2000；非連續姿態／速度／無載荷窗口。保存500Hz physics／50Hz RL run的2000拍為40s；C++雖讀max_t20，live vec_env沒有用它終止。首次位置誤差<.5m只用於 convergence time，也不是穩定保持。[實際成功 predicate](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/train.py#L471)、[episode 窗口](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/env_wrapper.py#L189)。

尤其 outer truncation可只換 goal／計數、物理仍持續飛；故一批200 eval windows不等於200次獨立隨機大擾動 reset。來源保存 NPZ 依現 predicate重算：s6三批各197/200；另一 latency s7最佳批196/200，最後76/200、最後三批0/200→174/200→76/200。這是 **REPORTED／保存數值重算**，不是本輪 rollout、倒置專屬成功率或穩定恢復能力。目錄名50M／55M也不代表該階段實際完成那麼多 steps；metadata須另核。

### 4.4 CBF／接觸／部署限制

CBF是部署逐拍 `min ||δu||²`，使速度增廣 halfspace barrier滿足導數限制；預設地面z≥1、頂面z≤8、機體margin .15m、kv=.5s、alpha=.6。沒有介入／退出遲滯或獨立 backup Actor。slack可放鬆條件；acados→OSQP→SciPy皆失敗時回 **clamped RL thrust**，不是已驗安全hover。[CBF QP](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/cbf_filter.py#L755)、[失敗 fallback](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/cbf_filter.py#L895)。

CBF導數使用13-state instant-input model，未包含actual motor／delay queue；物理有motor lag不等於CBF已證明含致動記憶安全。WorldBox越界直接裁切位置／速度，z越界甚至設回地板；不是碰撞solver或板面衝量模型。[WorldBox clamp](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/flightmare/flightlib/src/objects/quadrotor.cpp#L212)。

另有直接 code/doc 差異：Python比較器宣稱 sim-plant mass override只改plant、action scaling固定；C++ `setMass`卻同步改act_mean/std，vec_env真路徑調到它。這項矛盾指向compare_sim_plant／compare_fair路徑；訓練mass DR本來也走setMass，不能未核就引用「未知質量下固定尺度的policy泛化」。[質量與動作縮放](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/flightmare/flightlib/src/envs/quadrotor_env/quadrotor_env.cpp#L261)。

倉庫有 checkpoint／config／NPZ及ROS publish路徑，但沒有本輪可核真機恢復分母；ROS套件自述未接入Agilicious sources。[部署與書目自述](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/README.md#L288)。精確標題arXiv查無結果、Crossref未匹配；只能標為repo citation，不能杜撰正式論文內容。

**RM27 價值：** reward可比較遠近尺度與姿態符號不變性；命令歷史／延遲要與真實控制鏈對齊。採用時須另外用 RM27 frozen evaluator定義持續恢復，並保留完整馬達與事件初態；現有 reward-success／課程不能當能力 gate。

## 5. RAYA：把恢復餘量放入動作選擇，尚有公開實作語義差異

### 5.1 它學什麼、何時介入

[論文 §III-A–D](https://arxiv.org/abs/2609.21690v1)，PDF p.3–4：以某個閉迴路 rollout未來有限時域內的最小任務 margin作標籤 `y_t=smin_j m_(t+j)`，學 `hψ(ζ)=fψ(ζ)−T`，held-out rolls校準T；將局部線性化的h放入MPC。另用 episodic CEM搜尋11係數 logistic scheduler，按 survival→tracking error→reallocation排序，平滑／有界改tracking與恢復相關成本。

它不是 PPO nominal／backup切換、不是成功機率，也不是對所有可能控制求解的 viability／robust backward reachable set。**bounded-intervention guarantee只保證成本PSD／硬約束集合不被放寬等最佳化結構**；soft row可用slack，不提供模型誤差、forward invariance或實際recoverability保證。

四旋翼regressor為6→128→128→1 tanh，校準常數T≈1.68035；六特徵為z、vz、cosroll·cospitch、模型假定最大az、剩餘roll/pitch角度、||pqr||。不含板frame／接觸點／patch／衝量／actual或held motors。[凍結模型](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/models/barrier.hpp#L3)、[六特徵](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L759)。

每拍scheduler連續調權：XY tracking最低保留.1倍，roll/pitch／rates最多1.5倍，w=.70舊+.30新。另有手工 causal trigger，以前次預測殘差、margin縮小、飽和EMA等進出：score≥1.6／raw≥2／severe進入，score<.8且hold到期退出；一般20步、severe60步（20Hz為1s／3s）。learned row還有高空skip、structural guard和額外最低collective row。**無單一可直接搬成WAIT/TAKEOVER的threshold。** [殘差 trigger／遲滯](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L1426)、[scheduler 接入控制](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L2399)。

### 5.2 可達入口與重大索引差異

`CMake→raya_quadrotor→main→tiny_set_x0→inject/update_barrier_constraints→scheduler→tiny_solve→nonlinear plant`。state12D為p/Euler/v/pqr，input4D為hover中心化rotor increments；20Hz、20狀態horizon、30ADMM。每步即使solver未宣告solved也取available input。沒有接觸模型或馬達lag狀態。[main](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L2220)、[求解與使用iterate](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L2475)。

**CONFIRMED/static／移植前需先釐清：** README稱預設 `K=1` 是 first predicted stage，paper寫 `{1}`；實際selected path卻：

1. `i=0` 時用當前`x_now`；[建立 row 的狀態](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L1921)。
2. 寫 `tv_Alin_x.row(0)`、`tv_blin_x(0,0)`；[stage索引](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L2031)。
3. `tiny_set_x0`固定`x.col(0)`；forward pass首個未來state是`x.col(1)=A x0+B u0`；[固定 x0](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/third_party/tinympc/src/tinympc/tiny_api.cpp#L484)、[forward pass](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/third_party/tinympc/src/tinympc/admm.cpp#L26)。
4. solver投影使用同一column i，沒有i→i+1偏移；[state row投影](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/third_party/tinympc/src/tinympc/admm.cpp#L251)。

所以這條K=1 state row作用在已知當前x0，不能直接宣稱約束可由u0改變的下一狀態。embedded也同樣索引。collective row、scheduler、其他knobs與有限ADMM迭代仍可能改動控制，本輪未作消融，不唯一歸因其已報生存率增益。

### 5.3 硬體鏈、成功分母與缺少的訓練

公開Crazyflie控制器20Hz／5ADMM，內層PID500Hz；**真正輸出是 `problem.x.col(10)` 的0.5s預測位置/yaw給PID**，不是sim直接apply u0。[選取bridge state](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/embedded/crazyflie/src/controller_raya.cpp#L1316)、[交PID的setpoint](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/embedded/crazyflie/src/controller_raya.cpp#L1610)。有cache、hold、前次prediction等因果歷史，但沒有RM27 authority/lease/ACK與motor-memory介面；paper觀測最大44.32／44.52ms也非RM27每5ms控制的即插即用證據。

**REPORTED／來源receipt，未重跑：** release的 [paper reproduction](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/docs/paper-reproduction.md) 報quad1715/4200=40.83%、AV1462/3000=48.73%。quad success是整段z≥0、|roll|／|pitch|各≤50°、||pqr||≤20rad/s；追蹤誤差只算survivors，不等於精準接觸任務成功。四旋翼4200來自6families×7disturbance multipliers×100seeds，約14.05s任務。

論文 p.5–6報40個合計hardware flights：4controllers×2conditions×5；RAYA10/10六循環missions，三baseline各0/10。其中motor-loss一趟曾接地再恢復：該條件mission5/5、contact-free4/5。這是偶發floor接觸，不是目標板合法首觸。公開extraction自述僅compile/link、未flight-test，不能把作者paper flight結果當這份碼已獨立實飛。

release有凍結weights／cache／evaluation及hash tests，**缺 label生成器、完整regressor trainer、校準資料／程式、CEM trainer與optimizer states**。數值H_rec、training split／校準false-safe目標等不足以重建；T存在不等於本輪驗證校準。

**RM27 價值：** 下游完整policy結果應進入接管／動作前判斷；讓品質目標在恢復餘量縮小時有界讓位。可先用封存資料定義依賴policy/history的recoverability label並核排序；本輪不把RAYA換成runtime planner，也不從一個h分數宣告可安全接管。

## 6. TrajPlanARPL：Non-RL 對照應凍結什麼

本輪 `git ls-remote HEAD`仍為原`0a5da58…`；沿用 [完整筆記](TRAJPLANARPL_SOURCE_REVIEW.md)，沒有重做已完成讀碼。

初次perching將末端v/a設為QP等式，姿態藉`a+g e_z`方向決定；沒有通用零切向條件。90° YAML若採fallback `(1,0,−3)`，切向範數3m/s；impV未初始化使它不能稱必定default。replan的setFullStop又清零末端導數；timeOffset缺初始化、發布總時長向下截10ms，均影響照搬。[觸板條件](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/traj_gen/src/traj_src/TrajBase.cpp#L272)、[replan覆寫](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/ros_replanner_utils.cpp#L304)。

Robust論文T-RO2023，Snapdragon／VIO／AprilTag＋魔鬼氈；非DJI M600／IROS2022。原文有非零終端速度，S1/S3軸標內部不一致；無主動離板／恢復。不能借其數字作RM27硬體安全門檻。

**INFERENCE／對照基準規格建議，未實作：** Non-RL baseline應與RL使用相同完整起點（含actual/held motors與時鐘）、控制頻率／限幅、板幾何／接觸模型、允許空域、首觸與恢復evaluator、完整horizon。報告contact／separation／recovery／whole-flight body load與所有候選分母。規劃失敗／無解也進分母，不能只取成功末段。現有optimized+PD witness是模型可行參照，不是公平比較已完成，也不是RL成功。

## 7. REFLEX：優先論文深讀

### 7.1 任務與訊號信任邊界

[REFLEX §III-A–C](https://arxiv.org/html/2610.15867v1#S3.SS1)，PDF p.3：假設撞牆後仍在空中、推進可用，給定recovery trigger，先穩定、修復平移估測，再回nominal position control。它處理高速碰撞造成PX4 innovation gate拒收有效外部速度，並非指定底片合格首觸。

policy在Pixracer Pro上100Hz：**13D=比力3＋filtered rates3＋body-frame重力方向3＋前動作4**；不吃position／velocity／heading／altitude，但重力方向仍來自姿態估測。前動作是否取mask／clip／allocator後的實際命令，原文未交代。比力／rates分別經30／25Hz低通。Dense13→32(tanh)→GRU32→Dense4，6916參數；CTBR直接到stock rate loop／allocator，roll/pitch/yaw命令限220/220/200°/s，yaw被mask且未訓練。mode entry時GRU清零。PPO是**recurrent actor＋非recurrent asymmetric critic**；critic另見真實kinematics、注入姿態誤差、randomization參數（p.5）。

「不依賴平移估測的policy」不代表整個實驗不需外部量測。p.5 §IV-A：0.371kg、216mm柔性環FlexiQuad；Qualisys供估測器和真值。marker centroid跨過離牆0.2m平面才送外部mode-entry，因環前端已接觸而主減速尚未發生。所有實驗用這個觸發，**未展示機載proprioceptive collision detection**。接近由OFFBOARD發起，目標設牆後2.5m避免煞車，預先控制pitch<15°以避開>20°的翻倒情境。

### 7.2 訓練：量測觸後狀態，沒有模擬撞擊本身

[§III-E](https://arxiv.org/html/2610.15867v1#S3.SS5)，PDF p.4原文直接說 **“The collision itself is not simulated.”** 模型有24rigid bodies／48D6 spring-damper joints與PX4 rate loop／mixer、IMU濾波／飽和、transport delay及motor lag；實際訓練從碰後states開始。

47次真機碰撞在30–300ms、每10ms擷取1306個states，eval collisions與其disjoint。**1306幀不是1306次獨立碰撞**。70%episodes均勻抽量測states，30%synthetic，tilt最高120°、rates最高2500°/s，超過gyro2000°/s飽和。實測評估觸後tilt中位33°、最大76°，不能推成完整180°任意倒置實證。

spin-up／down τ=31／20ms、actuator delay3–9ms均由flight資料估；另擾動noise／frame oscillation／physical parameters／attitude error。這是有物理來源的reset／randomization，而非已展示成功門檻驅動的reverse curriculum。論文沒有可核完整PPO hyperparameters／總steps／seeds／checkpoint、exact motor/joint reset、crash/ceiling原始predicate；本輪標UNKNOWN。

### 7.3 Reward、simulation成功與真機成功分開

p.4 Eq.(1)/(2)令 `φ(v)=1/[1+(v/.5)²]`：

`r=2−3θ−.1||ω||+1.5φ(vz)+φ(vxy)−.05||Δa||²−.1(a_thrust−a_hover)²+I_set`，

crash或ceiling exit在終止時另扣50一次。`I_set`為tilt<25°、||ω||<90°/s、|vz|<.5m/s；**simulation成功是連續.2s保持此set**。水平速度在reward內，但不在I_set明列條件；沒有指定patch／禁bodyload gate。

真機成功（p.5）則是：最終由OFFBOARD持authority、impact後10s內到退避點、持續hold1s。5m/s實驗退避點離牆3m、指令2m/s；3m/s tier退避1m、1m/s。本文未給可直接移植的退避位置數值允差。

| 作者報告，未重現 | REFLEX | matched stock PX4 |
|---|---:|---:|
| 約5m/s | **19/22**，5.03±.09m/s | **1/14**，5.10±.10m/s |
| 約3m/s | **9/11**，3.22±.05m/s | **10/15**，3.21±.13m/s |
| 探索性6.02／6.05m/s | **2/2**，另列 | 無matched tier |

來源：[§IV-A/C與TableI](https://arxiv.org/html/2610.15867v1#S4.SS1)，PDF p.5–7。15次連續恢復是19/22的子集，且同一flight相關，不另加分母。6m/s兩次不建立reliability／安全包線。比較的是**整合REFLEX系統vs stock stack**，沒有隔離「相同reset/gate下classical reflex vs GRU」的消融。

### 7.4 估測重初始化與handback：有檢查仍可能失敗

[§III-D](https://arxiv.org/html/2610.15867v1#S3.SS4)，PDF p.3–4：

- mode entry後.30s，policy仍active時，同步重置velocity／height／xy；不用超過.50s的aiding sample。velocity優先live、其次cached finite sample；皆無則zero＋std1.5m/s。姿態不重置，保留重力方向連續。
- 正常handback需reset完成、local velocity有效、tilt<20°、roll/pitch rate norm<3rad/s、最大filtered velocity innovation ratio<2.5，全部**持續.1s**，於entry後.5–1.5s窗口判斷。ratio1是估測器本身拒收閾值，2.5不是所有量測已被接受的保證。
- active期間ratio>2.5連續.3s可再次joint reset，最多3次；不檢height consistency，也沒速度大小bound。
- 1.5s到期即使正常gate沒過仍request fallback mode；pilot stick input會延後handback／timeout。全部實驗fallback為OFFBOARD；這個timeout不能算正常通過。
- handback後不持續監測。**5m/s三次失敗都在交回控制後**：估測重新分歧、切換estimator instance造成速度符號錯、未抓到垂直速度錯。作者把持續監測／垂直一致性列為後續工作。

恢復空間亦不可忽略：19成功例的median handback=.74s、settle=2.5s；median最大離牆2.5m（range2.5–3.2m）。15連續flight的policy段包絡2.2×1.4×1.5m、最低觀測floor clearance=.3m。這些不能直接套入RM27 crop。p.7報平均cycle6.76μs、最大642μs是測得runtime，非所有情境的worst-case時延保證。

### 7.5 缺碼及RM27可轉用部分

PDF p.2寫 **“The code and raw experimental data will be made publicly available upon acceptance.”** 本輪檢查論文外鏈與targeted GitHub searches，未找到可核官方training／部署碼或raw dataset；因此本項是**論文深讀，非源碼驗證**。缺少可重跑的PPO配置、reset完整致動／joint狀態、精確termination／實機判定實作、weights與PX4 patch。

可借鑑：以真碰撞事件建恢復reset，按事件來源分離eval；critic可用privileged state但Actor只用可取得訊號；將短期穩定、估測可信、交回後持續飛行分開驗收。RM27已有GRU／前命令／CTBR；直接刪到13D會丟失觸前對齊需要的目標資訊，且REFLEX的mode／reset／OFFBOARD鏈不同於RM27同一Actor跨整段。軟機架存活也不是RM27指定底片／零body loading的證明。

## 8. 對RM27的具體研究結論

### 8.1 三個概念必須各有分母

| 概念 | 這些來源能支持什麼 | RM27需另外保留的證據 |
|---|---|---|
| 接觸正確 | SAR接觸部位／腳數；Traj終端規劃 | 原指定patch、點速、三組法線角、受壓載荷、有限板面；附著不算分離 |
| 能恢復 | safe_rl自由飛行；REFLEX真機碰後整合恢復 | 同一完整state／motor／history下，全horizon空域與末尾穩定窗，body loaded獨立記錄 |
| 值得接管／交回 | RAYA經驗margin／調權；REFLEX estimator trust gate | 下游frozen完整policy的條件化outcome、WAIT時導航演化、估測/時延/actual命令語義與false-safe分母 |

RM27現有法向點速`.02–.35m/s`、切向≤`.25m/s`、8°、0.6mm仍是simulation provisional profile；0.6mm是註冊平面法向允差。現有recovery-v0為末尾.5s無signed／loaded contact、tilt≤25°、rates≤1rad/s、COM speed≤1m/s並全程在crop；pilot另加完整horizon、零body loaded及無hard failure。外部reward-success／survival／trust-gate不能替代它。

### 8.2 優先可檢驗假設，不是本輪已實施方案

1. **先建立有恢復能力的近板集合，再擴早起點。** SAR沒有後半段Actor，safe_rl runner並非硬能力進階，REFLEX直接採真碰後狀態；它們不證明RM27應照其stage表。現有RM2763 resets已用reverse curriculum；新假設須真的以固定集合的合格＋恢復能力進階，而非再按steps切stage。
2. **把首觸後的控制／估測資訊完整性當獨立診斷。** 延續actual/held motors、前已接受命令、濾波／時鐘／contact ledger及合法GRU記憶；區分物理不可恢復、Actor輸出不合適、估測／事件帳本不一致。REFLEX的三次handback失敗顯示一次通過gate不足以保證後續控制。
3. **恢復餘量預測須綁定未來控制者與任務。** 可用封存CP0/final/witness先檢查label排序／可觀測欄位；horizon、body load、crop、normal-entry／late-start分母與source split預先定義。不把critic value或RAYA h直接叫成功機率／可達集合，也不在下游能力未成立時先訓接管selector。
4. **維持可比Non-RL baseline。** 同初態、致動、scorer與全horizon比較；末端低速witness支持模型可行，不提供RL成功或普適門檻。混合planner／CBF修正／獨立reflex接管若研究，應另列架構對照，不能暗改單Actor主線。

這些是假設排序，沒有凍結新reward／課程／架構。既有正常入口四checkpoint各qualified／recovery／full-task0/7；late pair兩者qualified7/7但recovery0/7；低速witness為模型參照。新來源不改寫這些歷史結論。

## 9. 本輪交付與驗證邊界

實際工作：唯讀取得／固定三個新倉庫；Traj確認HEAD未變並沿用前輪；讀三份PDF及safe_rl保存JSON／numeric NPZ；追可達入口、公式、contact callback、solver stage、部署輸出與判定。沒有執行上游程式／build／simulator／policy inference／PPO／硬體，沒有載入pickle／torch模型，沒有安裝依賴或修改外部倉庫。保存模型存在、來源reproduction receipt存在，均不標本輪實驗PASS。

交付文件限本筆記、唯一活動PLAN與root `handoff_to_chatgpt.md`。正式SPEC／DESIGN／ROADMAP、runtime、config、test、歷史artifacts與既有WIP保持；開始固定的195項檔案雜湊全部一致。50個固定版本源碼連結的檔案／行號、四個上游乾淨checkouts、三份PDF hash、本地引用與空白檢查通過；另以`allow_pickle=False`獨立重算兩組保存NPZ，確認上述分母／成功數，沒有model loading。SAR／safe／RAYA與REFLEX分工閱讀並完成關鍵內容獨立複核。下一最小工作仍可沿現有任務語義討論，確定指定底片與鄰近底殼接觸的容忍，再用封存案例驗證成功／品質／recoverability label排序；本輪研究未授權新Native／learning，原預算關閉。
