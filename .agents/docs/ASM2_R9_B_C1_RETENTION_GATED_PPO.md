# N1/R9-B-C1 — Native-retention-gated PPO paired development pilot

**COMPLETE / SCIENTIFIC NO-GO / NO PROMOTION.** 本輪真正完成A/B各98,304 PPO transitions及總計612次原生評估。B的完整learner回退機制實際運作，但沒有帶來earlier qualified contact。此為開發試驗，不宣稱泛化、部署或完整接觸恢復成功。

## 研究身份與邊界

4090 RL workspace: `/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project`。Git HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`，分支`codex/asm2-research-update`；保留既有WIP，無commit/push。本輪依使用者對唯一PLAN §34.11的明確授權執行；§34.12記錄完成。歷史R9 regularizer/R9.1與本N1/R9-B-C1是不同研究身份，未重跑歷史實驗。

A是原Fixed A PPO continuation；B唯一變量為每32,768 consumed transitions以native retention gate接受或回退完整learner。兩者Fixed A checkpoint、seed42722、214-row reset bank、10%terminal/45%braking/20%late/25%bridge mixture、45D Actor、Direct-CTBR、PPO loss/GAE/ValueNorm、reward、plant、geometry、scorer均相同。Fixed A SHA `eba759e7eeea93cd9fe06e0f8653d8f12bafc6cfd05a64bcbc11a7a78086fa3f`。Training-bank SHA `cfb193a9f6c1c25b356c1d561f17a9912cec2a2d8a3b8743733f76b878a0cf90`；bridge-bank SHA `0fcbff4428d8c9ceaa187251cde4d510f784b4d9e3c9fb5574999f20dd326fab`。

Gate保留原門檻：braking≥32/36、terminal≥27/30，兩cohort均零原生safety failure；不使用earlier結果接受block。單例forbidden接觸仍被原scorer拒絕，沒有改寫接觸契約。Actor/Critic/ValueNorm及兩個Adam完整回退；budget、RNG、sampler、環境與active episode不回退，下一次collect覆寫rollout並重新計算GAE。沒有teacher、BC、regularizer、reward shaping、新curriculum或新controller。

## 結果：候選與最終保留政策分開

|Arm|Consumed transitions|Braking|Terminal|Earlier|有qualified的distinct anchors|交易|
|---|---:|---:|---:|---:|---:|---|
|A|0|35/36|30/30|0/36|0/12|INITIAL|
|A|32,768|35/36|30/30|0/36|0/12|CONTROL_KEEP|
|A|65,536|33/36|30/30|0/36|0/12|CONTROL_KEEP|
|A|98,304|34/36|30/30|0/36|0/12|CONTROL_KEEP|
|B|0|35/36|30/30|0/36|0/12|INITIAL|
|B|32,768|34/36|30/30|0/36|0/12|ACCEPT|
|B|65,536|28/36|30/30|0/36|0/12|ROLLBACK|
|B|98,304|30/36|30/30|0/36|0/12|ROLLBACK|

0-dose沿用已pin且Actor完全一致的Fixed A既有評估，未新增native。每個正劑量節點只執行36braking+30terminal+36earlier=102例，兩臂三節點正好612。沒有另外跑原rotation36、fresh、heldout或額外replay rollout。

**最後比較：A的98,304 checkpoint與B最後接受的32,768 checkpoint。** 兩者都是earlier0/36、0/12成功anchors、0/12 robust3/3、braking34/36、terminal30/30。B消耗了98,304 transitions，但只保留第一block的更新；其65,536和98,304候選分別braking28及30，均拒收回到同一完整learner。不是把最後拒收候選當final，也不是只挑較好Actor。`final-selection.json`是本試驗正式選擇；舊workflow的通用`result.selected`排序不作本試驗選擇依據。

B的兩次回退後learner hash均為`7ca4546aba7d9d205ba9770915a14ec0e1626725f2e54773861f45042e3e197e`。恢復精確，RNG/environment/sampler保持當前狀態。所有耗用transitions計入，未退款；每臂96個完成updates、一次已計費重啟，零abandoned updates。

## 失敗與來源分布

以下為每個**候選**的earlier36例，所有未列出的原因為零；不把被拒候選的失敗換成最後保留政策成績。

|Arm|Transitions|Forbidden aircraft|Forbidden target|No signed touch|Flight-volume exit|Speed-limit|Footprint miss|Contact-point speed|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|A|32768|2|0|0|33|0|1|0|
|A|65536|3|0|0|33|0|0|0|
|A|98304|1|0|0|33|0|2|0|
|B|32768|2|0|0|33|0|1|0|
|B|65536|2|0|0|33|0|1|0|
|B|98304|0|0|0|33|3|0|0|

Braking失敗分類：

- A 32768: OUTSIDE_REGISTERED_FOOTPRINT=1.
- A 65536: OUTSIDE_REGISTERED_FOOTPRINT=2, FORBIDDEN_AIRFRAME_FIRST_TOUCH=1.
- A 98304: FORBIDDEN_AIRFRAME_FIRST_TOUCH=1, OUTSIDE_REGISTERED_FOOTPRINT=1.
- B 32768: OUTSIDE_REGISTERED_FOOTPRINT=1, FORBIDDEN_AIRFRAME_FIRST_TOUCH=1.
- B 65536: FORBIDDEN_AIRFRAME_FIRST_TOUCH=6, CONTACT_POINT_SPEED=1, OUTSIDE_REGISTERED_FOOTPRINT=1.
- B 98304: NO_SIGNED_TOUCH=2, CONTACT_POINT_SPEED=1, FORBIDDEN_AIRFRAME_FIRST_TOUCH=3.

所有正劑量terminal均30/30；所有retention cohorts的原生safety_failures均0。Earlier envelope/speed失敗另外計算，不能因retention安全通過便說整個earlier任務安全。

最後A/B來源分別都是：dev_far0/18（6anchors）、dev_lateral_positive0/3（1anchor）、stationary_1 0/15（5anchors）。三種numerical variants是同一anchor的相關敏感性檢查，不是獨立技能或來源。B最後保留政策失敗為33flight-volume exits、2forbidden-airframe、1footprint miss；A為33exits、1forbidden-airframe、2footprint misses。

Training rotation_bridge完成episode：A0/307、B0/296。這是訓練分母，不是native成功率。既有descriptor新entry在B候選三節點為6、12、12例，但entry後qualified全0；它不是經認證可達區域，也不能把entry當skill bridging。其餘歷史R4 rejected potential未使用。

## 科學解讀

1. **工程機制有效：** 兩次退化候選被拒，完整learner與記帳語義已實際驗證。這不是只對封存report跑predicate。
2. **學習研究No-Go：** 最後B未比A多任何成功earlier anchor，未達新增≥2anchors與≥1robust3/3的預登記條件。保住一個34/36 braking政策並沒有形成前段自主接入。
3. **不能過度因果歸因：** 相同初始化/seed/設定不保證GPU流程bitwise重現。首個gate前A/B learner已不同，braking35對34；差異來源未在本試驗隔離。本次A相對歷史R8 A同劑量計數相同但權重不同。單次配對只能報本次結果，不能證明方法普遍優劣。
4. **尚未解決的瓶頸：** 本次資料更直接顯示缺少真正成功的早段自主轉接；retention本身不是此預算內足夠的學習訊號。不能據此宣稱critic錯誤、觀測不足或物理不可達是已識別唯一根因。保住braking不等於驗證其可從任何導航狀態接入。
5. **評估限度：** Gate使用的native來源是訓練選擇資料；earlier也是development，不能稱獨立heldout。Navigation/G0 estimated-runtime、CTBR跨系統authority、separation、recovery、full-task和官方impact score均未在本輪驗證。G3.1.2 post-contact findings維持分開。

## 實作與驗證

新增隔離`src/rm27_asm2/retention_transaction.py`、`retention_experiment.py`、`configs/rm27_asm2_retention_c1.json`及`tests/test_asm2_retention_transaction.py`。沿用原workflow、PPO、native evaluator、記錄器與Docker image ID；不改核心trainer/loss/plant/scorer或歷史checkpoint。

- CPU preflight：5項PASS，涵蓋真實Fixed A與非空Adam/ValueNorm恢復、控制更新等價、接受/拒收/重啟、fresh collect/GAE、不可退款與native cap。Synthetic tensor fixture不是環境transition。
- 66-case retention subset透過既有native Python離線驗證，未建立simulator。初次在Torch容器import loader失敗是缺MuJoCo，已保留紀錄，未重建/安裝環境。
- 最初zero-dose JSON非原子發布造成consumer讀到部分JSON而停止，當時ledger0transitions/0native。失敗資料保留在`startup-zero-dose-failure-A/`；改用既有atomic write_json，`integration-amendment.json`保留原freeze與修改前後hash。未改研究條件或扣除任何耗用。
- 執行後：306組A/B完整state13、actual thrust4、held targets4與horizon完全一致；192個PPO rollout數值有限；612份native完整歷史有效，含49,543個CTBR控制命令。這是保存資料核對，不是重新執行612個案例。
- 兩臂0-dose五份learner state與Fixed A完全一致；各交易候選/接受checkpoint hash匹配，最終resume與最後accepted learner完全一致。原凍結source pins再次通過，Phase4/Fixed A保持。

## 產物與可重現性

本批全部結果位於`.agents/runs/n1-r9-b-c1/`：`authorization.json`、`rollback.zip`、`freeze.json`、`integration-amendment.json`、`preflight.json`、`suite-preflight.json`、`ledger.json`、`native-ledger.json`、`analysis.json`、`learner-verification.json`、`completion-verification.json`、`final-selection.json`。每arm保存4個checkpoint與portable NPZ、完整resume/accepted learner、learning.jsonl、transactions.jsonl及96份regional-rollouts。Native每例保存started/physics/contact/outcome/replay；612份replay均取自同次rollout，額外replay rollout=0。

最終政策：A `A/checkpoint-098304.pt`；B `B/checkpoint-032768.pt`。B `checkpoint-098304.pt`是**被拒候選**，不得拿它代替最終接受政策。Saved-data分析程式`analyze.py`、`verify_learners.py`、`plot_saved.py`保留；write-once JSON已有receipt，不要為累加測試數重跑。

![Native learning curves](../runs/n1-r9-b-c1/native-learning-curves.png)

![PPO curves](../runs/n1-r9-b-c1/ppo-curves.png)

![Representative saved trajectories](../runs/n1-r9-b-c1/representative-trajectories-3d.png)

代表replay按凍結suite順序每個source取第一個nominal anchor，沒有按成敗挑案例；路徑在`representative-replays.json`。圖是COM軌跡，不代替完整機身姿態或接觸資格判斷。

## 唯一下一項研究建議 — NOT_LAUNCHED

**另行批准一個訓練來源內的early-start native對照，而不是追加PPO：** 預先凍結現有bank全部24個rotation_bridge rows，完整恢復physical/actuator state，對比本輪最後接受的B與Fixed A deterministic native continuation；對已存在且身份/初態/horizon完全相容的Fixed A receipt直接沿用，新增上限48rollouts、0PPO。兩個來源內相關rows不能當24個獨立sources，仍不宣稱泛化。

本次跨來源earlier0/36與訓練bridge0/296尚不能單獨區分「來源內也沒學得可用native early skill」與「stochastic-training/deterministic-native或來源遷移差異」。這個限定對照只補**新政策尚未評估的訓練域起點**，不是重跑R5/R6舊政策或再改reset比率。實作成本低，可沿用現有完整state loader/scorer；結果能決定下一次機制研究應先解早段能力獲得，還是source/backend transfer。當前196608/612額度已用完並關閉；本建議未執行，需獨立批准。
