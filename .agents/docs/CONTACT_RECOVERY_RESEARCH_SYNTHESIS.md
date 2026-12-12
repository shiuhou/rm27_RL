# RM27 帶速接觸、主動分離與飛行恢復研究總結

## Contact 方法重審：2026-12-02 America/New_York

**決策：完成本輪M1離線重審，將現有Cubic Residual降為凍結研究對照；不再預設沿增加centers／半徑／少量教師後綴的方向投入。BC／Imitation與Direct RL保留同級候選，模型式控制作共同任務的可行性／性能對照。GRU及Residual不是已選定的最終架構。** 這是研究路線決策，不是已證明另一算法勝出，也不是宣布接觸任務或所有Residual方法無解。

使用者要求回答四個問題並設計下一輪獨立停棲／對接比較。本輪實讀4090及既有Contact候選樹的訓練／資料／觀測／reward程式，只讀保存證據。原研究物件仍依SPEC §1稱「研究接觸面」，不採用轉貼文字中的舊用途推論。新benchmark先做獨立平台接觸的仿真方案，不改RM27機體、物理、scorer或任務身份。Contact仍第一優先；Recovery另線，未代執行；Single Policy是後續研究，不是每個接觸候選的入場條件。

本輪`CONFIRMED`指程式靜態核對、原始陣列／計數／hash重新計算；航次能力與保存梯度診斷為`REPORTED`，未重飛或重新forward。`INFERENCE`是由實作與資料支持的解釋，`HYPOTHESIS`尚需配對實驗。Git `codex/asm2-research-update`／`128880a8bcfca3cbc861d48e042f88307fc1a66f`，既有WIP及13個tracked deletions保留。

### 1．凍結哪些基線，保留哪些失敗

凍結指保留現有檔案及SHA身份作對照，不另存模型副本、不chmod或改寫歷史study。四份Actor本輪重新hash一致：

| 身份 | SHA256 | 保存能力／用途 |
|---|---|---|
| BC2048 | `172ae3611f528069ebd1d58c40c71fae224d73c95fcb264b76740c00cc7dda33` | 原正常入口6/7，示範初始化參照 |
| 交接1024父模型 | `a5f6c706fcb7818465fe05a588279363eaa0e85de138fd07892e986b2afae6e0` | 正常7/7；後續修正共同父模型 |
| M3 Compact | `409c6c91252d98eee515dc1ef5942156b486760eff1eb46eff1e8ade6179014f` | 原14/14及兩個修正中心；新鄰域2/48 |
| M4 Cubic expanded | `46aaa5ca190c527e37387d2dab136932bf6748f16656fdd061065d0915f68589` | 原成功16/16、新教2/2、未教鄰點1/6；另4個原失敗仍0/4 |

普通修正BC32的已完成三例3/3→0/3、BC初始化PPO的6/7→0/7、M3鄰域失敗、三種M4候選的增益／退化、PX4唯一科學入口舊契約0/1都保留。它們是不同批次與分母，不串成一條總成功率。BC32另有一例技術中斷、16例未開始，不能改報0/20。PX4首觸截斷後是否能合格仍UNKNOWN，不能用沒有觀測的後段判死。

### 2．問題一：為何高度依賴名義入口

**CONFIRMED／資料覆蓋。** 原BC示範是7條×121控制點＝847標籤，只有1個synthetic source family，`heldout=false`。七個初態的位置X範圍−.75647269到−.75547269m、Z範圍.04835164到.04935164m，vx範圍1.63289936到1.64289936m/s；其他初始線速、角速皆0，姿態identity，y相同。這是名義入口的±0.5mm／±5mm/s小擾動，不能代表通用接近。後來用短prelude增加姿態／側向／致動耦合，仍是該入口族的開發變體，不是獨立導航來源。

修正BC增加的資料為14條保留序列1671個標籤＋兩條教師修正後綴200個標籤。最新M4的400個centers分解為：舊教師200＋兩個新教師後綴197＋保存學生前綴中已有非零修正的3點。另有1751個protected hidden states。不能把400當400次獨立教學成功，更不能把時間點隨機切成train/test後宣稱未見入口泛化。

**CONFIRMED／觀測。** `demonstration_learning.observations`／`native_full_task.native_observation45`的45D是：當前goal−COM的3D重複10次、世界線速3、姿態矩陣轉置展開9、機體角速3；再由`recurrent_full_task.actor_input`加上一筆已接受normalized CTBR4，成49D。前30D不是未來軌跡，也不是十個不同目標。保存資料的十個3D區塊逐元素相同。Actor不顯式讀actual motor state、平台法線／尺寸或sensor uncertainty；目前固定平台法線可由任務常量隱含，不構成這個固定任務的輸入bug，但若要多平台姿態，不能仍只給相同位置goal並假定策略能分辨不同接觸方向。上一命令不是實際推力，GRU對致動歷史可能有作用。

**CONFIRMED／局部修正的作用範圍。** `contact_compact_residual.CompactResidual`／`contact_kernel_residual.CubicResidual`在凍結的128D hidden上計算：

`d_j=||h−c_j||₂/r_j；r_j=0.5 min_{p∈protected}||c_j−p||₂`。

`a=tanh(base(h)) + Σ_j K(d_j) w_j`，再clamp／atanh回到原raw-action接口；修正精確為0時直接回傳base raw logits。Wendland為`max(1−d,0)^4(4d+1)`，Cubic為`max(1−d,0)^2(2d+1)`。半徑的單位是hidden feature distance，不是公尺或導航容差。輸出係數由kernel矩陣線性求解；最新並非對GRU做新一輪通用表示學習。

**REPORTED＋本輪重計counts。** M3新48鄰點的pitch分組修正僅啟用1–8個控制點，lateral分組0–2個；歷史兩中心則可維持約99/101點修正。修正一旦沒被激活，就返回原本在該區域可能失敗的父策略。這支持「支撐範圍窄且偏離後未持續修正」的機制，沒有證明所有失敗只由kernel消失造成。

**判斷。** 主要已知限制是入口與成功資料覆蓋窄、固定幾何觀測語義、以及被刻意限制為局部的輸出修正。尚不能把重複goal、GRU容量、直線軌跡本身各自認定為單一根因。分線1024與最新nominal整份states／motor thrust exact相同，近直線也不是近期分線才產生的退化。

### 3．問題二：平均imitation loss下降，為何閉環退化

**先分清兩種BC。** 最早BC2048是完整121步BPTT、每來源等權的raw mean與inverse-tanh教師動作MSE，Adam3e−4。後來失敗的修正BC32是`sequence_loss`對normalized action `tanh(mean)`作MSE，先對每來源有效後綴平均，再平均來源；20拍真學生前綴用於重建GRU，不計修正loss。Actor的encoder／GRU／head都可更新，log_std固定；critic／PPO未動。不能把兩個loss數值直接跨版本比較。

修正BC32明確優化`L=.5 L_retention+.5 L_correction`，Adam3e−5。保存診斷如下（本輪重新計算相對變化，未重新forward）：

| 量 | 父模型 | BC32 | 意義 |
|---|---:|---:|---|
| 修正MSE | .0116204880 | .0068559861 | 降低41.00% |
| 保留MSE | 2.90e−15 | .0011879102 | 原動作不再保留 |
| 加權總MSE | .0058102440 | .0040219481 | 仍降低30.78%，所以optimizer會接受這筆交換 |
| 已完成閉環接觸 | 3/3 | 0/3 | 三例皆body-first；其餘未完成不補分母 |

`.5/.5`是兩個任務loss等權，不是用1671對200的標籤數比重讓舊能力自然占優。保存梯度診斷在BC32的retention/correction cosine約−.966；這支持該端點兩目標有方向衝突，但沒有逐步因果消融，不能聲稱已完全證明哪層參數造成飛行失敗。

**INFERENCE／閉環分布。** 保存序列計loss時，下一拍觀測與previous command來自保存航次。實際飛行中，策略的小改動會改變物理狀態、馬達、下一觀測和GRU歷史。逐點平均誤差不保證新閉環保持在原資料附近，也不會特別保護接觸前少數敏感控制點。原程式確實從完整cold prefix重建GRU，因此不能把「忘了重建記憶／完全打散時序」當已發現bug。只是保存輸入下的訓練目標與閉環成功並不等價。

**下一輪應驗而未驗。** 按來源及接觸階段報動作誤差與最差偏差；同初態固定mean飛行驗保留；把新學生到達的狀態納入資料且維持來源分割。BC＋保留約束、BC＋RL或policy distillation都可比較。不能只把保留係數加大就宣稱解決，亦不能把所有受保護舊輸出鎖死當成通用學習。

### 4．問題三：現有教師資料是否足以支持通用技能

**答案：足以證明幾個局部可行動作與作基線，不足以支撐通用技能的主張。** 缺的是相互獨立的入口／幾何／動態組合、偏離後的可修正狀態，以及真正未用於開發的測試來源；不是單純時間點總數太少。

教師查詢已比固定tape前進：以真學生位置／姿態／速度／motor／前命令與剩餘時間求修正，只有詳細Native合格後綴才能納入。但這不是已建立可任意查詢且涵蓋廣域的教師。最新兩個教師沿舊對應可行suffix作seed，目標與deadline繼承既有.650s附近接觸設計；新98／99拍的後綴仍圍繞同族少數失敗點。完整前綴是真學生，查詢之後是教師控制的軌跡；它不能直接視作最新學生訪問分布上的完整DAgger收斂證據。

M4同一28開發案例的對照有辨識力：換Cubic但不加資料，兩個新教來源仍0/2、未教1/6；保留Wendland而加資料，新教2/2、未教0/6；Cubic＋加資料，新教2/2、未教1/6。三者均保16/16。支持資料與kernel各有局部影響，不支持已建立普遍技能；也不應只報選定候選而隱藏其他候選的新增body受載。這些body診斷不否決已完成的contact分項。

教師失敗需要保留：記錄求解不收斂、動作超限、幾何不合法、詳細物理不合格各自分母，不把未取得標籤的起點從測試刪掉。教師優化失敗不等於物理不可行。未來資料應按完整進場recipe／source family分割，不能把相鄰時間點或同一nominal的小擾動冒充獨立held-out。

### 5．問題四：GRU＋Residual是否值得保留

**拆開決定。** GRU是記憶表示；BC與RL是更新方法；Residual是控制／輸出結構；模型式控制是另一種產生命令的方法。它們不是同一分類層的三選一。可以有GRU＋BC、GRU＋PPO、MLP＋BC、或以RL學residual。現有hidden-space compact interpolation尤其不能代表所有Residual Learning。

| 部分 | 本輪決策 | 證據／解除保留的條件 |
|---|---|---|
| Cubic／Compact局部補丁作研究主線 | 停止預設擴張，凍結對照 | 保留點好、未見點弱；不再用增加centers代替方法比較 |
| 49D／128GRU | 保留為具名架構對照，不預定終局 | 曾有接觸成功；未與同資料同輸入的MLP＋固定history公平比較；不能判GRU必需或無效 |
| BC／Imitation | 高優先級候選 | 已證示範初始化可取得同族接觸；下一要驗資料覆蓋與閉環保留 |
| Direct RL／BC＋RL | 高優先級候選，分開實驗身份 | 一批PPO退化不足以排除；先把reward、終止、探索與保留拆清楚 |
| Model-based controller | 核心對照／教師候選 | 能辨認模型內可行性與學生缺口；規劃成本、觀測特權、切換與失敗都須公開 |
| Single Policy／共同接觸恢復 | M4條件式研究 | 不再作Contact每個候選的前置要求，亦不替代Contact本身的泛化證據 |

已有歷史GRU activation診斷顯示某些失敗端點飽和，其他失敗端點並不飽和；不能把解除飽和當通用解法（沿`ASM2_NATIVE_FULL_TASK_PILOT.md`歷史證據，本輪未重算）。更合理的記憶辨識是在相同外顯狀態、不同真motor／history下看所需控制是否不同，再比較固定歷史與GRU；單看hidden散點或將hidden清零的性能退化，不足以判定記憶架構好壞。

### 6．PPO與reward的實際身份：不能拿錯版本診斷

本輪核對的是`normal_initialized_ppo.py → value_clip_experiment → normal_contact_direct/contact_training_objective → CollectionValueClipPPO`，不是最早單world每64拍即更新的舊pilot。只有BC2048 Actor轉移，Critic、Adam與ValueNorm新建；raw Gaussian std=.5可學；無BC anchor／loss或teacher rollout。有效γ=1、λ=.95，2048決策由32×64序列chunk收集、每epoch8個minibatch、4epochs；LR=.0005、clip=.1、grad norm10。它使用已修正的collection-head value clip，不能把較早ValueNorm裁切問題直接再歸因到這一批。

觸前成本由`normal_contact_direct.direct_components`計算。設`B(e,s)=1−1/(1+(e/s)^2)`、`n(d)=1/(1+(2d/L)^2)`，每5ms控制期聚合：

`r_approach=−.002 [ B(d,L)+B(max(v_point−sqrt(v_terminal²+2 a_b d),0),1m/s)+n(d){B(angle,π/6)+B(tangent_excess,v_t_max)+B(rate_excess,ω_max)} ]`。

`d`來自有限底面點與有限平台的最近幾何；`L`由nominal初態一次算定；`a_b=2m/s²`、.002和π/6是當時預登記的學習尺度，不是實測煞車能力／最佳係數／成功門檻。`v_terminal=hypot(v_n_max,v_t_max)`以及excess的界線引用舊scorer數值。該cost在首次signed接觸後停用。

底層事件reward有合格+4、拒絕−4、living／effort等。**真正的訓練adapter**在direct模式首次判定即停止（合格或拒絕），移除該截斷回合的full-task／recovery項；拒絕另加−8訓練終止成本；合格同interval有body載荷則改成−1品質成本；真正同interval hard failure另有處理。固定mean評估仍保留完整歷史流程但contact分項另報。不能只讀`full_task_reward.WEIGHTS`就說此PPO仍在優化未截斷的完整恢復任務。

保存結果首2048決策：探索完成14回合0Q，固定mean由6/7→0/7，approx-KL .137638。這支持重審探索幅度、critic冷啟、更新保持與狀態覆蓋；本輪沒有「只探索不更新」「只更新Actor」「固定Critic」等配對，無法隔離單一原因。clip=.1不是對整個非線性策略輸出變動的硬保證。沒有證據可直接排定PPO、SAC、TD3優劣。

**語義前置。** 現行舊first-touch scorer過早終止與使用者允許擦碰後再有效底面接觸的需求不一致。新的算法比較須先凍結共同成功／事件／終止語義；不能一邊換算法、一邊放寬判準，再稱算法提升。既有RM27舊分數不重寫。這是方法比較的必要契約，不等於先強制完成PX4、感測或真機整合。

### 7．M2.0獨立平台接觸實驗：規格已定，原型執行無效／正式比較NOT_RUN

**核心問題。** 在同一平台、同一可辨識觀測、同一動作與底層動態下，哪種方法能從多種合理進場完成有效底面接觸，並在新條件／學到新技能後保留能力？這是獨立benchmark方法研究，結果不能直接升格為RM27／PX4資格。

**環境已定。** 使用獨立程序化有限矩形平台 `rm27_m2_flat_docking_surface_v1`：中心原點、半尺寸0.18×0.14m、厚度0.02m、無黏附、有限邊緣碰撞。平台尺寸是方法研究預先登記選擇，不是機體CAD或安全界線；車體仍沿用ASM2動力學只為隔離方法因素，因此結果不升格ASM2／PX4／真機資格。若日後加入磁吸／抓附／保持力／停留時間，另列新任務，不能與非黏附contact分母混算。全部首先是仿真，不操作真機。

**共同接口已定。** 22D輸入固定為平台座標質心位置3、平台座標速度3、相對平台四元數4、角速度3、上一筆已接受CTBR4、平台法線3、平台半尺寸2；排除teacher action、未來狀態、pending command、reference trajectory及影像。動作是同一normalized CTBR，rate ±2rad/s，collective沿現有hover解碼，全部經同一rate controller、allocator、motor lag及碰撞物理。actual motor／held target只作共同診斷，不進primary input；模型式控制不得直接指定pose。

**第一輪只比較三個方法身份。**

| 臂 | 學習／控制方式 | 公平比較要求 |
|---|---|---|
| A：BC／IL | 使用多進場recipe的具名教師資料學策略 | 保留全部教師查詢成本與失敗；資料按來源分割；測試全程學生控制 |
| B：Direct RL | 從同一共同策略架構的未訓練權重學習 | 與A用相同觀測／動作／環境與測試；不偷偷加teacher action／BC初始化；先選一種RL reference，PPO有現成實作可審，尚不宣告它優於SAC／TD3 |
| C：模型式控制 | 對當前狀態重新規劃的控制器 | 同一觀測、致動權限與期限；報求解失敗、超時、計算成本；固定tape只能另作可行示例，不能充當通用控制器 |

A與B先共享一個封存的encoder／記憶方案，以隔離更新方式；現有不帶Residual的GRU可作起始reference，但需補齊共同平台觀測，不能把49D ABI當新環境硬限制。MLP＋history與GRU的比較留作獨立配對，避免同時改資料、觀測、網路和算法後無法歸因。若為新環境選新網路，明標architecture candidate，不稱已找到RM27根因。

Residual保留兩種不同身份：現有Cubic只作RM27歷史離線對照；若要在新benchmark實測Residual，須另準備在該環境有能力的固定基底控制器、固定加法位置／動作界線，再以同一資料／預算比較增量學習。不能把RM27 checkpoint直接搬到不同幾何、輸入、底層就充當公平Residual臂。BC＋RL保留學習亦是後續獨立臂；首輪不把所有組合同時開跑。

**資料與評估已定。** 完整recipe是最小分割單位：train 15條（baseline加14條唯一單軸變化，nominal值去重），development 12條未見pairwise組合，一次性test 12條未見triple組合，另含±15°平台傾角。所有recipe由JSON固定軸與規則生成，標synthetic；相關descendant、時間切片、cold/warm變體不能跨split。測試開封後調參的候選退回development。方法共用逐例起點與physics seed，報每例成敗、source family、接觸時間、點速、對齊、其他接觸與飽和；零接觸、技術錯誤、教師失敗、硬失敗分開。

提案以3個training seeds作最小重複檢查，不宣稱統計充分；報每seed與配對差異，不將相關time steps當獨立試驗。測試案例數由預先選定的來源recipe清單決定，凍結前不編造成功率門檻或test分母。來源／幾何／速度範圍由所選平台與可達性資料決定；無資料的項目列待定，而非任意大範圍randomization。

**資源與停止已定。** 先做接口／成本pilot：每方法1 seed、2048控制決策、最多1,228,800物理步與900秒CPU wall；三方法合計3,686,400步／2,700秒，另600秒preflight。教師生成另有600秒／2,048 solver calls，失敗保留。只有pilot接口、契約、保存和成本通過，才可使用正式ceiling：每方法3 seeds、每seed8,192決策、4,915,200步／1,800秒；9組合計44,236,800步／16,200秒。這些是上限，不是自動訓練授權；來源不符、非有限、未註冊recipe、backend無效或預算到即停。

**採用／否決。** 看新來源完成能力和舊來源保留，而非loss／reward排名。development選定候選後一次性開test；test開封後再調參，該組自此改列development，重新建立未見test。若只有已教點進步、未見點不改善，不採納為通用能力；若表現相近但成本／推理／維護更小，可以保留較簡單方法；若共同物理／scorer不成立，先否決試驗有效性，不宣稱方法無效。精確非劣性界線與成功率目標需依用途／來源事前決定，本文不杜撰。

### 8．里程碑與實際交付狀態

| 新里程碑 | 完成條件 | 本輪狀態 |
|---|---|---|
| M1 Baseline & Method Reassessment | 凍結具名基線、查實資料與程式、回答四問、提出可反證方案 | **COMPLETE（離線重審）；原因的實驗隔離仍NOT_RUN** |
| M2 Independent Method Comparison | 完成平台資產／模型、共同觀測與事件契約、source split及成本freeze，再完成A/B/C公平對照 | **INVALID_EXECUTION／FORMAL_NOT_RUN**；本輪原型 runner 未通過環境／方法 conformance，所有 pilot 收據 scientific denominator=0，保留於 `.agents/runs/contact-m2a-20261203/` 與 `.agents/runs/contact-m2-methods-20261203/` 作失敗證據 |
| M3 Generalization & Retention | 已選候選在未見來源、技能擴充後舊集合、不同seed的配對結果 | **NOT_RUN**；held-out原則從M2即執行，不等M3才補 |
| M4 Single Policy Research | Contact與Recovery各自有來源證據後，獨立比較共同學習、蒸餾及保留 | **DEFERRED**；不要求Contact先服從現Actor架構 |

M2規格已結案；上一輪原型執行曾啟動但未通過環境／方法conformance，已停止並刪除其runner入口。所有收據標為INVALID_EXECUTION，不能當作算法負結果。下一個有效工作必須在同一執行入口內完成環境、接觸manifold、原始trace和方法實作的可採信驗證，再重新登記正式pilot；不另設文件或preflight里程碑。這些里程碑不授權跨5060執行、真機、發布或額外GPU資源。Recovery session可依它自己的有效授權推進，本輪沒有給它發消息或修改工作樹。

### 9．可追溯來源與本輪驗證

只讀重算入口：[audit.py](../runs/contact-method-reassessment-20261202/audit.py)；結果：[audit.json](../runs/contact-method-reassessment-20261202/audit.json)。本輪記錄42個實際讀取來源的hash，核四個Actor hash、15個被選程式與舊freeze的pin相符；原教師847、保留1671／修正200、擴充400分解及49D重複區塊均由NPZ／JSON重新核對；BC變化由保存診斷重算。0新physics、0訓練、0Actor forward、0GPU；不跑大量舊tests。這些檢查不是simulator或飛行能力重驗。

主要程式與證據位置如下，實際讀取SHA集合在audit.json。CONTACT＝同層`RM27_Agile_Flight_RL_Project_contact_teacher`，BC＝`..._normal_demonstration_init`，PPO＝`..._normal_initialized_ppo`。

| 問題 | 精確入口／保存資料 |
|---|---|
| 原BC來源與loss | BC `src/rm27_asm2/normal_demonstration_init.py::sequence_loss`；其study `demonstrations.json/.npz`、`reset-bank.json`、`freeze.json` |
| 修正BC權重／記憶／mask | CONTACT `contact_correction_bc.py::pack/sequence_loss/prepare/run`；study `dataset.json`、`demonstrations.npz`、`saved-review.json`、`scientific-review.json` |
| GRU／49D／CTBR | CONTACT `recurrent_full_task.py::actor_input/RecurrentHead/decode_action`、`native_full_task.py::native_observation45` |
| Compact／Cubic作用範圍 | CONTACT `contact_compact_residual.py::forward`、`contact_kernel_residual.py::forward`；M4 `learn.py::prepare/fit` |
| 支撐時間與48鄰點 | CONTACT `contact-m4-robustness-20261201/analysis.json`，新48配對與歷史anchors分開 |
| 最新資料及三候選 | CONTACT `contact-m4-teacher-20261202/{features.npz,learning-manifest.json,fit-completed.json,study.json,analysis.json}` |
| 實際PPO／reward | PPO `normal_initialized_ppo.py::initialize_learner`、`normal_contact_direct.py::direct_components`、`contact_training_objective.py::consume_training_transition`、`recurrent_value_clip.py::update`及`value_clip_experiment.py`；study `scientific-review-002048.json`、config／freeze |
| 直線／PX4限制 | 前輪`contact-trajectory-lineage-20261202/comparison.json`、PX4完成收據；本輪未重算航跡或新跑PX4 |

外部文獻僅沿下方固定版本的既有深讀，沒有在本輪重新下載或宣稱復現。SAR的觸發後鎖附與停止Actor、TrajPlanARPL的規劃終端、REFLEX的觸後恢復，均不能直接作本次非黏附完整接近技能的同任務成功率。下方歷史「恢復優先」及「指定首觸」敘述保留原日期，不是本輪Contact路線或新判準。

---

## 歷史文獻與整合結論（2026-11-22，保留原身份）

2026-11-22｜ASM2 機型，4090 RL 工作區。本文整合三份研究，原始碼結論沿用先前固定版本的靜態核查（`CONFIRMED/static`），外部實驗與本機試驗數字沿用論文及封存紀錄（`REPORTED`）。本次為文件彙整，新增模擬、訓練與真機複現均為 `NOT_RUN`。[TrajPlanARPL 源碼深讀](TRAJPLANARPL_SOURCE_REVIEW.md) · [四個候選與 REFLEX 深讀](CONTACT_RECOVERY_CANDIDATE_REVIEW.md) · [最新文獻核查](CONTACT_RECOVERY_LITERATURE_REVIEW.md)

## 一頁結論

**真機已經能有意接觸表面後繼續飛行，也能在完成接觸作業後主動脫開。** XPLORER 碰觸牆緣後抵達下一個航點，Elios 3 在探頭完成量測後主動脫離並恢復跟蹤。就三份報告核查的來源，尚缺同一組試驗，讓**同一策略從正常帶速入口自主對齊，以指定機腹部位完成合格首觸，再主動分離並持續穩定自由飛行**。對外陳述研究貢獻時，應完整寫出這些條件。「全球首次」仍需更廣的檢索支持。[XPLORER §V-D](https://arxiv.org/pdf/2305.17217v6) · [Elios 3 §III–IV](https://arxiv.org/pdf/2603.04642v1)

**我會把觸後恢復列在 RM27 下一個研究問題的首位。** 正常入口的四個策略檢查點各有 0/7 合格首觸，單看這組資料無從評價合格首觸之後的控制。把起點移到首觸前約 5 ms，初始策略與最終策略都變成 7/7 合格首觸，兩者仍都是 0/7 恢復。更有辨識力的差異在後段，初始策略七例均飛出許可空域，最終策略七例均出現機身受載。同一模型已有規劃控制完成全程、零機身受載的軌跡。這使「這些近板狀態下，策略與可行軌跡從哪裡開始分歧」成為比調整首觸容差更有根據的問題。[RM27 封存配對及模型對照](ASM2_NATIVE_FULL_TASK_PILOT.md)

## 哪些真機實驗最接近 RM27

| 研究 | 同一趟飛行實際完成了什麼 | 與 RM27 的差距 |
|---|---|---|
| **Elios 3 巡檢** | 從距目標約 1–2 m 對齊、慢速接近、以磁吸探頭量測，再由控制器命令脫開。釋放後約 **1 s** 恢復軌跡跟蹤。作者報告 **3 趟**自主巡檢。 | 對「主動分離」最有參考價值。接觸發生在探頭，採持續受力，首觸點法向速度未報告。[原文 §III–IV](https://arxiv.org/pdf/2603.04642v1) |
| **XPLORER／DART** | XPLORER 以機臂 **1.75 m/s** 接觸牆緣後飛到牆後航點。DART 展示在一趟飛行中先後觸碰兩面牆並續飛。 | 證明帶速接觸可以是計畫內的機動。兩者藉機臂承受接觸，XPLORER 的牆緣案例未報獨立成功率分母。[XPLORER §V-D](https://arxiv.org/pdf/2305.17217v6) · [DART §V](https://arxiv.org/pdf/2504.18780v1) |
| **Arza 等** | 接近窄開口的最後半公尺，平均前向速度 **2.07 m/s**。機臂接觸邊緣並折疊，穿越後由機載 NMPC 恢復。最大傾角 **94°**，**2.2 s** 內回到 **10°** 以下。 | 有從帶速飛行到觸後姿態恢復的連續紀錄。前向質心速度、機臂接觸及被動回彈各有明確物理意義。[原文 §III-B](https://arxiv.org/pdf/2611.09272v2) |
| **Hsiao 等／SLAP** | Hsiao 等用膠墊停附後主動剝離起飛，同一趟有兩次停附與起飛。SLAP 報告正常附著至少 10 s 為 **15/20**，另外人為弱化抓附後恢復懸停為 **2/2**。 | Hsiao 提供主動脫離的真機先例。SLAP 的恢復由滑落觸發，兩組試驗的分母應獨立引用。[Hsiao 等 Fig. 8](https://www.nature.com/articles/s44172-023-00087-y) · [SLAP §V-B](https://arxiv.org/html/2601.00238) |
| **Bredenbeck 等** | 觸覺護架提供碰後估測，Fig. 7 記錄 **5 次、2.3–3.7 m/s** 的真機恢復軌跡。Fig. 8 另展示碰撞後穩定、繞行及回到原航線。 | 能對照接觸後的估測和航線恢復。五次軌跡與回航展示屬不同實驗，系統使用動捕及地面控制。[原文 §6.2](https://mdpi-res.com/d_attachment/drones/drones-09-00758/article_deploy/drones-09-00758-v2.pdf) |

## 四個優先倉庫能回答的問題

| 候選與固定版本 | 源碼實際做到哪裡 | 對 RM27 的判讀 |
|---|---|---|
| **sar_simulation** · `37c025c` | 重置後注入帶速軌跡，SAC 選一次翻轉觸發時機與角加速度。觸發前每步獎勵為零，觸發後才評估時機、幾何、姿態及附著腳數。腳碰到表面後由 Gazebo 建立球接頭，後段由物理模型演進，首觸後逾時可結束回合。 | 適合參考「何時觸、哪個部件先觸、最後有幾隻腳附著」的事件記錄。該策略觸發後即退出控制，回合結束與主動飛離是不同事件。[環境與終止](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_projects/DeepRL/Envs/SAR_Sim_DeepRL.py#L412) · [附著機構](https://github.com/bhabas/sar_simulation/blob/37c025c331c510d7f5bf382a91c7305bd2e2c4eb/sar_gazebo/plugins/src/Sticky_Leg_Plugin.cpp#L25) |
| **safe_rl_agilicious** · `2a13f0f` | 前饋 PPO 讀取狀態及先前馬達命令，在自由飛行中回到位置目標。涵蓋高速、高角速及 180° 倒置情境。成功取決於回合長度和累積回報，課程用完預算也可進階。部署用的控制屏障函數（CBF）有鬆弛項，求解失敗會退回限幅後的策略命令。 | 可參考命令歷史與致動延遲。倒置案例的獨立成功率為未知，板邊恢復仍須量到實際離板與持續穩定。正式論文身份也待核實。[訓練與成功判定](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/train.py#L471) · [課程入口](https://github.com/esenoguzhan/safe_rl_agilicious/blob/2a13f0f8d3842f4e5851a89e5a245b89b4a279bd/scripts/run_curriculum.py#L384) |
| **RAYA** · `93f26c6` | 以有限時域的閉迴路結果估計恢復餘量，再調整 MPC 中跟蹤及恢復的權重。所查版本的 `K=1` 狀態約束落在當前已知的 `x0`。真機用預測位姿給內層 PID。 | 可借用的問題是「照目前控制方式繼續飛，還保有多少恢復餘量」。該分數與指定控制器和任務有關，尚無 RM27 的成功機率校準。論文的真機 **10/10** 指原任務完成次數。[原文](https://arxiv.org/abs/2609.21690v1) · [約束實作](https://github.com/RAYA-CONTROL/RAYA/blob/93f26c6dbbd0e12879705883af110722fc53d096/examples/quadrotor/main.cpp#L2031) |
| **TrajPlanARPL** · `0a5da58` | 初次規劃把終端速度、加速度寫入多項式 QP 的硬等式，透過加速度決定推力軸朝向。程式允許非零切向速度。公開的 `replan()` 在求解前執行 `setFullStop()`，覆寫先前的終端導數。 | 可作非 RL 進場對照，使用時須指明初次規劃或重規劃。現有證據不足以要求 RM27 把切向速度硬設為零。Mao 等的 *Robust Active Visual Perching* 正式刊於 **T-RO 2023**，真機以魔鬼氈附著為終點。[重規劃程式](https://github.com/arplaboratory/TrajPlanARPL/blob/0a5da582498e34377dd58550029d8fcc93c36e24/ros_traj_gen_utils/src/ros_replanner_utils.cpp#L304-L311) · [論文 DOI](https://doi.org/10.1109/TRO.2023.3238911) |

### REFLEX 為何值得優先讀

REFLEX 把訓練起點放在碰撞之後。作者從 **47 次真機碰撞**取得 **1,306 個觸後狀態**，每回合有 70% 機會自這批狀態取樣，其餘取合成狀態。訓練省略碰撞過程，由循環式 PPO 短暫穩定軟機架四旋翼，配合估測器重初始化，再交回 PX4。約 5 m/s 的真機試驗，整合系統 **19/22** 成功，原裝 PX4 **1/14**。真機成功須在撞後 10 s 內抵達退避點，由原飛控持有控制權並保持 1 s。實驗使用外部觸發與估測輔助，前次核查時未取得官方源碼及原始數據。[REFLEX §III–IV、Table I](https://arxiv.org/html/2610.15867v1)

**最值得帶回 RM27 的是失敗發生的時刻。** 這組高速試驗的三次失敗全發生在交回控制之後。短時間扶正、估測器提供可信狀態、接手後持續飛行，各自需要證據。RM27 已使用循環策略，REFLEX 的 19/22 只支持作者整套系統。對 RM27 更直接的啟發是把觀察延伸到離板後，尤其在日後接回導航時，明確記錄最後由誰控制、是否維持自由飛行。[REFLEX §IV-C](https://arxiv.org/html/2610.15867v1) · [RM27 恢復定義](SPEC.md)

## 哪些文獻數字可以引用

- **進場速度。** Gao 等的 **8.3 m/s** 是 SUV 車速，Mavic 3 峰值約 10 m/s，最後以魔鬼氈停靠。Ji 等把末端法向速度設為 **0.3 m/s**，並在實際求解中最小化切向速度，允許非零解。PerchRL 的磁吸斜板 Hard-I、Hard-II 真機各 **7/10**。這些工作各自有附著介面，引用速度時需注明量的是平台、質心，還是接觸點相對板面的運動。[Gao 等](https://arxiv.org/pdf/2312.11866v2) · [Ji 等](https://arxiv.org/pdf/2203.01061v2) · [PerchRL](https://arxiv.org/pdf/2606.03441v3)
- **停靠成功。** Kooi 與 Babuška 報告 **26/30 真機、28/30 模擬**。公開模擬以進入目標狀態範圍判成功，0.1 m 和 1.43° 分別描述位置與俯仰容差，未把物理首觸列為必要條件。Goldschmid 與 Ahmad 的真機 RL 結果是靜態 **96%（23 趟）**、平台 0.2 m/s **68%（25 趟）**、0.4 m/s **79%（28 趟）**。[Kooi 等，Table I](https://arxiv.org/pdf/2103.09043) · [Goldschmid 等，Table 11](https://link.springer.com/article/10.1007/s10514-024-10162-8#Tab11)
- **恢復起點。** Zhao 等由地面靜置姿態起飛，使用雙向推力，真機名義、風擾、附載各為 **10/10、8/10、8/10**，匿名程式連結在核查時回傳 HTTP 401。FlightNing 的 **23 s** 是狀態策略用 BPTT 的訓練時間，PPO 為獨立比較方法，真機手拋試驗以動捕生成視覺特徵。「SCOUT2026」仍缺可追溯的作者、題名或識別碼。[Zhao 等](https://arxiv.org/html/2606.16513v1) · [FlightNing §III–IV](https://arxiv.org/html/2410.15979v3) · [文獻核查範圍](CONTACT_RECOVERY_LITERATURE_REVIEW.md)

## 回到 RM27 的實際判定

| 封存評估 | 合格首觸 | 恢復與機身受載 | 能回答的問題 |
|---|---|---|---|
| 正常帶速入口，同七個起點，四個檢查點 | 各 **0/7** | 各 **0/7** 乾淨完成全程 | 可定位正常入口的首觸能力缺口。「已合格首觸之後」的條件恢復率在這組沒有分母。 |
| 晚起點，同七個物理狀態、循環記憶冷啟動 | 初始、最終策略各 **7/7** | 兩者恢復各 **0/7**。機身受載由 **0/7** 變 **7/7** | 首觸在重置後 **5.0–5.1 ms** 即發生。這組能比較觸後行為，自主對齊所需的進場段已經過去。 |
| 模型內的低法向速度規劃案例 | 合格 | 末尾穩定自由飛行，全程零機身受載 | 同一模型存在可行解。該例由規劃前段與後段控制器共同完成，只支持該初態與模型條件。 |

七個起點來自同一條名義軌跡及六個鄰近重規劃案例，彼此相關。另有隨機訓練期間 **843 回合中 326 次合格首觸、0 次恢復**，與上表固定策略、固定起點的評估採不同分母。[封存試驗、重置來源及逐例結果](ASM2_NATIVE_FULL_TASK_PILOT.md)

**合格首觸量的是機腹指定區域與板面的接觸。** 現行模擬的 **0.6 mm** 是觸點到註冊板平面的法向允差。**0.02–0.35 m/s** 是沿接觸法線的接近速度，計入機體旋轉造成的點速，切向上限為 **0.25 m/s**。**8°** 同時檢查機體推力軸、註冊板法線與局部接觸法線之間的三組夾角。落點正中與偏左 2 cm 的例子，在其餘條件合格時都算成功，正中品質較高。相鄰底殼接觸的容許部位、載荷與時間仍待界定。[接觸配置](../../configs/rm27_asm2_contact.json) · [SPEC §5](SPEC.md)

**恢復看的是末尾連續自由飛行。** 現行研究以最後連續 **0.5 s** 脫離幾何接觸與受載、傾角 ≤25°、機體角速率 ≤1 rad/s、質心速度 ≤1 m/s，且全程留在許可空域為準。試驗另報較嚴格的全程成功，要求合格首觸、恢復、全程零機身受載及通過完整時域等限制。這個末尾判據能確認已離板並穩定飛行。若要宣稱「策略主動分離」，還需從命令及接觸時間歷程辨識控制作用與被動回彈。競賽官方判定另依規則版本與模組校準，封存案例的官方得分為 `NOT_EVALUATED`。[SPEC §4.3、§5.5](SPEC.md) · [完整任務評估](ASM2_NATIVE_FULL_TASK_PILOT.md)

## 我的研究排序

1. **先用封存紀錄辨認觸後的第一個失敗事件。** 初始策略沒有機身受載，仍在七例全部越界。最終策略在相同起點合格首觸後，七例都出現機身受載。對照同初態可行軌跡時，應一起看首次離板、再次接觸、首次機身受載及飛出空域的先後，並保留實際馬達狀態、已執行命令、時序與循環記憶。現有結果可以定位失敗樣態，把原因歸於單一油門動作、獎勵或記憶仍是待驗假設。[封存事件分析](ASM2_NATIVE_FULL_TASK_PILOT.md)
2. **只有出現可重複的觸後恢復，才值得評估課程能否推回正常入口。** 先前已用七條相關軌跡、九個時點，共 **63 個重置狀態**。值得檢驗的新假設，是以同一批晚起點的「合格首觸且恢復」作為向更早起點推進的依據。最終仍由正常入口獨立評估全程，並另報晚起點結果。這是一項研究建議（`HYPOTHESIS`）。[既有課程與分母](ASM2_NATIVE_FULL_TASK_PILOT.md) · [反向課程原文](https://arxiv.org/abs/1707.05300v3)
3. **保留非 RL 規劃作為可行性對照。** 同入口、同致動限制、同空域和同一套判定下，規劃軌跡能幫助辨別「模型已有可行解」和「策略已學會重複完成」。TrajPlanARPL、RAYA 和 REFLEX 分別提供終端約束、恢復餘量及控制權交回的參考。若日後比較混合控制器，應公開哪一段由哪個控制器執行，讓同一策略全程控制的研究問題仍然可驗證。[TrajPlanARPL 深讀](TRAJPLANARPL_SOURCE_REVIEW.md) · [候選與 REFLEX 深讀](CONTACT_RECOVERY_CANDIDATE_REVIEW.md)


### M3.1：訓練量與網路瓶頸應先區分（2026-12-03，CONFIRMED）

同一Ver2非接觸hover／PPO／MLP／reward的40→200更新，開發47/64→63/64，新seed41/64→61/64，支持現有學習器仍有空間，不能由40updates不足立即推論需要GRU或history。所有觀測為仿真state，Critic原已有四個time欄；沒有新增asymmetry。這是恢復五個learner state後fresh env/RNG的單次續訓，不是完整runtime無縫恢復，也不是跨training seed結論。

但開發中途80/120updates曾32/64與1/64；fresh最後兩個原成功點失去資格。平均approx-KL小（本新增區間最大約.002295）仍可伴隨控制能力下降，不能以KL／loss代替閉環保留。前輪17失敗全為位置RMSE、1例兼peak；末端dev1/fresh3仍位置RMSE而非姿態／速度／高度失敗。這支持下一優先研究更新穩定與能力保留，沒有唯一證明reward、ValueNorm、同步reset或MLP結構是原因。源碼保持既有value-clipping／time-limit慣例，任何修正須另作單因子研究。精確資源、樣本與產物見同日M3.1 completed／comparison；不合併為Contact分母。
