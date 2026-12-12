# N1/R9 — Native Full-task Recurrent PPO Pilot

**2026-12-02 使用者重申／CONFIRMED：本contact session只驗接觸。** 從正常入口至獨立判定器確認合格接觸，即為本分項成功終點；不得再以合格後的body受載、越界、分離或恢復否決接觸成功。接觸幾何／對齊／實際受載等判準仍沿既有scorer，不因縮短任務而放寬，也不新增「精確中心重合」或停留時間數值。恢復線與未來同Actor完整整合另有分母。舊study的全尾段與clean數據保留歷史身份，不當本session必要成功條件。 本批保存112例的qualified與clean恰一致，重製接觸圖未改成功數；這種巧合不能支持把觸後條件混入接觸驗收。終止實作與驗證狀態以DESIGN／唯一PLAN為準。

**2026-12-02 America/New_York · 真偏離教師與修正持續性三臂比較（CONFIRMED）。** 兩個M4真學生支撐退出狀態（pitch .155s、lateral .160s）重新求解教師，原scorer2/2合格且至.700s body0/hard0；其成功只屬教師。各候選從原入口由單一Actor連續飛28例、三候選共84新航次，保留原評分及終止條件。表中成功均須首觸合格且全保存航次機身零受載。

| 候選 | 原成功入口保留 | 新教入口 | 其他未教鄰點 |
|---|---:|---:|---:|
| 歷史 M3（保存資料重算） | 16/16 | 0/2 | 0/6 |
| cubic-old-data | 16/16 | 0/2 | 1/6 |
| wendland-expanded-data | 16/16 | 2/2 | 0/6 |
| cubic-expanded-data | 16/16 | 2/2 | 1/6 |

原20例各為normal7/7、small7/7、large2/6；其餘4個large仍失敗。所選cubic-expanded-data的兩個未教點lateral_minus/m0d5_p0d0與pitch_plus/m0d5_p0d0相較M3新增body受載185／3筆solver接觸點紀錄，不是獨立事件數。未教成功僅pitch_plus/p0d0_p0d5，兩個cubic候選皆成功；新增示範幫到指定兩點，不能聲稱廣泛泛化或特殊協同。所選兩教點支撐100/120、100/120（M3 2/114、2/113），未教成功94/119（M3 8/111），新增body的lateral點36/101，故支撐持續不足以保證品質。三候選full-task各0/28，全部越界。

保存資料獨立核對112 Actor＋2教師scorer一致，28,326拍mean/hidden誤差0、初態exact；4必要行為測試PASS，兩圖已實看，84Actor＋2teacher回放DOM/JS PASS，browser pixels NOT_RUN。資料全部同一synthetic dev family，教師只驗至.700s，新Actor恢復／估測延遲／獨立導航／跨sim／真機未獲資格。保留局部研究候選及全部反例；artifact為contact_teacher樹 `.agents/runs/contact-m4-teacher-20261202/` 的analysis/scientific-review/completed、cases.csv與saved-flight-replay.html，精確預算及下一步只在唯一PLAN。

**2026-12-01 America/New_York · Contact M4凍結配對負結果。** 48新入口分別在pitch_plus與lateral_minus中心建立5×5耦合格點、排除2已知中心（各24新點），原基量.5mm/.005m/s/.05rad/s/1%mg、主scale6±.5/1與正交±.5/1，50ms物理前綴自然形成姿態/馬達，未覆寫reached state；同一完整snapshot各飛父與M3，總96。歷史中心只重建前綴exact、重用4舊flight，不混入新分母。

| 新入口組 | parent原首觸Q | M3原首觸Q | parent Q且body0 | M3 Q且body0 | M3最近鄰inner |
|---|---:|---:|---:|---:|---:|
| pitch_plus鄰域 | 1/24 | 2/24 | 0/24 | 0/24 | 0/8 |
| lateral_minus鄰域 | 0/24 | 0/24 | 0/24 | 0/24 | 0/8 |

M3兩Q為pitch offset(−1,+.5)與(−1,+1)，首觸.6358/.6346s、body-loaded73/27；後者父也Q/.6366s、body113。全96尾段越界/full-task0/96。Body-loaded cases parent21/48、M3 25/48；逐pair新增7、消除3。兩center事前inner8全clean＋零paired clean回歸規則不通過；兩臂clean皆0，不能以回歸0聲稱安全或泛化。

保存hidden診斷：歷史pitch中心觸前99/119拍支撐內，lateral101/121；新pitch各1–8拍（0.885–7.207%），lateral0–2拍（0–1.770%，18/24曾啟用）。典型neighbor於.150s短暫修正後大多distance/radius>1，回到父輸出；CONFIRMED是支撐短暫／缺失，INFERENCE為未形成持續偏離修正，尚非單因果消融或物理不可行證明。不盲目擴radius，原保留隔離要重新驗。M3模型未改，原已知點成果保留但不能升格為穩健接觸。

驗證：96新＋4歷史保存scorer/初態exact；24852控制點完整cold history重算mean/hidden差0；757manifest pins＋繼承runtime身份一致、2新CPUtests PASS、兩anchor前綴exact。50case回放DOM/JS及兩PNG目視PASS，browser pixels NOT_RUN。CPU1/0GPU/0learning/0新teacher，50preludes＋96flights共1214697物理步；帳本866.689551/1800s closed（含彙總字串TypeError失敗180s全額），process實測704.474698s；已保存telemetry的顯式分析完成只修status比較、重算exact，無補飛。產物在contact_teacher樹`.agents/runs/contact-m4-robustness-20261201/`。M4.1與局部量測完成，穩健性NOT_SUPPORTED，獨立導航M4.3因跨模型/CTBR與split條件BLOCKED；source原MJB已交付且3/3物理replay PASS，不能再以缺MJB解釋。本批不追加teacher/learning，下一需另訂真neighbor學生狀態的教師可靠標註與閉環修正比較。


**2026-12-01 · Contact M3達標，限原20-case開發集。** 新compact hidden-state residual Actor：normal7/7、small7/7、large2/6；pitch_plus .6432s、lateral_minus .6508s合格，14保留＋兩修正全程body0。其餘large四例OUTSIDE_REGISTERED_FOOTPRINT，body1027/1/33/20；全部20尾段FLIGHT_VOLUME_EXIT、safe full task0/20，新Actor獨立恢復未驗。原物理/CTBR/scorer/初態/49D觀測/128hidden/父權重保持，非teacher在eval接管，非PPO成功。每例初態、mean-action、連續hidden與每拍權重推論exact；20原scorer全欄重算exact。

BC32失敗後，受約束線性readout先保住7/7＋7/7但large0/6。兩global Gaussian residual候選最大保留誤差.004126/.004073超預登記.001，沒有Native；200個compact centers的局部修正支撐避開1711保留hidden，condition14.968/coeffnorm3.0316，保留MSE2.8976e−15、correction3.1373e−17、prefix增量exact0後才評完整20例。模型僅由當前循環hidden回饋，不讀case/time/reference/未來state；半徑由最近保留hidden距離的一半決定，是表徵margin而非物理包線。這是另一非參數readout架構候選；有限同族插值收益不能升格為heldout、完整DAgger或任意狀態泛化。

選定Actor SHA `409c6c91252d98eee515dc1ef5942156b486760eff1eb46eff1e8ade6179014f`，loader為contact_teacher樹contact_compact_residual.py。產物在`.agents/runs/contact-m3-goal-20261201/`：compact-residual/actor.pt、compact-evaluation20原始軌跡、qualification.json、completed.json、contact-m3.png、saved-flight-replay.html。新40完整Actor flights＋50-step SIGTERM smoke共474403physics步（final252816），CPU1/GPU0；帳本554.567437/7200秒closed，包含180秒失敗保留扣額；process實測377.584968秒，非同一指標。0PPO，沒有新teacher查詢。真SIGTERM在5ms邊界保存partial raw、不assess，mutable ledger與immutable evidence分離；4項現行必要tests及634基礎/新批pins PASS，PNG已看，回放20例雙視角DOM/JS PASS，browser pixels NOT_RUN。父新1024與所有失敗證據保留，餘額不自動啟新目標。


**2026-12-01 · Contact M3修正示範BC32 — SCIENTIFIC_NO_GO_RETAIN_PARENT。** 實際32updates/4.352686632training秒、CPU1/0GPU/0PPO。資料為1671個原正常/小擾動保留標籤＋200個早查詢成功教師觸前標籤，另40個真學生前綴時點只作GRU上下文；完整cold history每update重算。L=.5 retention normalized-CTBR MSE＋.5 correction MSE，source等權，fresh Adam3e−5（父BC3e−4的0.1研究選擇），Actor49D128GRU/critic/std/PPO/reward/physics/scorer不變。只原接觸能力保留後才可續128。

完成的matched normal nominal/distance−/distance＋：父3/3→candidate0/3，皆FORBIDDEN_AIRFRAME_FIRST_TOUCH，首觸.5467/.5464/.5470s、body loaded352/365/416；父首觸.5945/.5938/.5953s。三初態46D exact、mean-action/保存原scorer全欄exact。Nominal .35s高度相對父−8.398mm、.5s側向+9.202mm；首觸對板姿態誤差僅.7417°，接觸順序/位置/時序一起退化。保存資料最終MSE correction .01162049→.00685599、retention近零→.00118791；候選兩組parameter-gradient cosine−.96614，顯示此soft objective的局部取捨，不是兩能力共存不可能或單一根因證明。

工程/中斷如實分列：prepare第一次錯讀teacher metric_signed_contact key，0train/0physics修正；第一update後immutable writer被錯用於ledger，checkpoint/Adam/RNG已保存。凍結原source，在explicit execution coordinator修正mutable ledger生命週期，測重複更新/immutable拒覆寫，完整restore後只補31updates，1..32無重複。其後Docker events確認15:59:42.972 UTC signal15、exit143，發起者UNKNOWN；第4例已charge、raw未保存。故32評估為3complete/1interrupted/16NOT_RUN，small及large均未評，128 NOT_RUN。原ledger的eval秒0/open為stale，scientific-review.json作外部結案，不改寫歷史。

已知完整physics51092步，charged4case120000步；中斷步數UNKNOWN≤30000，不退額、不補飛，總實步只可給[51092,81092]界。容器start→die86.868938s是外部觀測，非精確eval wall。2CPU tests、ledger回歸、634/639pins與3scorer checks PASS；三例saved HTML DOM檢查及PNG實看，browser pixels NOT_RUN。BC32 artifact SHA15d3a11b5b804393c0271d0cd68a0b4d15f6e547b29d706d5d5e1d1a119685b7，不採用；父a5f6c706…afae6e0保持。新產物在contact_teacher樹`.agents/runs/n1-r9-normal-entry/v3-contact-correction-bc/`。下一保留約束/信賴域設計和SIGTERM控制邊界持久化仍需新實作與登記，沒有續訓此失敗批。

**2026-11-30 · Contact正常耦合入口與教師時機實驗結案（CONFIRMED）。** 固定recovery_goal_init1024 Actor a5f6c706…afae6e0、原MuJoCo3.12/100µs/200Hz、原scorer。50ms上游小脈衝自然形成聯合入口，cold Actor於absolute.050接手至原3s deadline；contact比較有效，不能視作與舊3秒恢復嚴格matched。第一級control+pitch±/lateral±/mixed±7/7 Q/body0；factor6六變體0/6，五OUTSIDE_REGISTERED_FOOTPRINT，pitch_plus FORBIDDEN_AIRFRAME_FIRST_TOUCH。兩級數值分別位置.5/3mm、速度.005/.03m/s、pulse.05/.3rad/s、1/6%mg，均研究probe；不是導航誤差或物理校準。所有tail仍越界、沒有完整任務能力提升。control首觸Actor elapsed.5945s與歷史nominal一致，前5900物理狀態maxdiff2.354e−14。

選pitch_plus與lateral_minus的真學生46D/actual及held motors/previousCTBR/絕對時間查詢，保存其真Actor GRU前綴。新增24係數全T/p/q/r教師為architecture candidate；末端匹配尺度沿原版，獨立非負約束residual保持。每query351free（含constructor/parity/finite-difference），原CTBR clipping保持；各6係數T修正±.25mg、rate±.5rad/s。目標是原成功teacher600ms狀態加50ms epoch，並詳細驗證到absolute.700s。每次先重放原學生2controls，四組state/motors exact；保存free對詳細Native所有觸前控制點亦exact。

| 同一學生來源 | query absolute.350s | query absolute.150s | 早查詢切速最大／法向範圍 |
|---|---|---|---|
| pitch_plus | .5998s CONTACT_POINT_SPEED，切速.28247m/s | .6432s QUALIFIED，body0/hard0 | .11298／.03948–.03979m/s |
| lateral_minus | .6182s OUTSIDE_REGISTERED_FOOTPRINT，across−59.11mm | .6508s QUALIFIED，body0/hard0 | .10706／.02334–.02346m/s |

原切速門檻.25m/s、across±50mm未變。四查詢均到free cap，早查詢最佳terminal位置誤差.853/2.305mm、晚查詢15.797/24.025mm。結果支持較早時機下此方法局部可行，不證普遍查詢能力/晚狀態無解/最優或收斂。兩點早查詢可作具名修正示範，晚點拒絕；Actor新增成功0（未訓），教師2/2不能與Actor7/7合併。教師tail只觀測至.700s，不驗恢復。

13Actor flights171538步、1404free calls5584404步、4詳細教師suffix18000步，合5773942記錄步；各批wall118.245/65.514/46.041/53.170秒，共282.970秒；CPU1/0GPU/0BC/PPO，全部closed。第一級control與pitch_minus各完成後發生JSON摘要/console export錯誤；raw及ledger保留，兩個明示continuation只完成未跑案例，無重飛/退額。4必要CPU tests PASS、17保存原scorer重算exact、496/498/520/530pins一致；PNG實看、三HTML全17case DOM切換/末幀通過，pixels NOT_RUN。產物位於contact_teacher候選樹`.agents/runs/n1-r9-normal-entry/v3-contact-entry-expansion/`。下一採用兩個合格修正示範的有界BC/父能力保留比較，尚未prepare/train；不宣稱已實作DAgger、完整入口包線或同Actor連續恢復。

**2026-11-30 · 新接觸線教師查詢證據（非新Actor成功）。** 接續最後handoff後，在隔離contact_teacher樹從真學生46D/馬達/前命令/時鐘重求解，保存真GRU前綴。BC2048 speed_plus tick5500→6044首次QUALIFIED，後綴至6500 body0/hard0（局部教師1/1）；tick6000→7000無觸。PPO2048 nominal tick3100的初求解無合法free候選；定位signed residual+1000的抵銷缺陷，單因素改為獨立非負約束residual後，free可留空域但詳細模型tick5388 CONTACT_POINT_SPEED、body-loaded233，仍不得作標籤。兩個舊失敗航次/三個查詢狀態，PPO重求解不是新來源；無連續範圍或新入口泛化聲明。保留原solver與所有負例；修正未回寫凍結歷史程式。這個12D collective/pitch末端匹配器只證局部可用，尚缺任意3D偏離與途中接觸約束。4CPU tests、3/3保存Native scorer重算exact；本接觸輪634free calls＋3Native後綴5400步、0Actor更新，三批closed。原新1024正常7/7與cold恢復2/3保持分項，未重飛。原始資料/回放、跨線完整state交換與下一步見唯一PLAN §0及根handoff。

**最終收尾（2026-11-30）：** 使用者暫停，所有本session研究進程已退出，Goal未完成。recovery_goal_init 0/128/512/1024端點正常Q依次6/0/7/7（分母7），獨立R依次0/0/1/2（分母3）；1024更新305.496584秒、33新Native、0PPO已closed，保留Actor a5f6c706…afae6e0。原正常3s評估仍full0/7，cold分項不得拼成全程；warm-continuous未prepare/run。347pins/8必要tests與七正常首觸saved重算通過；額外恢復重算因更嚴的整段零接觸斷言未完成，不改原判定。最終停止與兩線接續依根handoff／唯一PLAN；以下啟動狀態為歷史。

**2026-11-30當前：保留BC2048正常接觸6/7；接續PPO2048已退化至0/7並停止，不resume。** 14完成探索無Q，mean七例均body受載；更新approxKL .137638，不能單獨定因探索或更新。新recovery_goal_init以同Actor、明示retreat goal、719自身接觸前段＋1389既有PD後綴訓練；父模型新goal基線三例全越界，獨立恢復0/3，0端點正常7直接引用。8必要tests與獨立review通過，正式128 BC更新38.255510秒完成，root正在評7正常＋3恢復。原scorer/physics/CTBR與3s截止不改；保留正常6/7且新增獨立恢復才採用，warm連續全程尚未驗。下方PPO「啟動」等文字保留當時歷史，真排程只見唯一PLAN §0。

**2026-11-30最新：BC正常入口Q0→5→6/7，PPO接續實際啟動。** 用847個具名planner前段標籤、完整121步GRU歷史初始化後，BC128全指定底面觸板但切速超標，512五Q，2048六Q（speed_plus無觸超速）；所有body0、R/full0。原七t0入口無中途代飛，128全部1679自身觀測及GRU鏈只讀exact，非teacher forcing。BC2048/156.482秒/21Native已完整closed、229pins不變；選actor SHA172ae361…cc7dda33。此為同族開發初始化成果，原witness7/7仍較強，不冒稱RL貢獻。normal_initialized_ppo已實作6tests與獨立review，真2048pilot啟動；只移Actor，auxfresh，維持原normal-direct學習問題與scorer，以父6/7作PPO0保存參照，新28評估上限。真進度與下一動作依唯一PLAN。


**2026-11-30正常直接成本候選已停止：** normal-contact-direct-v1實際32768拍／768.322訓練秒，0abandoned；353完成探索全body-first，2048與32768固定正常Q/R/full各0/7。32k nominal觸前速1.546823m/s、對板誤差25.380987°，原未訓1.635961m/s與27.441111°；有小變化但未形成受控制動與轉姿。七例4越界／1allocation／2完整3s仍無恢復；原scorer維持。前8回合回饋/截尾離線核對exact，不能說reward沒生效。32k CP6ee6ce5ba626e0057fbe68718241e4ebce084e43bb40c0416498e1385006cb70，14新mean＋7初始引用；原freeze/raw/decision保留，65/98k NOT_RUN，不resume。下一具名planner示範初始化在normal_demonstration_init樹實作中：七條正常前綴各121真時序命令，當前49D逐bit相容，不取PD尾巴，不拿BC loss當飛行能力。計畫與執行仍只維護唯一PLAN。


**2026-11-30最新判斷：固定來源命令已能完成5/7近端接觸，原Actor6/7的能力意義下修。** 新15Native包含nominal原tape重現1例（全部物理raw/命令/原判exact）、保持predecessor7例得5Q、保持首Actor命令7例得0Q。原Actor7例保存引用；相對hold唯一新增合格為nominal，其hold因接觸點速拒絕。合計91616步/87.399秒/0PPO已結清。這證明五例不需Actor後續修正即可合格，不證零控制或一般閉迴路無價值；reset已替政策完成大部分接近/轉姿，正常入口仍0/7。此前6/7不能用作主研究線有效的證據。root據此停止noise292864與gamma94208、完整batch零遺失，兩容器exit0，原pending端點NOT_RUN不改判FAIL。方法未採用、所有歷史證據保留；不再以加測或加訓替代前段學習設計。下方為當時階段發現，最新執行僅見唯一PLAN。


**2026-11-30增量與能力限制：noise196608近端mean6/7、frontier同量0/7；正常仍0/7。** 源.45快照nominal已前移world X .67005m，速1.6379→.92832m/s，傾角0→26.2176°，不是Actor飛出的前綴，也不是淨空距離。六Q只再移COM約.075m、28–31完整控制拍後接觸；全body受載0（有signed輕擦），之後全越界、R/full均0。原contact收據固定runtime獨立重算七例全欄exact，55pins核對；原.45三端點21新+21重用均結案。6/7僅準備好狀態的末段接觸，不支持閉迴路修正必要性、正常入口或泛化。保留196k候選，原final393216另有前瞻7新/7保存參照的時間保留檢查，入口已review完成，尚未執行。

contact-v2目前approach disabled：觸前每拍living−.001、effort−.001 mean(tanh(raw)^2)，首次Q+4、拒觸−4、失敗末端−4且hard額外−8；Q終止拍body初次受載品質cost−1，其他時刻body成本沿原值。成功訓練在該控制拍截止，後續恢復不給這筆成功信用。稀疏回饋不是不可能有效，但正常入口無成功且沒有連接證據，不能把調σ或γ視為方案已正確。最新質疑以同快照固定前命令/首Actor命令對照檢驗，先驗原tape能在既有loop逐值重現；具體執行只在唯一PLAN登記。

gamma1/λ.94525已從共同父全learning state啟訓，54必要tests及pilot通過，32k正常0/7、lateQ7/7/R0、.45新7亦0/7超速；7對照保存引用。初始settings有意遷移、其餘net/Adam/norm/RNG exact。root漏掉預定10240匹配重啟，已如實記lifecycle差異，不聲稱嚴格單因子消融。後續按原98/196k review，不加時，不用工程PASS代替能力。

**2026-11-30新能力邊界：已驗真Actor接觸留下的三切點在固定PD下可恢復，現有cold Actor尚不會。** post_contact/v3-post-contact真Native共6例/1model/92000步/60.0075秒/0PPO已closed，source為frontier98k speed_minus，ticks6350/6850/7350，原3s截止。PD3/3末尾穩定窗2.0352/2.0075/1.9749秒；cold mean Actor0/3，在絕對1.4196/1.4420/1.4484秒越界。六段suffix都無signed/loaded/body或飽和；完整原始資料、真prefix接合與原recovery重算exact，末尾.5秒另驗完全在suffix。這是不同高階目標下的單航次三切點可行性，不是RL泛化或同Actor連續全程。原warm後綴僅引用，未作教師、PD部署切換或新多政策架構。

新增可用來源/接合函式與既有tests、6例harness和saved-only回放，90pins未改、code.diff可套用。回放`post-contact-replay.html`六suffix、`post-contact-curves.png`與`post-contact-cad-comparison.png`已保存且看圖；Node六case切換/末點/canvas呼叫通過，實瀏覽器pixels未測。工程一致性與飛行證據分開；原cold GRU獨立恢復尚未PASS。

**frontier196k已No-Go。** normalQ/R/full0/7，lateQ7/7/R0/full0且body7/7；.45 candidate/matched皆0/7，candidate無觸越界，最後14例130560步/86.296秒已closed。正常41827trained拍0/181，.45 69212拍256/557Q，98k單一固定mean正例未保留。精確runner TERM於204800完整停止、6360.526秒、0abandoned、252pins exact，decision禁止resume；保留98k正例，否決此批續訓，不推論所有reset方法無效。

**noise98k仍無新固定能力。** normal0/7、lateQ7/7但R/full0，.45新7全無觸超速，重用frontier98k對照1/7；新增66662步/57.259秒。sigma達.25，探索149/283Q且最後32k44/86並未崩潰，但不能代替mean行為。按原登記續第二review。下一非默認γ1／λ.94525設定正在隔離實作：真trace顯示同終端−12因延後失敗被折成較小成本，保持γλ而改return/bootstrap來檢驗此機制；數值屬預登記研究設定，非已證最佳。實際進度與去留只在唯一PLAN §0。


**2026-11-30增量：noise32k無新固定能力；真Actor觸後來源接合完成。** noise CP32k正常Q/R/full0/7，lateQ7/7、R/full0/7；.45新7例全部無觸超速，同端點frontier原7例亦0Q，直接引用不重飛。新77592物理步/57.178秒/0PPO，ledger closed；.45探索37/85Q（22曾body受載）、normal0/28，只是訓練行為，依登記續98k。首次projection在6144更新後，20480後四維全受cap限制；32768上限.816667，不能把projection KL與PPO approxKL相加宣稱總KL。

post_contact隔離樹新增專用Actor-source admission與authentic-prefix接合，保持舊witness gate/scorer。frontier98k speed_minus的6350/6850/7350 ticks是完整無觸控制邊界，真46D/actuator/predecessor/剩餘時限保留；三原suffix逐值重接exact且原recovery字典exact，仍FAIL/AIRSPACE_EXIT、最長穩定.0084秒。23 targeted tests PASS/3.810秒，獨立review無阻擋，0模型/物理/訓練；一次擴跑舊manifest測試遇跨樹symlink path error，未改規則，不藏為全套PASS。獨立suffix驗收仍NOT_EVALUATED，需真Native完整deadline/no hard stop及末窗全落新suffix，不能把只算recovery_metrics當通過。後續六例具體對照由唯一PLAN預登記，暫未執行。


**2026-11-30增量：frontier98k新.45固定mean1/7，暫保留、不升格。** 對照與原父同起點皆0/7。speed_minus經35完整控制拍後在.1771s合格首觸，.1800s末觸後無再觸至.9435s越界；最長穩定窗僅.0084s，R/full FAIL。normal仍0/7；.45探索89/260Q。14配對130078步/99.802秒已closed，需196608再現才能支持連續端點收益。noise上限退火四檔差分與33測試已完成，初始14exact、2048pilot58.398秒通過、10240完整匹配pause/resume，256pins不改；本段只是工程及啟訓證據，不是noise能力收益。當前作業/續接命令依唯一PLAN §0。

**2026-11-30增量：GAE跨chunk候選第二review無新增能力，停止；同權重隨機接觸與mean分開。** +196608正常0/7、晚Q7/7/R0/7且body7/7，中段三例兩臂0Q，.5僅保留父能力。兩次review合正常63007已訓拍0/248，故否決本候選；204800拍完整邊界停止、0遺失、251pins exact。不是GAE普遍無效或全局收斂證明。frontier +32768原mean七例0Q，新同checkpoint兩種子×七例有1Q、13無觸；唯一Q經25完整控制週期後觸板、其後.9355秒無再觸但最長穩定窗.118秒，恢復未過。1/14為共享兩seed的相關開發診斷，非可靠成功率。正例reward/GAE有正訊號，raw std仍約1且無entropy bonus；下一探索上限退火為可否證假設，不改正式mean/scorer。產物位於相應GAE/frontier樹既有output、HTML含新增14採樣；精確進度與下一動作僅見唯一PLAN。

**2026-11-30本輪驗證：** GAE+98304 normal0/7且預登記三個中段兩臂皆0/3；.5只有保留父能力，未有恢復。另帳8例72623步48.045秒，繼續第二review。固定frontier-reset已實作及39測試PASS、252來源freeze、初始14mean exact；2048pilot57.341秒後續訓。10240前.45探索8/24Q、23–27控制拍，不能當mean成功；未知TERM使作業在10240完整存檔exit0，來源/成本有效後按同預算resume。實際改動為full_task_resets、value_clip_experiment、既有測試、新config/exec launcher，物理/門檻不變；code.diff/preflight/replay與當前執行由唯一PLAN定位。

**2026-11-30增量：同設定續訓兩個科學review仍無正常接觸，停止單純加時。** +196608 normal Q/R/full0/7、lateQ7/7且R/full0/7，兩組body0；正常兩區間共64333已訓決策、0/288完成探索，超父33370決策。證據支持否決這次延長，不證PPO不可能。wrapper TERM未正常收尾：ledger200239 consumed／198656 trained、1583未訓，exit143；科學端點與249來源完整，原帳本保留，外部decision記真實中斷。GAE+32768同樣無新增能力，仍依登記續跑。固定reset分布下一候選將.575/.595的54/120移至.45，避免把幾乎自動接觸當學習進展；變更、預算、停止方式維護在唯一PLAN §0。



2026-11-30更新：collection已以98,304／70結案，無normal mean接觸。獨立同設定續訓已啟動，+32,768仍normal Q/R/full0/7、lateQ7/7且R/full0/7。八例父final／子+32k中段配對證實.3/.4三起點均無touch，.5 nominal皆Q但R/full失敗；最長無接觸1.1595/1.3428秒與最長穩定窗0並存，故離板不足以代表恢復。.5受載和allocation終止發生於再接觸後，未以raw動作未達rail推論分配一定可行。80,708步／56.928秒／0PPO，完整raw與保存回放在contact_continuation樹的v3-contact-continuation/contact-frontier-probe。四組是post-hoc同族development，不是新泛化資格。Native bulk warning工程等價與1.658x/1.304x兩例收益保留；未用工程改善代替飛行能力。最新執行與下一研究只在唯一PLAN §0維護。

同一父final的新增七例.45s診斷全未觸超速：先減速近零再反向加速，耗35,824步／43.371秒／0PPO。已有局部.5 Q不能外推到.45或正常入口。另已核對信用分配：200Hz gamma=.995/lambda=.95，直接TD殘差半衰期61.55ms，每64拍另算GAE；同一2048採樣批的晚期接觸不直接跨chunk傳回，前段仍有bootstrap。這支持單獨試跨chunk GAE，尚非失敗根因或能力收益證據。

### 2026-11-30 · Collection32,768仍無新增能力；AR1已實際啟動

collection已完成32,768拍固定評估，累計42/70。normal Q/R/full0/7，body7/7，皆ALLOCATION_SATURATION；nominal .4550s。lateQ7/7、R/full0/7、body0，皆越界，nominal .6248s。已看CAD逐格、軌跡/速度/傾角與同2,048決策窗口曲線。normal接近時只有小角度轉姿、碰後才迅速減速；late回正一些但仍外飛加速，非穩定恢復。新CP32,768的同CP0輸入診斷兩套7例皆0%極端update gate、RMS cap皆不啟用，保存mean重建max誤差<6e−8；正常相鄰觀測tanh輸出差RMS中位.00608，late.00109。**這否定「此端點只要解除GRU飽和就能解決」的前提；狀態反應存在仍未學會任務。** 原collection同作業續至65,536/98,304，212來源不改。

AR1候選248-input prepare完成，34項回歸及追加ledger三計數targeted檢查通過，獨立審查沒有阻擋接線問題。已於UTC `2026-11-29T21:39:04.092854052Z`啟動`rm27-v3-correlated-exploration`，init host PID287069、host exec session33377，當前初始14評估；勿重啟/重做prepare。工作樹`RM27_Agile_Flight_RL_Project_correlated_exploration`，原collection仍`rm27-v3-collection-batch`（PID283383）。兩個單CPU作業由主Agent統一排程。AR1首2,048成本pilot與實際likelihood check尚待完成；工程PASS不記飛行PASS。啟動命令`bash run_asm2_correlated_exploration.sh run`，停止用`docker kill --signal=TERM rm27-v3-correlated-exploration`後等2048邊界存檔；只對已記graceful stop、身份/成本有效及無interruption的作業使用`run --resume`，續跑是新物理reset，不冒稱中斷前原航次連續。

以下為依各端點保存的歷史記錄；當前作業以唯一PLAN §0與以上最新段落為準。

**接觸候選CP65,536已完成。** 累計56/70固定mean：normal Q/R/full0/7，七例均NO_SIGNED_TOUCH後PRECONTACT_SPEED_LIMIT；lateQ7/7、恢復/full0/7、七例越界，兩組body0。nominal normal .2334s上升／加速即超速；late .6502s上升外飛加速而越界。已看CAD逐格、軌跡／速度／傾角，沒有可控制動或恢復；不可把前端點下沉當固定根因。其own-input update gate約91.3%在極端、hidden centered RMS約.011／.010，仍不能以較少飽和當能力改善。舊scorer未變，所有65,536正常均未有任何signed touch，這不是body先擦規則造成的拒絕。沿原預算續至98,304；其後執行已登記8航次中段配對，再作去留與啟動已準備collection-batch的決定。


**接觸候選CP32,768已完成。** 原完整mean評估normal Q/R/full0/7，七例NO_SIGNED_TOUCH後FLIGHT_VOLUME_EXIT；lateQ7/7、R/full0/7、全越界，兩組body0。normal nominal .4435s未觸即下沉越界，late .5093s下沉外飛；已看CAD逐格、軌跡／速度／傾角及學習曲線。同期mixed正常也是0/7，但上升超速；不同失敗動作不是改善。contact normal／late平均CTBR約[1.204N,.806,−1.547,−1.859rad/s]，仍幾乎相同。相同CP0保存輸入以及各自真飛行保存輸入的offline Actor重建均通過mean對照；contact32,768 update gate約96%在<.01或>.99，兩端分別是寫入／保持，不能說全部記憶凍結。此為前向診斷，不是飛行或因果證明。原作業續至65,536／98,304，178inputs不動。

**下一候選僅實作準備：v3-collection-batch。** 已建獨立樹`RM27_Agile_Flight_RL_Project_collection_batch`／`codex/collection-batch`，共同WIP身份`.agents/collection-batch-base.json`。假設是每64個高度相關樣本立即四次更新，可能令表徵／動作過早收斂；改為同權重及ValueNorm收32×64真序列，再全2048 token正規化advantage，每epoch8個4-sequence minibatch、四epochs。保留每段完整真prefix、64拍GAE/bootstrap、49D/128GRU、接觸目標、mixed reset、physics及scorer。每2048拍Actor/critic Adam步128→32，behavior refresh32→1，每token仍看4次；這是更新安排整體介入，非單因子因果消融。ValueNorm先保存collection anchors，再按32段時間序逐段更新return統計，共同末統計轉targets，避免把β記憶長度無意拉長32倍。

入口`run_asm2_collection_batch.sh`與config已寫，learner/tests由子Agent在此隔離樹實作；當前prepare／train均NOT_RUN，先結案當前試驗及已登記8航次中段配對，再選擇啟動。預計同2,048pilot→98,304拍／10,800秒、五端點70完整mean，成本與Adam步數另列。必要驗證為單段退化等價、不同prefix不混、globaladv範圍、ValueNorm順序、stale collection在任何mutation前拒絕、profile restore身份。正常入口在後兩端點與可控制中段才支持能力；只減少飽和／loss或增加5ms接觸不採用為能力方案。完成後仍需恢復、連接與完整gate；若無進展繼續distinct hypothesis，不結束Goal。


**19,968拍與保存輸入機制診斷。** 同拍數新／mixed探索完成355／171回合，Q172／77，但正常0/57／0/34，.2/.3/.4新0/95；增加的Q仍留在晚起點。新.5 Q12/22，其中8例已確定body使舊clean-full FAIL，另4例尾段未觀測。不可用總Q分母宣稱能力。保存CP0 normal／late相同49D序列作checkpoint離線forward（保留CP0前筆命令，非閉迴路航次），初始mean重建與手算GRU gate對實際Cell皆close PASS。mixed32,768及final的update gate全部落在<.01或>.99；candidate tanh飽和約82%／78%，final normal hidden centered RMS4.49e−5。contact2,048仍有明顯狀態反應，不能概括所有checkpoint或宣稱飽和是學習失敗根因。產物沿用baseline-return-diagnostic.json（兩個新鍵）及activation_probe.py；0新增物理或訓練。下一固定端點沿原32,768／65,536／98,304，並檢驗相同輸入下表徵是否持續變化。


2026-11-20 UTC · `N1-R9-native-full-task-PPO-pilot-v1` · PLAN §34.24

**接觸候選pilot已完成並續訓。** 初始learner／shared sampler與14個CP0全程精確相同；首採樣回合23個物理／命令array欄位在共同前綴exact，正式Q才terminal/nextV0。2,048拍103.632秒，外推4,974.359秒，成本及有限更新通過，同作業續至原98,304上限。CP2,048 normal Q/R/full0/7、七例body-first受載，6越界＋1allocation；late Q7/7、R/full0/7、body0、皆越界。已看CAD逐格、曲線及逐例，normal nominal1.2926s失敗、late.5525s。29完成探索回合15Q，.5 Q4/4但不是固定mean能力；兩個Q+body真實終點reward約2.989／2.977，確認品質項−1生效，恢復未觀測不列失敗分母。

**CP2,048後續接觸檢查（保存資料，非新驗收）。** 為避免舊first-body拒絕掩蓋新需求允許的後續接觸，重建新／mixed兩臂normal共14例原判，14/14完整字典exact。只忽略body、仍採第一次底片manifold與所有舊gates的shadow，新候選0/7（均FORBIDDEN_TARGET_FIRST_TOUCH），mixed0/7（底片NO_SIGNED_TOUCH）；兩臂指定底片全程與已登錄有效目標的signed／受載均0。新nominal機身.5045s、底片.5048s受載，26個solver點列全為contact_rear對surface35389；橫向−110.8..−109.0mm超出工程區±50mm。模型缺STEP組件名，不能擅稱邊框或支架，也不是官方判定。結果與來源hash寫入現有baseline-return-diagnostic.json，0新推理／物理／PPO。

**最新增量：mixed結案，contact objective啟動。** mixed 98,304拍／70評估／4,051.867秒，0abandoned／中斷，144pins未變。Final正常Q/R/full0/7、七例觸前超傾；lateQ7/7、R/full0/7、七例越界且body0。984完成探索回合385Q、0恢復／full，normal155回合Q0；末一未完不列失敗。decision為NO_CAPABILITY_PROMOTION。Final normal .5074s、late .5042s，較低collective後轉為下沉，不能以中途向上失敗概括。contact objective已在mixed退出後啟動，精確作業與pilot狀態見唯一PLAN。

**2026-11-30 最新結果。** `v3-value-clip` 完成98,304決策、1,536更新、70評估，0 abandoned／技術中斷。正常final0/7首觸／恢復／完整，7/7觸前超速；late7/7首觸、0/7恢復／完整，7/7受載與越界。65,536與98,304兩端點無正常能力改善，不採用為能力baseline。111個原freeze inputs保持；final checkpoint `4a942c3ae1636192671f1849b951dab7e0c155e12a21a6ed6585abc3fc208eef`。修正首步裁切問題本身不能教會任務。

獨立8航次的中段CP0/final診斷完成：nominal source_time .2/.3/.4/.5 的原合格為0/0/0/1→0/0/0/0，恢復皆0。CP0 .5有14拍accepted控制，final12拍後CONTACT_POINT_SPEED，未習得可重複中段技能。全原始記錄與首次否決在 `v3-value-clip/intermediate-probe/`，原HTML亦含這8例。針對11/25已確認body先擦後有效patch的新語義，另做first-designated shadow：只忽略body先後、保留全部舊patch gates，8個原判精確重建；shadow仍只有CP0 .5合格，後續patch受載未自動成有效接觸。.3/.4的點速度／範圍仍未過，landing未分類，同tick順序未知；不是正式新驗收。

`v3-reset-interleaving` 已在隔離工作樹實際訓練。同updater、reward、physics、scorer，只改三名義stage等權混合reset；初始learner／sampler與CP0十四例exact，9項回歸PASS，2,048拍110.207秒成本pilot通過。32,768固定評估normal仍0/7 Q／R／full且全觸前超速；late Q7/7、R/full0/7、全越界，兩組body皆0。mixed正常nominal .5356s失敗、fixed .4445s，延後失敗不能算學會。逐格圖顯示前者爬升與回轉、晚起點則持續外飛加速，未穩住。原兩後端點仍在同一作業執行；最新活性／命令見唯一PLAN §0。

**65,536固定評估已完成。** 累計56/70 mean evaluations。mixed normal Q/R/full仍0/7，七例都在觸前超傾（nominal .5124s）；同端點fixed正常七例觸前超速（nominal .2049s）。兩臂late Q7/7、R/full0/7、body0/7、皆越界，mixed nominal .4730s、fixed .6330s。已看最新CAD逐格、軌跡／速度／傾角圖；mixed正常上升回轉、晚起點外飛加速且傾角超80°，沒有穩定恢復。按原批次續至98,304，沒有升格能力baseline。

**小批次與接觸回報的機制檢查（保存資料／原碼，不是新能力）。** 固定SimpleFlight預設Track+MAPPO是8192world×64拍、16minibatches×4epochs；本地1world×64拍實際每epoch僅一序列欄minibatch，且5ms週期讓相同γ=.995／λ=.95的GAE時間尺度減半。這些差異不直接證明根因。同前22,528拍fixed／mixed的sampled approx-KL P99為.118／.006，固定四epochs仍可因reset顯著改變KL尾端。mixed前16,384拍實際練到t0 2,849拍、27完成回合卻Q0；沒有normal正例不能以PPO loss改善聲稱技能。

下一個接觸子目標候選已在另一工作樹完成實作、16項測試與178個來源凍結，尚未啟訓。保存的兩個.5s起點探索Q例，在合格同控制區間的body−4抵消Q+4，後段再約−12.17；單純截尾仍未給這兩例正回饋。候選擬在正式Q後於控制區間末結束訓練、同拍body品質項−4→−1，保留原硬失敗與物理資料；固定mean評估仍完整原時限。這是整體訓練子目標假設，改變尾段回報及實際reset曝光，非單係數因果消融。先擦後有效接觸尚未被原first-Q學習標籤涵蓋；其拒絕不能當新需求FAIL。提前結束的恢復／全程記未觀測。具體設計、預算與停止條件維護在唯一PLAN，原始反事實回報算術在候選 `baseline-return-diagnostic.json`，0新physics／PPO。


**政策初始化的來源界限（只讀核對，未選新訓練）。** Ver2 Track的45D是十個50ms間隔前視位置，只有固定目標時才等同目前的當下goal重複十次；Fixed A與完整任務前45D語義一致。兩個舊Actor都是256維trunk直出四動作，新49D/128-GRU另有128瓶頸、GRU與head，因此只搬相同shape前段權重不能宣稱保留技能；舊critic／Adam／ValueNorm也不可直接當同任務續訓。`terminal_training.py:257–269`已做過Ver2完整MLP初始化接觸Actor，這不是新方法。原Ver2150g的normalized動作在現有ASM2自由飛行工具以142g的mg解碼，不可直接搬舊N值。若接觸子目標仍無進展，可檢驗同49D/GRU先取得受擾自由飛行，再在相同下游預算比較Actor初始化；預訓練成本另列、全程仍用原獨立gate。此項NOT_RUN，尚未承諾新增訓練；不能以舊Ver2懸停結果替新Actor背書。

**2026-11-30 Value clipping 事前機制與執行記錄（現已結案，非原 pilot 重開）。** 隔離 `collection-head-value-clip-v1` 只修正 ValueNorm 變更後的 Critic clip 基準：用收集時統計還原 head 作 anchor，回報目標仍用更新後統計。原 learner／reward／reset／physics／scorer 不改；固定 SimpleFlight 原碼支持此 anchor 順序，飛行效益仍待證。候選與 archived `full-task-approach-v2/baseline` 保持 CPU runtime、seed 42724、49D／128-GRU、初始化與三段課程一致。五項回歸通過，首 64 拍所有收集資料 exact，CP0 正常七例 state／motors／commands exact。歷史前 1,024 拍的 215 個首步平坦裁切樣本已從保存量重算，非全程比例。

2,048 拍 pilot 耗時 88.485 s；正常 0/7 首觸／恢復／完整、全部接觸前超速，晚起點 7/7 首觸但 0/7 恢復／完整。沒有能力改善聲明。成本檢查通過後同一進程自動續至最多 98,304 拍，固定後續評估 32,768／65,536／98,304；正常七例為能力分母，.595 s 晚起點仍只是診斷。結果位於 `../runs/n1-r9-normal-entry/v3-value-clip/`，新配置 `configs/rm27_asm2_value_clip.json`，可讀回放 `representative-replay.html`，最新工作與停止／續跑命令見唯一 PLAN §0。下文所有舊批次結案、預算及 No-Go 維持原版本。

**32,768 中期配對。** 新／舊正常入口都 0/7 首觸／恢復／完整，皆超速；晚起點都 7/7 首觸、0/7 恢復／完整，皆越界。候選晚起點 body loading 0/7，基線 7/7；候選 nominal 更早向下越界（0.3559 對 0.6456 s），不能據此稱安全改善。已生成同 checkpoint 的逐例比較及回放，候選目前仍未建立飛行能力；原作業進入較早起點課程，未重啟，下一固定評估 65,536。初始至本端點累計 42 評估。

**65,536 中期配對。** 正常入口新／舊皆 0/7 首觸／恢復／完整；新七例在 .2039–.2059 s 未觸即超速，舊七例先在 .3912–.3941 s 機身接觸受載。晚起點皆首觸 7/7、恢復／完整 0/7、受載 0/7，皆越界。候選正常 nominal collective 約 2.08 N（hover 約 1.393 N），失敗時 vz +.762 m/s、tilt 19.43°；不同於舊 final 的下降超速，不能用單一「推力不足」概括。仍無能力改善，現進入正常入口訓練，累計 56 評估。

**下一個可辨識問題。** 原正常入口只在第三段曝光；同一名義分布下，回合長度也影響 reset 數和逐時間實際決策比例。事前設計在隔離工作樹準備同 collection-anchor learner 的三段等權混合分布，從首抽生效；維持 learner／reward／physics／scorer，不聲稱精確相同樣本順序消融。新 sampler 明記排程、跨段及未完回合曝光，初始 learner 與共同 CP0 航次用於介入前一致性。此設計其後已啟動，最新端點見本文頂端及唯一 PLAN。

**COMPLETE — Scientific No-Go.** 98,304 trained decisions, 1,536 PPO updates, 27 new Native evaluations; no extension. All four normal-entry checkpoints: 0/7 qualified contacts and 0/7 clean full tasks. Engineering execution/restore passes; no learned policy adoption.


**2026-11-23 後續配對試驗已結案：** `N1-R9-full-task-recovery-v1` 共196,608訓練決策／112新Native；連續恢復reward候選 **NO_GO_RETAIN_BASELINE**。兩臂正常入口皆未建立首觸，晚起點皆未恢復。原2026-11-20 pilot及下列歷史診斷保持原身份；本批結果見文末「連續恢復 reward 配對實驗」。

## Research decision and frozen design

User approved execution with “do it”, following the proposal of one seed, at most **98,304 sampled decisions and 28 new development evaluations**. This is a new full-task development baseline, not an isolated causal comparison with Fixed A, R8, historical R9 or C1. Those policies and results remain protected. No automatic extension, alternate method, seed or coefficient sweep is authorized.

Question: can one recurrent Actor learn qualified first contact, separation and stable free flight without whole-flight body loading, then execute that skill from the existing normal moving entry? A reset near contact is a learning aid; success there is not normal-entry task success.

- Unchanged detailed MuJoCo plant, geometry, allocator, actuator and native first-contact scorer. Physics 0.1 ms; Direct-CTBR decisions 5 ms; original absolute episode deadline 3 s. Precontact envelope, crop and actuator gates remain enforced.
- Same versioned 49D input and independent Actor/Critic 128-unit GRUs from §34.21/23. Original 45D semantics/LayerNorm plus previous **accepted** CTBR. All Actor inputs are simulator-development state, not admitted estimated-runtime data. No contact phase, reference, teacher action or controller switch enters the Actor.
- Seed 42724, exact previously saved **untrained** initialization `native-actor-episode-v1/untrained-initialization.npz` (SHA-256 `4fcd04b39e2d05e8d1bfdcb83b43426440dbed8c5c3c142c868b35c417e01a19`). This is not a Fixed A weight transfer. Fresh two Adam optimizers and critic ValueNorm.
- PPO gamma .995, GAE lambda .95, clip .1, learning rate .0005, four epochs, gradient norm 10. One Native world, 64 fresh decisions per rollout, full current-episode prefix rebuilt under current weights before each loss; prefix excluded from loss. At most 16 sequence-column minibatches, therefore one minibatch per epoch in this single-world pilot. This differs from historical parallel-world effective batching and is not a matched historical experiment.
- A finite task deadline is terminal; collector cuts bootstrap without clearing memory. External truncations bootstrap the pre-reset state and end GAE recursion. Sampled allocation rejection is a terminal, charged zero-physics decision; no action correction or hidden-state commitment.

## Complete physical resets, not demonstrations

The fixed manifest contains **63 states: seven correlated source trajectories × nine times** `0/.10/.20/.30/.40/.50/.55/.575/.595 s`. It includes full 46D integration, actual/held motors, preceding CTBR/application time, solver state, control boundary and remaining horizon `3−source_time`. All starts precede first contact, pass recorded finite-body clearance and actuator checks. Each starts a fresh RL authority episode with explicitly cold GRU. Witness suffix actions are never training targets.

These are the nominal low-normal-speed success and six independently replanned numerical neighbors (distance/height ±0.5 mm, forward speed ±5 mm/s), all **one synthetic source family**, not seven independent navigation families or a certified entry region. The unexecuted working bank was expanded before freezing to avoid a large temporal coverage gap; no learning outcomes informed selection.

Fixed sampling probabilities per source time, divided equally across the seven sources:

| Sampled decisions | Time probabilities |
|---|---|
| 0–32,767 | .575:.50, .595:.50 |
| 32,768–65,535 | .20/.30/.40/.50:.175 each; .575/.595:.15 each |
| 65,536–98,303 | 0:.50, .10:.15, .20:.10, .30/.40:.075 each; .50/.55/.575/.595:.025 each |

The bank SHA-256 is `8d01ba2534d31f32c3baca8fd1491ae3eef97f150e07ea95a3eab7199cdb8aa2`. Complete transition coverage and useful archived return ordering are preflight evidence, not evidence the Actor can learn it.

## Fixed reward

Reward is computed immediately after each decision from only its newly executed intervals and the current latched native scorer. Let `d` be actual substeps/50 and `u` the raw Gaussian action. The fixed sum is:

`−.001 d −.001 mean(tanh(u)²)d +4 I(first qualification) −4 I(first rejected signed touch) −4 I(first body loading) −.1(body-loaded substeps/50)`.

After qualification, only while no body loading has ever occurred, add `.01(stable-free substeps/50) −.01(bounded stabilization excess/50)`. Stable-free uses the existing recovery tilt/rate/speed limits and no signed/loaded contact. The terminal term is `+12` for a clean complete qualified-and-recovered task, otherwise `−4`; a hard failure adds `−8`. No-signed-touch is absence, not a rejection-event bonus/penalty. A cut at the global training budget is not fabricated as task termination.

The hard-failure scale was set offline to avoid immediate abort outranking an otherwise uneventful full timeout. No future evaluation or learned outcome was used to tune it. Nine reward CPU tests and archived diagnostics distinguish seven clean witnesses (~19.144 undiscounted) from the body-loaded witness (~−4.727), untrained Actor crop exit (~−20.423), timeout (−4.6), and immediate abort (−12.001). These rankings establish reward accounting, not directional guidance or capability.

## Evaluation, selection and stop rules

Frozen checkpoints at **0 / 32,768 / 65,536 / 98,304**. At each, reload and use the mean Actor on the same seven normal-entry (`source_time=0`) starts, with cold memory and the original three-second horizon. The existing exact-initialization nominal engineering smoke supplies checkpoint-0 nominal; six other zero-dose cases plus three seven-case suites require **27 new evaluations**, below the cap 28. No new rollout is used for rendering. Source-family denominator stays one.

Primary endpoint: original first-contact qualification **and** original recovery PASS **and** zero whole-flight body loading, with complete horizon and no hard failure. First contact, body signed/loaded points, recovery, crop/envelope failure and allocation rejection are reported separately. Full physical/actuator/command/contact records are retained before assessment.

Only the **final checkpoint** determines the limited development decision; intermediate successes cannot select another endpoint. A limited GO requires at least 3/7 full-task successes, including nominal, and successful perturbations along at least two different axes. Otherwise scientific NO-GO for this bounded candidate. This threshold is a preregistered development continuation criterion, not statistical superiority, generalization or policy promotion. Historical braking ≥32/36 and terminal ≥27/30 gates remain unchanged and **NOT_EVALUATED** here. Navigation applicability, estimated inputs, independent heldout, hardware survival and official impact scoring remain unvalidated.

Stop at the budget or a technical, nonfinite or provenance failure. No outcome-driven extension. Each attempted decision/evaluation is charged before use, including unsuccessful calls. Full learner/ValueNorm/two Adam/RNG/sampler and counts are resumable; process restart discards uncommitted rollout decisions without refund and starts a fresh valid physical episode. Mid-contact physical process resume is not claimed. Incomplete charged evaluations are preserved and are not automatically replaced.

## Implementation and evidence

Isolated modules: `full_task_pilot.py`, `full_task_resets.py`, `full_task_reward.py`. Necessary collector/learner fixes retain rejected-action terminal transitions and permit a full anchored prefix plus a 64-decision suffix spanning real resets. Existing protected physics/scorer and historical checkpoints are unchanged. Machine artifacts reside in `.agents/runs/n1-r9-normal-entry/full-task-pilot-v1/`; `experiment.json` and `freeze.json` are the execution authority identities, bound to the user's existing approval by `authorization.json`.

## Actual results

Preflight: **42 CPU/saved-record tests PASS** (10 recurrent, 8 saved Native API iteration, 9 reset, 9 reward, 6 pilot). Final trained checkpoint also restored Actor, Critic, ValueNorm, both nonzero Adam states, RNG and cursor exactly, without forward inference or physics. All 55 frozen execution pins, including 36 protected baseline pins, remain exact. No live restart, abandoned decision, technical Native failure, source change, commit or push occurred.

Training completed **98,304/98,304 decisions and 1,536 updates**, with 843 completed stochastic episodes plus one budget-cut open episode. The latter is retained pending and is not fabricated as a task failure or terminal transition. New Native evaluations were **27/28**: 6 at zero plus 7 at each later checkpoint, with the old nominal supplying the other zero-dose case. The unused evaluation allowance is closed. Actual new physics: 4,888,192 training + 155,331 evaluation = **5,043,523 steps**; one Native model construction. Full training/evaluation wall time was 7,536.52 s (~2 h 5 min 37 s), CPU only.

| Decisions | Qualified / 7 | Original recovery PASS / 7 | Clean full task / 7 | Body-loaded cases / 7 | Exact failure breakdown |
|---|---:|---:|---:|---:|---|
| 0 | 0 | 0 | 0 | 7 | 7 forbidden airframe first touch; 7 crop exits (nominal is reused) |
| 32,768 | 0 | 0 | 0 | 0 | 7 no signed touch; 7 precontact speed-limit stops (~.23 s) |
| 65,536 | 0 | 0 | 0 | 7 | 7 forbidden airframe first touch; 5 allocation saturation, 2 crop exits |
| 98,304 | 0 | 0 | 0 | 0 | 7 no signed touch; 7 precontact speed-limit stops (.3061–.3085 s) |

No formal suite had a forbidden target-first contact, footprint miss, point-speed rejection, contact-angle rejection or qualified contact. The final zero body-load count follows termination before touch. The final `NO_LOADED_CONTACT` recovery failures do not exercise contact-to-recovery capability. Mean-action late-state continuation remains **NOT_RUN**. Historical braking ≥32/36 and terminal ≥27/30 retention remains **NOT_EVALUATED**, not relaxed or failed by inference.

### Training evidence, kept separate

| Reset source time (s) | Completed stochastic episodes | Qualified first contacts | Recovery / clean full tasks |
|---|---:|---:|---:|
| 0 | 178 | 0 | 0 / 0 |
| .10 | 55 | 0 | 0 / 0 |
| .20 | 69 | 0 | 0 / 0 |
| .30 | 63 | 0 | 0 / 0 |
| .40 | 79 | 1 | 0 / 0 |
| .50 | 58 | 12 | 0 / 0 |
| .55 | 4 | 4 | 0 / 0 |
| .575 | 159 | 131 | 0 / 0 |
| .595 | 178 | 178 | 0 / 0 |
| Total | 843 | 326 | 0 / 0 |

These are correlated episodes under changing stochastic policies, not independent successes or checkpoint evaluation. Of the 326 qualifications, 309 came from .575/.595 resets; .595 touch followed reset by about 5.0–5.2 ms. This supplies actual contact/recovery experience but does not establish learned entry. The single .40 success and four .55 successes are training-only contacts, with no completed recovery.

Training first-contact reasons: 326 QUALIFIED, 307 FORBIDDEN_AIRFRAME_FIRST_TOUCH, 149 NO_SIGNED_TOUCH, 52 CONTACT_POINT_SPEED, 6 OUTSIDE_REGISTERED_FOOTPRINT, 3 CONTACT_BODY_RATE, 0 forbidden target/alignment/penetration rejection. Hard outcomes: 451 crop exits, 270 allocation saturation, 107 precontact speed limits, 15 complete horizons without full-task qualification. Body loading occurred in 547/843 completed training episodes. Full-task terminal bonuses were never earned; very short clean stable intervals did occur (aggregate stable-free reward 1.099), without a qualifying trailing .5 s window.

## Mechanism findings and limits

**CONFIRMED:** the final mean policy fails before contact. In nominal, all 62 accepted commands have yaw rate near +2 rad/s; collective ranges .71272–.99107 N, below 1.39302 N hover thrust. COM velocity changes from `[1.637899,0,0]` to `[1.569023,-.279218,-1.208590]` m/s. At .3073 s its norm reaches 2.000121 m/s and triggers the unchanged speed gate. Roll/pitch/yaw motion plus insufficient vertical support accompany descent; this is an observed physical failure path, not evidence of a correct braking maneuver stopped by an overly strict scorer. Source validity and action ordering passed preflight; no control correction was applied.

**CONFIRMED:** qualified late resets do not complete stabilization under training exploration. In the descriptive .595 comparison of first10/last10 qualified episodes, minimum postcontact tilt ≤25° occurs in 9/10 versus 1/10; median fraction of commands with any normalized component ≥.95 grows from .299 to .929. The .575 subsets show 10/10 versus 4/10 righting below25°. These subsets are outcome-conditioned, stochastic, correlated and mix source variants/stages. They describe poorer late sampled behavior and high control use; they do not isolate a causal optimizer regression, nor prove frozen-mean late recovery absent.

**CONFIRMED physical reference, not an RL result:** the saved low-normal-speed witness completes contact/recovery with zero body loading. Its complete executed commands fit the current Actor interface: collective 1.280428–1.756122 N, body-rate commands within ±2 rad/s. No witness action was a target, teacher, policy switch or reference. Physical feasibility therefore has empirical support for this model example. No global reachable set, hardware safety or navigation tolerance follows.

**UNRESOLVED:** which training factor causes failure—exploration, event-credit assignment, curriculum competence, observation/memory or optimization. Changing reset coverage did not produce full-task learning here; this one package and seed cannot identify the responsible factor or prove RL unlearnability. The fixed schedule expanded before recovery was mastered in sampled training. No coefficient, noise, architecture or reset change was made after observing outcomes.

## Decision and exactly one next research action

**Scientific No-Go for this frozen pilot; engineering GO for the implemented Native recurrent training/restore workflow.** Keep Phase 4/Fixed A as their historical references. Keep this candidate and all failure evidence isolated for reproducibility; do not adopt it as a learned full-task policy or publish an RL navigation entry envelope. No automatic 196,608 extension, method sweep or unused-budget carryover.

**Historical post-pilot proposal (later separately approved and completed in the following section):** a **14-rollout frozen-mean late-start competence comparison**, zero PPO. Compare checkpoint0 and checkpoint98,304 at the same seven complete `.595 s` physical starts (7 per checkpoint), using the same cold-GRU episode semantics, actual/held motors, prior command, remaining 2.405 s horizon, plant, action limits and full-task scorer. No replacements or extra replay rollouts. Its purpose is to determine whether final mean actions can finish the already-supported late contact/recovery suffix, or whether that component itself remains absent; stochastic training failures alone cannot decide. These late states are component-test resets; navigation still targets normal moving entry. It does not establish navigation-entry competence or authorize more training. Freeze its exact manifest/criteria before any future separately approved execution.

## Evidence and replay

Machine artifacts: `.agents/runs/n1-r9-normal-entry/full-task-pilot-v1/{experiment,freeze,authorization,preflight,ledger,completed,analysis,diagnosis,resource-totals,checkpoint-verification}.json`. Full state, 46D integration, motor/held targets, CTBR, Actor inputs/hidden/log probabilities, contact points and rewards are preserved under `training-episodes/`, `final-open-training-episode/` and `evaluation/`.

Final checkpoint SHA-256: `52f3a467e168bd0534e2c23a217d7f3d3f3e831a8131d451584be66805983949`. Freeze SHA-256: `db1ce744834b5634df3a91d4798d00981072c9391686dda3e1feae9d5be96f9c`.

`learning-curves.png` was inspected; its layout-only annotation correction preserved every analysis value and budget. `full-task-replay.html` contains the zero-dose nominal and all seven final trajectories, including exact first-touch samples when present and missing-contact labels when absent. It uses saved CAD/Field assets and raw states only; **0 additional physics/inference**. HTML schema/asset checks pass; automatic browser rendering is NOT_RUN. All seven entry cases remain one synthetic family, no heldout.

## Approved late-start frozen-mean pair — completed (2026-11-21 client)

The user separately approved exactly14 new Native rollouts. The original pilot No-Go and closed98,304/27 budget remain unchanged. All14 were frozen and executed once, with0 PPO/replacement/replay rollouts. This is a component comparison at source tick5950, not a new normal-entry suite.

Checkpoint0/final各7/7 qualified、0/7 recovery、0/7 pilot-profile clean-full-task；新增／喪失／共同完整成功均0，兩者皆失敗7。CP0 bodyloading0/7，final7/7；全部首觸在reset後[5.0,5.1]ms，2accepted CTBR／1完整control interval／1有prior motor update。CP0最早crop exit+613.6–613.7ms；final最早BODY_LOADING+96.4–96.9ms（絕對.6914–.6919s），其後4allocation／3crop。

| Source | CP0 clean | Final clean | Body-loaded points CP0 → final | CP0 earliest failure (ms) | Final earliest failure (ms) | Final hard stop (ms) |
|---|---|---|---:|---|---|---|
| nominal | FAIL | FAIL | 0 → 330 | FLIGHT_VOLUME_EXIT 613.6 | BODY_LOADING 96.4 | ALLOCATION_SATURATION 250.0 |
| distance_minus | FAIL | FAIL | 0 → 323 | FLIGHT_VOLUME_EXIT 613.7 | BODY_LOADING 96.6 | ALLOCATION_SATURATION 245.0 |
| distance_plus | FAIL | FAIL | 0 → 588 | FLIGHT_VOLUME_EXIT 613.7 | BODY_LOADING 96.8 | FLIGHT_VOLUME_EXIT 680.2 |
| height_minus | FAIL | FAIL | 0 → 528 | FLIGHT_VOLUME_EXIT 613.7 | BODY_LOADING 96.6 | FLIGHT_VOLUME_EXIT 646.8 |
| height_plus | FAIL | FAIL | 0 → 321 | FLIGHT_VOLUME_EXIT 613.7 | BODY_LOADING 96.7 | ALLOCATION_SATURATION 245.0 |
| speed_minus | FAIL | FAIL | 0 → 465 | FLIGHT_VOLUME_EXIT 613.7 | BODY_LOADING 96.9 | ALLOCATION_SATURATION 305.0 |
| speed_plus | FAIL | FAIL | 0 → 425 | FLIGHT_VOLUME_EXIT 613.6 | BODY_LOADING 96.5 | FLIGHT_VOLUME_EXIT 371.9 |

All fourteen cases have qualified first touch and failed recovery/clean full task. Times in this table are interval endpoints relative to reset, resolved at100µs. Body counts denote loaded contact-point records, not separate impacts or damage. Zero-dose has no body loading, but fails by crop exit. Final develops body loading in every matched case; there were no baseline clean full-task successes to lose. Earliest tied body pairs are collision_0_340 and collision_0_774 against rmuc2027_surface_35372; distance_plus also includes collision_0_775. Full tied records remain in outcome.json; within-tick order is unknown.

Mean semantics are raw Gaussian mean followed by the original tanh/CTBR decoder. Each case restores identical46D integration, actual/held motors, priorCTBR/application at.590s, fresh zeroGRU/history and2.405s remaining horizon. No witness burn-in or checkpoint diagnostic cursor is used. Initial49D raw observations are exact within each pair; all saved raw actions equal recorded means. Source/restore mismatch never occurred.

This directly establishes absence of clean full-task completion for the final frozen mean policy on these seven late cold starts. The earlier concern that zero stochastic-training recoveries might hide useful mean late-state completion is not supported on this tested set. It does not establish failure under all warm histories/regions, general RL unlearnability or navigation-handover tolerance. Near-immediate touch from both untrained and final policies does not show learned approach or braking.

9 newCPU tests PASS; prior42 not rerun.14exact restores and coldGRU/motor/mean checksPASS;61manifest pins plus original23dataset pins unchanged. Actual newphysical steps70396, Actor requests1416, oneNative model, wall108.70s; postprocessing0physics/inference. Raw14trajectories/motor/CTBR/contacts/initial receipts and JSON/CSV/Markdown pair table are in`full-task-pilot-v1/late-mean-pair-v1/`. No extra replay rollout, source/checkpoint replacement, reward/physics/scorer/threshold edit, commit or push. No training is authorized by this comparison; future learning mechanism/budget remains unselected.

## Saved nominal control-to-contact diagnosis — COMPLETE (2026-11-21 UTC)

本輪只讀 `late-mean-pair-v1`：nominal CP0/final 從相同 `.5950 s` 完整 reset 到 final 首次 body loading `.6914 s`；其餘六對只核對失效順序。**新增 simulator／physics／Native／policy inference／PPO 全部 0**。14例及原 pilot 均不重跑，原 No-Go、scorer、reward、門檻和全部歷史證據不變。

### 事件表與時間語義

以下 `n=(-.4617148005,0,.8870284342)` 為註冊板面朝外法向，`v_n>0` 表示離板；`T` 為四馬達合力 N，角速度為 FLU body `p/q/r` rad/s。時間為原軌跡絕對秒，reset 後時間另列。`F_n` 僅含 rotor＋gravity，不含接觸；它不是全部合力。

| 原時間 s（reset 後 ms） | CP0 | Final | 可支持的事件／先後 |
|---|---|---|---|
| .5950（0） | 請求 `[T,p,q,r]=[1.393112,-.000554,-.000837,-.001208]` | `[.947493,+1.654802,-.785239,+1.999606]` | 完整初態、Actor input、actual motors 完全相同；第一拍 request／allocation 已分歧。兩者 actual T 仍為 1.590829 N，不能把 request 當即時力。 |
| .5951／.5952（.1／.2） | 原 filter 演化 | 同一 filter，但 targets 不同 | .5951 actual motors 首次不同；.5952 COM／速度／quaternion／body rates 首次不同。這是數值分歧時刻，非安全門檻。 |
| (.6000,.6001]（5.0–5.1） | 底片首觸 QUALIFIED；actual T=1.567162 N | 底片首觸 QUALIFIED；actual T=1.513816 N | 首次 signed 與首次任意正載荷同 tick6001。皆已接受2拍 CTBR，但只有1拍先經 motor update；第二拍尚未改變此接觸 interval 使用的 thrust。 |
| .6013（6.3） | `v_n=+.001487 m/s` | `v_n=+.000733 m/s` | 兩者首次出現 COM 向外運動。首次底片 loaded run：CP0 到 .6027，final 到 .6029。 |
| .6262（31.2） | 同時仍有朝外 rotor＋gravity 分量 | `F_n` 首次轉負 | 指保存 pose/motors 計算的無接觸力分量；不能稱為總加速度或立即的速度反轉。 |
| .6638（68.8） | `v_n=+.121245`、actual T=1.428818 N | `v_n=-.000125`、actual T=.966635 N | Final 首次由向外轉回向內；CP0 在指定窗口沒有向內回返。不是聲稱此後速度單調。 |
| .6695–.6715（74.5–76.5） | 無再次載荷 | 後底片再次 loaded；.6702 機身353×35365／36293首次 signed、force=0 | Signed body touch 早於 body loading，且涉及不同 pair。後底片接觸也能改變運動，不能把角速度變化全歸因 rotor torque。 |
| .6912（96.2） | 340／774 對35372有限間隙 7.286985／7.286963 mm | 有限間隙 .015177／.016008 mm | 真正有限凸殼間隙，非無限平面距離。 |
| .6913（96.3；下一接觸 interval 的 pre-pose） | actual T=1.411267 N；`F_n=+.175618 N`；`v_n=+.156768`；body-Z/板法向夾角 .04455°；有限間隙約7.29768 mm | T=.842351 N；`F_n=-.393565 N`；`v_n=-.033213`；夾角1.44380°；340／774 signed SAT=-.531／-.741 µm | Final 的靜態幾何已微量重疊。這是 Native 報告 (.6913,.6914] 使用的 pre-pose，不是額外提早發現一次獨立碰撞。 |
| (.6913,.6914]（96.3–96.4） | body signed／loaded 皆無 | 340／774×35372 四個點首次 body loaded，原生距離 -.446～-.742 µm | 各點自身法向力4.071／4.059／4.009／4.009 N。這是最早 clean-full-task 不可逆 veto；同 tick 內先後 UNKNOWN。 |

`actearly=false` 的 interval k 使用 **actual motors[k−1] 與姿態[k−1]**；保存的 actual[k] 是 filter 後狀態。新 command 改 held targets，不直接改 actual thrust。原一階 motor lag `τ=.04 s` 的重建誤差≤5.55e−17 N，20拍 allocator targets 重建最大差0；沒有以 command 取代 actual force。

### 控制、接觸與有限幾何的證據

**CONFIRMED — 力與平移。** Final actual T 在 .615／.635／.690 s 約為1.3366／1.1704／.8463 N；CP0 約1.5131／1.4660／1.4119 N。原 rotor geometry/mixer 重建 body wrench：.6913 final rotor moment `[+.00262825,-.00100285,+.00200065] N·m`，CP0 約 `[-.000000689,+.000007600,-.000003221] N·m`。兩者皆是實際馬達產生的力矩，不是角速度 request。

逐 interval 以 rotor＋gravity impulse 加 raw contact world impulse 重建 COM 動量，最大殘差≤3.95e−18 N·s。整個指定窗口，CP0 法向非接觸 impulse `+.0224063`、接觸 `+.00585723`、動量改變 `+.0282635 N·s`；final 分別 `-.00957376`、`+.01193298`、`+.00235923 N·s`。因此 final 並非「只有重力／沒有接觸作用」；底片反力一度令它離板，但後續無接觸力缺乏向外支撐。這是凍結模型內的記錄閉合，不是實機力學認證。

**CONFIRMED — Signed 與 loaded。** Nominal final 後底片 `contact_rear_000×35365/36293` 在 .6695–.6715 s 再次受載，113筆 loaded-point records，world impulse `[.001052648,-.000131781,.005756645] N·s`；其 onset 比首次 body signed早 .7 ms。Nominal final 首次機身 signed 在 .6702 s，力為0；首次機身 loaded 才在 .6914 s。後者四點自身法向 impulse 分別約 `.000407146/.000405925/.000400919/.000400919 N·s`。該 interval 全部接觸 world resultant `[10.147468,.138013,18.019713] N`，impulse 為其乘 `.0001 s`；不能拿四個自身法向力的標量和當板法向合力。完整逐點 force/impulse 仍在原 contacts.json。

**CONFIRMED — 平移與姿態都有幾何貢獻。** .6913 final 比 CP0 的 COM 沿板法向少向外6.909724 mm。相對實際 CAD 頂面法向的精確 plane-support 分解為 COM `-6.909726 mm`，姿態支撐項340 `-.525248 mm`、774 `-.545295 mm`；有限凸殼距離不能如此線性相加。只交換 pose 元件的靜態診斷中，`final COM+CP0 R` 仍有 `.584307/.584007 mm` 間隙，`CP0 COM+final R` 仍有 `6.749164/6.740662 mm`；兩個分量共同變化才在該 pose 產生這組重疊。混合 pose 不是積分後可達的飛行反事實。

首次 loaded 點距 **35372局部有限頂面邊界**僅 `.223–.371 µm`，contact normal 相對註冊板法向偏18.219–18.238°。預碰撞點速度沿各自 contact normal：平移向內 `.13387–.13398`、旋轉 `.01357–.01359`、合計 `.14745–.14756 m/s`；沿板法向則 COM `-.033213`＋旋轉約 `-.01103`＝約 `-.04424 m/s`。兩種法向不能混用。這支持局部邊界 engagement，不宣稱35372局部邊界等於整板 union 的外露邊緣。

不能用無限平面距離替代有限 clearance：reset 時兩個 body hull 已越過延伸頂面約 .910 mm，卻距有限35372仍約12.07 mm。靜態重建在首次 loaded pre-pose 與 Native signed distances 一致；沒有證據可將這次事件直接判成 solver 憑空產生。完整 solver 因果、free contact torque、整機對全場幾何、sub-tick順序及結構損傷仍 **UNKNOWN／NOT_ASSESSED**。原 raw 未保存 `wrench[3:]`，故不能宣稱已完成角動量／接觸扭矩閉合，也不能把 .67 s 後 rate 變化全算成馬達控制效果。

### 其餘六對：只核對失效順序

所有12條的首次 signed／首次任意 loaded 皆 tick6001、QUALIFIED，未發現更早的 positive-gap loading。六個CP0均沒有 body signed/loaded，最早 veto 為 reset+613.6–613.7 ms 的 crop exit。

Final 共同順序為 **qualified底片首觸 → body signed但零載荷 → body loaded（最早 veto）→ 後續 hard stop**。下列時間均 reset 後 ms；沒有對這六對進行 dense motion／機制泛化分析：

- distance_minus：signed75.1 → loaded96.6 → allocation245.0。
- distance_plus：signed75.4 → loaded96.8 → crop680.2；first-loaded 同 tick 另含775。
- height_minus：signed75.5 → loaded96.6 → crop646.8。
- height_plus：signed75.3 → loaded96.7 → allocation245.0。
- speed_minus：signed75.6 → loaded96.9 → allocation305.0。
- speed_plus：signed74.8 → loaded96.5 → crop371.9。

### 一個可支持的控制假設與其界限

**HYPOTHESIS：final 的低 collective／離板支撐損失，與多軸轉動共同消耗局部有限間隙，使已合格首觸後的機身再次進入板片邊界並受載。** 最早可定位分歧是 reset 第一拍的 Actor requests；actual motors、物理運動、有限間隙、載荷依序分歧。這比「只差 earlier entry」更符合這組資料。

但不能從兩條聯動變化的軌跡認定單一 collective 或 rate 軸是必要／充分原因，也不能判定 PPO reward credit、critic、curriculum 或 mean saturation 哪個造成該輸出。這組新 loaded pair 是340/774×35372，**不同於舊高法向速度 witness 在 .6006 s 的550×35364機制**，不可沿用舊50 µm平移診斷當這次根因。

同身份乾淨 witness 的23項保存資料核對 PASS：原 low-normal-speed-v1/candidate 在 tick5950 的 model metadata、full46D、state13、actual/held motors、clock和 predecessor CTBR/applytime 與兩個 Actor reset exact。既有完整3s witness 首觸 .6001 qualified、recovery PASS、body signed/loaded0；它由**最佳化CTBR前綴＋.61s固定切換的PD/reference**控制，僅作同初態物理可行性參照，不能算 Actor 成果、teacher label、導航入口或冷GRU學習保證。

### 唯一下一提案：collective-only 最小辨別，NOT_RUN／需另批

採用使用者指定的「若不能區分機制，提出最小辨別試驗」分支；**本輪不選新的學習 loss／reward，也不提出另一組 PPO**。目前足以提出控制假設，尚不足以合理選擇單變量學習干預。

問題：在維持 final rate requests 的情況，僅保留起始 collective 是否足以避免原 .6914 s 機身受載？

- A 對照：同一 nominal `.595 s` 完整狀態與 solver/motor/history/clock，使用原 final **20個保存 CTBR requests**（.595、.600… .690 s），到 .695 s 截止；不呼叫 Actor。
- B 單一自變量：只將這20拍 collective request 改為初始 actual thrust 總和 **1.5908294368507516 N**。同一20拍 p/q/r requests、時刻、原 allocator/rate feedback、limits、motor lag、physics/scorer 全部保留。馬達與姿態的後續差異是反應，不另行修正。這不是假定 actual force／torque 能被單獨鎖定。
- 提議上限：**2個100 ms Native prefixes、每臂≤1000 physics intervals，總≤2000；0 Actor inference／PPO／追加replay**。此為未批准的新預算，不沿用已關閉14例。只先執行A；A完整狀態／馬達序列及原事件不能 exact 重現則停止，B NOT_RUN，不調容差、不換case。
- 可量測目標：原 first-contact qualification/time、首次body signed與loaded的tick/pairs、實際T與rotor wrench、COM `v_n`／位移、姿態、340/774有限間隙，尤其原pre-pose .6913及loading interval .6914。另保存所有pair，不能只避開兩個指定geom便算通過。
- 支持條件：B仍qualified、在整個窗口沒有任何body loading／原hard failure，且原失效時間的有限間隙保持正值；同時量測是否保住法向分離／actual thrust。這只支持低collective是可干預的貢獻，不證明全任務恢復或學習有效。
- 停止／反證：A不符、任何 provenance／restore／technical mismatch即停；B allocation拒收、失去qualification、仍有body loading，或只是改碰其他body pair，均不支持此單變量修正的充分性。完成兩前綴即停止，不延長、不換旋轉軸、不接PPO。未通過不等於 collective 在任何情況都無關。

這是控制反事實辨別，不是可部署controller、Actor action correction或teacher actions。**當前學習機制 UNSELECTED／新Native與訓練 NOT_AUTHORIZED。**

### 本輪實際產物與驗證

只新增 run-owned `late-mean-pair-v1/control-mechanism/` 的 saved-data 分析程式／JSON／CSV：2×964 interval wrench/motor記錄、3860筆兩geom靜態幾何、六對稀疏順序及同身份reference receipt；不改 simulator 或 learner。分析期修正一個輸出名稱，`rotor_plus_gravity_impulse_world_Ns` 明確包括重力，數值未改且沒有重跑模擬。獨立15個凸殼距離／15個邊界距離數學核對最大差3.06e−16／6.80e−15 m；不是新的Native tests。原61 source pins、23 dataset pins、36 protected baseline、closed ledgers及13筆既有tracked deletions核對見本批receipt；原9/42等CPU receipt保留，未為累積數目重跑。

當前成果是**機制假設與最小辨別設計**，不是新學習成功。唯一PLAN與root `handoff_to_chatgpt.md`同步後停止；不commit/push。


## 2026-11-23：連續恢復 reward 配對實驗 — COMPLETE / Scientific No-Go

本節記錄使用者明確批准後執行的 `N1-R9-full-task-recovery-v1`，接續唯一 PLAN §34.24。這是原 reward 與 REFLEX 啟發連續恢復誤差的單變量比較；不是重跑 R8、歷史 R9 regularizer 或宣稱正常導航入口已可用。精確凍結公式、課程、初始化及判定見[研究設計 §7](design_baseonresearch.md#7-已接入候選單獨比較連續恢復誤差2026-11-23)。

### 實際執行及身份

Study SHA-256 `84740735080b59bad50c2587ade3c80b97dca2a21b01fd8cebfe5aeb6b33fd54`。Git HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`，branch `codex/asm2-research-update`，既有 WIP／13 tracked deletions 保留。83/83 frozen source pins 最終一致。兩臂 seed42724、同一未訓練 Actor/Critic、fresh Adam/ValueNorm、原63 complete resets、同一三階課程、49D／128-GRU、原CTBR／physics／scorer／thresholds；唯一 learning difference 為 `recovery_profile`。來源為七條相關軌跡的一個 synthetic development family，沒有獨立 held-out。

| 執行量 | A 原 reward | B 連續恢復 reward |
|---|---:|---:|
| Consumed / trained decisions | 98,304 / 98,304 | 98,304 / 98,304 |
| PPO updates（每次4 epochs） | 1,536 | 1,536 |
| 新 Native evaluation | 56 | 56 |
| Abandoned / restart / technical failure | 0 / 0 / 0 | 0 / 0 / 0 |
| 完整結束的 stochastic training episodes | 916 | 1,039 |
| 訓練中合格首觸 | 314 / 916 | 406 / 1,039 |
| 訓練中恢復／乾淨完整成功 | 0 / 916 | 0 / 1,039 |
| 訓練中曾 body loaded | 301 / 916 | 393 / 1,039 |
| 程序起止 wall time（含建模及評估） | 約125.34 min | 約164.21 min |

A：08:39:36–10:44:56 UTC；B：10:45:25–13:29:37 UTC。兩臂執行合計約4.83h，不是CUDA相對CPU的速度實驗。訓練步數相等，但策略造成episode長度及實際取樣個數不同；不能直接用406比314宣稱能力改善。每臂另有一個到總預算時仍開放的episode，A17/B33個已訓練決策，保留pending，不算任務FAIL，也不退還額度。

### 固定原生結果

每格分母均為7；每一列代表該checkpoint的同一組具名起點。A/B數字一致，但動作、軌跡及失敗時間不必一致。

| 每臂訓練步數 | 正常入口 Q / 恢復 / clean | 晚起點 Q / 恢復 / clean | 正常／晚起點 body loaded | 正常／晚起點 hard failure |
|---|---|---|---|---|
| 0 | 0 / 0 / 0 | 7 / 0 / 0 | 7 / 0 | 7 / 7 |
| 32,768 | 0 / 0 / 0 | 7 / 0 / 0 | 0 / 0 | 7 / 7 |
| 65,536 | 0 / 0 / 0 | 7 / 0 / 0 | 0 / 0 | 7 / 7 |
| 98,304 | 0 / 0 / 0 | 7 / 0 / 0 | 0 / 0 | 7 / 7 |

所有checkpoint／suite的配對clean新增、喪失、共同成功均0，共同失敗7；signed再接觸及loaded再接觸均0。正常CP0七例首次為 `FORBIDDEN_AIRFRAME_FIRST_TOUCH`，同tick也有body loading，之後 `FLIGHT_VOLUME_EXIT`；同tick次序UNKNOWN。其餘三節點正常入口每臂每組七例皆 `NO_SIGNED_TOUCH`／`PRECONTACT_SPEED_LIMIT`。四節點晚起點全部 `QUALIFIED`，之後 `FLIGHT_VOLUME_EXIT`，沒有恢復。

Final逐例失效時間（reset後；A/B，同單位ms）：

| Source ID | 正常入口速度超限 A / B | 晚起點空域退出 A / B |
|---|---:|---:|
| nominal | 204.9 / 195.1 | 660.4 / 596.2 |
| distance_minus | 204.9 / 195.1 | 660.4 / 596.2 |
| distance_plus | 204.9 / 195.1 | 660.4 / 596.2 |
| height_minus | 204.9 / 195.1 | 660.4 / 596.2 |
| height_plus | 204.9 / 195.1 | 660.4 / 596.2 |
| speed_minus | 205.9 / 196.1 | 660.4 / 596.3 |
| speed_plus | 203.9 / 194.1 | 660.4 / 596.3 |

本批final晚起點首觸落在reset後 **[5.1,5.2]ms**，2次接受命令、1個已完成控制區間、2個具先前motor更新的命令；不能沿用舊14例的[5.0,5.1]ms數字，亦不能當作學會正常進場。A/B最後晚起點都沒有body loading，但B更早越界，沒有測得恢復改善。

### 實際收到的學習訊號

僅讀保存reward帳本，沒有重新模擬或改評分。A的311/916個已結束episode、39,024個決策收到非零 `stabilization_excess`；B的400/1,039個episode、40,868個決策收到。B每個啟用決策的扣分中位數−0.007362，A−0.003631；reward公式及實際軌跡不同，這不是能力分數比較。B的.575/.595s起點佔40,734/40,868個有該訊號決策；0–.4s各起點沒有收到它，因為這批沒有達到其合格後啟用條件。

兩臂各27個episode曾拿到短暫 `stable_free`，A259/B331個決策，但沒有任何末尾0.5s恢復PASS或完整成功。精確啟用秒數不由非零決策數換算，保存rows未明列該時長，標UNKNOWN。以上統計只涵蓋已結束episode，排除17/33步的開放尾段；完整訓練帳本仍各98,304。可排除「候選完全沒接入／沒啟用」，不能由此唯一歸因於reward、critic或課程。

### 判定、保留及唯一下一工作

**NO_GO_RETAIN_BASELINE。** 未達正常入口≥3/7（含nominal及至少兩擾動軸），65,536與final都沒有相對提升，晚起點也沒有恢復。這否定本reward改項在這套固定課程／預算下足以帶來採用收益；不證明RL無法學、REFLEX方法普遍無效或狀態不可達。保留baseline reward作後續參照，**不表示baseline政策已可用**。不挑中途checkpoint、不調係數、不追加本批預算。

唯一推薦的後續工作是：**準備按恢復能力進階的單變量課程候選，reward固定為baseline。** 目前32,768及65,536評估仍0/7恢復，原課程卻照步數前移；這支持檢驗進階時機，尚不證明它是根因。下一輪先用現有reset／事件／GRU語義完成離線規格及測試：只有具名晚起點通過預登記恢復條件才前移，否則留在該階段且在固定總額度停止；正常入口的原完整任務gate不降低。新PPO／Native需獨立批准，本次沒有啟動。

### 證據與驗證

本批artifact根目錄：`.agents/runs/n1-r9-normal-entry/full-task-recovery-v1/`。

- `comparison.json`：凍結程式產生的正式決策；兩臂closed ledger及8份report共112例身份一致。
- `final-audit.json`：獨立保存資料核對PASS；CP0十四組A/B各23個physical/motor/action/GRU/value arrays exact，所有112例初態、mean-action輸出記錄、時間與事件一致性核對，**沒有新policy inference**。
- `postprocess/paired-cases.csv`、`results.json`、`reward-exposure.json`：56對完整個案及訓練分項。
- `postprocess/learning-curves.png`、`representative-replay.html`：預先選定A/B×CP0/final×nominal正常/晚起點，共8個保存資料clip，沒有新增replay rollout。HTML含58個embedded meshes、無外部資產依賴；JS syntax及Firefox離線render檢查PASS，見`artifact-validation.json`及`replay-preview.png`。原write-once匯出receipt的browser NOT_RUN為較早階段記錄，另存後續render證據，未覆寫它。
- 先前60項CPU/CUDA tests PASS receipt保留，沒有為累積數目重跑；本輪實際新增為196,608環境決策／3,072次PPO update／112 Native evaluation，後處理0新增physics／inference。

最終checkpoint：A `baseline/checkpoints/checkpoint-098304.pt` SHA `2ec6de38e987797a56167098431ef852e9b81329860794a485ee462d95f7fc0c`；B `candidate/checkpoints/checkpoint-098304.pt` SHA `d13f754e8f37ac2e5d314e564fad003249ff85b78340c0d2697a32e0be2c0a89`。完整Actor/Critic、optimizer／ValueNorm／RNG／sampler皆存於原格式；本批未發生resume。已closed的run不可再續跑。

程式與配置保留僅供重現本批結果，候選不設為預設；現有baseline預設未改，無需破壞性回退其他WIP。歷史Phase4／Fixed A／R8／R9／R9.1與witness均未重跑或覆寫。單seed、單來源族；獨立泛化、舊braking/terminal retention、導航交回與官方接觸事件判定均未在本批評估。零新增replay rollout、無commit/push／5060／硬體操作。全部額度結案。

**後續設計釐清（2026-11-23）：** 使用者要求檢討原reward；上述No-Go及全部數據不變。「保留baseline」不代表原設計足夠，原只改課程的建議不能當已證根因。接觸前對齊／點速、恢復方向與門控、事件品質及終點折扣的具體文獻對照見[研究設計§7.6](design_baseonresearch.md)。下一個最小建議先做reward設計與離線反例比較；新配置／PPO／Native未批准。


## 2026-11-24：接觸前 reward v2 配對實驗 — COMPLETE / Scientific No-Go

**CONFIRMED：`N1-R9-full-task-approach-v2` 已按新授權完整結案，`NO_GO_RETAIN_BASELINE`。** 這是原 baseline reward 對 `balanced_potential_v2` 的單變量開發試驗；兩臂均無 REFLEX 恢復改項。保留 baseline 作研究對照，不表示原 reward 已完善或 Actor 可執行任務。修訂公式與文獻改編見[研究設計 §7.12](design_baseonresearch.md)。本輪停止，不另起下一批。

### 身份、實作與資源

Study SHA256 `385e81b66762877db6ddb05b584889470f43955b2463668f0e2b5f06e6eddb81`，102 frozen pins。A/B 各98,304 consumed＝trained、1,536 PPO updates、56 Native evaluations；合196,608／112，0 abandoned／重啟／替補／額外replay rollout。兩臂 exit0、closed=true、沒有 technical-failure receipt。牆鐘估計A6,985.77s（116.43min）、B5,685.63s（94.76min），共211.19min，含固定評估；由保存start到completed檔時間計算，不含launcher前後開銷。

新模組 `full_task_approach_v2` 與兩份v2配置，接入原reward ledger→rollout→GAE/return→PPO；6個既有程式／tests修改、4個新檔，精確差分在本批`implementation.patch`。位置／對齊／法向點速／切向點速／角速率各自先有界，再同點等權聯合；寬窄尺度各半，取消遠場near抑制。幅度.29500012876827675由保存CP0首64拍的預登記GAE尺度規則一次算定。原Actor/Critic、GRU、reset／課程、PPO、CTBR、physics／geometry／scorer及門檻不變。

**跨輪身份不可混同。** 前輪recovery-v1在CUDA，本輪兩臂在CPU；兩輪相同seed42724、初始化weights、reset bank和物理metadata，但第一個隨機raw action已不同，早於任何PPO update。因此前輪late body0/7與本輪7/7不是相同隨機試驗的重現比較，亦不能歸因於改了baseline reward。裝置／隨機流差異有直接保存證據，但未隔離其對最終結果的全部因果。本輪A/B則CP0 Actor、Critic、ValueNorm、CPU RNG、reset／模型及首次更新前64拍observation/action/command/logprob/value exact一致；14組CP0各23個保存陣列亦exact。證據見`postprocess/historical-device-check.json`。

### 固定Native結果

每格分母7，是同一相關synthetic來源族的具名development案例，不是獨立heldout。Q=合格首觸，R=Q後恢復，C=乾淨完整任務，Body=全程任意機身受載。

| Checkpoint | Normal A / B：Q,R,C | Normal Body A / B | Late A / B：Q,R,C | Late Body A / B |
|---|---|---|---|---|
| 0 | 0,0,0 / 0,0,0 | 7 / 7 | 7,0,0 / 7,0,0 | 0 / 0 |
| 32,768 | 0,0,0 / 0,0,0 | 0 / 0 | 7,0,0 / 7,0,0 | 7 / 0 |
| 65,536 | 0,0,0 / 0,0,0 | 7 / 0 | 7,0,0 / 7,0,0 | 0 / 0 |
| 98,304 | 0,0,0 / 0,0,0 | 0 / 0 | 7,0,0 / 7,0,0 | 7 / 7 |

各checkpoint兩臂normal／late都7/7硬失敗；所有分組clean新增、喪失、共同成功皆0。65,536正常A非法首觸／body，B尚未觸板即speed-limit；這個中間checkpoint的body減少不能代替合格任務改善。Final正常A首觸前speed-limit、B首觸前tilt-limit；final晚起點兩臂皆有signed及loaded再接觸7/7，再body7/7。32,768晚起點body A7/B0的差異沒有保留至final。

Final逐例時間均以reset為0；normal reset為來源t0，late為來源t=.595s。Body是最早完整任務否決事件，通常早於終止模擬的hard failure，兩者分列。

| Source | Normal A → B（首次硬失敗，ms） | Late A → B（首次body，ms） | Late A → B（終止硬失敗，ms） |
|---|---|---|---|
| nominal | speed 307.3 → tilt 443.9 | 96.4 → 99.1 | allocation 250.0 → allocation 205.0 |
| distance_minus | speed 307.3 → tilt 443.9 | 96.6 → 99.1 | allocation 245.0 → allocation 205.0 |
| distance_plus | speed 307.3 → tilt 443.9 | 96.8 → 99.3 | exit 680.2 → allocation 215.0 |
| height_minus | speed 307.3 → tilt 443.9 | 96.6 → 99.3 | exit 646.8 → exit 420.4 |
| height_plus | speed 307.3 → tilt 443.9 | 96.7 → 99.2 | allocation 245.0 → allocation 200.0 |
| speed_minus | speed 308.5 → tilt 443.9 | 96.9 → 99.3 | allocation 305.0 → exit 411.7 |
| speed_plus | speed 306.1 → tilt 443.9 | 96.5 → 99.0 | exit 371.9 → allocation 220.0 |

Final late首觸全在reset後[5.0,5.1]ms，來源絕對時間約.6001s；之前2次accepted CTBR、只有1個完整控制區間，不是已學會正常進場的證據。首觸後A在96.4–96.9ms、B在99.0–99.3ms首次body；B多維持數毫秒不構成恢復能力。最終硬失敗A4allocation／3exit，B5allocation／2exit。全部正常與晚起點都未完成原3−source_time的乾淨任務時限。

### 學習曝光與可支持的判斷

B新approach項在882個完成訓練episode中全部出現，非零36,907拍／98,250拍（37.56%），正10,962／負25,945；第一階段1,752／32,768（5.35%），不是先前乾淨參照預估的.828%。原baseline恢復誤差A作用25,257拍、B39,641拍；所以不能用「沒接入」或「恢復完全沒有訊號」解釋本次No-Go。A完成訓練843episodes、326合格；B882episodes、389合格；兩臂訓練恢復與clean均0。這些隨機訓練分母、回報及reset訪問數不等於固定Native政策效果。

A尾段8拍、B54拍已用於更新但episode未完，保留為`BUDGET_CUT_NOT_TASK_TERMINATION`；從完整episode曝光與成功／失敗分母排除，不是abandoned或未訓練額度。

**封存normal nominal的窄範圍方向核對（事後診斷，不再選參）。** B在.2→.3s仍選同一底片點7，Phi .454675→.471453，但板面對齊誤差22.689°→33.061°；位置／速度／角速率品質抵銷對齊退化，確有分項補償。然而該20拍重建PBRS全為負，合計−.00879356，因此沒有正的PBRS數值；但是否相對其他動作產生正advantage並強化了旋轉仍UNKNOWN，不能由reward符號代替政策梯度因果分析。B最終world tilt60.008°觸發原60°precontact gate，COM速度1.8815m/s，選點法向／切向速度.5214／1.8116m/s，仍離板.1481m且板外偏差.1491m；不是只差放寬首觸8°。A最終速度2.00012m/s、點法向1.6610m/s，雖間隙.0303m仍板外.2267m。這些是保存幾何／運動事實，不能由mean-eval軌跡唯一倒推訓練原因。`postprocess/normal-direction-check.json`記29個來源hash與零新物理計算範圍。

**最強剩餘能力缺口：** 正常入口的轉姿態／點速度／位置協同仍未形成，而即將合格首觸的起點也未建立持續分離與穩定自由飛行。已確認新訊號接入，未隔離reset分布、事件歷史、探索、reward或PPO誰是首要原因；本次不能否定所有接觸前reward方法。PBRS保留同初態完整折扣排序，沒有修正baseline本身的任務偏好。

### 決策、下一個最小辨別提案及停止

未達65,536及final正常clean相對改善、final≥3/7含nominal／至少兩擾動軸，因此不採用B，不改baseline預設，也不部署任一checkpoint。候選程式／具名配置僅保留為可重現實驗，沒有新的開訓授權。修訂前WIP的精確快照、6舊檔／4新檔回退清單和guard保留；`rollback.py`只完成dry check，沒有覆蓋其他工作或刪除歷史證據。

**唯一下一提案（NOT_RUN，需獨立批准）：零PPO、最多14次Native的直接恢復起點辨別。** A/B final × 相同七筆同源「接觸已清空、但仍未穩定」witness狀態，各一次；按預先指定首個符合條件的控制邊界取樣，不能看policy結果挑起點。固定完整物理／actual與held motor／前命令及apply time、coldGRU、mean-action、原剩餘horizon與安全／恢復門檻。現有late結果和witness只作封存參照，不重跑、不把witness前段合格記為Actor成果。

若直接恢復起點仍兩臂0/7，這批近板自由飛行恢復能力仍未建立，進一步支持研究專門恢復練習狀態的假設；若有恢復而late皆失敗，優先研究接觸／分離過渡及歷史，不能單獨歸因GRU。最早前置缺項是postcontact branch事件／scorer帳本和完整還原的CPU preflight；不足即BLOCKED，不填造事件。來源／還原不符、非有限或技術錯誤即停，不補抽或追加；診斷通過也不自動批准訓練。

### 驗證、證據與回放

48唯一CPU／tensor checks PASS；原receipt不重跑覆寫。38封存原檔／45視圖、完整折扣消去殘差≤2.75e−15；不是政策改善。完成後102pins、112逐例身份／還原／mean-action／預算及原判定重算PASS；earliest-failure／recontact／touch-control標記沿用原evaluator，未冒稱獨立重做scorer。另以歷史保存資料測了回放schema／資產及接觸事件取樣，未新增物理。

原始證據在`.agents/runs/n1-r9-normal-entry/full-task-approach-v2/`：`comparison.json`、兩臂四checkpoint／各56eval／ledger／learning與episodes；`postprocess/final-audit.json`、`reward-exposure.json`、`results.json`及`paired-cases.csv`（56對）。學習曲線為`learning-curves.png`；八條預先指定CP0/final×A/B×normal/late nominal存於`representative-replay.html`，使用保存姿態及接觸事件，不新增rollout。Firefox初始雙視角render PASS；全八clip互動未全面測試。官方impact、實機、獨立泛化均NOT_EVALUATED或NOT_ESTABLISHED。0 commit/push，保護既有WIP及13個tracked deletions。
