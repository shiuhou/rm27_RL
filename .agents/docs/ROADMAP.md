# RM27 Agile Flight RL — ROADMAP

**Version:** 1.4

**Date:** 2026-12-03 Asia/Shanghai

<a id="current-status"></a>

## Current status

**2026-12-04 · Scope correction.** Civil horizontal landing runs created from an incorrect prompt are retained only under `OUT_OF_SCOPE_WRONG_PROMPT`. They add zero Contact, Recovery, or research-contact-surface denominator and do not change the valid Contact status below.

**2026-12-04 · Contact environment and Direct PPO pilot.** `ContactEnvironment` now owns the reusable M2 task interface and `AirframeModel` owns per-airframe mass, inertia, actuator, MJCF and collision identity. The registered ASM2 instance passed 0.1 ms physics / 5 ms control conformance. A one-seed CPU Direct PPO pilot completed 2,048 control decisions and 32 updates over 15 train recipes. The fixed paired baseline diagnostic was 0/1 before and 0/1 after, both `UNLOADED_FIRST_TOUCH`. This is an executable negative pilot result with no demonstrated contact capability, not formal generalization. M2 development/test comparison, multi-seed methods comparison, Recovery and Single Policy remain unstarted.

**2026-12-04 上海 · Contact。** 歷史審計結案。水平有限平台的無動力落座及平台外負對照已取得物理紀錄。原 M2 PPO 入口缺失，獨立閉環對接實驗 BLOCKED，訓練與策略評估 NOT_RUN。具體阻塞及收據見 [活動 PLAN §0](../plans/plan_new_airframe_phase0_01.md)。Recovery 獨立，Single Policy 未啟動。

**2026-12-03 · M3.2-R Reward Alignment 已結案。** Ver2 非接觸航線的速度誤差 reward 達到預登記的候選保留條件。固定終點在預留樣本的完整航線由 6/64 提升至 14/64，懸停由 59/64 提升至 64/64。航線能力仍低於 58/64。CP200 續作歷史懸停基線，接續決策待使用者審查。

**2026-12-03 · M3.2 通用自由飛行遷移與保留實驗結案。** Ver2 150 g 空場，固定 CP360 航點全程 9/64（父本 11/64、中點 15/64），獨立原版懸停 63/64（父本與中點各 64/64）。本輪保住懸停樣本門檻，航點能力及轉移收益均未達標。CP200 保留為懸停基線。M3.3 True History、M3.4 Asymmetric Critic 為條件式，M4 架構選型、M5 泛化、M6 多技能策略待決。ASM2 接觸與 Recovery 的分母無新增。詳唯一 PLAN §0。

**2026-12-03 · M3.1 實驗完成並停止；PPO仍有學習空間，穩定收斂未證。** 同PPO/MLP從CP40續至固定CP200（新增20,971,520transitions，訓練process80.68s）。Development 47/64→63/64、舊47全保留；fresh同分布seed配對41/64→61/64，救回22但失去2。兩末端樣本都達58/64門檻，CP80/120卻曾32/64、1/64，故不稱單調／可靠收斂。所有384評估保存，完整reset配對／五learner restore／raw重評通過；來源與M2-R原件未改。保留CP200為Ver2非接觸研究候選，非ASM2/Contact/真機能力。下一建議先查更新穩定與能力保留；M3.2 True History、M3.3 Asymmetric、M4架構、M5泛化、M6 Single Policy仍待定，未啟動。來源見唯一PLAN §0及`.agents/runs/m3-1-ppo-convergence-20261203/completed.json`。

**身份更正（CONFIRMED source audit）。** 前輪handoff的「ASM2 flight profile」寫錯；M2-R實際是`simpleflight_lab.rm27`的Ver2 150g自由飛行proxy、工程估值致動模型，並非ASM2 142g／全CAD模型。M3.1保持同Ver2模型，不將其結果改名為ASM2或Contact能力。舊收據原件保留，更正適用於後續引用。

**2026-12-03 · M2-R Direct RL Baseline complete.** The Contact line returned to the V3/Plan A PPO and Direct-CTBR path. The former M2 prototype remains `INVALID_EXPERIMENT_NOT_METHOD_RESULT` with scientific denominator zero. One fresh PPO/MLP run used the existing SimpleFlight RM27 free-flight hover environment for 5,242,880 transitions and produced a finite checkpoint. Independent held-out evaluation finished 64/64 episodes with 47/64 passing the hover gate (73.44%, below the 90% gate). This is a reusable algorithm baseline and a negative capability result, not an RM27 Contact result. The complete receipt, curves, raw trace and replays are under `.agents/runs/m2-r-ppo-baseline-20261203/`; no M3 work was started.

**2026-12-03 · Contact M2.0 規格完成（規格文件狀態）。** M1離線重審已完成，Cubic／Compact與父Actor按hash凍結為歷史對照；BC／Direct RL保持候選，模型式控制作共同對照。M2.0 已凍結獨立非黏附有限矩形平台、22D共同觀測、normalized CTBR／共同致動鏈、接觸事件與終止語義、15/12/12 recipe split，以及教師／物理步／更新／推理／CPU wall／solver 成本上限。規格見 [CONTACT_METHOD_BENCHMARK_M2.md](CONTACT_METHOD_BENCHMARK_M2.md) 與 [rm27_m2_method_benchmark_v1.json](../../configs/rm27_m2_method_benchmark_v1.json)；實際 M2 執行狀態由下一段與唯一 PLAN §0 維護。M3泛化保留、M4共同策略研究後置，Recovery未被本輪操作。

**2026-12-03 · M2 原型執行已撤回；formal comparison NOT_RUN。** 使用者要求轉入 Execution 後，曾啟動 M2a/M2b/M2c 原型 runner；事後核對確認其臨時接觸幾何、模型預測、PPO/BC 實作與 raw conformance 不符合可採信比較條件。所有收據均標為 `INVALID_EXPERIMENT_NOT_METHOD_RESULT`、scientific denominator=0，保留於 `.agents/runs/contact-m2a-20261203/` 和 `.agents/runs/contact-m2-methods-20261203/`。兩個原型 runner 已刪除，沒有把 2/5、2/5、0/4 寫成方法結果；formal 3-seed、M3 independent-source generalization 尚未執行。下一個有效算法里程碑需在單一執行入口完成可採信的環境／方法／trace接線後重新登記，不能再使用本輪原型。

**2026-12-03 · Contact舊弧線對照完成，未新增能力評估。** 找回Phase 2／3規劃回授示範及優化前段→Fixed A的舊弧線；三者先向外退再下降回正，非全程RL或實際爬升，與最新帶速入口不matched。分線1024與最新native nominal整份states／motor thrust exact相同，近直線不是分線後才出現；同初態換PX4的保存結果顯示轉姿／減速較晚，不能由線形單獨推斷可行性。七航次同尺度回放與原始hash／數值對照已交付；Node互動harness PASS，瀏覽器預覽timeout、pixel未驗。0physics／訓練；接觸及恢復能力分母、原scorer與closed budgets不變。詳唯一PLAN §0及導航入口證據的軌跡比較段。

**2026-12-02 · Recovery保存交付同步（截至15:36 UTC；本主線只讀核對）。** 新候選90803904…已完成M10–13登記範圍：六帶速開發起點恢復6/6、同航次普通導航6/6；兩預留混合來源新舊／PD各7/7，最差漂移／掉高改善；橫滾複合14點0/14→10/14、正俯仰4/14→5/14、正俯仰複合7/14→8/14，保住舊成功。M12–13含168結果／82新與86沿用；M14–15尚無完成收據。主線核對相關17檔hash，未重跑恢復或改其工作樹。仍非同Actor接觸＋恢復或PX4／真機資格。根handoff已按使用者要求完整整理兩線分開至今25節歷程，詳唯一PLAN §0；下方舊進度保留歷史身份。

**2026-12-02 · CONFIRMED／Contact規則審查：過早終止的語義落差已定位，修正尚未實作。** SPEC §4.3於11月25日允許其他部位先觸後再完成有效機腹接觸；現行scorer與PX4 adapter仍按首次碰觸拒絕即停。故下列PX4 0/1限定舊first-contact契約；其後底面接觸／恢復能力UNKNOWN，截斷trace不可重評出不存在的後段。建議版本化分開「事件不合格」與「整趟終止」，保留底面幾何／對齊／受載，先只對照接觸順序語義；暫定速度／角度門檻另審，不全數自動降為偏好。本次0新航次／訓練，原scorer／收據不改；詳唯一PLAN §0。

**2026-12-02 · CONFIRMED：原Actor→真PX4閉環已完成，接線驗證PASS、接觸0/1。** `px4-contact-actor-20261202` 唯一normal/nominal入口三次技術執行均在.5416s機身先觸，非三個獨立案例。最後109/109命令與PX4 ULog逐值／時鐘一致；觀測、mean／hidden／decoder及原scorer獨立重算exact，判定後零physics。權重／PID／物理／判準未改；前兩次記錄收尾不完整保留，最後用獨立post-episode時鐘完成logger收尾，完整integration不動。4項unit tests PASS；4/4 launches、實際124.317s／19248步，保守扣271.680/600s與43832/100000步，CPU1/GPU0/訓練0，study closed。真值Actor、synthetic帶速reset與diagnostic EV+IMU的限制保留；非光流／導航接入／真機資格。回放靜態checks PASS，瀏覽器互動NOT_VERIFIED。下一先讀保存指令／gyro／motor定位偏離，不盲調PID或追加訓練；詳唯一PLAN §0。下方Actor NOT_RUN為上一批歷史狀態。


**2026-12-02 America/New_York · 真PX4 SITL接線已有實證；Actor閉環尚未執行。** 接收ceo5060正式包並驗5152 hashes，原PX4 v1.17.0 binary在4090實跑，CTBR200Hz→PX4→HIL250Hz→原ASM2 Native10kHz。4介面／terminal保存tests PASS；原保存輸入重播於.5945s合格，換PX4同輸入於.5338/.5339s因接觸速度拒絕（同一來源的兩次技術執行，非Actor分母）。三trace原scorer重算exact、判定當拍停止；最後partial HIL及完整integration已保存。小幅三軸方向有響應，yaw較慢且超調，未驗頻寬。固定pose初始化／帶速synthetic reset、numerical EV+IMU與舊控制器history不同；逐命令接受／source clock尚未證明，下一先閉合該接口，再接原Actor正常入口閉環。CPU1五次129.357s／44622積分步，GPU0／訓練0，study closed；無5060代執行／真機。工程不等於SITL接觸能力或真機資格，詳唯一PLAN §0。

**2026-12-02 使用者重申／CONFIRMED：本contact session只驗接觸。** 從正常入口至獨立判定器確認合格接觸，即為本分項成功終點；不得再以合格後的body受載、越界、分離或恢復否決接觸成功。接觸幾何／對齊／實際受載等判準仍沿既有scorer，不因縮短任務而放寬，也不新增「精確中心重合」或停留時間數值。恢復線與未來同Actor完整整合另有分母。舊study的全尾段與clean數據保留歷史身份，不當本session必要成功條件。 本輪已按qualified重製接觸圖，所選16/16保留、2/2新教、1/6未教不變，0新physics。此處原提出的接觸專用停止接線，現已由上方PX4 adapter及重播驗證補上；Actor閉環仍另待；下列full-task數字屬既有歷史診斷。

**2026-12-02 America/New_York · Contact M4教師／修正持續性比較完成，有局部增益及退化。** 2真學生教師查詢通過後，3候選共84新航次；所選研究候選cubic-expanded-data保留原16/16，教過入口2/2、其他未教鄰點1/6。只改核的候選為0/2、1/6，只加資料為2/2、0/6，不能外推廣泛泛化。未教點仍5/6失敗，兩例新增機身受載185／3筆；各候選full-task0/28、全部越界。112保存Actor評分及28,326拍mean/hidden重算exact，另2教師評分一致。CPU1扣額828.339/3600秒、4,508,932步，帳本closed；模型只保留為局部研究，穩健性未驗收、獨立導航仍BLOCKED。下一先以保存資料定位兩個新增受載反例；具體來源、去留及授權見唯一PLAN §0。研究接觸面命名與正式目標不變。

**2026-12-01 America/New_York · Contact M4局部量測完成，穩健性NOT_SUPPORTED。** 固定M3／父模型在48新入口配對（96flights）：原首觸parent1/48、M3 2/48；Q且body0皆0/48。兩中心各8個最近鄰M3均0/8；新增機身受載7pair、消除3pair。M3歷史中心修正啟用99/101拍，新pitch僅1–8、新lateral0–2拍，有限支撐未持續修正偏離軌跡；原M3 7/7＋7/7＋2/6僅保留已知點資格，不升格穩健包線。M4.1/局部M4.2完成、M4.3獨立導航評估仍BLOCKED；無新學習。CPU1扣額866.690/1800s、1214697步closed，100保存scorer/初態、24852mean/hidden exact；配對結果圖/CSV/真回放已交付。下一需另訂真neighbor教師可行/修正與保留比較，精確來源及授權見唯一PLAN §0。

**2026-12-01 · Contact M3 COMPLETE（有限同族開發集）。** 同一compact hidden-state residual Actor在原scorer下normal7/7、small7/7、large2/6，含pitch_plus/lateral_minus，16必需案例全程body0；20逐例scorer/初態/連續hidden/mean推論exact。父49D/128GRU與輸出基線保持，新增200個局部修正centers；是具名非參數模仿架構候選，無case/time/reference輸入，非PPO/heldout/導航包線資格。四個其他large仍失敗；20尾段越界、full-task0/20，新Actor恢復NOT_RUN。真SIGTERM partial持久化已驗。新總帳本closed：CPU1扣額554.567/7200s、GPU0；40完整flights＋50步中斷smoke，無追加資源。selected Actor409c6c91…179014f、來源及去留見唯一PLAN §0和contact_teacher study completed/qualification；回放與checkpoint已交付。

**2026-12-01 · Contact M3 BC32否決，保留新1024。** 用兩段已驗教師修正＋14條保留前段的equal-weight BC，32updates後已完成正常三例由父3/3→0/3，均機身先觸，違反保留gate；128不續訓。評估另遭SIGTERM143，20例中3完成/1已charge中斷/16未跑，不能寫正常0/7或新擾動收益；來源UNKNOWN、所有原始中斷紀錄保留。修正MSE下降約41%但保留漂移、局部梯度相反，下一先設計有明確保留約束的更新及可靠中斷保存，再登記新pilot。M1小幅7/7/大幅0/6、M2早教師2/2仍是上一批獨立結果；沒有新Actor擴包線或warm恢復能力。科學No-Go及資源closure見唯一PLAN §0，當前接觸作業已退出。

**2026-11-30 · Contact耦合入口量測完成，兩個新失敗已有局部教師修正。** 凍結新1024第一級7/7合格、scale-six0/6（五有效區外、一機身先觸）；13新航次均為同族dev，不是導航包線。選兩真失敗狀態，24D全軸教師absolute.350查詢0/2，較早.150查詢2/2於.6432/.6508合格且至.700s body0/hard0。只證兩點教師可行，Actor未更新，恢復/完整任務未改善。13+4保存scorer重算exact、4必要tests PASS；全部批closed，接觸槽空閒。恢復線local512已closed且無local stable成功，尚不整合。下一M3為已驗修正示範＋原能力保留的有界BC pilot，NOT_RUN；廣泛DAgger仍缺任意狀態教師證據。這裡M1/M2/M3是contact session工作包，非下方全專案同名里程碑的晉級。原始結果與資源只在唯一PLAN §0維護。

**2026-11-30 · 新接觸 session 已接手；首批教師接口完成局部證據。** 原BC2048失敗speed_plus在真0.550s狀態重新求解，詳細Native於0.6044s合格接觸、後綴body0/hard0（教師1/1，非Actor增益）；0.600s查詢無觸、PPO0.310s查詢仍速度拒絕及body受載，不能宣稱任意學生狀態教師或連續可行域。修正signed residual罰項抵銷缺陷，4tests與3/3保存scorer重算PASS，三批closed、0權重訓練。保留新1024正常7/7＋獨立冷恢復2/3；其七個真離板完整state/GRU/事件交換已匯出，與恢復線兩個合成half-hover起點仍有致動差異。接觸槽已空，恢復線單CPU局部研究另行進行，warm全程NOT_RUN。下一先以新1024驗合理耦合入口dev，再依真偏離選教師/擴示範；唯一PLAN §0維護預算與結果，以下舊暫停僅屬前session。

**2026-11-30 · 主線已收尾停止，Goal PAUSED、未完成。** recovery_goal_init正式完成1024BC更新／305.496584秒／33新Native，347pins一致、ledger.closed=true。保留同權重正常接觸7/7與獨立恢復2/3；正常board-goal全程仍0/7，warm-continuous只有草稿，prepare/run均NOT_RUN。08:51 UTC實查無本session研究作業，子Agent已結束，兩個單CPU槽已釋出。使用者自行重開接觸（總排程/文件/整合）與恢復（獨立workspace/權重）session；恢復樹目前僅乾淨Git基線，需選取現行最小WIP/資料。最終checkpoint、原始產物及未完成檢查見根handoff與唯一PLAN §0；下方ACTIVE/即將啟動均為歷史，不能據此重啟。

**2026-11-30 · 使用者確認接觸／恢復並行。** 主session負責接觸穩健性、教師／DAgger決策、總排程與整合；獨立恢復session使用不同worktree／checkpoint，從物理合理的對齊貼板／剛離板狀態學退離與穩定，再納入偏差和真Actor觸後分布。接觸BC2048凍結保留，原混合512評估由主線收尾後交接後續恢復。局部恢復不要求同步學接近，最終仍驗同Actor正常入口連續任務。責任、資料與資源交接沿唯一PLAN §0的parallel-contact-recovery；此為研究安排更新，沒有新能力結果。

**2026-11-30 · V3 方法已接入能力決策。** 接觸保留／獨立恢復／同趟連續的順序不變；現在準備偏離狀態的教師查詢能力，於下一次恢復端點／候選 review 決定 DAgger pilot、擴展示範或教師缺件處理。再次 PPO 前先處理已見的能力退化並設父模型保留對照；資料覆蓋、時序資訊、phase、物理回饋、估測與 randomization 均依具體失敗觸發，不預設全用。廣入口泛化須獨立 source-family 評估，不能由同族6/7替代。具體條件、實作與去留只維護在[唯一 PLAN 的 V3 方法接入條目](../plans/plan_new_airframe_phase0_01.md#v3-method-adoption)；本次僅計畫更新，沒有新訓練或驗收結果。

**2026-11-30當前：具名規劃器示範初始化已使Actor從正常入口完成5/7→6/7合格接觸，恢復/full仍0/7。** 三端點body受載0；真正t0由Actor自行接近、制動、轉姿，初始化同族開發能力可保留，不宣稱獨立泛化、PPO收益或優於原7/7witness。BC2048／156.482秒／21新評估已closed，選2048 Actor。以此父模型開始的PPO2048 pilot已實跑61.858秒，父6/7→0/7並body7/7，已停止不resume；14探索全無Q，不能無假說加時。保留BC2048，下一同Actor以明示研究retreat goal學獨立恢復、同時蒸餾既有接觸；只重用PD3保存示範，目標保持正常6/7並新增獨立恢復，之後才驗warm GRU連續全程。正常直接成本從未訓mean的32k候選仍保存停止（normal0/7）；舊frontier/noise/gamma與控制/PD對照不重跑。下一仍是接觸穩健性、同Actor獨立恢復及連續完整任務。Goal ACTIVE，唯一PLAN §0記排程。

**2026-11-30最新：近起點保持原命令已5/7，Actor6/7不作主線進展；兩訓練已保存停止。** 原.45來源已代做接近、減速、轉姿，保持predecessor CTBR也有5/7合格，Actor僅多nominal一例；保持Actor第一命令0/7。正常入口與恢復仍0/7。15例診斷含1原tape等價、14固定命令，共91616步/0PPO已closed，不再補試。noise292864、gamma94208完整batch停止、零遺失、容器退出、禁止原批resume；未到noisefinal與gamma98/196k記NOT_RUN，非方法全盤否定。真Actor觸後PD3/3而coldActor0/3仍只證控制可行性。使用者要求先判斷合理性、避免多餘實驗；下一先重建能教正常進場的學習問題，不因局部接觸或工程檢查繼續加時。Goal仍ACTIVE未完成，身份及下一動作維護在唯一PLAN §0。

**2026-11-30 · 以下為collection啟動前的歷史階段紀錄。** value-clip與mixed reset兩批各98,304拍／70評估皆結案，normal首觸0/7、late恢復0/7，未採用為能力baseline。mixed訓練4,051.867秒，144來源未變，所有失敗與checkpoint保留。接觸子目標候選已在另一隔離樹完成16項測試、178-input freeze並實際啟動，CP0十四例exact、2,048pilot103.632秒通過後同作業續至98,304上限；normal仍0/7、late恢復0/7。正式mean仍評完整飛行，Goal未完成。接觸CP32,768仍normal0/7／late恢復0/7，已看保存回放及狀態反應診斷；下一2048拍收集再更新候選已完成19項tensor測試和212-input freeze，尚未啟訓。唯一PLAN §0為當前作業與下一動作權威。

**2026-11-28 · 合併擾動的無接觸懸停閉迴路對照已結案。** PD 與凍結 Ver2 Track 各 13/13 通過原穩定門檻。末尾半秒最大位置誤差分別為 0.092 cm 與 4.01 cm。保留為同一無碰撞模型的自由飛行證據，完整任務的進場、接觸、分離與續飛本輪未評估。[逐例結果](../runs/asm2-flight/v3-perturbed-hover/review.json)

**2026-11-28 · v3 無接觸致動診斷結案。** MuJoCo 3.12.0 下重現原 PD 25/25 及凍結 Ver2 Track 24/25，兩組歷史狀態、命令和馬達資料逐元素相同。新增離線推力估計比較，完整歷史在已知模型與初態下通過數值一致性，16 拍窗有個案退化。保留作離線診斷，閉迴路觀測變更仍需證據。接觸、分離與觸後飛行本輪未評估。最新工程結果、重現命令與限制見唯一 PLAN §0。[逐例原始結果](../runs/asm2-flight/v3-actuator-history/review.json)

2026-11-25 最新討論：第一階段優先接觸，恢復分開練，後續再驗同趟串接。指定機腹先接觸是品質偏好；其他部位先碰、之後機腹有效接觸也算接觸成功，品質較低。機腹先碰後擦、貼板和滑動可接受。落地結束當次空中恢復，保留先前接觸分項。恢復要求在空中且速度可控，偏好板前方、可辨識綠燈的區域。實際辨識及空域邊界尚待量測，第二次接觸尚非本輪驗收。約 5 ms 貼板起點排除能力分母。這是新需求，舊評分維持歷史身份。

此區是當前研究狀態與優先級的唯一摘要。下方帶日期的結果、提案與「下一步」保留其歷史語境。精確消耗與結案以各 study 的保存 ledger／completed receipt 為準，不能由文件時間推定進程仍存活。

**2026-11-24 · 研究重整已交付，新增實驗暫停。** 目前要交付的是同一 Actor 從有容許偏差的帶速入口完成指定底面輕觸、主動分離與穩定自由飛行。正常入口最終兩臂均 0/7 合格首觸。觸前約 5 ms 接手均 7/7 合格、0/7 恢復。直接從已離板狀態接手的能力尚未測。門檻依據、方法取捨與可否證的訓練設計統一收在[研究主線 §0](design_baseonresearch.md#research-line)。

| 需要交付的飛行能力 | 目前依賴與狀態 |
|---|---|
| 從合理的觸後狀態飛穩 | 先辨認有可用觀測、控制時間與剩餘空間的離板未穩狀態。直接起點未測。 |
| 自主完成輕觸且留下可恢復狀態 | 舊 contact-only Actor 有局部煞車技能。全程 Actor 缺可介入觸前組的證據。 |
| 同一 Actor 連續接觸、主動分離與恢復 | 需要連續命令及可歸因的離板。乾淨規劃軌跡屬模型可行例。 |
| 正常帶速入口及容許偏差下完成全程 | 同族開發組尚無政策成功，獨立導航來源的入口範圍待驗。 |
| 估測誤差、延遲與更廣入口下完成並交還控制 | 待狀態版全程及導航估測資料。 |

前兩項為可分開驗收的局部能力，練習先後由可用飛行資料決定。第一個實作工作包規格已定，以 8 個封存 Actor 案例及 1 個規劃參照標出「哪些事件前仍有有效控制機會」，再決定觸前、離板後或混合練習的去留。工作包實作尚未開始，所有實驗預算已關閉。量化分母、可觀看交付、失敗分支和停止條件維護在唯一活動 PLAN §0。以下 M0–M8 及有日期的 study 保留原任務、原分母與原結案身份。

**最新研究結案（2026-11-24 UTC）：** `N1-R9-full-task-approach-v2`完成A/B各98,304 trained=consumed／56Native，0abandoned／重啟／extra replay；102pins與112逐例核對PASS。**Scientific No-Go，保留baseline對照，不採用候選或宣稱可用policy。** Final正常兩臂Q/R/clean皆0/7（A speed、B tilt）；late兩臂Q7/7、R/clean0/7、body與再觸7/7。候選approach確作用36,907個完成episode拍；不是沒接入。CPU工程與凍結試驗已完成，全部新額度關閉。當時提出的「直接恢復起點辨別」保留為歷史未批准提案；已由上方研究重整取代當前優先級，不自動進行preflight或14Native。原approach-v1 HOLD未訓練、recovery-v1 No-Go及觀測工具工作保持獨立。詳[完整結果](ASM2_NATIVE_FULL_TASK_PILOT.md)與[修訂設計§7.12](design_baseonresearch.md)。

**最近已完成訓練：** `full-task-recovery-v1`兩臂各98304／56，NO_GO_RETAIN_BASELINE；正常首觸0/7、late7/7，恢復／clean均0/7，全部額度結案。新potential不抹去此負結果，不代表原reward已理想；[原生結果](ASM2_NATIVE_FULL_TASK_PILOT.md)保持。

---

## 1. Roadmap Principles

- Milestone describes a capability/result, not a list of coding tasks.
- Each milestone has an explicit deliverable and evidence-based exit gate.
- A milestone is not PASS merely because code exists or training completed.
- Training does not start until the new airframe, contact task and evaluator are sufficiently defined.
- Old-model results remain historical evidence and are not silently transferred to the new model.
- Independent work may proceed in parallel only when dependencies allow it.

## 2. Overall Roadmap

| ID | Milestone | Status | Main dependency |
|---|---|---|---|
| M0 | New Airframe CAD & Design Freeze Candidate | COLLISION/MASS REVIEWED; design freeze pending | Contact-region intent and physical characterization |
| M1 | New Airframe Physical Model / Frozen Plant v0 | PROVISIONAL_FREE_FLIGHT_PASS; plant not frozen | Actuator/control characterization |
| M2 | Full-Underside Contact Contract & Conformance | Native and proxy fixtures pass | Impulse accounting and contact response conformance |
| M3 | Deterministic Feasibility & Validated Handover Set | Sampled simulated handovers verified | Navigation estimation, latency and broader reachability |
| M4 | Terminal Agile Contact Skill | Braking promotion gate passed | Broader approach coverage |
| M5 | Full Handover-Distribution Agile Policy | C1 and Native full-task pilot Scientific No-Go; normal model witnesses exist | New normal-entry learned competence; shared-runtime gates remain separate |
| M6 | Vision-Based Adaptation | NOT_STARTED | M5, perception/VIO interfaces |
| M7 | Sim-to-Real Flight / Contact Readiness | NOT_STARTED | M1–M6, safety authorization |
| M8 | Agile Contact + Recovery Integration | Native workflow PASS; final mean late-state full task0/7 under matched cold starts | Late stabilization and normal-entry learning remain unestablished |

### 2.1 N1/R9 研究路線（2026-11-18）

本路線整合「正常帶速導航 → 接管 → 敏捷接觸 → 分離 → 穩定恢復」的共同研究目標。以 [SPEC §4.2](SPEC.md#42-n1r9-共用研究邊界2026-11-18) 為需求、[DESIGN §6.5–6.6](DESIGN.md#65-n1r9-a-shared-scenario-consumer--fixed-handover-protocol) 為架構。以下為 gates，沒有日期承諾或自動預算。

| Gate / 工作包 | 最新狀態 | 交付與通過條件 | 未通過時 |
|---|---|---|---|
| G0 正式共用資料發布與 4090 身份驗收 | 新發布 `19846d09ec7d6da2d4e48c790be2b95b59a507be` 接收PASS；原 `9ea8051` 保留 | 203項artifact hashes／79 sources；6 records含3個RECORDED_SIM_ESTIMATED admitted states，一個admitted dev family | 身份與offline admission不等於runtime／完整任務資格 |
| **R9-A Shared Scenario Consumer / Fixed-handover Protocol** | **target-r1 45D與Fixed A shadow COMPLETE；整體BLOCKED** | 沿用已驗證3筆projection；新增4 CPU tests及3次非致動inference。新3 revisions、0 eligible／0 evaluated；非3個新獨立起點 | 下一milestone：同3筆source CTBR-to-motor離線語義closure；3×5ms physics已bitwise PASS，仍不訓練 |
| G1-R RL protocol readiness | BLOCKED；fixed-handover protocol 僅離線準備 | admitted published snapshots、Actor observation/normalizer/history、模型／scorer／時間相容性，以及 Direct-CTBR authority 語義需就緒；任何 native smoke 另批 | 不啟動 PPO；published REFERENCE_TRAJECTORY conformance 不替代 RL runtime readiness |
| **R9-B Controlled Learning Experiment** | **C1 COMPLETE / SCIENTIFIC NO-GO** | A/B各98304，612native；兩次完整learner回退，final earlier0/36 | 額度關閉；原24-row/48-rollout來源內diagnostic降為可選，未啟動；主線轉§2.2 |
| G2 Common Fixed-handover Capability | NOT_PASSED | 共用 scenario 上的分項 contact／separation／recovery／安全與 timing 結果；RL 新 anchor、跨來源與 retention 證據 | No-Go 也形成結果；不能由完成訓練宣稱能力成立 |
| G3 Full Navigation / Autonomous Handover | DEFERRED | 固定接管能力具覆蓋後，才研究各自接管選擇；所有合法 navigation attempts 作分母 | 不先訓練 discrete selector 迴避難例 |
| G4 Robustness / Hardware readiness | NOT_AUTHORIZED | 有依據的估測／時延／模型擾動、重複任務與尾部計算時延；硬體另有安全批准 | 不作真機／泛化聲稱 |

5060 的 N1-A/B/C 是獨立 Non-RL 路線與授權；4090 不執行其規劃器、native 預算或 remote 修改。共享的是正式資料和評分語義，RL observation、action、PPO 和 training pipeline 獨立。非 RL 的七條可行連接、幾何相似或同一來源相鄰 frames 不構成 RL 泛化。

#### 歷史證據與命名界線

| 歷史項目 | 已完成證據／判定 | 本路線用途 |
|---|---|---|
| Phase 4 | checkpoint-186368.pt，verified learned baseline | 保護與 regression reference，非完整接觸恢復能力 |
| Fixed A | checkpoint-196608.pt，continuation reference | 既有自主末段接觸對照，不當作一般導航入口 |
| R8 BC → PPO | A/B 各 393,216 transitions；BC 0/3，均 forbidden；B 中途 earlier 3/36 僅一 anchor，final/fresh earlier 0/36；Scientific No-Go | 保留全部正負結果，不重跑 |
| **歷史 R9 demo-regularized PPO** | 393,216 transitions，726 native/replay；final earlier 0/36，braking 25/36，terminal 30/30；No-Go | 證明較好 imitation 未形成 bridging；不是待做方法 |
| R9.1 corrective generator | 0/9 qualified corrections；1152 optimizer integrations，9 validations；refit/PPO 未跑 | 拒絕此有界 label generator，不推論全局不可達 |

歷史報告與凍結 `R9_EXPERIMENT_SPEC.md`、`R9_COMPARISON_PLAN.md`、`r9/` 等身份保持不變。為避免同名混淆，新工作一律寫 **N1/R9-A consumer**、**N1/R9-B controlled learning**；新實驗 ID 與機制尚未決定，不能覆用歷史 R9 config／輸出目錄。

附件將 regularizer 描述為「僅 CPU 實作、未訓練」與本機較新完成證據衝突，採本機原始 artifacts／最終報告為準。因此 R9-B 不預選 regularizer，需在 R9-A 後提出新的具體假設並獨立批准。完整恢復 gate 的來源與本地尚未驗證的邊界見 SPEC；本輪僅執行已授權的 R9-A CPU consumer／protocol 準備。

### 2.2 正常帶速進場與完整任務主線（2026-11-19）

承接使用者批准的計劃，先由 RL 研究反推有物理依據的候選進場，再請導航配合；不把「歷史更早幾幀」當真正任務。SPEC §4.3定義任務，DESIGN §6.7／§11記錄方法。這是本地設計路線，不將未完成的 shared-runtime gates 寫成 PASS，也不等待 G0 才做本地離線準備。

以下按實驗順序保留歷史進展。各段當時的未批准／下一工作不取代[目前摘要](#current-status)中的新 study 身份與有效額度。

| 工作順序 | 狀態 | 交付與下一 gate |
|---|---|---|
| 1. 任務／進場設計與CPU指標 | **COMPLETE，僅離線** | 8 Sobol名義＋8相關敏感度IDs凍結；13 CPU tests PASS；0 eligible／evaluated。導航數值仍REFERENCE_ONLY |
| 2. 有界正常進場接觸／恢復可行性 | **單例＋六個數值鄰近點COMPLETE** | §34.19同入口低速修正PASS；§34.20六個微擾點各自重規劃6/6通過，body接觸0。兩輪預算皆關閉，原pilot不恢復；0PPO，失敗與非最佳試算保留 |
| 3. 候選進場地圖與完整任務 conformance | **離散樣本ONLY；PhysX試驗結束／CONFORMANCE_NOT_ESTABLISHED** | §34.22兩case物理各3s已執行；high trace保存但恢復出crop／impulse閉合不合，low因postprocess先失敗未保存、結果UNKNOWN。預算60008worldsteps全用完，不補跑。導航區域未證明 |
| 4. 單一 recurrent PPO 完整任務 | **歷史PILOT_NO_GO；recovery-v1亦NO_GO；後續study見目前摘要** | recovery-v1的196,608／112已完成，normal與late皆無恢復／clean成功，保留baseline參照；approach-v2另有凍結身份與額度，不沿用歷史budget |
| 5. 凍結控制器後的 WAIT/TAKEOVER | **DEFERRED** | 先證不同fixed-handover starts能完成contact+recovery，再訓離散PPO時機選擇；全部navigation attempts入分母，工程控制權獨立 |
| 6. 導航可用建議／退出邊界 | **NOT_RELEASED** | 輸出耦合距離／高度／速度與容差、已驗證限制；與真實導航可達性／估測延遲／退出能力取交集，才可發布runtime規範 |

**§34.24 歷史 pilot 結果／該批額度關閉：** [Native full-task pilot](ASM2_NATIVE_FULL_TASK_PILOT.md) 已完成 98,304 decisions、1,536 updates、27 新 Native evaluations；四個正常入口 checkpoints 均 qualified／full task 0/7。843 stochastic episodes 中326首觸合格、0恢復。42CPU tests及實際完整 learner restore PASS；1 synthetic family、0heldout、歷史retention NOT_EVALUATED。Scientific No-Go，不延長或採用。其後另批14例 mean late-pair已完成，Q7/7但clean/recovery0/7，body0→7；此段的後續learning當時尚未選定／授權。

**短期 milestone：** 正常帶速模型例與六個獨立重規劃的數值微擾點已存在；recurrent PPO 完整episode工程及單次learning pilot完成，能力No-Go。完整任務仍未學成，導航可用入口區域未發布。其後14例晚起點mean配對亦已完成，未驗得後半段完整能力；不要求導航先完成旋轉，不啟動新訓練。

**2026-11-20／§34.21增量：** 上述CPU準備已按使用者「Please implement the plan」完成並停止。原高法向速度負例保留，新增安全分項FAIL；其餘7條封存記錄PASS，皆非新rollout。原runtime scorer8/8 exact；Torch環境categorical8/8一致但衍生浮點欄位exact不一致，failure／diagnostic保留，未放寬標準。唯一下一建議是另批原高／低速兩條完整命令在候選訓練backend的有界episode conformance（最多2條、合計6s，0PPO／新native）；此前須靜態凍結backend／時間步／模型身份，若不能保持原模型就BLOCKED。任何PPO budget仍未批准；完整規格待決不以CPU PASS代替。

**§34.22最新結果：** 使用者批准執行及一次技術重啟；原兩例在detailed PhysX各跑滿3s。Agent的序列化／quaternion精度處理缺陷導致low trace遺失，不能宣稱完整兩例驗收。已保存high在raw first-contact diagnostic上QUALIFIED，但恢復AIRSPACE_EXIT且point impulse closure差.0192446Ns；trusted body loading UNKNOWN。CPU記錄修正7tests PASS，未再模擬；2constructions／60008worldsteps額度全關閉。下一項僅建議在原detailed MuJoCo作完整任務Actor離線接線；不再自動追加PhysX replay，不啟動PPO或沿用舊budget。

**§34.23最新結果（2026-11-20 America/New_York）：** 使用者要求同Actor接通detailed MuJoCo；已完成工程接線與8項CPU／1個Native工程smoke。原46D restore exact、同一49D／128-GRU自主293拍，.4665s body first touch後再199拍，1.4626s原crop gate終止，14626physics steps、0PPO／技術重試。未訓練Actor的任務FAIL如實保存；工程PASS不是RL成功。Raw先保存後評分；offline逐拍Actor／critic／allocator／motor／scorer核對PASS，沒有新增飛行。接線milestone完成。唯一下一工作為full-task學習spec：reward＋合法reset/history＋初始化＋selection/retention及小型PPO預算提案；不自動開訓或追加Native campaign。

**§34.24 late-mean 配對最新結果（2026-11-21）：** 使用者另明確批准14新Native後已完成14/14，0PPO。CP0/final同7個.595s完整cold resets，兩者qualified7/7、recovery／cleanfulltask0/7；bodyloading0/7→7/7，clean新增／喪失／共同成功0。首觸[5.0,5.1]ms／2acceptedcommands／1prior motor update，無學得進場證據。Final最早bodyloading+96.4–96.9ms，CP0crop+613.6–613.7ms；全部來源／還原一致，9新CPU tests PASS。冷啟晚集合的mean後半段未完成已直接測得，非僅由stochastic training推論；不延伸為warmhistory／導航／泛化結論。原pilot No-Go及全部額度關閉，舊14例「未批准」文字為已被本次批准/完成取代的提案快照。後續learning未選／未授權，停止。逐例證據見[Native pilot報告](ASM2_NATIVE_FULL_TASK_PILOT.md)與唯一PLAN§34.24。

**§34.24 saved-only機制診斷（2026-11-21 UTC）：** nominal第一拍CTBR即分歧，final低collective與多軸控制後失去離板餘量；.6695後底片再受載、.6702 body signed無載荷、.6914才340/774×35372 body loaded。有限幾何支持COM與姿態共同閉合，但未隔離單一控制／學習原因；六對只核對順序。同完整初態clean witness僅物理參考。0新physics／policy／PPO；原No-Go及closed budgets不變。唯一下一建議是另批2×100ms collective-only控制辨別，**NOT_RUN**；不選新學習機制、不追加PPO。完整事件表、反證／停止條件在既有[Native pilot報告](ASM2_NATIVE_FULL_TASK_PILOT.md)。

## 3. Milestone Details

The [ASM2 Aircraft Model Release v1.0.0](../../artifacts/asm2_model_release/README.md) packages the provisional MuJoCo plant and the Phase 4R.2 Isaac proxy. Its sampled first-contact gate reproduced 64/64 labels on RTX 4090.

A separate [MuJoCo collision proxy v0.1.0](../../artifacts/asm2_mujoco_proxy_v0.1.0/README.md) exports the 3,522 Phase 4R.2 hulls to actuated MJCF. Its first-contact classification matched the detailed native reference on the ten frozen controls.

The [repaired Isaac runtime](DESIGN.md#34-isaac-runtime-on-the-rtx-4090) passed
GPU kernel/image I/O, deterministic flight and both sampled first-contact layouts
on 2026-11-12. The main launchers use this separate image; research milestone and
training authorization status are unchanged.

### M0 — New Airframe CAD & Design Freeze Candidate

**Status:** COLLISION/MASS REVIEWED; design freeze pending. Contact-region intent and physical characterization remain dependencies, as recorded in the milestone overview.

Objective:
- Receive and review the complete new drone assembly.
- Identify all parts, coordinate frames, rotor locations and underside geometry.
- Clarify the intended full-bottom-shell contact region.
- Record CAD-derived mass properties and their assumptions.

Deliverables:
- CAD assembly inventory.
- Coordinate-frame convention.
- Part/role map.
- Candidate underside contact region.
- CAD mass-property report.
- Unknowns / measurement plan.
- New-airframe reference version.

Exit gate:
- Complete assembly is available and interpretable.
- Relevant component geometry and coordinate frames are identified.
- Contact-region intent is confirmed by the user.
- CAD estimates are distinguished from measured physical properties.

No RL training in M0.

### M1 — New Airframe Physical Model / Frozen Plant v0

**Status:** PROVISIONAL_FREE_FLIGHT_PASS; plant not frozen. Actuator/control characterization remains outstanding; sampled simulation success does not supply physical calibration.

Objective:
Build and validate the new rigid-body and actuator model.

Work:
- Convert CAD to visual, collision-proxy and evaluation geometry.
- Establish mass, COM and inertia.
- Establish rotor positions, axes and thrust model.
- Characterize motor/ESC response and rate-controller response where possible.
- Implement the new plant in Isaac and MuJoCo.
- Validate free-flight response against analytical checks and available measurements.

Deliverable:
`RM27 New-Airframe Frozen Plant v0`

Exit gate:
- Physical parameter provenance documented.
- Hover trim and actuator mapping are coherent.
- Basic free-flight and angular response tests pass.
- Model limitations and uncertain parameters are documented.

### M2 — Full-Underside Contact Contract & Conformance

The Phase 2 evaluator distinguishes qualifying patch contact from forbidden contact on the verified 2027 Field crop. The 3,521-hull proxy passes the sampled geometry and Isaac fixture checks. Fine-step native qualification and matched coarse-step diagnostics expose distinct sampling, solver and reporting effects. [Phase 2 contract and commands](DESIGN.md#94-asm2-phase-2-contact-contract)

Official impact qualification remains a separate **BLOCKED** measurement/calibration dependency; historical competition-score results are **NOT_EVALUATED**. V1.0.0 uses duration and surface cumulative impulse together, but numerical α, acceptable ranges and the sensor-to-area mapping are unavailable. Engineering fixture/scorer PASS does not establish official contact-event detection. [Scope and verified rule source](SPEC.md#55-官方接觸事件判定與工程接觸資格)

Objective:
Replace the legacy sphere-contact definition with a CAD-grounded underside contact model.

Work:
- Define allowed shell/contact patch.
- Define local normal and surface-frame representation.
- Define overlap/contact-centroid metrics where geometrically meaningful.
- Define first-contact and forbidden-contact classification.
- Derive thresholds from official rules, geometry and physical evidence.
- Build MuJoCo scorer.
- Build matched Isaac/PhysX contact conformance fixtures.

Deliverable:
`RM27 Full-Underside Contact Contract v1`

Exit gate:
- Contact geometry is tied to the new CAD.
- Scorer distinguishes valid underside contact from forbidden first contact.
- Positive and negative fixtures are reproducible.
- Isaac training contact events are sufficiently consistent with the independent evaluation reference for the tested domain.

### M3 — Deterministic Feasibility & Validated Handover Set

Phase 3 qualified eight moving handovers on the detailed native model. The existing navigation controller reached nine of twelve proposed gates. A frozen held-out case reached handover and then failed on body-first contact. Three stationary stress references qualified. These results establish a sampled set for the provisional plant and ground-truth simulated navigation.

Objective:
Prove physical feasibility and define a handover distribution that the actual navigation system can reach.

Work:
- Implement deterministic planner/witness or other feasible controller.
- Identify contact-feasible states and approach trajectories.
- Generate candidate reset states.
- Measure the conventional navigation controller's achievable handover distribution.
- Include state-estimation error, delay and safety boundaries.
- Compare feasible states with navigation-achievable states.

Deliverable:
`RM27 Handover & Feasibility Benchmark v1`

Exit gate:
- At least one reproducible nominal feasibility witness exists, or infeasibility is explicitly characterized.
- Handover set is supported by navigation reachability evidence.
- Training and held-out evaluation distributions are frozen before training.
- Handover set is not arbitrarily narrowed to inflate policy success.

### M4 — Terminal Agile Contact Skill

**Status:** Braking promotion gate passed on its recorded suite. Broader approach coverage remains unestablished; the normal-entry full-task results belong to M5/M8 and do not replace this terminal-skill evidence.

Objective:
Learn the final approach/braking/contact portion from physically valid terminal-neighbourhood states.

Candidate methods:
- PPO baseline.
- TD3 challenger.
- Direct-CTBR first candidate.
- Target-relative observation with history if justified.
- Witness-derived reset states, without teacher-action replay.

Deliverable:
A reloadable terminal-contact policy and independent evaluation report.

Exit gate:
- Held-out contact states qualify under the frozen scorer.
- Baselines are evaluated on matched initial states.
- Contact kinematics, geometry, rejection reasons and saturation are reported.
- No success is counted from deterministic witness execution.

### M5 — Full Handover-Distribution Agile Policy

**Independent terminal-set feasibility complete (2026-11-13): bounded GO.** Reusing the three saved R6.1 safe seeds, twelve native validations produced twelve feasible prefixes and seven qualified Fixed A continuations across all three seed identities and both original source families. Terminal support used 125 actual states from 25 successful R5/R5.1 continuations; proximity alone failed on four in-neighborhood candidates. Cost: 1,197 detailed optimizer integrations plus three failed pre-integration calls, conservatively charged as 1,200 evaluations; total summed worker time bounded at 46.02–46.15 minutes (46.37 conservatively charged). Exact same-instance physical/actuator transfer and remaining episode time verified; zero PPO. This is optimized-prefix feasibility, not autonomous RL success or a certified basin. No Auxiliary PPO dependency. One unlaunched recommendation: twelve early-state robustness validations of two successful saved control sequences, without reoptimization. [Evidence, native outcomes and limits](ASM2_TERMINAL_SET_FEASIBILITY.md).

**R7 complete — No-Go.** Actual Fixed A continuation-success supervision influenced Actor features through fixed .01 BCE. A/B each used 98,304 transitions. Earlier native 0/36 each, braking 32/36 versus 16/36, terminal 30/30 each. Fresh earlier 0/36 each, braking 15/18 versus 9/18. No extension. [Report](ASM2_R7_CONTINUATION_AUXILIARY.md). One unlaunched next action is an offline auxiliary/PPO feature-gradient interference analysis.

**R6.1 complete — decision C: no matched connection found.** Exactly twenty native development validations across five families, after 3,211 bounded optimizer prefix integrations. Three safe but off-target prefixes reached Fixed A; none qualified. Seventeen prefixes stopped at forbidden contact; none matched the full-state/actuator target. Zero PPO, unchanged plant/scorer/checkpoints. This is not proof of global unreachability. [Report](ASM2_R61_INFORMED_CONNECTIONS.md). One next recommendation, not launched: bounded clearance-aware multiple-shooting feasibility restoration from the three saved safe prefixes, with unchanged native gates. R5.2 remains pending; R6 closed results remain below.

**R6 complete (2026-11-13): local learning confirmed; skill-bridging and promotion No-Go.** Actual literature/supplements and pinned curriculum source informed one competence-gated predecessor reset experiment. A/B each completed 98,304 transitions; endpoint earlier qualification 0/36 each, robust anchors 0/12 each, braking 34/36 versus 31/36, terminal 30/30 each. Fresh earlier and reached-handovers remain unsuccessful. B learns narrow native development gains at fast:808, stationary_2:330/322 and the stationary_0:327 slope triplet, with substantial losses elsewhere and nonmonotonic support; no certified region or generalization claim. Complete physical/actuator trajectories, tests, checkpoint/resume verification and replays preserved. No extension; preserve Phase 4 and Fixed A. R5.2 remains pending. One unlaunched next study: bounded CTBR/actuator-constrained informed-reset connection feasibility into verified Fixed A success states before further PPO. [Evidence and limits](ASM2_R6_SKILL_BRIDGING.md).

**R5.1 complete (2026-11-13): mixed transverse sensitivity.** Exactly ten prescribed across-tangent variants yield 9/10 native qualifications, with five R5 nominal controls reused. Four anchors pass both signs; dev_fast:816 negative has an unloaded forbidden body point in the first signed manifold and remains rejected by the frozen scorer. Three anchors have successful slope/across samples at the same frame; stationary_0:330 lacks same-frame slope trials. These are useful multidirectional samples, not a continuous reachable region or early-rotation bridge. Complete 0.1 ms state/actuator records, matched plots, two tests and saved-data scorer/actor verification pass; all 148 pins preserved, zero PPO and no held-out use. One three-case negative-cross amplitude-bracketing study at dev_fast:816 is recommended, not launched. [Evidence and limits](ASM2_R51_CROSS_TRACK.md).

**R5 complete (2026-11-13): local Fixed A backward extension observed, full early-rotation bridging unproved.** Exactly 20 new native continuations yield 16 qualifications, two body-first-manifold failures and two footprint failures. Sampled 3/3 slope-sensitive entries extend 20–25 ms in four training sources; stationary_0 gains a single nominal pass 5 ms earlier but fails its earlier triplet. near_slow 702 pass / 706 fail / archived 707 pass excludes a single monotonic temporal threshold. All new starts are already recentering; no certified continuous region is claimed. Complete 0.1 ms state/actuator histories, commands, 20 replays, source manifest and offline scorer/actor verification are preserved; zero PPO and no additional verification rollout. Phase 4/Fixed A unchanged. The recommended cross-track sensitivity study was subsequently authorized and completed as R5.1 above, without repeating R5. [Results, timing, mechanics and limits](ASM2_R5_BACKWARD_FRONTIER.md).

**R4 complete (2026-11-13), Step 1 No-Go; conditional PPO NOT_RUN.** One full-state potential was tested against 120 archived Fixed A continuations (58 qualifications). It recognizes success-like states but lacks validated early directional guidance: only 2/5 saved-motion checks pass, with 0.435–0.730 s potential decreases; historical witness action limits are explicitly separated. Its plane-clearance mask falsely excludes 15 known successful starts, whose finite detailed-hull gaps are 1.992–2.156 mm. Ungated source-excluded AUC is 0.984 versus 0.726 with the mask. Three unit tests, an analytic distance check and exact saved-score reproduction pass. Zero new rollouts or PPO transitions; no held-out evaluation or new checkpoint. Preserve Phase 4/Fixed A and frozen first-contact scoring. Its recommended bounded native-only backward expansion was subsequently authorized and completed as R5 above. R4 remains rejected, with no PPO. [Evidence, limits and reproducible implementation](ASM2_R4_BRAKING_POTENTIAL.md).

**R3 complete (2026-11-13), skill-bridging No-Go.** One exploration-scale-only matched PPO study completed 196,608 transitions per arm. Final native earlier contacts 0/36 each, robust 0/12; B reduced exits 33→0 but produced timeouts/footprint misses. Both retained 35/36 braking and 30/30 terminal. Fresh A/B/Fixed A: earlier 0/36 each, separate-source rotation 1/18 each, braking 15/18 / 16/18 / 16/18, terminal 18/18 each, reached handovers 0/4 each. Three rare B training successes did not consolidate into autonomous bridging. Preserve Phase 4 and Fixed A. Budget closed; its recommended potential follow-up was subsequently authorized and completed at the R4 Step-1 gate above, without PPO. [Evidence and analysis](ASM2_R3_SKILL_BRIDGING.md).

**Phase G3.1.2 complete (2026-11-13 Asia/Shanghai): both exact G2 contact tails develop mechanically loaded forbidden body contact.** Two 10 ms cases / 200 native steps; archived first contact reproduced bit for bit. Body load appears in the second [0.1,0.2] ms solver interval, with 2.958/2.871 mN·s body normal impulse. Front loading is 6.4 ms each; rear/bilateral loading zero. Original native verdicts and G3.1.1 contact order stand. Final 1.9/2.0 ms contact-free spans are short separation observations, not recovery qualification. Three focused tests and saved-data accounting pass; no new controller, training, physics/scorer/geometry changes, remote work or Git publication. **One proposed next experiment:** one preregistered actuator-feasible pre-contact terminal-release candidate with existing feedback, compared against saved baseline; NOT_RUN. Phase 4 / Fixed A and prior evidence remain protected. [Report and reproducible evidence](ASM2_G312_CONTACT_TAIL.md).

**Phase G3.1.1 complete (2026-11-12 America/New_York): continuous designated-first order SUPPORTED for saved-motion reconstruction.** All 27 cases retain designated-first ordering; seven native co-contact rejections have a 64.485–80.983 µs front lead and remain rejected under the unchanged engineering contract. Finite-hull checks exclude earlier intersections in both saved G2 prefixes. Censored body-occurrence intervals and physical/sensor uncertainty remain explicit. Ten focused tests pass; zero new rollouts, training or repeated alignment/impulse experiments. Original evidence and 15,597 protected pins are unchanged. The 3.83% projection statistic does not establish incorrect legal geometry; official impact qualification remains unknown. Its proposed two-case 10 ms contact-tail study was subsequently authorized and completed as G3.1.2 above. Phase 4 remains the learned baseline; Fixed A the continuation reference. [Results, provenance and limits](ASM2_G311_CONTACT_ORDER.md). Prior G3.1 literature/actuator audit remains [archived evidence](ASM2_G31_AUDIT.md); read-only 5060 integration (2026-11-13 Asia/Shanghai) now verifies historical source/artifacts: all 15 legal patch hashes match and 25 finite base hulls agree within 5.604 nm. Remote proxy body hulls and loaded-contact scorer differ, so no results are pooled. Seven existing force windows and R1 robustness findings are reused; no completed experiments are repeated. The exact G2 detailed-model tails are now documented in G3.1.2; their outcomes remain separate from remote proxy results. [Cross-workspace provenance](../runs/asm2-g311/cross-workspace-evidence.json).


The regional PPO-update weighting pilot completed 98,304 transitions per arm. B qualified 2/36 earlier trials versus A 0/36, both from one already-recentering anchor; both retained 0/12 fully robust anchors and 33/36 earlier exits. Braking was A/B 34/36 versus 32/36, terminal 30/30 each. Scientific and baseline promotion decisions are No-Go. Keep Phase 4 and Fixed A; no larger campaign is authorized. [Results and limits](../plans/plan_new_airframe_phase0_01.md#21-regional-ppo-update-balancing)

The instrumented Phase R2 pilot completed exactly 98,304 transitions per arm. A and B qualified 0/36 reserved earlier trials each. B entered the transition/braking descriptor on 3/36, exited on 36/36, and retained 19/36 braking and 30/30 terminal. Both scientific and baseline promotion decisions are No-Go. Earlier resets consumed 56.52% of B's transitions with zero qualified training episodes. Keep Phase 4 and Fixed A. [Matched results and regional learning evidence](../plans/plan_new_airframe_phase0_01.md#20-instrumented-phase-r2-earlier-reset-pilot)

The actuator-memory diagnostic is closed with Decision B. A second development anchor showed a qualification split under a filtered-thrust contrast, with the same locally viable actions and no preference reversals. The tested controls leave decision-relevant aliasing unresolved. [Final observability probe](../plans/plan_new_airframe_phase0_01.md#19-phase-r15-m2-final-observability-probe)

The earlier archived Phase R2 comparison completed at 98,304 transitions per arm. Its intervention qualified 0/12 robust bridge anchors, tied the control, and exited the flight envelope in 33/36 reserved trials. Braking and terminal retention passed in that archived run. Its evidence remains distinct from the instrumented pilot.

Phase R localized the sampled PPO boundary to rotation before the transition into braking. Both learned controllers failed all 72 development handover, early and mid-rotation trials by envelope exit. The capped deterministic reference qualified 37 of the same 72. Fixed A improved the transition, and the full-handover gate remains unmet.

The fixed/adaptive curriculum comparison completed at 299,008 transitions per arm. On final perturbations, fixed and adaptive qualified 1/18 and 0/18 rotation starts, and each qualified 0/4 reached handovers. Fixed improved historical braking to 33/36 from Phase 4’s 28/36. Phase 4 remains the verified reference, and the full-handover gate remains unmet. [Resumable workflow](DESIGN.md#74-resumable-fixed-and-adaptive-comparison)

**Full-task evidence:** The historical Native pilot and recovery-v1 did not establish normal-entry learned competence. See §2.2 for their separate results and [Current status](#current-status) for the subsequent controlled study.

**Goal Hybrid closure.** Keep Phase 4 Direct-CTBR PPO `checkpoint-186368.pt` as the verified learned baseline. Goal Hybrid showed local tracking and some qualified braking. The tested transitions did not establish a reliable path from rotation to qualified contact. Preserve matched resets, including realized rotor thrust and previous motor targets, and use the frozen native MuJoCo scorer for signed first touch when comparing approaches.

The passive checker passed its held-command gate in 402 comparisons, with 84 correct warnings, 190 correct safe labels, 128 unknowns, and zero false-safe or false-unsafe labels. The separate replay comparison with changing commands produced seven false-safe labels at the 200 ms horizon. The checker exceeded the 5 ms control period, with 26.1 ms p95 even at the 50 ms horizon on the development host. Its supported use is offline diagnosis. Live shielding and readiness for Goal-conditioned RL remain unverified, and the results do not establish inherent PPO superiority.

Objective:
Learn autonomous complete maneuvers from a useful range of normal moving approaches. Historical backward-frontier expansion is evidence, not the definition of navigation entry.

Work:
- Dynamics-validated normal-entry design and complete-task feasibility (current §2.2 priority).
- Valid autonomous/feasible reset histories without action imitation; curriculum only after task/conformance gates.
- Held-out boundary and unseen handover tests.
- Retention checks on mastered regions.
- Stationary-hover extension as a separate stress/generalization evaluation.

Deliverable:
A policy that autonomously controls the complete agile manoeuvre from the validated handover distribution.

Exit gate:
- Independent full-handover evaluation passes pre-registered criteria.
- No teacher action or full reference trajectory is used by the deployed actor.
- Navigation can demonstrably deliver the tested handover distribution.
- Basic-flight and contact capabilities are reported separately.

### M6 — Vision-Based Adaptation

**Status:** NOT_STARTED. M5 capability and the perception/VIO interfaces remain prerequisites; state-based simulation results are not vision qualification.

Objective:
Replace privileged ground-truth state with realistic perception/localization outputs.

Work:
- State-policy to estimated-state adaptation.
- Observation noise, age, latency and dropout.
- Target visibility / camera FOV loss.
- Temporal encoding or recurrent policy if needed.
- VIO confidence and validity handling.

Deliverable:
Vision/estimated-state agile policy and robustness evaluation.

Exit gate:
- Frozen task remains unchanged.
- Policy passes independent evaluation using realistic observation pipeline.
- Failure under degraded perception is classified and reported.

### M7 — Sim-to-Real Flight / Contact Readiness

**Status:** NOT_STARTED. Physical characterization, earlier milestone evidence and separate hardware safety authorization remain prerequisites.

Objective:
Establish controlled deployment readiness on the new aircraft.

Work:
- System identification and selective domain randomization.
- PX4 CTBR interface validation.
- Policy inference timing.
- Safety supervisor and failsafe.
- SITL/HITL.
- Controlled free-flight tests before any contact experiment.

Deliverable:
Sim-to-real readiness dossier and separately authorized test procedure.

Exit gate:
- No automatic flight authorization.
- Each real-hardware test requires explicit user approval and safety review.
- Free-flight validation precedes any physical contact testing.

### M8 — Agile Contact + Recovery Integration

**Status:** Native continuous-episode workflow PASS; learned complete-task capability remains unestablished. The historical pilot and recovery-v1 have no recovered clean full tasks on their recorded suites. Subsequent study progress is maintained in [Current status](#current-status).

Objective:
The same Actor aligns, contacts, separates and returns to stable free flight, before returning authority to navigation. Sliding/recontact can precede recovery; SPEC §4.3 defines initial metrics.

Work:
- Impact detection.
- Post-contact state capture.
- Attitude/rate stabilization.
- VIO reinitialization / estimator confidence.
- Return authority to navigation after stable free flight; no return-to-origin requirement.
- Runtime estimator/control ownership work is separate; no PX4/hardware work in this package.

Deliverable:
Continuous contact-and-recovery environment/policy and independent component evidence; not a contact-triggered controller switch.

Exit gate:
- State continuity across contact and recovery.
- Recovery success measured separately from contact success.
- Safe control handover demonstrated in simulation before hardware tests.

## 4. Historical Parallel Recovery Options — deferred

The following historical alternatives are not the current implementation plan. The selected design is one continuous Actor (§2.2); these alternatives and hardware work are not launched:

- Classical quaternion-based recovery.
- Reachability-based recovery switching.
- Proprioceptive recurrent reflex policies (e.g. REFLEX-inspired).
- Impact-resilient mechanical design.
- VIO reinitialization and PX4 handover.

Do not launch these alternatives or treat their implementation as a prerequisite for the selected local offline package.

## 5. Current Active Priority

以頁首 [Current status](#current-status) 為準，執行交接續用唯一活動PLAN §0／§34.24。W&B／資料索引／環境診斷讀取保存輸出，與主線實驗並行；不因工程整理變更其source pins、額度或控制設定。G0／導航runtime與selector依賴保持獨立。

### Historical consumer progress snapshots (superseded by §2.1 / §2.2)

**2026-11-18：研究計劃對齊及 N1/R9-A 授權的 CPU-only Consumer／Protocol 工作已完成；整體 readiness 仍 BLOCKED。** 繼續使用現有 `plan_new_airframe_phase0_01.md` 的 §0／§34，不另開 active plan。該計劃為本地工作入口；正式需求、設計與 gates 已自足記錄於 SPEC／DESIGN／本 ROADMAP，不依賴個人附件或未跟蹤 PLAN 才能理解。若收到指向 5060 Non-RL component 的工作要求，先停止並提醒使用者，不跨 host 執行。

**本輪交付：釘選發布子集，完成最小 consumer、離線 replay 與 protocol tests，明列剩餘 blockers 後停止。** 80 個發布檔案已置於 `upstream/rm27_g0/9ea8051/`，原始 producer receipts、逐檔接收方 SHA-256 與來源差異存於 `.agents/runs/n1-r9-a/acquisition.json`；發布 commit 不包含 standalone checksum/test receipt release 檔，不以接收方產物補稱 producer 正式發布。最終本地測試與評估準備狀態以同目錄 `results.json`、`replay.jsonl` 和 `fixed_handover_protocol.json` 為準。

**下一項依賴：正式發布可 admission 的完整 G0 recorded scenario package 並完成 RL 兼容性核對。** 當前發布只有 3 筆 diagnostic records、單一 dev family、0 admitted cases；另有 receipt 描述的 3 筆 `RECORDED_SIM_ESTIMATED` closure 為 `published=false`，不匯入本地 dataset、不當作已發布成果。需補足可追溯的 runtime observation/history、模型／scorer／時序相容性及 Direct-CTBR authority 決策；單一 dev family 不構成獨立 held-out distribution。本輪不為此重做導航、幾何或 actuator-memory 實驗，不修改 frozen contract。R9-B 保持 BLOCKED／未選方法／無訓練預算。

**後續本地差分已完成（PLAN §34.6）：** 沿A分支保留原發布包與55項receipt，沒有新code／tests／simulation。已核對G0 D1 XML在本地artifact的byte identity、本地detailed模型／actuator／target axes／scorer與時間身份，以及七項scenario資格。精確差分見同批 `compatibility.json`；不把XML相同推為full-plant相容，不把3筆BLOCKED寫成任務FAIL。下一個最小工作是取得經批准且正式發布的一筆完整dev estimated snapshot／profile及registration，先做限定離線projection資格核對；獨立train/held-out是後續泛化／學習的另一項依賴，不能由單family拆出。本輪不輪詢或自取新包，R9-B維持UNSELECTED／NOT_AUTHORIZED。

以下 R8 完成狀態為歷史證據；其「下一建議」已被後續歷史 R9/R9.1 結果及 §2.1 取代，不是現行執行任務。

**R8 COMPLETE — scientific/promotion No-Go.** Demonstration BC plus ordinary PPO and matched control each completed393,216 transitions. Final earlier0/36 and braking23/36 both, terminal30/30 both. B's transient3/36 belongs to one previously favorable anchor and disappears. BC and PPO qualify0/3 demonstrated starts; fresh earlier0/36 all. Preserve Phase4 and Fixed A; no additional training is authorized. [Evidence, checkpoints and one unlaunched recommendation](ASM2_R8_DEMONSTRATION_LEARNING.md).

**The Phase 4 braking promotion gate is verified.** Rotation and moving handover remain open. Actuator characterization remains a dependency of plant freeze.

No new contact PPO/TD3 training until:
- New airframe model is defined.
- Full-underside contact geometry is defined.
- Independent contact evaluator is validated.
- Training and evaluation distributions are specified.

## 6. Historical Work — Retained, Not Reopened by Default

| Historical asset/result | Disposition |
|---|---|
| SimpleFlight Direct-CTBR flight baseline | Retain as reference |
| RM27 old Ver2 Hover/Track checkpoints | Retain; validate before transfer |
| Old sphere-contact PPO checkpoints | Retain as legacy research |
| 20/20 moving-frontier terminal contact | Retain as terminal-skill evidence for old task |
| 0/19 stationary contact and 0/57 handover | Retain as failure evidence for old task |
| Deterministic old-model witness | Retain as old-model feasibility evidence |
| Old MuJoCo scene/scorer | Freeze and preserve |
| Old Isaac PGS + 1 µm contact tests | Preserve; not assumed valid for new shell |

## 7. Roadmap Update Rules

When a milestone changes:
- Update status and date.
- Link evidence and artifacts.
- Record unmet exit criteria.
- Record changes to dependencies.
- Do not mark PASS based solely on implementation completion.
- If scope/acceptance changes, update SPEC first and record the reason.

### Research-to-Code Handoff v2

**Historical snapshot — superseded by the completed R9/R9.1 results and current §2.1.** 下列提案、awaiting-approval、running 字樣僅記錄當時進度，均不代表有效授權。

Completed source ingestion and R8 saved-evidence verification. R9 decaying demonstration likelihood is an isolated, CPU-tested candidate only; no new PPO/native budget authorized. See [read receipt and concrete proposal](CODEX_READ_RECEIPT.md). R8 remains closed Scientific No-Go.

### Historical R9 controlled demonstration regularization — preflight complete

CPU/offline preflight PASS; zero new PPO environment transitions or native rollouts. The fixed .01 linear-decay mechanism retains archived R8 B as control, original selection/retention gates and a maximum393216/831 proposed dose. Training awaits explicit `APPROVE_R9_393216`; R8 remains Scientific No-Go. [Specification](R9_EXPERIMENT_SPEC.md), [preflight evidence and limits](R9_PREFLIGHT_REPORT.md), [comparison plan](R9_COMPARISON_PLAN.md). Actual simulator integration and efficacy remain NOT_RUN.

Historical execution authorization received: `APPROVE_R9_393216`. The isolated single arm was active within393216 transitions /831 native cap at that time; it is now complete and closed as recorded below. Preflight specification remains immutable; execution approval and wiring pins are in the R9 run directory. R8 remains archived No-Go. No extension or commit/push authorization.


### R9 completed — Scientific / Promotion No-Go

The approved run completed393216 transitions and726/831 native rollouts (including68 exact reproductions); archived R8 B was not rerun. Final earlier0/36, braking25/36, terminal30/30; fresh earlier0/36 and independent rotation0/18. The two transient qualifications at196608 came from the same existing favorable anchor and did not persist. Improved late action imitation did not produce skill bridging; no checkpoint passes the braking gate. Preserve Phase4 and Fixed A. All full histories, policy commands, checkpoint states and original/amended pins verify. [Final report](ASM2_R9_DEMONSTRATION_REGULARIZED_PPO.md). Prior preflight/running entries above are historical and superseded. Authorization is closed; no automatic use of the remaining105 native allowance.

One next proposal only, NOT_LAUNCHED: a bounded corrective-demonstration pilot using policy-visited states at the three existing demonstrated starts, evaluated for autonomous qualified contact and braking retention before another PPO campaign. Separate manifest and approval required.


### Historical R9.1 corrective-demonstration pilot — proposal snapshot

[Concrete specification](R9_1_CORRECTIVE_DEMONSTRATION_PILOT.md) defines9 policy-visited correction states, qualified-label acceptance, matched equal-compute supervised A/B refits and unchanged retention thresholds. Proposed ceiling: zero PPO transitions,1152 optimizer forward integrations,576 supervised updates and189 native validation/evaluation/replay episodes. Current authorization is documentation only: implementation, fitting and simulator calls NOT_RUN. No broad skill-bridging or promotion claim from this local two-source pilot. R9 is complete No-Go; no prior unused budget carries forward.


### R9.1 completed — corrective-label gate No-Go

[Results](ASM2_R9_1_CORRECTIVE_DEMONSTRATION_RESULTS.md):0/9 qualified corrections,6 forbidden-body prefix contacts and3 safe transfers followed by Fixed A forbidden-body touch.1152 optimizer integrations and9 native validations; no supervised fitting/PPO or subsequent evaluations. Original label gate failed, so conditional training/evaluation allocation is closed. Saved-data verification passes; historical baselines intact. This rejects the bounded label generator, not learnability or global reachability. One unlaunched recommendation: a separately bounded optimizer-convergence test, changing only the call allowance on the same9 states. Prior proposal status above is superseded.

**2026-11-18 parent發布增量歷史記錄（target缺項已由下列target-r1解除）：** G0 `19846d09` 正式交付後，原「未取得recorded closure」限制已解除。用既有 `/tmp/rm27-g311-env` 加system jsonschema fallback完成35個distinct checks；沒有安裝環境／重新跑原55項。新三筆估測覆蓋0.820–0.830 s，原始錄製及來源身份可驗，但全部target_geometry為null，0:30不可建。Full branch／Direct-CTBR／完整scorer／source independence仍各自BLOCKED，contact／separation／recovery／full-task維持NOT_EVALUATED。下一個最小milestone是**R9-A registered-target完整45D投影**；只需先補來源已釘選target bytes與註冊，不要求先做多family訓練。此次高成本決策為不訓練，不是環境缺依賴。詳見DESIGN §6.5新發布增量與本地 `release-19846d09/results.json`。


**2026-11-18 target-r1後續完成：** `e3274c608956`是本地commit且已交付、未push。既有完整45D projection receipt沿用；本輪3次Fixed A shadow推理和4項CPU tests完成。目標註冊不再是Actor最早阻塞。現在最早不能執行的步驟是精確physical branch：缺full true姿態／角速度、predecessor held command／apply timing／memory／horizon及模型相容決策。只計算輸出：pitch rate−1.42353至−1.36441 rad/s，allocator無clipping；不能推論飛行安全。下一項只有同三筆branch-complete資料交付／離線審查，未啟動native或R9-B。單family可做工程整合，不能做獨立泛化。


**2026-11-18 branch evidence進展：** 三筆真實physical state／warmstart／held-command時序已取得，不能再要求來源重新錄製相同資料。離線3×5ms motor endpoint一致性PASS，4新CPU tests PASS；0新inference/physics/PPO。下一最小物理驗證只缺原MJB及獨立執行manifest：3×5ms固定錄製命令source-model重放，不需歷史controller/estimator記憶。完整process resume、runtime CTBR、cross-model scorer及獨立families仍分開BLOCKED。見DESIGN branch evidence增量；R9-B維持UNSELECTED／NOT_AUTHORIZED。


**2026-11-18 原MJB重放完成：** 3×5ms／150steps全部63D終態bitwise一致，無warnings，binary portability在本receiver PASS。0新Actor／PPO；不是contact或完整任務成功。新增離線allocator對照不一致（true/estimated rate皆非bitwise），故下一個最小里程碑為同3筆source CTBR-to-motor語義核對，不自動擴physics或policy evaluation。原MJB缺失已解除；完整閉迴路記憶／runtime authority／跨模型scorer及source independence仍各自保留。


**2026-11-19 並行Learning研究：** 舊凍結ASM2任務的offline診斷可不等待G0接口。144完整reset配對與868同輸入Actor評估支持更新造成已有braking能力流失，但不能唯一解釋未學得early技能；coverage、Isaac/native與critic等仍有未隔離因素。唯一候選N1/R9-B-C1為native-retention-gated PPO training-time接受／回退；PROPOSED／NOT_AUTHORIZED，提案每臂98304與合計612native，需CPUtransaction preflight。不得重跑No-Go regularizer、用只保braking當skillbridging，或把gate使用過來源當blindholdout。R9-A接口線保留獨立待辦，不阻止此offline研究。

**N1/R9-B-C1 historical execution authorization (closed; completion follows):** 使用者後續明確批准§34.11配對開發試驗；先前PROPOSED/NOT_AUTHORIZED敘述為歷史提案狀態。完整learner transaction與monotonic budget CPU preflight已通過；新run `.agents/runs/n1-r9-b-c1/`按原門檻執行，不等待5060、不代表shared-runtime/full-mission或泛化通過。結果尚待完成。

**N1/R9-B-C1 completed:** [Controlled result](ASM2_R9_B_C1_RETENTION_GATED_PPO.md). 兩次真實reject/restore保留34/36braking，但無earlier新anchor；不把transaction PASS當研究成功。完整五份learner回退與monotonic consumed budget已驗證；原PPO/reward/Actor/plant/scorer未改。總196608transitions與612native已完成並停止，任何後續訓練或評估另須批准。先前AUTHORIZED/RUNNING段落為執行歷史，非現行未完任務。
