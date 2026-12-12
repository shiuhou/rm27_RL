# Contact M2.0：獨立停棲／對接方法比較規格

日期：2026-12-03 America/New_York。身份：`rm27-m2-independent-docking-v1`。此文件和 [JSON 設定](../../configs/rm27_m2_method_benchmark_v1.json) 是 M2.0 的規格交付；狀態為 `SPECIFIED_NOT_RUN`。它不修改 ASM2 研究接觸面的模型、scorer、Actor、PX4 接線或歷史分母。

## 平台

M2 使用獨立的程序化有限矩形平台 `rm27_m2_flat_docking_surface_v1`。平台中心在自身座標原點，半尺寸 0.18 m × 0.14 m，厚度 0.02 m，沒有磁吸、黏附、球接頭或位姿傳送。邊緣碰撞會保留為事件。這些尺寸是方法研究的預先登記選擇，不是機體 CAD、現場裝置或安全界線。

為了隔離「學習方法」這個因素，M2 仍使用現有 ASM2 四旋翼動力學、CTBR、allocator、馬達延遲和 Native 積分鏈；只替換平台與任務身份。這是平台獨立的算法 benchmark，不是全新機體驗證，也不把結果升格成 RM27 或真機資格。

## 共同觀測和動作

三個方法都讀同一個 22 維 simulator-development state：平台座標中的質心位置 3、平台座標中的速度 3、相對平台座標的機體四元數 4、機體角速度 3、上一筆已接受 CTBR 4、平台法線 3、平台半尺寸 2。觀測排除 teacher action、未來狀態、pending command、參考軌跡和影像。循環策略可以使用自己的 hidden state；所有方法的評估都從 cold policy state 開始。

動作是同一個 normalized CTBR：三軸 body rate 上限 ±2 rad/s，collective 使用現有 hover thrust 解碼，再經共同 allocator、馬達 lag 和剛體積分。模型式控制不得直接寫入 pose；教師只在產生 BC 資料時使用，評估時由學生逐拍控制。

actual motor 和 held target 可保存作診斷，但不放入主要輸入。若日後研究記憶或致動狀態，必須把這項變更作為獨立架構因素，三個方法共同更新觀測後再比。

## 接觸判定

指定接觸區由共享機體的 `contact_front` 和 `contact_rear` 兩組構成，每組至少一個受載接觸點。有效事件同時滿足：法向接近速度 0.02–0.35 m/s、切向速度 ≤0.25 m/s、機體軸與平台法線夾角 ≤8°、角速度 ≤1.5 rad/s、接觸點在平台有限 footprint、平面誤差 ≤0.6 mm、穿入 ≤0.25 mm、法向衝量 ≥1e−7 N·s，並在1 ms內形成受載。這些值沿用現有暫定接觸契約作為版本化研究判定，沒有損傷或安全含義。

任何部位先碰只記錄 first-any-contact 和事件順序，繼續觀察；它不會單獨把整趟判死。只有非有限狀態、初始重疊、物理後端無效或時間到等硬失敗才終止。合格指定接觸發生後立即停止本 M2 接觸 episode；不測 recovery。沒有合格指定接觸則到 horizon 記為失敗，保留所有碰觸、穿入、飽和和 solver 資訊。

## 資料切分

完整進場 recipe 是最小分割單位，整條 episode 不切片。訓練集 15 條由 baseline 加上 14 條唯一的單軸變化組成；registered axis 的 nominal 值去重，不把同一物理狀態重複計入。development 12 條為訓練沒有出現的 pairwise 組合；一次性 test 12 條為未出現的 triple 組合，其中包含 ±15° 平台傾角。所有 recipe 由 JSON 內的固定軸和規則生成，標為 synthetic；不稱 navigation-heldout。相關 descendants、時間切片、cold/warm 變體不能跨 split。

目前未產生這些 episode，也未宣稱任何分母已完成。開 test 前凍結資料與評估器；開 test 後調參的候選退回 development，重新建立 test。

## 三個方法

| 方法 | 身份 | 公平條件 |
|---|---|---|
| A | 多 recipe BC／IL | model-based controller 只產生資料；教師失敗保留；評估全程學生控制 |
| B | Direct RL | fresh policy；不給 BC 初始化、teacher action 或 reference trajectory；第一個 RL reference 暫用 PPO，未宣稱優於 SAC／TD3 |
| C | Receding-horizon model-based | 同一觀測、動作、底層和期限；solver failure、timeout、計算成本全部記錄 |

現有 Cubic Residual只作 ASM2歷史離線對照。若日後把 Residual 加入 M2，必須先有在 M2 平台具備能力的固定 base controller，再用相同資料和成本另立方法臂；不能把 ASM2 checkpoint直接搬來充當公平比較。

## 成本和停止

先做接口／成本 pilot：每方法 1 個 seed、最多 2048 個控制決策、每方法最多 1,228,800 個物理步、900 秒 CPU wall；三方法合計上限 3,686,400 物理步和 2,700 秒，另有 600 秒 preflight。教師資料生成另有 600 秒和 2,048 次 solver call 上限，失敗查詢保留。

只有 pilot 的接口、契約、資料保存和成本都通過，才可進入事前凍結的正式 ceiling：每方法 3 seeds、每 seed 8,192 控制決策、最多 4,915,200 物理步和 1,800 秒；9 個 method-seed 組合合計最多 44,236,800 物理步和 16,200 秒。這是上限，不是自動授權；任何來源／契約不一致、非有限值、未註冊 recipe 或預算耗盡立即停止。

pilot 不決定方法優劣。採用依 frozen test 上的逐 recipe qualified contact、舊能力保留、事件品質和計算成本；loss 或 reward 不作主要判定。所有結果按 split、source family、method、seed 分開報告，相關時間點不當獨立試驗。

## M2.0 狀態

規格已確定，執行為 `NOT_RUN`。下一步是只讀 preflight：驗證 JSON、平台生成器、共同觀測維度、CTBR decode、事件／反例 evaluator 和 recipe split 不互相矛盾；通過後再由明確授權啟動 pilot。這份規格本身不批准新訓練、仿真、硬體、PX4 或發布。
