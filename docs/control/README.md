# RM27｜飛行、接觸與恢復控制知識

版本：2026-11-28 文獻整合版 v3（基於原 20 章 v2）。

這是跨 **RL、Non-RL、Navigation、Sim、PX4、Onboard** 的共用研究手冊。它解釋飛機怎樣減速、轉姿、以指定部位接觸，以及如何保留退離和恢復餘量。它不是另一份正式 STATE／CONTROL contract，也不是活動 PLAN。

## 從哪裡開始？

主文件：[FLIGHT_CONTACT_RECOVERY_GUIDE.md](FLIGHT_CONTACT_RECOVERY_GUIDE.md)。原 20 章主體保留，新增 §21 文獻導覽。物理與控制主線集中在這一份 MD；學術證據另存文獻報告。

| 想解決的問題 | 建議閱讀 |
|---|---|
| 飛機實際要怎樣飛？ | §4、§6–§10 |
| Hopf、flatness、CTBR 差在哪裡？ | §5 |
| 電機輸出與碰後回正為何會互相限制？ | §4.3–4.5、§6.3、§9、§13.5 |
| Fast-Perching／PerchRL 實際做了甚麼？ | §18 |
| 新 RL 研究方案與 Plan A/B/C | §19 |
| 是否包含這次對話的主題？ | §20.1 覆蓋對照表 |
| 想查 36 篇研究的原文分析、圖表和失敗證據？ | [文獻索引](literature/README.md)；[§21](FLIGHT_CONTACT_RECOVERY_GUIDE.md#s21) |
| 哪些是事實、提案或未知？ | 文件開頭、§13、§15–§16 |

## 圖與離線互動

用瀏覽器開啟 [interactive.html](interactive.html)。四組滑桿展示：

1. 加速度如何決定推力方向，jerk 哪個分量令它轉動。
2. 固定推力方向下，Hopf twist 如何改變機頭；twist 與水平 heading 的區別。
3. 質心退離時，回正邊緣仍可能掃向板的原因。
4. 偏心單點撞擊如何同時改變 COM 速度與角速度。

互動頁無網路依賴；不是飛行仿真、控制器或電機命令產生器。`assets/` 內的 PNG 供 Markdown 閱讀，SVG 供清晰縮放或引用。圖中全為標明假設的教學示例。

## 檔案內容

| 路徑 | 用途 |
|---|---|
| `FLIGHT_CONTACT_RECOVERY_GUIDE.md` | 完整主手冊 |
| `literature/RM27-literature-deep-read-v2.md` | 使用者上傳的 36 篇文獻逐篇深讀報告原文，原編號與正文不改 |
| `literature/README.md` | 主手冊／文獻／研究方案跨文件索引與逐篇行號定位 |
| `interactive.html` | 四組離線教學互動 |
| `assets/*.png`、`assets/*.svg` | 四張靜態圖的兩種格式 |
| `sources/PLAN_A_REFERENCE.md` | 使用者 Plan A 附件原文字節副本 |
| `sources/PLAN_B_REFERENCE.md` | 使用者 Plan B 附件原文字節副本 |
| `sources/PLAN_C_REFERENCE.md` | 使用者 Plan C 附件原文字節副本 |
| `sources/NOTION_RL_RESEARCH_2026-11-28.txt` | Notion 主頁本輪取回的正文快照，含原頁標記 |
| `sources/NOTION_ORIGINAL_APPENDIX_2026-11-28.txt` | 原始研究附錄快照；先讀主手冊 §19.13 的校訂 |
| `source_manifest.json` | 原件 URL、日期、Repo/blob 身份及本地快照 SHA-256 |
| `verification.json` | 本版文件／解析圖驗證摘要，不是 RM27 飛行結果 |

`sources/` 是參考封存，不是可執行 PLAN；原件已有的研究限制與未批准狀態保留。Notion 內的舊嵌圖不隨快照下載，本包提供自己重建的四組物理圖。

## 放入 Repo

ZIP 的頂層是 `docs/control/`；在 `rm27_drones` 根目錄對照後合併這個資料夾即可。若現場已有同名文件，按正常 Git diff 合併保留已有修改。此包沒有控制程式、模型 XML、訓練設定或 scorer 變更。

匯入時的單獨原件 `RM27_FLIGHT_CONTACT_RECOVERY_GUIDE.md` 與包內主文件內容相同。現行主文件已套用本地用語修訂，封存原件對應原匯入版本；使用四張圖片及互動頁時請保留 ZIP 的相對目錄結構。

## 證據與驗證範圍

v3 僅實讀使用者提供的文獻深讀報告與上一版文件，整合索引及來源保全。沒有重新查閱 36 篇論文的上游原件；其中 #12、#15 的全文缺件等狀態依原報告保留。未重新驗證控制程式、圖示計算或飛行能力。

v2 曾讀取 Notion 正文及附錄、三份附件、兩份 Space 正文、固定 GitHub commit 的八份相關文件，並核對核心原始論文／作者程式。歷史實驗維持來源、模型、checkpoint、分母及 PASS／FAIL 身份；沒有登入 4090／5060 或重跑 Native、PX4 SITL、訓練及實機。

v2 的文件驗證包含公式／數值一致性、圖像視覺檢查、互動 JavaScript 的離線計算與重設檢查、文件連結和 ZIP 完整性。互動圖已在窄寬兩種 SVG 尺寸及邊界場景檢查；沒有宣稱通過完整瀏覽器／CSS 相容性驗收。


v3 只核對新增索引、文獻原文 SHA-256、主文件一致性、未修改資產及 ZIP CRC。詳見 `verification.json`；上一輪圖表與互動頁檢查保留為歷史紀錄。

2026-12-02 本地用語修訂依 SPEC §1 將主手冊的競賽接觸判定稱呼統一。原件與既有 verification.json 對應匯入版本，歷史驗證範圍依原日期解讀。
