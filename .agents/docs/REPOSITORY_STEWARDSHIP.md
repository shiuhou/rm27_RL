# RM27 倉庫治理索引

本索引供 RM27 的 Repository Steward 與接任者使用。巡檢從本頁、實際 Git 根和工作樹開始。研究進度以 [ROADMAP](ROADMAP.md) 及[活動 PLAN §0](../plans/plan_new_airframe_phase0_01.md) 為準。通用審查方法使用 `$repository-steward`。

## 基準、範圍與接續點

專屬 Codex 對話為 `Repository Steward`（`01a20cb6-a79f-7420-926e-359ea97ab19d`）。在本工作區說「接續上次巡檢」即可接手。這台主機的桌面對話若遇到 bwrap 初始化錯誤，可從 `rm27_steward` 讀取 `steward://rm27/handoff`。它按次查詢本機 Git 並讀本頁，測試成績沿用有日期的紀錄。後續深審仍要取得相應原檔或執行驗證。

2026-11-24 交付驗收：原對話已從此資源讀取基線與觀測工具清單。另一個無對話歷史的會話由 AGENTS.md 找到本頁，回查 recovery-v1 的負結果與 4/4 本機上游映射。通用 Skill 亦在臨時目錄的第二個 Git 倉庫通過交付入口及樣本保留試驗。RM27-003 首次本機測試為 25/25，同日工具更新後重跑為 27/27；基線提交的交付差異仍在。

- 2026-11-24，4090 RL 工作區，`codex/asm2-research-update`，`128880a8bcfca3cbc861d48e042f88307fc1a66f`。初次盤點 1 個 worktree、9 個 tracked 修改、13 個 tracked 刪除、57 個未追蹤檔。本次寫入治理索引前為 9／13／58；觀測測試已增加 `tests/test_observation_sync.py`。以上均為取樣時刻的工作樹計數。
- 已盤點頂層目錄、Git 身份、容量、主要入口、研究來源雜湊、封存腳本及觀測工具的文件交付。BOOTSTRAP 曾檢查 167 個 Python、9 個 shell 檔的語法、193 個本地文件連結。核心模組逐符號審查、乾淨環境完整還原及上游依賴交付仍待覆蓋。
- 2026-11-24 第二次全倉盤點涵蓋本機隱藏及忽略目錄、四個上游 checkout、Git refs 與發行包。當時 1 個 worktree、9 個 tracked 修改、13 個 tracked 刪除，另一次取樣為 61 個未追蹤檔。有其他工作同時寫入研究資料與工具。RM27-001 中有 27 個 run 來源尚未在已查材料找到第二份，清理時必須保留原路徑。觀測工具的固定輸入重現方式見 RM27-007。數量及雜湊詳下方本輪紀錄。

## Findings

| ID／狀態 | 證據及影響 | 結案條件 |
|---|---|---|
| RM27-001 · P1 OPEN | CONFIRMED，工作樹 102/102 SHA-256 符合 study。根 HEAD 可原樣提供 37 個，兩個上游的 gitlink revision 可提供另 4 個。`shared_handover.py` 的 tracked 版本與工作樹有差異，另 60 個根 HEAD 缺少的路徑分布於 runs 32、src 17、tests 6、configs 3、文件 1、啟動器 1。[來源清單](../runs/n1-r9-normal-entry/full-task-approach-v2/study.json) | 本機第二來源已查實 75/102，剩餘 27 個均屬 runs。完整的獨立環境還原仍待驗，來源分解見下方。 |
| RM27-002 · P1 OPEN，本機 4/4 | CONFIRMED，四個獨立 checkout 的 HEAD、origin URL 均與根 HEAD 的 gitlink 及 `.gitmodules` 一致。工作樹已有刪除 `.gitmodules` 的變更，README 已補四組來源 URL 和 revision。[倉庫入口](../../README.md) | 從預定交付版本在乾淨環境取得四個來源並驗 revision。 |
| RM27-003 · P1 OPEN，交付差異已重現 | 工作樹的 `python3 -m tools.observation --help` 成功，`test --suite tools` 通過 25/25。5 個工具／依賴檔及 3 個測試檔未追蹤。從基線建立獨立 checkout，納入根檔、tools、tests，README 尚無該命令，執行入口退出 1，缺少 tools 模組。此結果定位兩個版本的交付差異。[工作樹指令](../../README.md#observe-saved-experiments) | 當維護者選定包含此功能的版本，從該版本取得 README、程式、工具依賴與測試，重跑入口和工具套件並記下 revision。 |
| RM27-004 · P2 OPEN | CONFIRMED，12 份已自工作樹移除的歷史腳本有 11 份與封存 run 腳本逐位元相同。封存的 `run_trial.sh` 仍讀取同目錄的 `continue_braking.py`。`phase4-meaningful/analyze_trial.py` 第 270 行圖例位置有異，HEAD／run 的 SHA-256 分別以 `acc0dfce12a8`／`68893d790f56` 開頭。 | 原圖使用的分析版本 UNKNOWN。保留封存路徑與兩個版本身份，待圖表來源可驗再整併。 |

## 資產保留策略

| 決定 | 本倉適用範圍與理由 |
|---|---|
| KEEP | 保留基準、No-Go、來源與設定、評估分母、相應 checkpoint、ledger、receipt 和 replay。例如 recovery-v1 的負結果保留兩臂對照與正式判定，接手者可據此辨認已做過的實驗。參見[結果摘要](ROADMAP.md#current-status)和[原始比較](../runs/n1-r9-normal-entry/full-task-recovery-v1/comparison.json)。 |
| ARCHIVE | 結案研究先列引用與重播依賴。在另存位置核對雜湊並試讀，取得移動授權後才調整位置。持續寫入或在 study pins 內的檔案維持原位。 |
| CONSOLIDATE | 內容相同的歷史腳本和報告先查呼叫端、圖表或文件引用與版本差異，保留可還原來源。RM27-004 待此判斷。 |
| REGENERATE | 觀測索引或快照可用固定的輸入與工具版本試重建，核對記錄身份及統計分母。單次重建成功只涵蓋該樣本。 |
| UNKNOWN／DELETE 候選 | 五份根目錄 NvStreamer 診斷檔合計 31,298,615 bytes，診斷用途及唯一性尚未證實。保留待查。列入刪除候選須有擁有者、使用狀態、可重建或可還原依據及授權。首次盤點確認可刪容量為 0。 |

容量盤點約 62 GiB，其中 `.agents/runs/` 約 60 GiB。這是歷史盤點時的佔用。可用現有觀測工具依目錄讀取 metadata；其索引報告 logical bytes。各類單位與可回收容量分別記錄。[保留規範](../../AGENTS.md) · [觀測工具](../../tools/observation/diagnostics.py)

## RM27-005 · Statsig 稽核（2026-11-24）

範圍為 4090 RL 工作樹與根倉庫可見歷史，HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`。已驗證可安全移除的物件為 **0 項**。使用者確認「RM27 沒有使用 Statsig」。本專案適用的 Statsig 物件為 0，稽核結案。

| 證據來源 | 實查結果 |
|---|---|
| 工作樹與 HEAD | CONFIRMED。搜尋 SDK 名稱、套件與網域、設定下載端點、閘門／實驗／實驗層讀取方法，以及 featuregates、dynamic_configs、layer_configs。涵蓋本地隱藏和忽略的來源與配置。寬鬆詞樣在封存環境命中 SciPy、Pygments；專案來源搜尋無對應 Statsig 接線或物件識別碼。 |
| Git 與 PR | CONFIRMED。根倉庫本地 refs 共可達 79 個提交。依差異搜尋 Statsig 與常見閘門 API，以及在 GitHub 五個 PR 的標題／正文搜尋 Statsig、feature flag、feature gate，皆無相符結果。 |
| 正式環境 | 使用者直接確認 RM27 未使用 Statsig。匿名 Console API 請求回傳 HTTP 401，專案範圍依使用者確認及倉庫證據判定。 |
| 成本 | 本專案無適用物件，逐項評估成本及 CPU 成本不適用。 |

### 按負責人與檔案分組的已驗證項目

| 負責人 | 檔案／呼叫位置 | 物件與正式值 | 清理證據／Console 連結 | 評估／CPU 成本 |
|---|---|---|---|---|

本表有 0 筆。草稿 PR 為 0。

## 2026-11-24 全倉清理盤點

**CONFIRMED，實際刪除 0 B。** 整棵工作樹以 `du -x -B1` 先後量得 66.31 與 67.09 GiB，取樣時研究仍在寫入。以下檔案佔用採 `st_blocks × 512`，內容查重採未壓縮的檔案長度。重複資料、快取及歷史輸出可能相交，各表不可相加。

### RM27-006 · P3，可再產生的本機檔案

| 可處理的確切範圍 | 檔案數 | 已配置磁碟空間 | 依據與保留條件 |
|---|---:|---:|---|
| `src/rm27_asm2/`、`simpleflight_lab/`、`tests/`、`tools/observation/` 各自的 `__pycache__/*.pyc` | 90 | 2,002,944 B | 全部未追蹤、被忽略，有對應 .py 且單一硬連結。歷史 Python 版本會在相應環境按需重建。 |
| `.venv/observation/` 內有相應來源的 `__pycache__/*.pyc` | 1,680 | 24,563,712 B | 逐檔查回 1,680 個 .py，全部單一硬連結。保留環境、來源、依賴與安裝紀錄。與上列合計 1,770 個來源均用 Python 3.12 在記憶體編譯成功。 |
| `.agents/runs/rm27-observer/index.csv` | 1 | 6,844,416 B | 保留同次的 `index.json` 和現行產生器，以暫存目錄重建原 18,696 筆 CSV，SHA-256 同為 `8c4a05eac7ad163fce82d9ff57a707b2b1d9255acef6788c99be2a98ed499773`。重掃成長中的 runs 會得到新時間點，驗收使用原 JSON。[產生器](../../tools/observation/__main__.py) |

這 1,771 個檔案共 29,418,694 logical B，已配置 **33,411,072 B（31.86 MiB）**，與現行 102 個 study pins 及歷史 36 個保護路徑均無交集。可讀的程序 FD 在取樣時無命中，其餘使用者程序權限受限。實際清理時重新核對範圍及使用狀態，回收量以當時檔案系統為準。快取可隨下一次 import 再成長。

### 需保留或有條件才可處理的資料

| ID／優先度 | 實測與判定 | 處理條件 |
|---|---|---|
| RM27-008 · P2，執行期快取 | 6 個 run 目錄內名為 `cache` 的子樹共有 2,640 個非 pyc 一般檔、591,328,001 logical B。其中 `kit/nv_shadercache` 與 `kit/DerivedDataCache` 合計 37 檔／574,411,885 logical B，約 547.8 MiB。Viewer、collision、contact、flight 與 lab 啟動器將這些目錄掛入容器。 | 只將上述兩種 Kit 快取列為條件候選。須先確認沒有讀寫者，並用相同版本驗證冷啟動或從保存副本原樣還原。冷啟動 NOT_RUN。[Viewer 掛載](../../run_visual_replay.sh) |
| RM27-009 · P2，研究資料與發行資產 KEEP | 取樣三樹 `.agents/runs/`、`artifacts/`、`assets/` 各有 60,244／3,554／18,994 個一般檔。同長度非空檔做 SHA-256，實讀 64,767 檔，找到 14,295 組、21,547 份額外副本，合計 **19,696,584,912 logical B（18.34 GiB）**。最大一對是 approach-v2/baseline 與 pilot-v1 的 `training-episodes/train-000188/contacts.json`，各 1,111,162,059 B，分屬獨立紀錄。 | 保留 checkpoint、log、replay、失敗樣本、study 路徑、交易鎖與回退快照。若日後採無損封存，以每個原路徑、hash、獨立讀取及寫入隔離驗收。 |
| RM27-010 · P3，根目錄診斷檔已清理 | 根目錄五個 NvStreamer ETLI 有五個不同 SHA-256，共 31,298,615 B。`MUJOCO_LOG.TXT` 有兩筆帶時間的 arena memory 警告，共 334 B。W&B staging 的 17 檔共 770,277 B，未在本機 wandb 輸出找到相同內容。 | 使用者確認刪除六份根目錄診斷檔，共 31,298,949 B。W&B staging 的同步狀態仍待確認。 |

另一次取樣補查三樹外的 9,851 個一般檔，略過 Git 物件目錄、符號連結，按檔案大小篩選後比對 SHA-256。跨三樹多 57,425,389 logical B，其餘目錄內另有 96,480,377 logical B 重複。具體例為 6,433,636 B 的 mesh，上游兩個場景與封存場景的 XML 各自引用一份。發行 tar 校驗通過，打包模板與發行 README 各有用途。三樹與補查採樣時間不同。

### 工具、程式、文件與 Git

| ID／優先度 | 發現及證據 | 可驗收的處置 |
|---|---|---|
| RM27-007 · P2，觀測索引會計入自身 | CONFIRMED，預設掃描範圍包含 observer 的 JSON、CSV、lock。暫存 fixture 固定 1 個 21 B artifact，執行 CLI 三次均 PASS，容量依次為 2 檔／21 B、4 檔／1,604 B、4 檔／1,674 B。另查 study 分支解析同一 JSON 兩次再獨立 hash。[入口](../../tools/observation/__main__.py) · [資料掃描](../../tools/observation/diagnostics.py) | 從資料盤點排除 observer 的輸出，或將工具產物獨立計數。以同一固定輸入連跑驗證檔數、bytes、分類及身份一致。對 study 以同一次有界讀取解析並計算 hash。 |
| RM27-011 · P3，歷史程式與依賴 | R6／R7／R8 的 `run`、`main` 函式 AST 分別相同，R6／R7 的 `train` 也相同。三個模組當前 SHA 符合各自 freeze。兩個公開 helper `load_visual_geometry`、`plot_development` 在已搜尋的來源未見 caller，但檔案已有歷史 pin。`geom_clearance`、`shadow_command` 有封存腳本呼叫。37 份 JSON config 正規化後整份重複 0 組，兩個看似未用的 suites 由上層設定引用。觀測工具兩個套件均有延遲載入用途。[R6 入口](../../src/rm27_asm2/r6_experiment.py) · [設定引用](../../configs/rm27_stage1c_sim_experiment.json) | 保留歷史模組及設定。日後有新版本再共用有實際呼叫的入口。低成本原始碼候選為 `tests/test_observation_data.py` 的未用 `contextmanager` import，驗收為工具測試通過。 |
| RM27-012 · P3，規範與歷史引用 | `engineering.md` 前後段重述退役、行為驗證及有界診斷。根 README 有一筆歷史證據曾引用會輪替的 handoff，活動計畫有一處歷史章節錨點失效。本輪已修正兩個引用及 README 資產來源說明。 | 編輯工程規則時可合併三處重述，保留專案例外。文件內部連結須能在相應的工作樹或發行 tar 中定位。 |

**RM27-001 的還原證據。** 以不重複計數，37 份來自根 HEAD、4 份來自兩個上游 gitlink、9 份來自 before.tar、9 份用原始快照與 implementation.patch 在暫存目錄還原、2 份由早期 recovery-v1 的快照與補丁還原、5 份在本機其他路徑有相同 SHA、另 9 份可在本機 Codex 工作快照 `5c9943d049b21d38638fd6465fa425996c43bcd5` 以原路徑讀回。合計 75/102。應用程式內部 ref 的長期留存 UNKNOWN。在已查工作樹、快照、Git 與回退資料中，其餘 27 個只在原 run 路徑核驗。異機完整還原 NOT_RUN。[補丁與快照收據](../runs/n1-r9-normal-entry/full-task-approach-v2/implementation-receipt.json)

**測試與驗證。** 42 個測試檔、316 個 test 方法，整檔或完整方法主體 AST 相同均為 0 組。19 個測試檔尚未追蹤。觀測工具 27/27 PASS，Python 3.12 標準庫 trace 的四模組可執行行合計 1,089/1,506（72.3%），data 465/534、diagnostics 345/395、sync 279/378、CLI 0/199。此分母只含該套件主程序，CLI 重現另計，其他測試的行／分支覆蓋與線上服務為 NOT_RUN。第一方 169 個 Python 完成 AST parse，9 個 shell 通過 `bash -n`。逐符號語義等價與倉外呼叫 UNKNOWN。

**Git 與交付。** 根 HEAD 有 19,222 個索引項目（含四個 gitlink）。19,222 項中的 18,991 個已追蹤 assets 路徑及四個 gitlink 都匹配忽略規則。根 HEAD 的三個 ≥10 MiB blobs 合計 99,817,837 B，均為 USD 資產。本地三個分支，當前與 origin 的本地追蹤 ref 相同。與現行 HEAD 比，`backup/main-before-author-fix` 有 2 個獨有提交、落後 2 個，`codex/r9a-before-g0-19846d09` 有 1 個獨有提交、落後 0 個。兩個 tip 都未被本地 remote-tracking refs 包含，保留。上述 refs 為本機觀測。RM27-003 的 25 項為歷史驗證，本輪工具測試為 27 項，乾淨版本的交付狀態仍待驗。
### 2026-11-28 根目錄入口與測試清理

- 檢查截圖列出的 8 個根層 shell 入口和 `tests/` 的 43 個 Python 檔。316 個測試方法沒有完整方法主體 AST 重複。現存 study／freeze 檔包含 15 個測試檔路徑的 SHA-256。不同測試能否在保留驗收行為下合併仍待逐項驗證。
- 移除 `tests/test_observation_data.py` 未使用的 `contextmanager` import，以及 13 個有對應源碼、由 Git 忽略的測試 bytecode 檔，總長度 190,267 B。修改前後觀測工具測試各 27/27 通過。8 個根層啟動器通過 `bash -n`，未執行啟動器及全套測試。
- `run_lab.sh` 和 `run_visual_replay.sh` 有舊版重現用途。`run_asm2_terminal_pilot.sh` 另有封存腳本引用與歷史 freeze。`run_asm2_full_task_recovery.sh` 在三份 study 的 source pins 內。保留這些路徑。使用者確認後，已刪除五份 NvStreamer ETLI 與一份 MuJoCo 診斷 log。

## RM27-013 · 2026-11-30 舊實驗工作樹退役

**CONFIRMED／已完成，使用者明確授權。** 先前盤點的11個RM27及2個AIRBOT舊工作目錄均完成封存及退役；12個Git worktree註冊移除，另1個無提交的Goal Hybrid獨立副本封存。未刪分支、未commit/push，未操作研究或硬體作業。13棵共249,999個檔案／目錄／連結條目先完整打包並與原件逐檔比較；7個有現存依賴的根路徑保留為symlink，指向沒有根.git的可讀歷史快照。這7棵的runs按原檔SHA、連結文字及mode核對後只保留一份，其他來源及原Git staging壓縮保存；其餘6棵只留完整壓縮包。

範圍原配置空間12,127,989,760B，封存／可讀快照約10,080,342,016B，淨減少約1.91GiB；少量後續README及驗證紀錄另計。這是該範圍差值，不是整機df差。6組保留中研究的source pins／859個不同來源檔與三個指定checkpoint hash均未變。初始封存、讀回、移除後重核13/13 PASS；未重跑訓練／物理／scorer航次。

[清單及還原說明](../runs/worktree-cleanup-20261130/README.md) · [完整receipt及原Git狀態](../runs/worktree-cleanup-20261130/receipt.json) · [保護項驗證](../runs/worktree-cleanup-20261130/protected-after.json)。相容symlink待全部讀取者遷移、原路徑重現依賴解除才可移除。封存快照不作新工作樹；重現程式先依README還原checkout。研究能力與當前計畫不因本項維護改變。
