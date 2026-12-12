# 遙控器切換 Recovery：MuJoCo 操作說明

這是本機 **142 g ASM2 模擬器模式**，不包含真機連線、解鎖或飛控輸出，也不構成策略採用或真機資格驗證。預設使用未採用的 exp08 `actor_0112.pt`，SHA-256 `bddde32e0996f2df1e8bd93347680a0caed809d285ddcfdf067182ec1639a703`。

## 啟動

在本 Recovery 工作樹所在主機的圖形桌面開終端，RadioMaster 接 USB 並選 Joystick 模式。先確認作業系統可以辨識搖桿。

```bash
cd /home/dsa-cli/ceo_pj/RM27_recovery_line
bash run_asm2_recovery_radio.sh --probe
bash run_asm2_recovery_radio.sh --calibrate
bash run_asm2_recovery_radio.sh
```

有多個裝置時加 `--device 1` 等索引；啟動時會列出名稱。校準檔預設在 `.agents/runs/recovery-local-20261130/radio-recovery/radio.json`。不覆寫既有檔；換裝置或重校可指定新的 `--radio-profile .agents/runs/recovery-local-20261130/radio-recovery/radio-new.json`，後續啟動使用同一路徑。

校準依序：所有桿置中（含不自動回中的油門）→ right、forward、up、yaw_right 各自正方向／反方向到底 → 獨立 Recovery 撥桿 OFF／ON。只動指定通道，保持端點不動，在 **Radio 面板**按 Enter 擷取。支援 SDL axis 或 button 撥桿，沒有預設猜測通道編號。裝置 GUID 與軸數不符會拒絕啟動。

## 操作

模擬初始懸停位置是 `[0,0,2] m`，啟動為暫停。MuJoCo 視窗看機體，Radio 面板顯示模式與接受鍵盤快捷鍵。

| 操作 | 行為 |
|---|---|
| 四桿置中、Recovery 撥桿 OFF，按 Enter | 開始／恢復模擬 |
| 右桿左右／前後 | 移動世界座標位置目標；ASM2 +X 前、−Y 右 |
| 左桿上下 | 移動高度目標；中位保持高度，**不是直接油門** |
| 左桿左右 | 改變偏航目標 |
| Recovery 撥桿 ON | 策略接手，忽略搖桿目標移動 |
| 撥桿 OFF 或按 M | 人工退出，當前位置／偏航成為手動新目標 |
| 按 M 後撥桿仍 ON | 保持手動；需先 OFF 再 ON 才能重新接手 |
| D | 模擬注入 60° roll、6 rad/s roll rate、0.5 m/s 下墜；保留馬達狀態 |
| Space | 暫停；重新開始須 OFF 且四桿置中，再 Enter |
| R | 重設為初始懸停並暫停 |
| Esc／關閉視窗 | 結束並保存紀錄 |

按鍵需 Radio 面板有焦點；搖桿可在背景讀取。Recovery 不自動退出；本版專門驗證人工切換。機體藍色代表手動、橘色代表 Recovery，紅點是目標。外觀為示意圖，地面觸碰仍以完整 `cad-support.npz` 頂點逐物理拍計算。

底層使用現有 `NativeFlight`（1 ms）、`filterexact` 馬達與 5 ms CTBR 控制。手動控制是本線幾何位置控制的操作版本；Recovery 使用原 `recovery_v2`，±15 rad/s、物理逐馬達限幅與 `allocation_veto=False`。切換不重設剛體、馬達實際／保持推力、已接受 CTBR 或時鐘；進入 Recovery 時清空 GRU，目標取當前位置。退出時手動從當前位置開始，避免回追舊目標。設定集中於 `configs/recovery_teleop.json`，示範操作範圍不是研究驗收門檻。

斷線／非法讀值會停止程式並保存紀錄；觸地／數值故障停止推進，需 R 重設。UI 迴圈超過 0.25 秒會暫停，不批量補跑控制。此為模擬器保護，並非真機 RC failsafe；不能識別仍枚舉為 USB 裝置但韌體停止更新的所有故障。預設每次最多 600 秒壁鐘，可用 `--duration` 調整。

## Runtime 與紀錄

GUI launcher 沿用本線固定 Docker 映像與倉庫內 MuJoCo，新增 vendored `glfw==2.9.0`（上游授權在 `vendor/python/glfw-2.9.0.dist-info/LICENSE.txt`）。使用 X11／XWayland socket、Xauthority、SDL 與軟體 OpenGL，不需要 4090 GPU。容器沒有網路、不掛載串列裝置，不使用 privileged。需要目前桌面使用者具有 input 裝置讀取權限；無 DISPLAY 或未連接遙控器時不宣稱互動功能已驗證。此入口僅支援本機 X11/XWayland，不是 SSH 遠端串流方案。

紀錄預設在 `.agents/runs/recovery-local-20261130/radio-recovery/<時間>/`：

- `receipt.json`：checkpoint hash、plant 物理 probes、設定、切換事件與故障。
- `trace.npz`：每拍前後狀態、實際／保持馬達推力、前一 CTBR 及套用時間、當拍 CTBR、飽和比例、CAD 淨空、控制模式、reset episode 編號。完整欄位順序在收據。

這些紀錄標記為 `SIMULATOR_MODE_INTEGRATION_NOT_QUALIFICATION`，不混入 81／913 案驗收分母。

```bash
# 不需要遙控器或顯示器的真實原生 plant 切換測試
bash run_asm2_recovery_radio.sh --headless-smoke
# 單元與回歸測試
bash run_asm2_local_recovery.sh -m unittest \
  tests.test_asm2_recovery_teleop tests.test_asm2_local_recovery \
  tests.test_asm2_recovery_envelope tests.test_asm2_recovery_v2 -v
```

2026-12-09：參考使用者已實測的 `ceo5060:/home/shiuhou/.codex/worktrees/28f0/rm27_drones/research/se3_radio_starter/`，唯讀檢視 `core.py`、`pygame_io.py`、`upstream_adapter.py`。只沿用操作概念與四軸校準 JSON 格式，另加 `recovery_switch` 欄位；沒有引用遠端 runtime 或搬用其 33 g 機體／混控。本機缺遙控器與 DISPLAY，實體 RadioMaster 互動、桌面視窗與斷線操作實測仍為 `NOT_RUN`。
