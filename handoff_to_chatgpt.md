# RM27 4090 RL → Non-RL handoff

This file is the current self-contained handoff for the 2026-12-11 packaging task. The review archive is [rl-to-nonrl-handoff-20261211.zip](/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project/.agents/runs/rl-to-nonrl-handoff-20261211.zip) and its SHA-256 is `197abb0ac0865ea0ca7d99049190d341a766399ca4f7a97b6d37952796329800`. The unpacked review directory is [/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project/.agents/runs/rl-to-nonrl-handoff-20261211](/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project/.agents/runs/rl-to-nonrl-handoff-20261211). Its `MANIFEST.sha256` SHA-256 is `bcc45d8204151ba0bc4955743d1f891268b2f9dc71097b02182c3942a4b31a84`.

# RM27 4090 RL → Non-RL 唯讀交接

**日期**　2026-12-11，America/New_York

**來源工作區**　`/home/dsa-cli/ceo_pj/RM27_Agile_Flight_RL_Project`

**Git 身份**　分支 `codex/asm2-research-update`，HEAD `128880a8bcfca3cbc861d48e042f88307fc1a66f`

**交接目的**　讓 Non-RL agent 審查 4090 RL 線已完成的介面、模型、負結果與證據，決定可採用或只作參考的部分。此包是唯讀審查資料。它不授予 merge、訓練、硬體、韌體或飛控命令授權。

## 先讀的來源

本輪先讀取使用者指定的 Contact 對話。

- thread `01a22c45-0d95-75b0-b5bd-26c31badbe9a`
- host `remote-ssh-discovered:dobot4090-cli`
- 讀取結果顯示 Contact agent 已把 Contact 線固定到 `/home/dsa-cli/ceo_pj/RM27_contact_line`
- 該線回報的基線是分支 `contact_line`、HEAD `6dd5623c`，並確認工作樹乾淨
- 對話最後的有效結論是 ASM2 environment conformance 加上 Direct PPO 負 pilot。水平平台 soft-landing 產物已標成 `OUT_OF_SCOPE_WRONG_PROMPT`

完整可讀的參考對話不是本包的權威研究文件。權威狀態仍以本包的 receipt、SPEC、DESIGN、ROADMAP 和活動 PLAN 為準。

## 這次實際做了什麼

本輪只做來源讀取、工作樹核對、精簡檔案選取和 hash 封存。

- 沒有啟動訓練、rollout、PPO update、Actor inference 或新 physics
- 沒有修改 Non-RL、Contact 或 Recovery 工作區
- 沒有 commit、push、真機操作、解鎖、韌體修改或 flight-control command
- 目前 RL 工作樹本身有既有研究 WIP。`git/status.txt` 和 `git/tracked-worktree.patch` 保留現況，不能把此包解讀成乾淨 release
- 本包排除多 GB 的 training episode、raw native record 和未審核 checkpoint。原檔仍留在來源工作區的原路徑

## 已完成工作與證據身份

| 項目 | 身份與分母 | 結果 | Non-RL 解讀 |
|---|---|---|---|
| ASM2 model release v1.0.0 | `REPORTED`，2026-11-10 release receipt | 142 g ASM2 的詳細 MuJoCo、free-flight、Field registration、Isaac proxy 與模型 manifest。CPU regression 已確認。RTX 5060 Ti Isaac gate `NOT_RUN` | 可作模型與幾何來源參考。COM、慣量、rotor centers、motor lag、thrust cap、yaw reaction 仍有 provisional 項目 |
| ContactEnvironment conformance | `REPORTED`，`PASS_INTERFACE_CONFORMANCE`，0 training transitions，0 PPO updates | 0.1 ms physics、5 ms control，6,002 physics ticks，diagnostic recipe 在 tick 6,002 形成 designated contact。這是 task/evaluator 接線證據 | 可檢查 observation、CTBR、actuator、contact event 和 trace schema。它不是 learned capability |
| Direct PPO pilot | `REPORTED`，1 個 baseline evaluation case | 32 updates、2,048 control decisions。before `0/1`，after `0/1`，兩者都是 `UNLOADED_FIRST_TOUCH`。checkpoint SHA `5d29d99c442e893e56f4fbbc267b1406da6bc39abe571c3fb5def7a22d8df058` | 負 pilot。不能作 Contact policy 或 Non-RL controller |
| N1/R9-B-C1 retention-gated PPO | `REPORTED`，A/B 各 98,304 transitions，合計 612 native evaluations | A 最終 34/36 braking、30/30 terminal、0/36 earlier。B 接受的 32,768 checkpoint 同為 34/36、30/30、0/36。B 後續 65,536 與 98,304 candidates 被 rollback。科學判定 `DEVELOPMENT_NO_GO` | 可作 retention transaction、rollback、帳本和 failure taxonomy 參考。不能採用任何 actor |
| N1/R9-A shared handover consumer | `REPORTED`，80 個 package files 的 static/offline replay | `offline_consumer PASS`。dataset readiness、formal RL evaluation、runtime observation mapping、physical branch、Direct-CTBR authority 和 independent split 均 `BLOCKED`。training transitions 0 | 可作 fail-closed source admission、identity/hash、denominator freeze 與 missing-field 分類參考 |
| N1/R9 normal-entry package | `REPORTED`，offline only，13 tests PASS | `eligible=0`、`evaluated=0`。physical branch、estimated observation、continuous episode adapter、optimizer objective、independent navigation split、runtime CTBR authority 都 `BLOCKED` | 可作離線 schema 與 preflight 參考。尚無 runtime navigation entry |
| PX4 Actor / SITL contact diagnostic | `REPORTED`，一個 normal nominal source | 原始 Contact actor 0/1，於 body-first touch 下停止。uORB publication 與 saved trace 對齊有工程證據，估測、導航、真機資格仍 `NOT_RUN` | 可審查 command publication、timestamp 和 stop semantics。它不是硬體 approval |
| 水平平台 soft-landing | `REPORTED`，歷史 32-case／128-case 等結果 | M1/M2/M3/M4 研究普通水平平台落穩。該 prompt 與研究接觸面不相符，已標 `OUT_OF_SCOPE_WRONG_PROMPT` | 不進 Contact、Recovery 或 Non-RL adoption 分母 |
| Recovery handoff nested package | `REPORTED`，獨立包內 45/45 tests，R-M3 3/3 fixed-state replay per policy | 固定 handover diagnostic 通過。完整 first-contact → loaded-contact → separation、runtime lease、epoch、ACK、estimator timing 缺件，狀態 `BLOCKED` | 可參考 supervisor、handover schema、trace continuity 和 fault semantics。不可稱 Contact→Recovery qualification |

歷史結果均保留其原 receipt、模型身份和分母。`REPORTED` 不等於本輪重新重現。

## Non-RL 可先取用的內容

以下檔案適合做唯讀介面和資料契約審查。

- `source/src/rm27_asm2/shared_handover.py`。包含固定來源身份、hash 驗證、snapshot admission、missing fields、denominator freeze 和 fail-closed runtime trust
- `source/src/rm27_asm2/handover_shadow.py`。只讀 offline projection。它不建立 plant、不發布 command、不更新 policy
- `source/src/rm27_asm2/full_task_records.py`。驗證保存的 state、actual motor、held target、CTBR、contact event 和 scorer 結果的一致性
- `source/src/rm27_asm2/full_task_resets.py`。從已保存完整航跡建立 reset admission，檢查 contact-free boundary、predecessor CTBR、actual/held actuator 和 source pins
- `source/src/rm27_asm2/contact_environment.py` 與 `source/src/rm27_asm2/backend_conformance.py`。M2 task layer、AirframeModel identity、physics/control clocks、actuator boundary 和 conformance witness
- `source/src/rm27_asm2/flight.py`。ASM2 的 CTBR allocation、motor target、first-order actuator lag 與 wrench 計算。此模型含 provisional physical assumptions
- `model-release/`。可移交的 142 g ASM2 model release、manifest、validation report、tar archive 和 archive SHA sidecar
- `evidence/n1-r9-a/`、`evidence/n1-r9-b-c1/`、`evidence/n1-r9-normal-entry/`。緊湊 receipt 和 decision evidence
- `related/recovery-handoff-20261211.zip`。Recovery 線的獨立 handoff。它有自己的 `HANDOFF_TO_NON_RL.md`、`MANIFEST.sha256` 和 archive SHA

Non-RL 若要移植 `shared_handover.py`，先對照自己的 plant、clock、geometry、estimator、command owner、contact scorer 和 runtime supervisor。這些對照沒有在本輪執行。

## 需要介面審查後才可移植

- `normal_entry.py`、`entry_feasibility.py` 和 `configs/rm27_asm2_normal_entry.json` 目前是 offline feasibility 與 objective preflight。它們不提供可直接使用的導航 runtime
- `px4_actor.py`、`px4_sitl.py` 是 simulator/HIL diagnostic adapter。它們保留 publication barrier 與 contact stop 的研究語義。它們不是 onboard implementation
- M2 flat docking surface 的 22D observation 和 4D normalized CTBR 是獨立方法 benchmark。它的 platform size、recipe split 和 threshold 不能直接套到 Non-RL 的物理任務
- `full_task_records.py` 的保存資料格式需要 Non-RL 提供相同欄位語義。欄位名稱相同不代表模型、時鐘或座標相同
- model release 的 Isaac gate 在 RTX 4090 有歷史 `CONFIRMED`，RTX 5060 Ti 在本包中是 `NOT_RUN`。Non-RL 若採用，需先在自己的 runtime 重做 manifest、CPU smoke 和 GPU gate

## 目前不可採用的內容

- N1/R9-B-C1 的 A/B actor、checkpoint、rejected candidate 和任何 training bank。它們只有 development evidence，沒有 held-out Contact qualification
- Direct PPO pilot checkpoint。它的正式 paired result 是 0/1 → 0/1
- `civil-landing-m1-poc`、`civil-landing-m2`、`civil-landing-m3`、`civil-landing-m4` 的水平 soft-landing policy、曲線和 replay。它們只保留作錯誤 prompt audit
- Ver2 150 g simpleflight 結果。它們不能重新命名成 ASM2 142 g Contact 或 Recovery result
- deterministic CTBR witness、Fixed A continuation 或模型式軌跡作為 teacher action、tracking reference 或 RL success
- N1/R9-A 的 recorded projection 作為 runtime observation、estimated state、motor state 或 Direct-CTBR authority
- Recovery R-M3 的 fixed-state `3/3` replay 作為完整 Contact→Recovery 能力
- 任何 threshold、scorer、physics、geometry、source pin 或分母的放寬

## 尚未解決的證據缺口

狀態標記按倉庫規則使用。

- `BLOCKED`　沒有完整 producer source package，包含 first contact、loaded contact、separation continuation、actual/held motors、predecessor CTBR、command apply time、observation time、runtime lease、epoch、ACK、estimator timing、contact normal/impulse、model/geometry/scorer hashes
- `BLOCKED`　沒有同一 plant、actuator history 和 control clock 的 approach → first contact → loaded contact → separation → Recovery continuous replay
- `BLOCKED`　Contact、separation、stable Recovery、full Contact→Recovery 的分母仍需分開建立
- `BLOCKED`　N1/R9-A 的來源目前只有 static/offline package，沒有 receiver runtime trust 或 independent held-out family
- `BLOCKED`　N1/R9 normal-entry 的 physical branch、continuous adapter 和 runtime CTBR authority 尚未建立
- `NOT_RUN`　Non-RL workspace 的 model import、source pins、clock mapping、estimator mapping、command ownership 和 regression suite
- `NOT_RUN`　RTX 5060 Ti 的 Isaac release gate
- `NOT_RUN`　真機接觸、真機 Recovery、PX4 firmware change、flight-control command

## 給 Non-RL agent 的最小可逆下一步

1. 先驗證 archive 外部 SHA 和 `MANIFEST.sha256`
2. 閱讀 `HANDOFF_TO_NON_RL.md`、`git/status.txt`、`git/tracked-worktree.patch`、`evidence/n1-r9-a/results.json`、`evidence/n1-r9-b-c1/final-selection.json`、`model-release/validation_report.md`
3. 對照 Non-RL 的 state、motor、clock、estimator、contact event 和 command ownership schema。只做讀取和 compatibility report
4. 若要建立 producer contract，至少要求 state13、actual motors、held targets、predecessor CTBR、command/observation timestamps、physics/control tick、runtime lease/epoch/ACK、estimator state、contact normal/impulse、model/geometry/scorer hashes
5. 用分開的 denominator 記錄 qualified contact、separation、stable recovery 和 full task。保留 `FAIL`、`SURVIVAL_UNKNOWN`、`INVALID`、missing source 和 technical interruption
6. 只有在上述 source package 和 continuous replay 完整後，才由 Non-RL agent 自行提出新的研究決策。此包沒有替它授權訓練或採用模型

## Package layout

- `HANDOFF_TO_NON_RL.md`　此摘要
- `PROMPT_FOR_NON_RL.md`　給 Non-RL agent 的審查提示
- `MANIFEST.sha256`　每個 unpacked file 的 SHA-256
- `bundle_metadata.json`　來源工作區、thread 和 package identity
- `git/`　Git identity、status、tracked diff、submodule pins 和 diff check
- `docs/`　SPEC、DESIGN、ROADMAP、PLAN 和研究報告
- `source/`　選定的 source、tests、configs
- `evidence/`　compact receipts 和負結果
- `model-release/`　ASM2 v1.0.0 transfer package
- `related/`　Recovery handoff archive 和 sidecar
- `validation/`　本輪封存命令

原始大型 rollout 與 checkpoint 沒有刪除。它們仍在來源工作區原路徑，使用前需依本摘要的身份和限制重新核對。
