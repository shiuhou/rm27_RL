# RM27 Agile Flight RL — DESIGN

**Version:** 1.4

**Date:** 2026-12-03 Asia/Shanghai

**Status:** This document records architecture and dated experiment designs. Current execution status and budget scope are maintained in [ROADMAP / Current status](ROADMAP.md#current-status). Historical results and proposals below retain their original study identities; they are not instructions to reopen closed runs.

---

## 1. Design Overview

本文件描述 RM27 Agile Flight RL 的目標系統架構與主要技術決策。它不代表所有模組已實作。

核心架構：

```text
Perception / VIO / Target Tracking
              |
              v
     Conventional Navigation
              |
              v
    Handover State Validation
              |
              v
       Agile Policy (RL)
              |
              v
     CTBR / Low-level Control
              |
              v
       Motor / Rigid Body
              |
              v
     Full-Underside Contact
              |
              v
     Independent Contact Scorer
              |
              v
       Same Actor: Separation / Recovery
              |
              v
       Return Authority to Navigation
```

任務層分工：RL 研究給出進場建議，Navigation 配合正常帶速進場；同一 Agile Actor 負責接管後敏捷機動與恢復。Contact Scorer 是並行評估器，不是 Actor 或控制器切換訊號。現有 contact-only 程式保留，新連續任務設計見 §6.7／§11。

**2026-12-02 America/New_York／方法比較邊界。** 上圖是長期整合研究，不是本輪候選架構的強制前提。依SPEC §1，現有49D／128GRU＋hidden-space Cubic Residual凍結為歷史對照，不預設繼續擴充局部中心。M2.0 的獨立平台benchmark規格已於2026-12-03凍結：共同物理／rate controller／actuator、22D可辨識的平台相對觀測、版本化事件／成功／終止契約、按完整來源分割資料；BC／Direct RL共用封存策略架構，模型式控制經同一致動鏈，另報教師與求解成本。GRU對MLP＋history、BC＋RL、Residual與Single Policy各自作獨立研究因素，不一次混改後宣稱算法因果。原RM27 scorer、ABI、physics、模型及接線未變；M2a／M2b／M2c 原型 execution 已撤回，formal comparison尚未執行。完整欄位與成本上限見[Contact方法比較規格](CONTACT_METHOD_BENCHMARK_M2.md)，實際進度只在ROADMAP／唯一PLAN維護。

**2026-12-04 · M2 environment instance boundary.** `src/rm27_asm2/contact_environment.py` separates the reusable `ContactEnvironment` task layer from the immutable `AirframeModel` instance layer. The task layer owns the 22D observation, normalized CTBR action boundary, policy/physics stepping, episode timeout, raw contact records and PPO-compatible return tensors. An airframe instance supplies its model identity, hash-pinned profile, MJCF source, collision-group registry and body-frame contact reference point. `AirframeModel.asm2()` registers the current detailed 142 g ASM2 asset. A changed mass, inertia, actuator layout or CAD source creates a new instance identity and requires conformance checks before comparison. The task interface may be reused after that validation. The implementation passed a fixed-recipe physics conformance run and a bounded Direct PPO pilot. Those receipts establish execution and a pilot result, not formal method comparison or deployment capability.

N1/R9 先對齊同一任務鏈的輸入、事件和評估語義。4090 消費 5060 正式發布的 G0 資料，保留 RL 自己的 observation/action/PPO/training pipeline；共用 scenario consumer 的證據限於離線與固定接管 protocol，詳見 §6.5。獨立的本地 Native 完整任務工程與學習研究見 §6.7；它不解除共用估測／導航runtime與接管時機的 Gate。

## 2. Main Components and Responsibilities

| Component | Responsibility | Key output |
|---|---|---|
| Target Perception | 綠燈/研究接觸面檢測 | Target observation |
| VIO / Localization | 自身 pose、velocity、uncertainty | Vehicle state estimate |
| Target Tracking | 目標相對狀態與時間更新 | Target-relative estimate |
| Navigation | 接近目標並產生 handover candidate | Candidate handover state |
| Handover Validator | 檢查狀態是否在已驗證集合及安全範圍 | Takeover permission / reason |
| Agile Actor | Closed-loop agile control | CTBR action |
| Low-level Rate Controller | 將 body-rate/thrust command 轉為 actuator commands | Motor allocation |
| Actuator Model | Motor lag、thrust、limits | Rotor forces/torques |
| Physics Model | Rigid-body and contact dynamics | Physical state |
| Contact Scorer | 獨立判定接觸是否合格 | Qualified / rejection reason |
| Integrated Agile Actor / Recovery Evaluator | 同一 Actor 觸後控制；獨立量測恢復。估計器維護另行工程處理 | Contact、separation、recovery 分項結果 |
| Saved-data Observer | 只讀實驗紀錄與封存判決，提供身份、分母、預算及案例入口 | W&B Report、JSON/CSV index、既有回放 artifact |

模組應透過明確資料契約連接，避免 Actor 直接依賴 simulator-specific internals。

### 研究接觸面的資料相容性

對使用者的名稱為「研究接觸面」。既有來源登記資料使用 `armor_surface_center_m`、`armor_normal`，共用發布資料使用 `armor_surface.surface_center_T_m`；它們分別表示接觸面中心、法線及接觸面在目標座標系的中心。這些欄位隸屬已有 SHA-256 身份的來源或外部發布 schema，讀取端按原鍵解析。新增說明與顯示文字採用 research contact surface；未來欄位遷移須攜帶明確版本和舊資料相容性。

## 3. Airframe and Simulation Asset Design

### 3.1 Geometry layers

新機型至少維持三種幾何表示：

1. **Visual Mesh**：Viewer / rendering。
2. **Physics Collision Proxy**：訓練時可計算的碰撞表示。
3. **High-fidelity Evaluation Geometry**：獨立接觸驗證。

Collision Proxy 可由合理的 primitives 或 convex decomposition 構成，但必須對照高精度幾何測試 first-contact event、contact location、normal、impulse 及 multiple-contact pattern。

不得在 CAD 尚未完成前凍結底殼 proxy。

### 3.2 Frozen Plant

Frozen Plant v0 將機體與控制鏈分開描述：

- Rigid body: mass, COM, inertia tensor。
- Rotor layout: position, axis, thrust/torque model。
- Actuator: motor/ESC lag, saturation, voltage dependence（若量測可得）。
- Control: CTBR decoder, rate controller, mixer/allocation。
- Physics: gravity, integration step, collision and contact parameters。

每個參數應帶來源標記：`MEASURED`、`CAD_ESTIMATE`、`MANUFACTURER`、`IDENTIFIED`、`PROVISIONAL`。

### 3.3 ASM2 provisional free-flight baseline

`configs/rm27_asm2_flight.json` pins source parameters: user-reported 0.142 kg, COM at the origin, full CAD inertia tensor, and four CAD motor centers. The historical Ver2 rate loop and motor assumptions remain provisional. Physical CTBR is `[T_N,p,q,r]` in FLU. The allocator uses the full inertia tensor and gyroscopic term, plus each rotor's force lever arm and alternating yaw reaction. It holds targets for 5 ms, applies current thrust at each 1 ms tick, then advances the exact 40 ms thrust filter. No ground effect, drag, battery dynamics or calibrated thrust curve is modeled.

`IsaacFlight` advances batched, collider-free GPU rigid bodies. `NativeFlight` independently integrates site actuators and `filterexact` in MuJoCo. See [Isaac Sim local-frame wrench conventions](https://docs.isaacsim.omniverse.nvidia.com/4.5.0/py/source/extensions/isaacsim.core.prims/docs/index.html) and [MuJoCo actuator integration](https://mujoco.readthedocs.io/en/latest/computation.html#actuation-model). The default controller uses position/velocity feedback, acceleration feedforward and attitude error to produce CTBR. Frozen Ver2 Track inference is an optional transfer comparison with the original 45 inputs and hover-centered collective scaling for ASM2. Neither path writes checkpoints.

The benchmark reuses the 19 historical Hover starts and four 0.20 m Shift cases with their 4 s horizon and settled criteria sampled every 5 ms. It adds two analytic moving arcs with declared error thresholds. This is isolated flight evidence; the detailed contact candidate and [its limitations](ASM2_COLLISION_INTEGRATION.md) remain separate.

Run from the project root with unused output prefixes:

```bash
./run_asm2_flight.sh --output .agents/runs/asm2-flight/my-isaac
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .agents/runs/rm27-stage1/native-env/bin/python \
  -m rm27_asm2.flight_native --output .agents/runs/asm2-flight/my-native
./run_asm2_flight_viewer.sh .agents/runs/asm2-flight/isaac-pd.npz \
  --episode moving_left_arc --self-test
```

For interactive private-LAN playback, replace `--self-test` with `--detach --paused` and use the Isaac Sim WebRTC client. If the legacy viewer is using TCP 49100 / UDP 47998 on that address, stop it with `./run_visual_replay.sh --stop` before switching. `./run_asm2_flight_viewer.sh --stop` stops only ASM2 playback. The viewer uses actual CAD visuals and recorded Isaac poses, without running a policy or physics during playback.

### 3.4 Isaac runtime on the RTX 4090

The root launchers share `docker/isaac-runtime/launch.sh` and use the
`isaac_image` field in `configs/rm27_asm2_collision.json`. The current image is
`rm27-sim:isaac2.1-fixed`, derived from the unchanged, digest-pinned
`xtrainer-astra:isaac-2.1.0` image. Build it from the project root:

```bash
sudo -n docker build --network none -t rm27-sim:isaac2.1-fixed docker/isaac-runtime
./run_lab.sh -u /sf/tests/isaac_runtime_check.py \
  --output /sf/.agents/runs/isaac-runtime-check/result.json
```

Choose an unused output file. The build downloads checksum-pinned official
packages, upgrades both Kit Warp extensions to 1.8.1 and replaces Kit's malformed
torchvision wheel with the official `0.20.1+cu118` wheel. Kit continues to select
PyTorch `2.5.1+cu118`; the separate cu124 pip installation is not substituted.
Warp's [official 1.8.1 release](https://github.com/NVIDIA/warp/releases/tag/v1.8.1)
includes the `cuDeviceGetUuid` driver-entry-point fix. The image's original
Isaac Lab/Sim code, PhysX settings, aircraft assets and scorer are retained.

Launchers use `sudo -n docker` for the default local socket when the calling
account cannot write it, without changing socket permissions. Containers retain
the caller's UID/GID and receive a writable temporary home with existing cache
mounts. Existing containers continue using their original images.

**CONFIRMED, 2026-11-12, RTX 4090 / driver 580.178.04:** after actual Kit startup,
the Isaac Lab Warp CUDA raycast kernel passed hit/miss and Torch-buffer checks;
PNG read/write, CUDA JPEG decode and CUDA NMS passed. The targeted Warp UUID and
torchvision ELF startup errors were absent. ASM2 deterministic flight passed
19/19 Hover, 4/4 Shift and 2/2 moving cases. The unchanged v1.0.0 release
first-contact gate passed 32/32 placements in each of two layouts. These remain
sampled simulation checks, and do not authorize new learning or establish
post-impact conformance. The sealed release and Goal Hybrid copy retain their
original runtime references.

## 4. Control Interface

### 4.1 Initial candidate: Direct-CTBR

第一個新機型候選保留：

\[
a=[T_c,\ p,\ q,\ r]
\]

其中 \(T_c\) 為 collective thrust command，\(p,q,r\) 為 body-rate commands。具體 normalization、limits、units 和 mapping 必須依新機體與 PX4 rate-loop 實測決定。

優點：
- 延續 SimpleFlight / RM27 Direct-CTBR 經驗。
- 比 direct motor RPM 更容易隔離低階控制與 policy learning。
- 與既有 rate-controller deployment path 較容易對接。

限制：
- Policy 的行為依賴 rate controller、mixer 和 motor dynamics。
- 大角度機動時仍需驗證 rate limits、thrust authority 和 saturation。
- 新機型不能直接沿用舊 150 g 模型的參數。

### 4.1.1 Optional PX4 SITL contact adapter

`rm27_asm2.px4_sitl` is an isolated experimental consumer of the pinned `rm27_px4_sitl` backend exported with PX4 v1.17.0 (`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`). The backend must be supplied explicitly on `PYTHONPATH`; it is not a fallback PID or a replacement of frozen legacy studies. Source export and binary provenance must be checked before starting a local runtime. Current execution evidence belongs in ROADMAP / the active PLAN.

- Physical input `[T_N,p_FLU,q_FLU,r_FLU]` maps to MAVLink `SET_ATTITUDE_TARGET`, mask128, FRD rates `[p,-q,-r]`, normalized collective `T/(4×1.103625N)`. The imported adapter enforces its force bounds.
- The original first four HIL motor outputs retain actuator order and map linearly to `[0,1.103625]N`; original `.04s filterexact` motor dynamics and detailed `NativeContact` physics remain authoritative. Compiled rotor sites and yaw reaction gears determine PX4 allocator parameters. This numerical linear mapping is not measured ESC calibration.
- Command submission is nominally200Hz, PX4 HIL250Hz, native physics10kHz. Forty native substeps form one HIL interval. Native world/body NWU/FLU convert to NED/FRD with `diag(1,-1,-1)`; numerical specific force uses body-frame `(world acceleration − gravity)`.
- `NativePx4Plant` calls the unchanged independent contact scorer each physics tick. A terminal verdict raises `ContactTerminal` immediately; `ContactRuntime` persists the interrupted partial HIL interval in `finally`. The runner saves trace, raw contact records and final full integration state before exiting. No remaining substeps execute after qualification or first-contact rejection.
- Diagnostic external odometry is derived directly from simulator position, velocity and quaternion, not camera/VIO processing. EKF2 can fuse this aid while the rate controller uses simulated gyro feedback. The backend adds small IMU noise (gyro σ=.0003rad/s, accelerometer σ=.003m/s²); this is not a measured sensor calibration. No optical-flow messages are produced in this profile. An enabled `EKF2_OF_CTRL` alone does not establish active optical-flow fusion; inspect actual data and estimator flags. CTBR rate mode bypasses attitude and position setpoint tracking; exported rate PID gains are provisional, not hardware-qualified tuning.
- The held-pose initialization fixture only advances the sensor clock and is explicitly excluded from integrated-flight evidence. A restored moving snapshot after startup is synthetic and does not restore PX4 estimator/controller history. The diagnostic EV+IMU profile is distinct from flow-estimator qualification.
- The learned Actor requires previous **accepted** CTBR. `rm27_asm2.px4_actor.AcceptedCTBR` confirms fresh matching `vehicle_rates_setpoint` rates **and thrust** from the owned local PX4 instance before committing the float32 wire-decoded predecessor. Listener text tolerance `5.01e-6` only accounts for five-decimal serialization; full-rate ULog independently checks exact float32 values and publication timestamps. This is a slow local diagnostic publication barrier, not proof of rate-controller consumption, hardware ACK or real-time latency. A motor packet already received remains held for its HIL interval. Default downsampled ULog is insufficient for every200Hz input; diagnostic profile changes only `SDLOG_PROFILE=17` for capture.
- The frozen Actor loader reads explicitly pinned candidate classes and checkpoint without writing candidate bytecode. Original 49D observations, 128D GRU, cubic residual and decoder operate on current simulator state and confirmed predecessor, without teacher/tape control. Synthetic entry uses a cold GRU; external estimator/controller history remains distinct from the legacy initialization. Saved-input parity and independent saved-flight inference/scorer reconstruction are separate acceptance checks.
- PX4 logger termination requires its lockstep clock to advance. `flush_logger_after_terminal` sends a bounded separate post-episode sensor clock and discards motor packets, without stepping the physical plant. The runner checks complete integration state before/after, while the helper checks native time/tick. Cleanup packets are labeled separately and excluded from flight/recovery evidence. Recorded-input replay remains a controller-response diagnostic with zero learned-policy evaluation denominator.

### 4.2 Alternatives

保留以下候選作有問題導向的比較，不在第一階段同時實作所有接口：

- Attitude + collective thrust。
- CTBT (collective thrust + body torque)。
- Direct motor RPM / rotor thrust。
- Residual action over a conventional controller。

只有當 CTBR 出現可證明的限制，才啟動相應 action-space ablation。

## 5. Policy Observation Design

初步設計以 target-relative state 為核心：

- Relative position in a documented frame。
- Relative linear velocity。
- Target surface frame / normal。
- Aircraft orientation representation。
- Body angular rate。
- Previous action。
- Short state/action history where needed for partial observability and actuator lag。
- Validity, confidence and observation age when using estimated/vision-based inputs。

新底殼接觸任務可能需要：
- Contact-patch relative pose。
- Projected contact-region offset。
- Local surface normal information。

這些 feature 要在 CAD 幾何可用後再確定，避免用未定義的 point-contact proxy。

Actor 不得取得未來完整 reference trajectory 或 scorer outcome。Critic 可評估 privileged training-only state（例如真實 dynamics parameters），但必須明確記錄並確保不洩漏到部署 Actor。

Temporal actor / TCN / recurrent policy 是候選設計，不是已凍結要求。先用最小充分 observation baseline，再由可觀測性或延遲測試決定是否增加 history。

## 6. Handover Architecture

### 6.1 Handover set

定義：

\[
\mathcal H =
\{x:\ p_{rel}\in P_H,\ v_{rel}\in V_H,\ R\in\mathcal R_H,\
\omega\in\Omega_H,\ x\in\mathcal S_{safe}\}
\]

具體範圍不得預先猜測。

建立方式：
1. 由新機型 feasibility analysis 找到可行機動狀態。
2. 量測/模擬 Conventional Navigation 能提供的狀態分布。
3. 將定位誤差、延遲、速度和姿態變化納入。
4. 交叉檢查 handover states 是否在可行集合內。
5. 凍結 training / evaluation distributions，避免為提高成功率事後縮小範圍。

### 6.2 Runtime handover

Handover Validator 至少檢查：
- State estimate validity / age。
- Relative pose and velocity validity。
- Safety-volume membership。
- Handover-set membership。
- Actuator/controller health。
- Target estimate validity。

失敗時保持原導航/安全控制，不應把無效狀態交給 Agile Actor。

### 6.3 ASM2 Phase 3 feasibility

The Phase 1B position controller flies frozen navigation references on the detailed native plant. At the fixed 2.4 s gate the planner reads live pose, velocity, body rates, filtered rotor thrust and held targets. The approach continues on the same plant. A polynomial matches the live position, velocity, acceleration and jerk, then targets the Phase 2 patch plane with a low normal speed and aligned thrust. The planner ranks a bounded grid of durations and depths using contact-free previews. The detailed scene and Phase 2 scorer determine qualification. The position-derivative mapping follows the quadrotor flatness formulation. [Trajectory generation and control reference](https://faculty.washington.edu/minster/bio_inspired_robotics_2020/papers/mellinger_michael_kumar_Trajectory_Generation_Control_aggressive_quadrotors_Jroboticsresearch2012.pdf)

The sampled set measures navigation using ground-truth simulator state. The feasible observations describe a finite bank of actual states and cover the tested static crop. Navigation estimation and latency remain open. The gate retains rejected navigation attempts and body-first outcomes in their original split denominators.

Use a fresh run directory to reproduce the suite and reset corpus.

```bash
export PYTHONPATH=src OPENBLAS_NUM_THREADS=1
.agents/runs/rm27-stage1/native-env/bin/python -m rm27_asm2.handover \
  --output .agents/runs/asm2-handover/repeat
.agents/runs/rm27-stage1/native-env/bin/python -m rm27_asm2.handover_curriculum \
  --run-dir .agents/runs/asm2-handover/repeat --verify-native
./run_asm2_contact_isaac.sh --handover \
  .agents/runs/asm2-handover/repeat/dev_center.npz \
  .agents/runs/asm2-handover/repeat/held_diagonal.npz \
  --output .agents/runs/asm2-handover/repeat/isaac-matched.json
./run_asm2_contact_isaac.sh --handover \
  .agents/runs/asm2-handover/repeat/dev_center.npz \
  .agents/runs/asm2-handover/repeat/held_diagonal.npz \
  --terminal-lookback-ms 50 --output .agents/runs/asm2-handover/repeat/isaac-terminal-reset.json
./run_asm2_flight_viewer.sh .agents/runs/asm2-handover/repeat/dev_center.npz \
  --self-test-output .agents/runs/asm2-handover/repeat/viewer/contact.png
```

For interactive recorded-state playback, launch the viewer with `--paused` in place of the self-test arguments and connect to its printed private IP from the Isaac Sim WebRTC client. Choose an address with the viewer's ports free if the legacy stream is still active.

### 6.4 視覺導航至 RL 接管接口（2026-11-15）

需求來源：[SPEC §4.1](SPEC.md#41-視覺導航與-rl-分工確認2026-11-15)。本節記錄本輪對齊的責任邊界與待驗證設計，不表示接口已實作。§6.3 的固定時間交接是歷史 feasibility 設定，不是新任務要求。

#### 責任與流程

| 負責方 | 責任 | 交付 |
|---|---|---|
| 使用者側視覺導航 | 識別綠燈、估計目標、控制接近方向與高度，按 RL 進場要求調整位置和速度；未接管時退出重來 | 即時狀態、導航意圖、控制權交接 |
| RL 研究側 | 驗證可處理的進場狀態，給出導航可用的數值規範，選擇接管時機，研究接管後觸板與恢復 | 進場範圍、接管判據、退出邊界需求、策略與驗證證據 |

流程：導航持續接近 → RL 持續觀察並等待或請求接管 → 許可條件滿足時確認交接 → 自主居中、對齊、觸板和恢復。未接管且到達動態退出邊界時，由導航退出；本次窗口關閉。

「舒服的進場」是一片具備實證支持的狀態範圍，必須與導航可達狀態、估計誤差和延遲相容，不是單一點，也不是已認證可達集合。導航應讓飛機經過這個窗口，無固定距離懸停要求。

现有样本的数值、坐标变换、已测试误差与尚不能发布的导航包线，见 [导航进场证据整理](ASM2_NAVIGATION_ENTRY_EVIDENCE.md)。该文档为证据分析，不新增接管阈值。

#### RL 側必須提供的進場規範

| 項目 | 導航需要的具體輸出 | 目前狀態 |
|---|---|---|
| 位置與高度 | 相對板中心的法向距離、沿坡／橫向偏移，及導航使用的重力方向高度對應關係 | `UNKNOWN`：數值待驗證 |
| 速度 | 不同距離與偏移下的法向接近速度、沿坡／橫向速度範圍 | `UNKNOWN`：不得用獨立上下限忽略狀態耦合 |
| 姿態與動態 | 相對板面姿態、角速度、執行器響應的允許範圍 | `UNKNOWN` |
| 接管 | 許可條件、接管請求與確認、控制周期與資料時效 | 本節為設計草案，門檻未凍結 |
| 退出 | 依速度、姿態、延遲及制動／退出能力決定的最晚退出邊界 | `UNKNOWN`：需與導航退出能力共同驗證 |
| 證據 | 每個範圍的來源、完整任務成功率、失敗類型、擾動覆蓋及模型版本 | `NOT_RUN`：本輪無新增驗證 |

歷史 witness 和首次接觸成功可提供候選狀態，但不能直接視為「接觸加恢復」的成熟接管範圍。

#### 導航／估計側提供給 RL 的資料

| 資料 | 內容 |
|---|---|
| 目標註冊 | 綠燈到板中心的幾何關係，板面法線、兩個切向軸與有限板面邊界 |
| 相對運動 | 目標座標系中的相對位置與速度；相對姿態、機體角速度、重力方向 |
| 執行器與歷史 | 最近實際執行的 CTBR、飽和標誌，以及實際可取得的推力／轉速估計與可信度 |
| 導航意圖 | 當前接近速度指令、減速／退出狀態，讓等待決策知道導航正在做什麼 |
| 資料品質 | 時間戳、資料年齡、有效性、估計誤差或不確定度 |
| 交接管理 | 接管許可、控制權持有者、退出餘量或退出標誌 |

所有座標軸方向、單位、時序、頻率及失效語義須在實作前凍結；重力高度不等於斜板法向距離。單一綠燈圖像位置不能單獨確定距離與板面朝向，須明確標定與估計來源。資料可由感知、估計器或控制器提供，不要求全部由導航算法產生。

不得以仿真真值替代部署時不可得的 Actor 輸入。接管後仍持續提供狀態估計，接觸與恢復所需事件感測接口待定。現有 45 維觀測是否足夠需逐項映射，本輪不改動。

#### 接管與退出判據

- 工程許可與 RL 選擇分開。許可至少檢查估計有效性、資料時效、機體淨空、運行範圍與控制器／執行器狀態；不要求交接前已完成居中、對齊或煞停。
- 交接在約定控制周期邊界確認，始終只有一個指令來源；保留實際推力、濾波記憶與控制歷史，不重置物理狀態。
- 退出依據為「再等一個周期後，是否仍能以導航已驗證的退出能力安全離開」。需考慮延遲、姿態、速度、執行器響應、有限機體幾何與誤差；不能只採固定距離或名義點質量煞停距離。
- 估計失效、包線風險或退出餘量不足時導航退出，不強迫接管。退出啟動後關閉本輪窗口，避免控制權反覆切換。

#### 算法候選與尚未決定事項

`HYPOTHESIS`：接管後沿用連續動作 PPO／Direct-CTBR 作研究候選。接管時機的獨立離散 PPO 僅保留為 G3 後續選項；N1/R9-A/B 不訓練 selector，以凍結 slices 評估控制能力。尚未選定或實作接管學習器。

若採學習式接管，等待期間導航持續推進；回報需涵蓋交接後的接觸與恢復，不能在接管時截斷，亦不能用 Fixed A 成功分數代替完整任務結果。接管與控制周期不同時，折扣應按實際時間一致處理。

本專案不開發導航／MPC。前次討論中的導航 MPC 是未採納的範圍建議。2026-11-19 已選定同一 Actor 連續接觸／恢復為新研究設計（§6.7／§11）；仍待實作驗證，不修改歷史 contact-only 控制器。

完整評估需同時報告全部進場嘗試的任務成功率、接管率、接管後成功率、不同初態族結果、合法／非法觸板、未接管退出與恢復成功。不能只在容易接管的少數案例中計算成功率。

本輪僅更新文件；未啟動訓練、native rollout、控制器修改、硬體工作、commit 或 push。

### 6.5 N1/R9-A Shared Scenario Consumer / Fixed-handover Protocol

本節為 2026-11-18 架構決策，取代 §6.4 中可能被理解為「先學 selector」的次序。需求見 [SPEC §4.2](SPEC.md#42-n1r9-共用研究邊界2026-11-18)，狀態與 gate 見 [ROADMAP §2.1](ROADMAP.md#21-n1r9-研究路線2026-11-18)。最小 consumer 已通過 33 官方 + 22 本地 CPU tests，最終 receipt 為 `.agents/runs/n1-r9-a/results.json`；資料重放不步進物理，整體 R9-A／正式 RL evaluator 仍 `BLOCKED / NOT_RUN`。

#### 發布方與消費方

```text
5060 正式 G0 release：契約／scenario／版本與雜湊／producer tests
                         |
                         v
4090 release identity acceptance + 本地模型／scorer 相容性核對
                         |
                         v
Shared Scenario Consumer ── source-family split / frozen handover slice
             |                                      |
             v                                      v
可取得的估測 runtime view                  完整初態／actuator history／GT
             |                                      |
             v                                      v
RL 自有 45D observation adapter              restore / diagnostics only
             |
             v
既有 Actor → 自有 action decoder → CTBR / plant
             |
             v
版本化 contact / separation / recovery ledger（缺失能力明示）
```

1. 只驗證並消費正式 G0 release；契約檔名、schema 欄位、版本字串與必填規則均以發布包為準。本機不新建同名 G0 contracts，不將附件 JSON／ROS 示例當成實際接口，也不自行採用 N1 的候選搜尋參數。
2. 分開記錄 producer 的 release/version/source revision 和 consumer 的本地 HEAD/path/hash。相同內容可以有不同本地路徑；相同版本文字不能代替內容雜湊。缺檔、版本不支援、模型／時間語義不相容時給出明確原因並停止相應比較，不能自動用本地舊資料冒充共用 scenario。
3. 核對的對象包含機體與 target geometry、合法／禁止部位、註冊標定、動力學／actuator model、control hold 與 physics timing、scorer 及輸出定義。格式可讀不等於物理相容；若有差異，保留獨立任務標籤，另提相容性決策，不改 frozen plant。
4. G0 的 producer test evidence 與 4090 consumer test evidence 分開。已取得的小型原始 producer receipts 與接收方核對存於 `.agents/runs/n1-r9-a/`；producer 未 committed 的 checksum/test receipt 不冒稱已在發布 commit 中。歷史原始 logs、發布說明和接收方本次測試分開，不由 portable tests 推導 same-state cross-consumer PASS。

本次以 `git@github.com:shiuhou/rm27_drones.git` 的發布 commit `9ea80518259173c15882ae8a3ab6059eb2643336` 取得 80 個 immutable Git blob，保留原相對路徑於 `upstream/rm27_g0/9ea8051/`。版本為 `0.1.0-draft / PROPOSED`、snapshot `rm27.handover/1`、scenario manifest `1`；逐檔 SHA-256 和本地映射見 `acquisition.json`。不匯入 remote dirty working tree，不複製整個 repository，不改 frozen contracts。

已發布 scenario manifest 只有 legacy PX4 navigation 的 3 筆 diagnostic records，屬 `fixed-waypoints-half-height-001:single-source-trajectory` 的單一 `dev` family，沒有 admitted recorded scenario。其 `native_record` 可作 provenance 與逐筆診斷重放，缺失的 frame/clock/epoch/COM/model/actuator registration 不可從診斷 GT 補齊。原始大型 source logs 未匯入，本地只驗證已發布 projection；保留 `originals_verified=false`，不把 manifest 中的 raw hash 當作本機已重算原 log。另取得的 closure receipt 描述 `asm2-moving-handover-01-02-common-prefix` 的 3 筆 `RECORDED_SIM_ESTIMATED`，但 `published=false`；未發布 fixture、`trusted=false` 與 heading-history FAIL 不成為本地 admitted dataset。

最小本地入口為 `src/rm27_asm2/shared_handover.py`，隔離於既有 PPO、reward、plant 與 native scorer。它消費發布方 schema/validator、保存來源 metadata、建立 Actor 欄位可用性報告、逐筆離線 replay，並輸出 fixed-handover protocol；測試入口為 `tests/test_asm2_shared_handover.py`。CPU 驗證、`replay.jsonl` 與 `fixed_handover_protocol.json` 收在 `.agents/runs/n1-r9-a/`，不改 Actor 輸入或從缺失資料製造 Tensor。

#### RL 輸入和控制保持獨立

現有程式 `terminal_native_eval.learned_controller` 的原始 45D 特徵為：`goal-position` 重複十次（30）、world velocity（3）、`R.T` 展平（9）、body rates（3）。該重複不是十幀歷史，沒有 motor-state input；native 路徑目前取自模擬物理狀態。R9-A 對每欄標記正式 G0 runtime 來源、frame/unit、時間、可用性、normalization/ordering、GT-only 風險及缺失處置；不把缺值填零、複製 GT 或改網路當成 conformance。既有特徵為 float32 physical features，保留 checkpoint Actor LayerNorm，不新增 scalar normalizer。`synthetic_actor_observation` 只在 `SYNTHETIC_TEST` 的已註冊 producer world／target-centred frame 測試欄位排列與轉換，既不是 runtime mapping，也不證明與 4090 模型等價。已發布 diagnostic records 的必要 estimated state 與 target registration 不完整，因此 Actor readiness 為 BLOCKED，不能因可讀 JSON 即宣稱可執行 policy。

現有 Actor 正規化動作次序為 `[p,q,r,T]`，經 tanh 後轉成物理 CTBR `[T_N,p,q,r]`：rates 為 `2*action[:3]` rad/s，collective 為 `mg*(1+0.5*action[3])`。這是本地現行接口描述，不是 G0 schema 要求或新的硬體限制。consumer 必須保留該解碼與相應 checkpoint 語義；是否需擴 observation 必須另立單變量研究。

完整轉移／恢復需保留 actual rotor thrust、held targets、可用控制／估測歷史與剩餘任務時間。離線 snapshot restore 僅在 case 起點進行；在線交接及接觸到恢復之間不得 reset。歷史 NPZ 缺少完整 solver integration vector 時照實標記，不以 physical-state restore 宣稱 bitwise solver restore。

#### 固定接管協議與 CPU 驗證邊界

- 使用正式 scenario ID、來源 trajectory/family、predeclared slice/timestamp、完整初態／歷史及 split。slice 選擇與無效輸入處置在看控制 outcome 前凍結；不得由 learned accept/reject 篩掉困難案例。
- 按正式契約的 request/accept/adjust/abort/ack/timeout、sequence、expiry 與 authority 語義測試。接管前驗證最新狀態與許可，所有時刻只有一個指令持有者；不以預測到達狀態替代實測狀態。
- 釘選的發布方 protocol 只接受 `REFERENCE_TRAJECTORY` successor，其 Snapshot continuity、ACK boundary/history、lease/expiry 和 command validation 測試只證明此 offline contract。不能將它改名為 Direct-CTBR runtime authority、連續 plant branching 或實際 RL handover PASS。G0 D1 的 3522 與 RL 3521 proxy 等 model/scorer 身份差異仍待正式相容性決策。
- R9-A 的首個驗證層為純資料／CPU：release hashes、frame/quaternion/unit、timestamp/ordering、來源 split 無洩漏、motor/history 完整性、unsupported schema 拒絕，以及修改 diagnostic GT 不影響 runtime observation。
- 先用已發布 archive／明示的合成測試輸入檢查資料與時序語義；合成輸入不計作真實 navigation source 或 admitted scenario。離線 replay 不呼叫 plant step。若需要實際 plant step 或 native smoke，即使沒有 PPO 也須另列預算與批准；本輪不啟動 evaluator。
- 保留既有 contact-only native evaluator，full-task ledger 另按正式 G0 語義映射。合格首次接觸 latch 與後續 forbidden load／separation／recovery 分欄；尚無恢復模組時記為未評估，不能推定 PASS。
- 原 Phase 4、Fixed A、R8、歷史 R9 的 archives 不覆寫；它們未跑過新 scenario 時記為 `NOT_EVALUATED_ON_G0`。舊 fresh 已公開結果的 case 只作 regression，新 heldout 依正式 source-family split 留存。

#### R9-A 本地靜態相容性差分（2026-11-18）

未交付或批准取得具名新版G0時，只核對原發布包與本地已有材料。本批沒有Consumer／Actor／訓練器／契約修改，沒有重跑原55項tests。分項資格與精確檔案hash以 `.agents/runs/n1-r9-a/compatibility.json` 為本批receipt；原 `results.json`／frozen protocol保持原樣。Package/source identity、data admission profile、Actor input、physical branch、CTBR authority、independent split、evaluation semantics分開判定；3筆BLOCKED不是0/3任務失敗。

- **模型身份分層。** 本地 `artifacts/asm2_mujoco_proxy_v0.1.0/models/asm2_isaac_proxy.xml` 的SHA `2356bc3f…`與G0 D1宣告值完全相同，只有XML byte identity PASS。Fixed A的native evaluator從詳細MJCF與Field／actuator recipe建構，具有11874個aircraft hulls（15指定合法）；原training proxy manifest有3521 entries，Phase4R.2 overlay補reference hull。不能以任何一者的同名／byte-match推定完整scene、transitive mesh、compiled physics或scorer相容。本批不編譯plant。
- **Target及45D。** Native world將原research contact surface center `[11.4561,0,1.079] m`平移至零；其target frame columns為 `[-registered_slope, across, normal]`，local region halfwidth順序為slope/across `[.045,.05] m`。G0要求 `[across,slope,normal]`，必須依實際註冊建立det=+1的旋轉，不能只交換兩軸或借用別run的target。本地goal offset `.01786282 m`沿normal，並非G0給出的新進場起點。需要可追溯EstimatedState及world/body-origin-to-COM（含非零lever arm時的velocity修正）、target、clock／epoch／各channel informative time才可project；raw PX4 arrays／synthetic fixture不提供這些資格。
- **Branch與控制範圍。** Actual thrust `act[4]`及held targets `ctrl[4]`必須分開。現有rate allocator為無積分memory的代數feedback；native actuator為`.04 s filterexact, actearly=false`，motor cap `1.103625 N`，native contact primary dt `.0001 s`、CTBR `.005 s`。Actor各rate±2 rad/s、collective `[.69651,2.08953] N`，與allocator±20 rad/s及total clamp `[0,4.4145] N`不同。現有offline restore寫qpos/qvel/act/ctrl後forward，重設local clock/tick；未恢復solver warmstart／完整integration vector，也未表示外部PX4／estimator／delay memory。上述scope、控制相位及remaining horizon須明示，不能借phase名稱自選fresh horizon。
- **Scorer語義。** Local first-signed-manifold、first-pair timely loaded qualification與reason可作具名contact-profile映射的候選；它是first-contact latch。`positive_separation_records`只計正distance的native reports，不能映射為Q_separation。既有rollout在contact判定後停止，不能提供完整Q_clearance／separation dwell／stable recovery的window。三筆catalogue的contact／separation／recovery／full-task維持NOT_EVALUATED。

CTBR接口差異的**可審查提案，尚未批准／未實作**：由producer正式決定DIRECT_CTBR successor與command admission版本，沿用single owner、lease generation、epoch撤銷與expiry原則；明定ACK是資料回聲還是何時實際接管，不能把離線Snapshot同一性當運動中的state freeze。首個`t_apply`需對應已註冊clock及control phase，predecessor負責此前有效held command，successor僅在state／measurement／lease與首個命令都有效時切入。本地physical `[T,p_FLU,q_FLU,r_FLU]`對共用FRD rates用`diag(1,-1,-1)`、T為N；policy bounds與allocator bounds分開。Actual motor state與held input連續，不加blending、首拍覆寫、slew limiter或action correction。Pending timeout只能保留尚有效的predecessor；已失效／切換後stale由具名且已驗證supervisor/fallback承擔，沒有這項決策即BLOCKED／NO_VALID_CONTROL，不能聲稱safe hover。發布的`adapt_physical_ctbr`僅synthetic、target-free helper，不是runtime權限實作；4090不擴寫凍結protocol。

#### 已發布 recorded closure 的接收方整合（2026-11-18）

正式交付 `19846d09ec7d6da2d4e48c790be2b95b59a507be` 位於 `upstream/rm27_g0/<full-commit>/`，由固定SHA的 `delivery_manifest.json` 驗證PUBLISHED身份；內層README／manifest保留生成時的RC標籤及舊base，不將它們改寫成新成果。203項artifact hashes、205個delivery entries、79個source files（11新增或修改）、13項provisioned inputs均已核對；交付目錄不寫入。舊 `9ea8051` 路徑及原protocol保留。

`shared_handover.RecordedScenarioConsumer` 是既有consumer的明確版本入口，CLI使用 `--release 19846d09ec7d6da2d4e48c790be2b95b59a507be`，預設仍為舊版。共用官方API import流程，但同process遇到不同release的同名module會拒絕，防止混用。新版驗證固定交付清單後，用官方 `rebuild_recorded_fixture` 對已交付raw trace／sensor／captured sources重建並逐欄比較，再經官方 `RECORDED_SIM_ESTIMATED` admission。原始錄製驗證按來源分開：moving02已核對，legacy PX4原檔未交付，aggregate `originals_verified=false`。

新case為 `asm2-moving-handover-02:165/166/167`（0.820／0.825／0.830 s）。三筆估測position、velocity、FLU rotation、body rates的逆轉換與原始estimate差異分別為0、0、最多2.22e-16、0；來源世界中的Actor 30:45欄位以原float32語義可離線投影。這不是完整45D observation，也不是對真值的accuracy證明。三筆 `target_geometry=null`、registry `targets={}`，0:30的goal−COM不能產生。`recorded_actor_observation`明確拒收，不使用本地另一個run的goal。`trusted=false`、未校準covariance、歷史heading-at-transfer FAIL保留。

每case仍分七項資格。新三筆package/source與offline data admission PASS，其餘Actor input／physical branch／CTBR authority／independent split／evaluation semantics BLOCKED；舊三筆只有package identity PASS。新版protocol為6 catalogued／3 admitted／0 eligible／0 evaluated；所有任務分項NOT_EVALUATED，不是0/6 FAIL。三筆新資料只跨10 ms、同一dev family，不構成三個獨立anchor。

**最小缺項：** recorded config指向 `configs/base_target.json`，summary釘選SHA `898b3c71b214768e7b3811112906deea5294fd93aaea3fc36b30432033e2e84e`，但檔案未交付。需來源方發布該target資料及同world／epoch的TargetGeometry／registry binding；新內容作明確revision，不暗改已有snapshot hashes。完整branch另缺真實全姿態／角速度、predecessor held command與apply phase、memory／solver scope／remaining horizon。raw資料含diagnostic motor activation及same-tick issued command，但這不等於完整branch；estimated actuator仍UNKNOWN。REFERENCE_TRAJECTORY authority與本地Direct-CTBR差異仍未解決。

本批只做offline consumer，不讀N1-A appendix成為額外dataset，不產生policy actions或模擬接觸。25項官方增量、8項接收端、2項舊loader受影響回歸通過；4項需要未交付legacy raw的官方tests明示BLOCKED／NOT_RUN。原55項不整套重跑。證據位於 `.agents/runs/n1-r9-a/release-19846d09/`，含逐case資格、完整JSON replay、estimated projections、frozen protocol及test attempts。R9-B研究決策為 **NO-GO readiness**，不是授權不足或新的RL負實驗。

#### Target-r1增量：已驗證45D → non-actuating Fixed A（2026-11-18）

Parent包與舊consumer不改。新revision `e3274c6089569d324c8aabc652f8936ed6195009`獨立交付在 `upstream/rm27_g0/19846d09-target-r1-e3274c608956/`；本地commit／已交付，不稱GitHub發布。其manifest SHA `4b0feddc8d4e64ef3f7aa2b0e2917be27ef659c7a5b76aa42578af32c1aba471`，完成projection receipt SHA `5fac5f3edd029ead43d105ffe78882350cf6d379b25d5ed22bd9872b0488206e`。來源target是已錄製同scene的靜態reference，不是新的視覺量測。三個ID增加`:target-r1`，舊snapshot/hash/protocol保持。

新增 `handover_shadow.py`只讀取固定SHA且已完成的projection receipt，檢查scope／順序／finite45D；呼叫現有 `NativeActor.layers/mean`，保持float32、LayerNorm與native action解碼：Actor `[p,q,r,T]`，physical `[hover*(1+.5*a_T),2*a_p,2*a_q,2*a_r]`。再用原 `allocate_ctbr`作純代數分配，不建plant／Actuator、不演化motor filter、不發布命令。不是新的runtime consumer或admission profile。Actor只讀estimated45D；diagnostic原始命令僅供輸出後比較。4項CPU測試涵蓋decode、壞值、身份hash及scope／case拒收；既有target18tests不重跑。

結果3筆collective1.385986／1.388927／1.391961 N，pitch−1.423534／−1.396630／−1.364415 rad/s，無allocator clipping。與錄製same-tick issued CTBR相差pitch1.423534／1.395896／1.361127 rad/s。這不是實際predecessor-held跳變，更不是stability／contact證據；原source模型與receiver模型未證明相容。Actor看到的`physical_state_13`其實是estimated kinematics，不得因命名將其當完整simulator restore。

Package identity、offline admitted data、offline Actor input三項PASS；physical branch、runtime CTBR authority、independent split、evaluation semantics四項BLOCKED。Runtime trust=false、covariance UNKNOWN、歷史heading FAIL不變。三筆相鄰5ms、一個dev family；0 eligible／0 evaluated，所有task outcomes NOT_EVALUATED。Shadow資源只有3次inference，0 physics／native／PPO。

下一最小交付：同3 IDs的full true state、actual motor thrust與stable rotor IDs、predecessor held targets與last/first apply time／phase、必要controller／estimator／delay memory與solver restore scope、elapsed/remaining horizon、source/receiver model對應。必須另有明確simulation-only CTBR單一owner交接定義；runtime lease／ACK／撤銷與stale責任繼續獨立BLOCKED，不能擅加blending或首拍修正。保持first-contact benchmark且不由其填full-task分項。具體逐項owner／why／驗收見本批`next_requirements.json`；此為交付需求，不新建共享schema，不授權遠端寫入或新錄製。

#### Branch evidence增量：物理邊界與open-loop／closed-loop分開（2026-11-18）

新交付workspace `fab30dd23f37d529d3203f2b5ed1b91d6d5f43c84183628a325731ff6aa25bc6`是base e3274c608956的未提交工作樹快照，不是新commit或完整checkpoint。原63D integration已提供true姿態／rates、actual thrust、held/next命令、warmstart及時序。原estimated Actor snapshot保持，truth不能補其欄位；新`branch_boundary.py`用ID/hash/family/time與已保存shadow輸出連接，不新增推理。

三個source-recorded5ms區間以closed-form filterexact核對，誤差≤2.8e-16N；錯誤held-command時序負控1.29e-4–3.15e-4N。這是原始motor endpoint一致性，不是rigid-body physics rollout。4項新CPU測試PASS，既有11branch tests receipt沿用。真正held targets與prior shadow target最大差.02687–.02955N；source導航當拍變化.00110–.00268N，不能由差值推論失穩或qualify交接。

分開三種restore：①原source-model固定錄製命令的open-loop replay已有完整63D物理邊界；最早阻塞是原159MB MJB缺失。②完整歷史閉迴路process續跑還缺controller／estimator／queues／RNG記憶與完整invocation；不猜初始化。③本地detailed模型Fixed A分支另需跨模型幾何／scorer與restore決策，不能偷換source3522。804B MJB header只是layout witness，XML3550絕對mesh引用不等於portable model。本機distribution metadata MuJoCo3.12.0相符，未import或建model。

唯一下一提案是原hash MJB交付後3×5ms／150steps source-model recorded-command replay，無Actor／PPO；先exact integration readback，再保留每欄terminal residual，沒有事後調整容許。Runtime lease／ACK／撤銷／fallback不因synthetic protocol tests或open-loop replay成立。Scorer full-task窗口未驗證，任務分項NOT_EVALUATED。限一dev family可做此工程驗證，不能推論泛化。此proposal不是共享schema改動或自動執行授權。

#### 原MJB source-model物理重放結果（2026-11-18）

原compiled MJB sibling attachment已交付，hash `b3793d6f…`／159466700bytes，直接在receiver MuJoCo3.12.0載入；沒有XML重編或替代mesh。原branch包的bundled=false是歷史記錄，不修改。3個boundary各restore完整63D mjSTATE_INTEGRATION，保留time/base/actual motors/warmstart/外力，只更新原四motor next ctrl；各50step／.0001s，總150steps。3/3終態所有63D與封存下一row bitwise一致，0warning。Source-model固定命令physics conformance PASS，不是完整process resume、RL成功、跨模型或runtime CTBR資格。

額外0-step封存CTBR檢查：原local allocator分別使用source true及estimated FLU rates，三筆motor targets均非bitwise等於source；最大差true-rate .00086812N，estimated-rate .00168768N。原因未確定，不能用較小誤差挑一個模式就宣布介面等價，不能fit／修改原allocator。下一最小工作為同三筆的source allocator/call-site／effective params／實際feedback時序／blended_ctbr_target語義核對，離線重建12targets後作明確協議決策。完整process記憶與runtime lease另有gate，不能用physical replay取代。Contact/full-task NOT_EVALUATED。

#### 與接口並行的學習診斷／候選（2026-11-19）

只用原凍結任務：144組完整reset跨checkpoint一致。Final R8A/B/R9相對各自初始化丟失13/11/10個braking成功；R9丟失10例全forbidden。相同輸入的R9initial-action RMSE失敗組.0591、保留組.0886，故不能把scalar action closeness當任務保證。214reset五來源與36earlier開發評估三來源disjoint，七demonstrations兩family；但BC在自己示範起點0/3，不能將所有early失敗稱泛化問題。868離線policy-state評估與完整配對結果在learning-bottleneck/，不使用fresh raw，不重跑critic/memory舊診斷。

**歷史候選N1/R9-B-C1／提案原文（已完成，末節記錄）：** Native-retention-gated PPO update acceptance。兩臂從FixedA同seed42722、原reset/45D/CTBR/reward/PPO/plant/scorer開始；無BC或示範loss。B每32768frames用原braking≥32/36、terminal≥27/30且零safetyfail predicate接受block；否則回退完整Actor/Critic/ValueNorm/Adam，不回退budget/RNG/sampler/environment，不重用stale rollout。A相同節點評估但不回退。舊R8/R9是訓練後選checkpoint，沒有training-time完整learner回退。

每臂98304／合計196608frames、3節點×2臂×(36braking+30terminal+36earlier)=612native為提案上限；無自動延長。Earlier不參與update acceptance，仍是development（來源與gate重疊）；原fresh已看過，獨立promotion需另凍結未用sources。FinalacceptedB必須新增至少2distinct earlier anchors、1robust3/3並保retention才支持pilot；保braking但early0、只rejectedcandidate改善、所有block被拒等均No-Go。這是檢驗retention-mediated bottleneck，不保證解決未學得early技能，不宣稱已證明gradient conflict。

提案當時只有offline分析與原pure eligibility predicate dryrun（15舊report），trainer transaction尚未接線。下一CPU preflight須驗完整state restore、charged ledger單調與新rollout語義；完整預算另批准。此候選不依賴G0接口完成，但不能當shared-handover能力成果。

### 6.6 N1/R9-B Shared-scenario Learning Gates — historical initial design

附件提出的 decaying demonstration regularization 已在**歷史 R9** 完成，結果為 Scientific No-Go，詳見 [歷史 R9 報告](ASM2_R9_DEMONSTRATION_REGULARIZED_PPO.md)。本節的 N1/R9-B 是新的工作包名稱，不重用 `r9/`、舊 config／manifest 或原批准字串，不把舊訓練改名為新共用 scenario 實驗。

2026-11-18共用scenario方案的 learning mechanism 為 `UNSELECTED`；其資格gates仍有效。本地C1已另行批准並結案，新完整任務設計見§6.7。先完成 R9-A／G1-R，才據輸入可用性、共同 scenario 覆蓋和已有負結果選出一個可反證假設。不得以另一個 lambda、reset 比例或對同七條 demonstrations 的 sweep 當作新機制。若需要新的診斷或 native 資料，先單獨列出其授權和成本。

R9-B 批准前必須凍結：單一 intervention、matched control 與可比性、checkpoint／optimizer／normalizer 初始化、dataset/split/sampling、reward/observation/action/PPO 語義、seed、loss 與 gradient path、terminal/truncation、checkpoint cadence、development selection、fresh quarantine、retention/promotion/stop gate，以及 training 和 native/replay 各自預算。使用歷史 R8 B 作 control 僅限 task/source/config/physics 等身份可比；新 G0 分布不能套用舊成功率假裝 matched。

只有跨不同 earlier anchors／source families 的新 autonomous qualified contacts、持續性和 braking/terminal retention 可支持 contact mechanism adoption。完整任務還必須驗證 safe separation 與 stable recovery。Action likelihood、descriptor entry、reward 或低 imitation error 均不替代 native 結果。原歷史 braking ≥32/36、terminal ≥27/30 等 gate 不降低；新 scenario 的分母和 full-task gate 必須另行預登記，不能套用舊分母。

歷史授權：使用者當時給予至2026-11-18 16:00 UTC的研究及高成本決策權；資格核對後決定不開新PPO／native／replay預算。權限不取代G1-R gates，附件393,216等舊數字與歷史剩餘額度不延用。該時點R9-B機制為UNSELECTED、執行NOT_LAUNCHED；之後的C1與Native studies各有自己的凍結身份、預算與結果。

### 6.7 正常進場 → 接觸 → 恢復：首個離線工作包

本節按原始工作包及後續增量保留設計演進；早期「尚未實作／未批准」只描述該時點。已實作Native episode、learning pilot、recovery-v1及approach-v2分別見其具名段落，最新執行摘要見ROADMAP。

**身份：** `N1-R9-normal-entry-recovery-v0`，屬現行 N1/R9 路線的本地設計，非新 R10、非 G0 contract、非已完成 C1 的追加訓練。唯一活動 PLAN §34.13。`normal_entry.py` 僅讀取現有 pinned 模型描述、產生 synthetic design candidates 和量測已保存／合成軌跡；沒有 plant、optimizer、Actor 或訓練呼叫。`candidate_manifest.json` 在 `.agents/runs/n1-r9-normal-entry/` write-once 保存；新的執行版本另凍結，不覆寫。

**搜尋座標與初始化。** 使用正式註冊 target rotation 的 outward normal 水平投影作 standoff 正方向，接近速度指向其反向；高度沿 gravity-up，橫向沿 target-across。當前模型對應 p=(-d,a,h)、v=(u,v_across,0)，不是沿斜板法線自由落下。範圍 d=0.30–0.75 m、h=−0.05–0.30 m、u=0.20–0.80 m/s、a=±0.04 m 僅是搜尋假設；位於既有 crop 的 COM 不等於有限機體淨空。

Scrambled Sobol（seed42723）8個四維名義點；預選 indices0/2/4/6 各加 ±0.5 mm／±5 mm/s across 成對敏感度，共16 IDs。偏移沿同一符號且不改姿態／motor；沿用 R5.1 數值量級，不把它當導航誤差。全部一個 synthetic trim family／development，8 variants 與 parents 相關；無獨立 heldout、無 replacement／結果導向選點。

起態為 level translating trim proposal：機體 X 指向接近方向、Z 朝上，零 rates，actual thrust=held targets=既有 mixer 算出的 hover trim，predecessor CTBR=[mg,0,0,0]。平飛不是停下等接管。這是現有無阻力假設下的代數初始化，不宣稱已完成 native force balance。未來需0.20 s平飛 prelude，核對 native 中的氣動項、完整機體淨空、motor memory、held/apply timing、solver state及時間；若 prelude 導致設計狀態變化，另保存實際 reached boundary，不冒稱 exact 原起點。不能獨立隨機拼湊角速度／motor，不補假 estimator history。

**有界可行性方法（已隔離實作；native未執行）。** 6個控制點的 clamped cubic B-spline 表示 normalized CTBR，現有輸出排列[p,q,r,T]及 decoder 不變；forward direct shooting、bounded Powell，完整非線性 native dynamics。固定3 s完整 horizon，沒有 prescribed contact/reversal time或精確 archived terminal target；觸板後繼續同一物理系統。最大8×256=2048 optimizer integrations；每次最多3 s、dt0.1 ms。16個preludes各最多0.2 s（32,000 steps）、16 final validations各最多3 s（480,000 steps）；optimizer最多61,440,000 steps，總上限61,952,000。這是**提案上限，全部未批准／未消耗**；額外 replay reruns=0，影片應從保存軌跡生成。每次objective呼叫（含差分／失敗）收費，初始不合法也保留ID／原因，不補抽。敏感度8例重用其nominal控制序列，不重新優化；parent無候選時保留NOT_RUN依賴原因，不補案例。

優化需分開保存硬約束 violations、原first-contact資格與新recovery指標；比較可行候選時先任務／約束，再進場寬度及控制餘量，再時間。不用位置或某個Fixed A descriptor box作完成條件。Powell仍需要明確的搜尋 surrogate／尺度；首包僅凍結candidate/budget；後續本輪已完成下述objective、adapter與execution freeze。不能拿candidate manifest單獨開跑；實際native preflight與預算批准仍需完成，也不把256-call未收斂當不可達。

**連續執行與搜尋接線（2026-11-19，CPU preflight PASS）。** `entry_feasibility.py`現在提供完整離線可審查路徑：`prepare_candidate`從正常飛行prelude建立實際branch；`NativeBranch`保存／恢復全`mjSTATE_INTEGRATION`（含motor、held targets、warmstart、time）並要求exact readback；`continuous_episode`保持原native scorer鎖存，繼續同一plant；`optimize_candidate`作bounded Powell，`validate_candidate`只收費一次原生重現；`run_pilot`按全部nominals再變體的固定順序執行，不自動重啟或補案例。這些native路徑已寫好，**沒有建model／步進來測過**；不能把封存資料迭代測試叫作native restore PASS。

所有命令仍是原[p,q,r,T] normalized → [T,p,q,r] physical；無首拍覆寫、blending、slew limiter或contact-time reset。碰前保留原speed/rate/tilt包線；觸後這些瞬變量繼續記錄，恢復由§11判定。全程crop exit、actuator saturation／limits或數值失效仍失敗。真實prelude／完整field的finite-body初始與邊界淨空及exact restore將使用已提案prelude／validation額度，不額外加smoke rollout。失敗呼叫先記帳不退費，跨source總額和每candidate額度都限住；native積分技術錯誤停止搜尋，所有已得結果保留。

**固定search objective。** `J = tier + .70*C + .20*R + .05*A + .05*E`，每個C/R/A/E均由非負殘差s映射為s/(1+s)，因此總tie-breaker<1。tier=0完整qualified-contact＋recovery；1僅qualified contact；2未合格；3hard failure或未完整執行。這保證接近、懸停、退出或恢復但首次不合格，不會靠較小幾何cost勝過合格完整任務。C在**同一個物理時刻**計算虛擬底面中心的target相對位置、body-Z與target-normal對齊、含ω×r的接觸點速度、rates；取時間上的最小整組殘差，不拼不同時刻的最佳分量。切向位置按既有footprint半寬、姿態／速度／rates按native thresholds正規化；法向search尺度固定.10m（研究量級，不是接觸容許）。R計算最後.5s的姿態／rates／速度超限與無接觸穩定窗口欠額；A為terminal held-target−actual-motor lag／mg；E為整段normalized CTBR effort。精確公式以已釘選source為準，原生scorer＋recovery才決定成功，C不是viability label或PPO reward。

Powell的xtol=.01、ftol=.0001、maxfev=256每nominal；初值為6個zero-normalized trim控制點，沒有teacher／相位或固定接觸時間。此小預算可能停在局部解／未收斂，有限失敗不等於全局不可行。保存每個objective outcome、每次新的best完整軌跡，以及每個prelude／final validation的state、motor、contacts和integration history；只從保存資料輸出viewer-compatible replay，不重跑物理。最終nominal validation須與所選optimizer trace的state／motor／commands／time逐位元相同，差異明列為technical blocker，不放寬門檻。變體使用相同名義controls但自己的物理邊界。

**來源與驗證界線。** 新15項CPU測試PASS；G3.1.2兩條封存10ms尾段在新loop內完整讀完，各101狀態／100intervals與motor／46D integration arrays一致，原first-contact verdict保留。這是saved-data iteration而非重新積分，也沒有重新判定G3.1.2的結論。0.5s恢復條件不可能由10ms資料證成。原13項設計測試receipt沿用，沒有整套重跑。execution manifest SHA `1bdbd974e1f7765393fe53efac6724d725390743cdfb8d04a0d2383d88bc2ae6`，在`.agents/runs/n1-r9-normal-entry/execution_manifest.json`；它凍結source/objective/budget，但`pilot_execution_authorized=false`。唯一CLI是offline `--freeze`；實際試驗入口為`run_pilot`，本輪未呼叫。此stage只宣稱offline preflight，不宣稱live/native conformance。

**批准後執行（PLAN §34.15）：** 使用者「批」授權原frozen pilot；authorization.json保留批准與hash，以上NOT_RUN／未批准為離線freeze時快照。首個0.20s正常帶速prelude完成，initial/boundary finite-body clearance為0.596761／0.533591m，全integration-state restore exact readback已實際通過；native搜尋執行中。單次成功的restore檢查不代表整個搜尋、最終validation或完整任務已通過。

**正常入口反推增量（PLAN §34.17，2026-11-19）。** 原pilot保持暫停。獨立`derived-entry/experiment.py`重用NativeFlight全3D inertia／motor／allocator、0.1ms積分，以registered normal導出接觸pitch與速度，逆推level moving initial velocity/position，再由詳細NativeContact驗證。第一個0.55s接近控制已qualified；平滑回正尾段沒有制動導致crop exit。單次修正重用現有PositionController產生觸後制動恢復，再凍結完整命令開環獨立重放；全部state／motor／contacts exact。未修改plant/scorer/Actor/PPO，沒有把reference或固定0.61s切換加進未來Actor；這只是規劃模型可行性的構造方法。初態約水平0.756m、高0.049m、速度1.638m/s；contact0.6001s、末尾連續1.9767s穩定。觸後機身載荷存在，故僅宣稱permissive-recovery-v0通過。單例不定義導航範圍。詳細來源、失敗及預算在唯一PLAN／derived-entry/analysis.json。

**同入口低速增量（PLAN §34.19）。** 隔離low_normal_speed.py使用封存mjSTATE_INTEGRATION exact restore，保持入口而不再逆推初態；12個cubic collective／q修正係數只用於實現新的終端法向速.03m/s，其餘終端state／actual motors按事前容差匹配。原PD／switch／gains／plant／scorer保持。詳細單例無任何body signed／loaded，首次接觸與恢復PASS，完整命令重放exact。該控制序列仍是模型witness，不向Actor提供reference或teacher actions；方法沒有變成已學RL策略。

**唯一 learning 架構（Native pilot 已完成；工程 PASS／完整能力 Scientific No-Go）。** Recurrent PPO + Direct-CTBR，單Actor跨接觸／恢復；45D原數值語義保留，加4D「上一個實際接受執行的 CTBR」並換新觀測版本，以128-unit GRU保留序列。45D前30維仍是當前goal−COM重複十次，不是歷史。前命令依原[p,q,r,T]與rate/collective尺度正規化，不能用未真正生效的policy request代替。GRU初態由同源過去觀測／實際commands burn-in，不能借未來或別個run；需要有效估測／註冊／延遲來源，GT只用於物理restore與獨立評估。PLAN §34.21記錄CPU準備、§34.23記錄實際Native工程接線；simulation-development Actor輸入明標simulator state，不冒充estimated-runtime資格。Reward/reset/driver 已於 §34.24 完成並執行單次 pilot，結果與未來授權邊界見下文。

**§34.21 CPU版本與資料流（2026-11-20）。** `recurrent_full_task.py`版本`rm27.normal_entry_recurrent/1`；Actor/critic各自獨立的原45D LayerNorm＋3×256 encoder投影128，拼接4D predecessor command後進GRUCell(132,128)，各有output head。45D內容與LN維度保留，但新權重／GRU／optimizer不與Fixed A等價；拒絕legacy checkpoint，沒有暗中移植或訓練。Actor輸入版本`original45-plus-previous-accepted-ctbr/1`，上拍physical[T,p,q,r]轉為[p/2,q/2,r/2,2*(T/mg−1)]。`actor_input`檢查排列、有限值、控制限幅、非未來apply time與來源標籤；`ESTIMATED_REGISTERED`仍依賴上游已核對receipt，不自行建立G0 admission或承諾ACK可信度。

新`RecurrentPPO.prepare_batch`從顯式reward、raw old values、**pre-reset next values**、terminal/truncation建立GAE targets，`update`只對連續sequence columns取minibatch；不打散時間。episode-start才清GRU，contact／rollout cut不清。burn-in選完整同episode prefix，每次loss前用current weights重建且no-grad，prefix不計loss；不指定一個無依據固定歷史長度。缺prefix拒收；cold-start僅適用真正RL episode起點，不偽造導航歷史。`refresh_cursor`在權重更新後重建live記憶，避免沿用舊weights的hidden。3s有限任務deadline視為terminal、64-step rollout切片不是terminal；外部time-limit truncation從最後未reset state bootstrap並截斷GAE遞迴。

Gaussian likelihood一律raw[p,q,r,T]，tanh只在原CTBR decoder，PPO ratio無額外tanh Jacobian；保留gamma .995／lambda .95／clip .1／lr .0005／4epochs／16 sequence minibatches上限／grad norm10。Actor loss沿用−4×clipped surrogate mean。critic採逐token clipped/unclipped Huber最大值再masked mean，與舊版先mean後取max的寫法不同，已明列新版本差異。ValueNorm僅critic，更新時排除padding，old raw values與returns都轉到**同一組當前統計**再clipping。Actor/Critic/ValueNorm/兩Adam＋Torch CPU RNG＋episode/source/epoch/control cursor＋history/前命令/雙hidden完整snapshot/restore；這不是physical simulator snapshot，也沒有GPU restore驗證。

**Episode與分項接口。** 沿用`continuous_episode`的同一branch／首次scorer latch語義；新`full_task_records.assess_saved_episode/load_saved_episode`用封存rows執行原ContactScorer＋permissive recovery，另列body signed/loaded。新增本地`safe_full_task`只在完整3s、無hard failure／allocation saturation、原首觸QUALIFIED、原恢復PASS且全程body loaded=0時PASS；body signed獨立報告，不修改舊scorer／恢復。這是具名開發判定，非正式比賽／結構安全或runtime導航交回。沒有把witness .610s PD切換、prefix或未來action加入新Actor；尚無Actor→live plant collector，不能稱完整物理接線已驗證。

**資料、runtime及邊界。** 8條既有記錄＝1條body-loading negative＋1條low-normal nominal＋6條相關neighbors；原runtime 10項saved-data tests PASS，8/8原first-contact及recovery exact。low＋6共7條新增安全分項PASS，負例仍FAIL。另在既有凍結Torch image、無GPU/network、repo唯讀環境完成9項tensor tests；輸出8×600個49D開發tokens，前45D exact，前命令t0來自synthetic snapshot、後續取preceding command，不是teacher actions或新估測資料。全數單source family，不拆held-out。兩runtime合併測試曾因scorer浮點衍生欄位last bits不同失敗；保留failure log／diagnostic，categorical結果8/8一致，角度差≤3.39e−21°／衝量差≤2.17e−19Ns；未放寬exact標準，正式saved評分固定原runtime。跨simulator長時碰後conformance仍NOT_RUN。

訓練reward、reset curriculum／sampling、training initialization、development selection與保留評估history資格尚未凍結；`prepare_batch`只接受外部targets，不選reward，不把shooting tier／R4 similarity當reward。CPU fixture更新只留記憶體，不產生research checkpoint。完整proposal及19項驗證receipt在`n1-r9-normal-entry/recurrent-preflight-v1/`。未來預算另批，不沿用歷史剩餘額度。

**§34.22 實際PhysX完整episode試驗／未建立conformance（2026-11-20）。** 使用者批准原高／低速兩條封存CTBR，另明確批准一次初始化技術重啟。選既有`TerminalSim(diagnostic=True,detailed=True,physics_dt=.0001)`，保留原詳細asset11874shapes／Field1822／合法targets25與CTBR motor方程。這是現有detailed diagnostic backend，並非對舊reduced-proxy learner的偷偷替換。唯一新observer呼叫原`ASM2Sim._contacts`，繞過first-contact closed-filter來保存全程signed／positive-gap／raw impulse；沒有改原TerminalSim、物理、scorer或geometry。2worlds共享scene但獨立初始化，source tick0為cold／無contact；native solver cache不可跨engine移植，明標NONTRANSFERABLE，非exact full integration restore。

v1因constructor實際2scene events＝4world-steps、超過預留2而在兩條命令前停止。v2原兩條各跑滿30000intervals／3s，總用量60008world-steps＝v1startup4＋v2startup4＋data60000；2scene constructions皆消耗。後處理第一world時，`state_metrics`的native quaternion norm tolerance1e−8拒收PhysX float32最大2.116e−7；當時程式尚未寫第二world，故high-normal完整trajectory/contacts保存、low-normal資料未保存。這是Agent造成的持久化順序缺陷，不是低速軌跡失敗；low狀態／結果UNKNOWN，不填零、不用source代替，也不再重跑。兩版executed runner／CPU test source與原hash均保存。

已作CPU最小修正：新`save_batch_records`先持久化全部worlds，然後才評分；`diagnostic_state_metrics`保留raw並僅在analysis copy轉unit quaternion，strict native encoding FAIL仍保留，不更改physics／scorer gate。7項focused CPU tests PASS，包括用實際high trace重現拒收、確認raw未修改，以及第一world metrics失敗時第二world檔案已保存。修正未經新physics驗證，原v2結果不冒稱由修正版產生。

可保存的high trace first signed是.5994s front（native .6001s），原ContactScorer作用於raw PhysX reports給diagnostic QUALIFIED，不能稱native authority PASS。診斷恢復FAIL／AIRSPACE_EXIT（1167個saved state samples出crop）；PhysX raw body signed/loaded均0，而native高例body loaded443points，分項行為不同。原始point impulse與獨立`mΔv−Fdt`的向量閉合差最大.0192446Ns、7intervals超出事前float32 rounding scale。per-pair load trust保持UNKNOWN，不以縮放raw reports過關。整體為CONFORMANCE_NOT_ESTABLISHED／配對資料不完整，不能據此在此candidate開完整任務PPO；亦不宣稱PhysX全球不可用或RL失敗。

下一項研究建議僅為：將首輪完整任務接線限定到已有完整接觸／恢復證據的detailed MuJoCo backend，保留49D／128-GRU與既有物理／scorer，先做離線Actor→continuous-episode接口。尚未實作該變更、訓練或新增閉環測試；reward/reset/history/selection與新budget仍需各自凍結。

**§34.23 同一Actor→detailed MuJoCo完整episode（2026-11-20 America/New_York）。** 使用者明確要求承接；新`native_full_task.py`提供`RecurrentCommandStream`及`NativeFullTaskEpisode`，無reward／PPO update。以原`NativeBranch.restore`恢復完整46D integration、actual thrust、held targets、時鐘與solver warmstart，禁止用會重設motor/time的`NativeContact.reset`替代。每5ms僅消耗一次Actor/Critic observation49，記raw Gaussian action/logprob、requested physical CTBR、實際allocated targets與accepted狀態，使用原allocator後每拍逐50個.1ms步進。allocation失敗不接收命令、不再步進，改動的held targets仍留在request紀錄；沒有首拍覆寫、blending或action correction。

ContactScorer逐physics tick觀察並鎖存，任何first-touch結果都不發出reset／PD takeover／GRU clear。全程同Actor自主控制；仍按原crop、actuator及precontact envelope退出。`collect(64)`僅為資料分塊，非episode terminal/truncation；有限source remaining horizon為真terminal，外部time-limit可明確truncated，最後未reset state的critic lookahead使用temporary hidden，不重複消耗persistent記憶。終止Vnext=0；每個partial-last-control interval記實際substeps。真正episode起點才zero GRU；同物件跨chunk保留scorer/history，禁止新scorer在mid-episode重建或初始已contact時假稱首次任務。跨process／mid-contact完整resume未實作，不能由learner CPU restore推定。

Raw states／integration／actual+held motors／contacts／Actor inputs/actions/hidden／allocation先保存，之後才assess。即使step例外、native時鐘倒退也保存attempted boundary並把缺失contact interval標UNKNOWN，禁止補false contact flag或評成成功。所有結果標simulation-development；reward UNSELECTED、training batch eligible false。工程mean-action smoke不冒稱sampled on-policy資料，也不使用witness actions／reference或future-state Actor inputs。

**驗證。** 8項CPU tests PASS（原3s封存資料僅作API iteration，驗證600control boundaries／首觸後持續控制與記憶、不作Actor引起該軌跡的證據）；新單一nominal engineering smoke使用seed42724未訓練同版Actor。原Native C library SHA與新Python3.10 overlay逐位元相同`bd3f702a…`，model metadata及初始46D restore exact；原PPO／scorer／physics／geometry不改。實際1model、14626physics steps、293accepted Actor commands；.4665s forbidden-body首觸後仍199個新Actor requests，至1.4626s crop exit才真terminated（最後控制interval26substeps）。工程接線PASS，未訓練Actor任務FAIL／恢復AIRSPACE_EXIT，非學習負結果。無技術重試或PPO。

同runtime封存核對293Actor actions/logprobs/hidden/observations exact、293next-value欄位exact（終止欄為0）、293allocator/held-target exact、14627行46D與physical channels一致；原contact/recovery scorer exact、motor filter最大殘差5.55e−17N。Actor/Critic hashes unchanged，兩Adam無state。原始資料均保存，0額外physics核對。證據在`native-actor-episode-v1/`。此路線不需要PhysX先通過才可做Native-only開發；跨engine／estimated runtime／導航handover與generalization仍各自未驗證。下一步僅凍結full-task reward、合法reset/history／初始化、checkpoint selection及有界PPO proposal，不自動開始訓練。

**§34.24完整任務Native learning pilot。** 使用者「do it」批准單seed最多98,304decisions／28新developmenteval；詳細固定設計見[Native full-task pilot](ASM2_NATIVE_FULL_TASK_PILOT.md)。新增`full_task_reward`／`full_task_resets`／`full_task_pilot`隔離模組；不修改原physics/scorer。每次collect(1)立即用當前scorer事件計reward、同Actor全程控制；63completephysicalstates按固定三stage取樣，newauthoritycoldGRU、完整remaininghorizon，不用teacheractions。Raw先持久化再terminalassessment；64freshdecisions＋fullprefix、rejectedzero-stepaction同樣計loss與額度。完整learner／兩Adam／ValueNorm／RNG／sampler可restore，processrestart放棄未commit suffix不退額度，freshphysicalepisode，不冒稱midcontactresume。Final-only checkpoint selection；27新t0eval＋舊nominal0-dose，1syntheticfamily／0heldout，歷史retentionNOT_EVALUATED。42CPUchecksPASS，freeze／authorization及後續真實training結果以本批receipt為準；歷史「未選reward／未批准訓練」文字為當時狀態。

**§34.24 最終結果。** 固定 98,304 decisions／1,536 updates／27 新 Native evaluations 全部完成並停止；0/32768/65536/98304 每組正常入口均 qualified 0/7、full task 0/7。843 完整 stochastic episodes 中 326 首觸合格、0 recovery／full task，另1 budget-cut open episode 保留 pending。最後 mean policy 約 .3073s 因 2m/s speed gate 終止，未觸板；觀測到低於 hover 的 collective 與接近 +2rad/s 的 yaw commands。Engineering training/actual-learner restore PASS、55 frozen pins／36 protected baseline exact；新 policy 不採用。原先未測mean late-start的缺項，已由其後另批14例配對補上：CP0/final皆qualified7/7、recovery/clean0/7，bodyloading0→7；限定這7個cold starts，後續learning未選／未授權。詳細 frozen design、分母、機制證據及資料在[Native full-task pilot](ASM2_NATIVE_FULL_TASK_PILOT.md)。

可依 recovery → contact+recovery → moving-entry全episode安排有效狀態curriculum；執行始終一個Actor，不給phase標籤、接觸GT、teacher actions、固定反轉時間或軌跡tracking loss。模型可行軌跡只提供完整reset state/history與可行性證據。reward設計使用任務／恢復進度及控制成本，另凍結，不恢復R4相似性potential。新task/observation/memory不能與C1宣稱單因素因果比較；需continuous-episode tests與跨simulator長碰後conformance後才提出訓練預算。

**§34.24 late-mean 配對最新結果（2026-11-21）：** 使用者另明確批准14新Native後已完成14/14，0PPO。CP0/final同7個.595s完整cold resets，兩者qualified7/7、recovery／cleanfulltask0/7；bodyloading0/7→7/7，clean新增／喪失／共同成功0。首觸[5.0,5.1]ms／2acceptedcommands／1prior motor update，無學得進場證據。Final最早bodyloading+96.4–96.9ms，CP0crop+613.6–613.7ms；全部來源／還原一致，9新CPU tests PASS。冷啟晚集合的mean後半段未完成已直接測得，非僅由stochastic training推論；不延伸為warmhistory／導航／泛化結論。原pilot No-Go及全部額度關閉，舊14例「未批准」文字為已被本次批准/完成取代的提案快照。後續learning未選／未授權，停止。逐例證據見[Native pilot報告](ASM2_NATIVE_FULL_TASK_PILOT.md)與唯一PLAN§34.24。

**再後續 handover selector。** 固定控制能力有用後凍結完整任務Actor，再研究離散PPO WAIT/TAKEOVER。等待時導航持續移動；selector不擁有工程許可、lease/ACK或fallback權限。退出基於實證導航餘量，無固定距離強接。所有進場attempts入分母。這些是未實作設計，既有G0 REFERENCE_TRAJECTORY不因此變成Direct-CTBR runtime authority。

#### 6.7.1 完整任務重新設計草案（2026-11-21）

**已確認的任務意圖。** 導航持續帶速進場。接管後同一 Actor 根據當時可見狀態完成對齊、底面輕觸、分離和穩定自由飛行。使用者已判定，在有效板面內、其餘條件皆合格時，正中與偏左 2 cm 都成功，正中品質較高。這兩趟是假想對照。導航接管時機屬後續選擇器研究。[任務偏好](SPEC.md#52-geometric-intent)

**官方接觸判定分層。** 上述成功／品質屬工程接觸與恢復。V1.0.0官方衝擊事件另須時間與面累積量條件，α數值及合格範圍未給齊，F的感測／面積權重未定義；需求與來源見 [SPEC §5.5](SPEC.md#55-官方接觸事件判定與工程接觸資格)。保留Native `QUALIFIED`與工程full-task欄位，官方衝擊結果另列NOT_EVALUATED，映射／校準BLOCKED，不能以工程結果回填。

現有MuJoCo每點以resolved force的世界向量乘dt記錄衝量；每點自身normal的正分量合計是工程量 `J⁺`，不是官方面積分。現有scorer是在單一tick將首次pairs的正normal impulse與原floor比較，不積完整α事件。資料缺少空間感測單元／面積／壓力場及權重，solver點數會隨離散化改變；不能賦予任意面積補出C。[事件資料](../../src/rm27_asm2/contacts.py) · [原生力映射](../../src/rm27_asm2/native.py) · [工程判定](../../src/rm27_asm2/contact_task.py)。未來只有具備模組語義、時序及校準資料時，才能另提具名official-detector比較；本輪不實作、調reward或重標歷史。

| 要判斷的事 | 封存例子或測量方式 | 對設計的意義 |
|---|---|---|
| 底面是否確實接觸並承重 | train-000002 的底片有正衝量，首觸各點法向接近速度約 0.0195–0.0196 m/s，舊判決為速度不合格，之後越界 | 可檢討低速、確有受力的底面首觸。只改接觸標籤也救不回這次飛行 |
| 鄰殼碰到時在做什麼 | 晚起點 nominal final 於 0.6001 s 合格首觸、0.6702 s 機身幾何碰觸而法向力為零、0.6914 s 另一組機身表面首次受載，之後控制分配失敗 | 分別記部位、時序、各自衝量和持續時間。單看「碰過」會混合不同事件。哪些鄰殼屬可容許表面、能承多少載荷仍 UNKNOWN |
| 分離後能否飛穩 | 低法向速度模型 witness 尾段連續穩定 1.9733 s，沒有機身受載。較高法向速度 witness 的寬鬆恢復也通過，全程卻有機身受載 | 接觸、載荷和恢復各自出判決。兩例均為規劃加控制器結果。後者能恢復不足以判定機殼承載安全 |
| 兩次成功中哪次較好 | 候選量測為首次指定底面有效受載時，機體底面中心基準在板上的投影距板中心多遠，另列機體軸與板法線夾角 | 位置誤差用板內兩軸，方向用角度。需明定 CAD 基準、時刻和註冊，避免把最先碰到的一個底片接觸點當成機體中心 |

原首觸門檻為 provisional engineering profile。0.02–0.35 m/s 量首觸點沿局部接觸法向的接近速度。0.6 mm 量首觸點到註冊平面的法向誤差，原設定計入 0.4 mm proxy 位移。8° 在首次 signed 接觸時逐點比較機體 Z、板法向與接觸法向的三個夾角。封存訓練的 843 次中有 52 次以接觸點速度為首要拒絕理由，0 次以角度為首要理由。先用 CAD 與註冊證據查平面允差，用邊界案例查速度和角度的任務意義。資料不足以訂出新的數值或實機安全載荷。[門檻與依據](../../configs/rm27_asm2_contact.json) · [事件判定實作](../../src/rm27_asm2/contact_task.py)

**Reward 草案。** 獨立 evaluator 給每趟飛行任務判決並另報品質。訓練時可以在中途給進度訊號。先用封存例子確認三種排序：兩次成功中正中的品質較高；同等接觸後能穩定離板的一次優於碰完失控；反覆觸板或貼板等待不應靠累積獎勵超過完整成功。若試居中品質項，候選是在一次有效底面接觸時記一次有界分數，單獨列出其對總回報的貢獻。它只教到有觸板的樣本。逐拍獎勵「靠近中心」會讓停在板前也得分。恢復進度可考察接觸後連續、脫離且穩定的自由飛行時長，檢查再接觸重置窗口、反覆分離是否能重複得分。新係數和容忍門檻均未選定；優先驗證回報排序，再用獨立完整任務表現檢驗是否幫助控制。現行 +4 首觸、+12 完整成功和恢復訊號的啟用條件可從逐拍帳本核對。[訓練 reward](../../src/rm27_asm2/full_task_reward.py)

**Actor、Critic 與 PPO。** 草案以現有 49D、各自 128 單元的 GRU 和 Direct-CTBR 作對照。Actor 每 5 ms 用當前相對位置、世界速度、姿態、機體角速度及上一個已接受命令作決策。前 30 維重複同一個位置差，跨拍記憶來自 GRU。未直接觀察馬達實際推力、接觸力或 scorer 結果。在單一固定板姿態的開發資料上能用世界座標學到的關係，換板姿態或估測延遲後仍須驗證。若兩個需要不同反應的狀態在可用觀測歷史中無法區分，先查導航可估到的板姿態和時間對齊。Critic 從自己的觀測歷史估計照當前策略往後飛的折扣回報。PPO 用實得 reward 和 Critic 的前後拍估值計 advantage，據此調整抽到的動作機率。正回報、能飛穩或因果責任是三件不同的事。訓練訊號須來自當時可計算的事件，Actor 不接收未來判決或物理接觸真值。[Recurrent PPO](../../src/rm27_asm2/recurrent_full_task.py)

**訓練與驗證草案。** 上輪按 transitions 切換起點分布，近板能觸時尚未會恢復。將「能在一組預先固定的近板起點合格且恢復，才提高較早起點比例」列為一個可單獨檢驗的課程假設。保留較晚起點驗證和正常帶速入口測試，分開各自的分母。完整恢復物理／馬達、前一命令、時鐘與原剩餘時限。觸後半途續接另需接觸事件帳本及語義相容的策略記憶；目前 63 筆 reset 均在觸前，cold GRU 是新接管語義。未建立這些條件前可從觸前已有資料討論。未來若比較課程，兩臂固定 reward、架構、初始化、預算及 evaluator，只改課程推進方式。若比較 reward，則兩臂固定同一套課程。以正常入口完整成功和既有能力保留判定，完全相同的飛行可依版本並列舊、新判決。只提升近板首觸、總回報或重標籤，均不足以採用策略。現有七個起點同屬一個 synthetic family，跨來源能力需要獨立來源另驗。[封存實驗與各起點分母](ASM2_NATIVE_FULL_TASK_PILOT.md)

討論順序先確定鄰殼輕擦的任務意圖，再以有時序和載荷證據的案例建立正、負、待定對照，最後選一個學習變量。上輪 pilot 維持 Scientific No-Go。舊 collective-only 前綴提案及新訓練均未執行或授權。

#### 6.7.2 可執行單變量恢復 reward 候選（2026-11-23）

`full_task_reward.FullTaskReward(recovery_profile=...)` 預設沿原baseline，候選`reflex_continuous_v1`僅以REFLEX啟發的連續世界傾角／角速率／速度誤差取代原stabilization_excess形狀。其他reward、qualification/body gating、49D／128-GRU、CTBR、三階reset分布和Native評分不變。配置及paired runner實際重用原`full_task_pilot` collector→GAE→PPO，不另寫training algorithm。新增明確CPU/CUDA device與對應RNG checkpoint；同一Actor跨越接觸前後，沒有控制器切換。

可執行公式、啟用／時間單位、初始化、配置／命令、restore和採用門檻見[研究設計§7](design_baseonresearch.md#7-已接入候選單獨比較連續恢復誤差2026-11-23)。CPU／CUDA tensors及封存資料工程驗證完成後，使用者另批的配對試驗已實際完成：各98,304 decisions／56 Native，83pins保持，判定NO_GO_RETAIN_BASELINE。四節點正常入口0/7首觸、晚起點7/7首觸，所有恢復／clean皆0/7；baseline仍是參照而非已可用policy。候選保留僅供重現，預設reward不變。詳[實際結果](ASM2_NATIVE_FULL_TASK_PILOT.md)。全部額度結案；官方接觸判定NOT_EVALUATED，先前相鄰底殼容忍討論不改當前具名profile。

#### 6.7.3 可執行接觸前聯合準備候選（2026-11-23）

`full_task_approach`以15個CAD底片代表點、有限板內區域、body Z／板法向及`v_COM+omega×r`計當下聯合quality。`FullTaskReward(approach_profile="joint_potential_v1")`新增`gamma Phi_next-Phi_current`，首次signed後吸收為0，真正terminal做歸零修正，truncation保留bootstrap。既有Actor/Critic、GRU、LayerNorm、CTBR、PPO、reset課程及scorer保留；訊號經原逐拍reward→GAE/return→PPO更新Actor，無privileged Actor feature或teacher。閉合回合的同初態折扣排序不變；不是R4成功狀態相似度或reachability certificate。

43項CPU tests與38份封存原檔／45視圖PASS，實際新physics／Native／training transitions皆0。原工程TRAINING_READY_PENDING_NEW_AUTHORIZATION receipt保留，尚無policy能力改善；2026-11-24尺度與曝光審查建議暫緩直接開訓，先修訂reward尺度／方向，詳研究設計§7.10。凍結源碼／配置未改。配置`rm27_asm2_full_task_approach.json`沿原paired runner，兩臂唯一差異為approach_profile。完整公式、限制、可執行命令、rollback與新196608／112預算提案見[研究設計§7.8](design_baseonresearch.md#78-已接入接觸前聯合準備的-potential-差分候選2026-11-23)。歷史recovery-v1 No-Go及關閉額度維持；本候選沒有開訓。

#### 6.7.4 接觸前 reward v2：分項有界與封存尺度校準

`balanced_potential_v2`以位置／對齊／法向點速／切向點速／角速率五個分項各自有界，寬窄尺度各半，再以同一CAD代表點聯合平均及最大值構成Phi。取消v1的遠場near乘數，episode固定參數，經原PBRS事件ledger→GAE→PPO；不改Actor、reset、課程、physics或scorer。幅度0.29500012876827675由預登記CP0 GAE尺度規則決定。原baseline保持預設；完整公式、研究限制與凍結條件見[研究設計§7.12](design_baseonresearch.md)。本次196608／112配對已完成Scientific No-Go，baseline仍為預設；候選具名程式／配置保留供重現本研究，不是已採用方法。結果見[Native full-task報告](ASM2_NATIVE_FULL_TASK_PILOT.md)，最新狀態／授權以ROADMAP為準。

#### 6.7.5 Contact M3 的局部 residual 研究 readout（2026-12-01）

**2026-12-02 使用者重申／CONFIRMED：本contact session只驗接觸。** 從正常入口至獨立判定器確認合格接觸，即為本分項成功終點；不得再以合格後的body受載、越界、分離或恢復否決接觸成功。接觸幾何／對齊／實際受載等判準仍沿既有scorer，不因縮短任務而放寬，也不新增「精確中心重合」或停留時間數值。恢復線與未來同Actor完整整合另有分母。舊study的全尾段與clean數據保留歷史身份，不當本session必要成功條件。 接觸專用執行應在scorer確認QUALIFIED的physics tick保存末狀態與時鐘並結束episode，不繼續補完控制週期或恢復尾段；超時／未合格的失敗仍保留分母。這是接觸consumer的終止責任，不改共用full-task runtime的歷史語義。既有ContactScorer鎖定首次事件，「先不合格、後來再合格」是另一判定語義，未於本次暗改。**[2026-12-04 補充：候選樹 `RM27_Agile_Flight_RL_Project_contact_teacher` 已新增 `src/rm27_asm2/native_contact_only.py`（`NativeContactOnlyEpisode`、`create_contact_only_episode`），並於 `tests/test_asm2_native_contact_only.py` 通過 8/8 離線／存檔測試（與原有相關測試合計 12/12 PASS），凍結之 `native_full_task.py` 未動；以本新入口進行之 live MuJoCo 評估尚未執行。]**

**2026-12-02研究增量（CONFIRMED，未採部署）。** `contact_kernel_residual.py` 在候選樹加入cubic smoothstep核 `(1-d)_+^2(2d+1)`，其中d為hidden距離除半徑；原Wendland核保持為對照。半徑仍取到最近保護hidden距離的0.5倍，old-data對照沿原半徑。凍結49D／128GRU／父readout及critic、PPO、reward、reset、physics，只重解局部係數；這是事前手選機制比較，非最佳核證明。擴充資料含原200 centers、197個新教師觸前標籤及3個真M3前綴非零修正目標，共400 centers；保護hidden由1711到1751，固定資料輸出exact保留。新教師查詢保留真學生物理／致動／前命令／時鐘與完整循環歷史，不以舊tape同時刻動作充當答案。

原資料＋cubic、新資料＋Wendland、新資料＋cubic各保留16/16已成功入口，兩新教入口依序0/2、2/2、2/2，六未教鄰點1/6、0/6、1/6。所選cubic-expanded-data僅為局部研究候選，SHA256 `46aaa5ca190c527e37387d2dab136932bf6748f16656fdd061065d0915f68589`；使用相應kernel loader，不交給舊線性loader。相較M3有兩個未教失敗點新增機身受載（185／3筆接觸點紀錄），延長支撐不保證回到合格軌跡；全部候選full-task0/28，無穩健性、恢復或部署晉級。方法證據見Native報告，執行身份與資源見唯一PLAN；以下保留原M3架構及M4凍結比較的歷史定義。

**後續M4證據限制（2026-12-01 America/New_York）。** 凍結本readout的48新同族鄰域入口沒有任何Q且body0（0/48），兩center內圈均0/8；原scorer首觸2/48但都有後續body受載，另7pair相較父新增body受載。已知center修正啟用99/101控制點，新pitch僅1–8、新lateral0–2，顯示有限資料支撐不能直接視為閉環吸引域。既有20-case結果仍有效，模型未更新；其資格限定在已驗離散點，未通過本M4局部穩健性判定。不可由此自行擴radius、改保留限制或宣稱導航包線；原因仍需獨立機制比較。詳見Native報告與唯一PLAN。


本增量是獨立contact_teacher候選樹的有限同族接觸模型，未替換正式部署或PPO入口。保持原49D觀測、128D GRU、父encoder/memory/線性輸出/log_std；以同一當前hidden h計算 `a = clip(tanh(mu_parent(h)) + Σ k_i(h)c_i, -1, 1)`，再轉為有限raw mean送原CTBR decoder。支撐外修正精確0、raw mean直接沿父值；飽和normalized命令仍以原界限解碼，不改物理動作authority。Critic、ValueNorm、reward、physics、reset、deadline與ContactScorer保持。無case ID、絕對時間、contact GT、teacher tape、reference或觸後記憶reset輸入。

`CompactResidual`使用200個已驗教師觸前hidden centers，`k_i=(1-d_i/r_i)_+^4(4d_i/r_i+1)`；`r_i=.5 min_{h∈P}||h_i-h||`，P是原正常/小擾動1671個precontact hidden與兩真學生40個prefix hidden。半徑是事前選定的資料表徵保留margin，非導航誤差、物理viability或安全門檻。800動作係數由200×200插值系統求得；教師normalized label含飽和值，固定父記憶完整重算。此為局部狀態回饋模仿，支撐外沿原Actor；有限dev符合不保證支撐外或新history的能力。

同一checkpoint原20-case gate已通過（normal7/7、small7/7、large2/6含指定兩例及body0）；20尾段均越界，full-task0/20。選定checkpoint SHA409c6c91252d98eee515dc1ef5942156b486760eff1eb46eff1e8ade6179014f需要CompactResidual loader，不能直接用舊線性Actor loader；PPO續訓、板端成本、估測介面、獨立來源泛化和本新Actor恢復尚未驗證。方法與結果見[Native研究報告](ASM2_NATIVE_FULL_TASK_PILOT.md)，精確資源只在唯一PLAN與study帳本。

## 7. Witness-Based Curriculum

### 7.1 Role of deterministic witness

Deterministic planner / witness 的用途：
- Feasibility witness。
- Benchmark against RL。
- Generate reset-state candidates。
- Estimate feasible state tube / terminal set。

主 policy 不使用 witness action labels，不做必要的 behavior cloning，也不追蹤預先指定的完整 trajectory。

### 7.2 Curriculum concept

暫定順序：

1. Terminal contact neighbourhood。
2. Terminal braking region。
3. Rotation / translation states。
4. Expanded witness-derived state tube。
5. Validated navigation handover distribution。
6. Broader handover boundary / uncertainty。
7. Stationary-hover extension and OOD stress tests。

每個階段要有重疊的 reset distribution 和 held-out evaluation。只有在 backward reachability 被實際計算、驗證後，才使用該術語；否則稱為 witness-based reverse curriculum。

### 7.3 Phase 4 terminal inputs

Use the `reset-dataset/manifest.json` from the Phase 3 run to verify sources, array hashes and split membership. Begin with the `terminal` rows in `development.npz`. Restore the 13 state values, four filtered motor thrusts and four held motor targets together. The state order is COM xyz, body-to-world wxyz, world linear velocity and FLU body rates. Positions use world axes translated to the target center. Store control actions separately from the reset corpus.

For evaluation, `heldout.npz` holds qualified phase snapshots and `heldout-handover.npz` holds the full four-state reached handover benchmark, including the body-first case. The source run retains all failed navigation cases and their recipes. The witness outcome flag belongs to evaluation metadata.

The runtime inputs are `configs/rm27_asm2_flight.json`, `assets/asm2/proxy/manifest.json`, `configs/rm27_asm2_contact.json`, and the frozen 2027 Field registration pinned by the manifest. CTBR has a 5 ms update interval. Native qualification uses 0.1 ms physics and the Isaac comparison uses 1 ms physics. The existing normalized Ver2 output is `[a_p, a_q, a_r, a_T]`, with rates `2*[a_p, a_q, a_r]` rad/s and collective `(1 + 0.5*a_T)*m*g`. Its range contains every measured witness command from the sampled terminal regions. This is an action-range check for the terminal subset.

Phase 4 needs an Isaac reset and contact-event regression before a learner starts. Both 50 ms terminal replays missed within the recorded windows at 1 ms in Isaac and MuJoCo, while the source trajectories qualified at 0.1 ms. Use a fixed set of positive and forbidden-contact controls, repeat the reset and signed-event checks across world layouts, and include a constant-command comparison. Keep native MuJoCo as the independent qualification reference. The Phase 3 manifests record deterministic evidence and carry `training_allowed=false`. [Terminal replay evidence](../plans/plan_new_airframe_phase0_01.md#5-phase-3-deterministic-feasibility-and-handover)

### 7.4 Resumable fixed and adaptive comparison

This is the historical fixed/adaptive comparison workflow. Its commands,
checkpoint format and restart semantics belong to that archived study. They do
not resume or extend the current Native full-task paired study, whose frozen
launcher and authorization are described in §6.7 and the study manifest.

The comparison continues PPO from the verified Phase 4 checkpoint `checkpoint-186368.pt`. Both arms use the same seed, learner settings, observations, actions, reward and episode rules. Isaac uses the verified Phase 4R.2 overlay with 16 worlds, 0.1 ms physics and a 5 ms control interval. The fixed sampler preserves the existing stage mixtures and promotion gates. [Comparison configuration](../../configs/rm27_asm2_resumable.json)

The adaptive sampler estimates each reset's success fraction `p` from three complete autonomous rollouts in native MuJoCo. It tests the nominal state and paired shifts of ±0.5 mm position and ±0.005 m/s velocity along the first target tangent. At initialization and every 49,152 transitions it refreshes the probabilities using the latest saved actor. It assigns 55% of resets in proportion to `0.05 + 4*p*(1-p)`, 10% uniformly across the bank, 10% uniformly to terminal states and 25% uniformly to braking states. Earlier states, including the five development handovers, can receive more weight when their outcomes place them near the success boundary. PPO samples the original bank rows with their filtered rotor thrust and held motor targets. The perturbations are for estimating reset difficulty.

The launcher runs A then B. Both arms have a one-update restart check charged to the campaign. Each arm has at most 300,000 transitions and 4,500 learning seconds. The shared limits are 600,000 transitions and 9,000 learning seconds. The ledger reserves a complete update before collection and conservatively charges an interrupted reservation. A checkpoint at a complete update stores the learner, both optimizers, normalization, schedule, RNG and sampler state, configuration and evaluation history. The simulator snapshot is diagnostic because its PhysX solver and contact caches cannot be restored exactly. On restart, the learner discards active episodes and collects a new PPO batch from valid resets with the restored actor.

Run these commands on the host using the project's native MuJoCo environment. After interruption, repeat the `run` command with the same configuration and output directory once the previous launcher has exited. It reloads the arm's `resume.pt` and continues against the existing ledger. When the host Python has the W&B SDK and configured project access, set `SF_WANDB=1` before `run` to enable the existing monitor. Local JSONL records are always available.

```bash
cd /home/dsa/project/ceo_pj/RM27_Agile_Flight_RL_Project
export PYTHONPATH=src:. OPENBLAS_NUM_THREADS=1
rm27_python=.agents/runs/rm27-stage1/native-env/bin/python
rm27_config=configs/rm27_asm2_resumable.json
rm27_run=.agents/runs/asm2-terminal/resumable-comparison

"$rm27_python" -m rm27_asm2.terminal_workflow --workflow-config "$rm27_config" freeze
"$rm27_python" -m rm27_asm2.terminal_workflow --workflow-config "$rm27_config" run
```

The host launcher services each development request automatically. For a saved request, run the same evaluator directly after the launcher has exited.

```bash
"$rm27_python" -m rm27_asm2.terminal_workflow --workflow-config "$rm27_config" evaluate \
  --request "$rm27_run/A/evaluation-request.json"
```

Use only development results for sampling and checkpoint selection. The native first-touch evaluator compares the selected checkpoints on the frozen final perturbation suite and the historical regression suites of 105 phase starts, four reached handovers and 18 braking starts. The final suite contains 18 rotation starts, 18 braking starts and four perturbed navigation-reached handovers. It uses new perturbations of the historically examined `held_center_mid`, `held_diagonal`, `held_fast_offset` and `held_outer_slow` source trajectories. Treat the four perturbed handovers separately from the original four reached states. Simulator outcomes in the training log describe Isaac feedback. Native evaluation reports contain the complete first-touch outcomes.

After both arms complete, run the final evaluator.

```bash
"$rm27_python" -m rm27_asm2.terminal_workflow --workflow-config "$rm27_config" final
```

The final evaluator writes `native-comparison.json`, per-suite episode results and representative native trajectories in `final-replays/`. To play an available rotation outcome from arm A, use the existing viewer.

```bash
rm27_replay=$(rg --files "$rm27_run/final-replays" -g 'A-rotation-*.npz' | sort | head -n 1)
./run_asm2_flight_viewer.sh "$rm27_replay" --paused
```

### 7.5 Instrumented earlier-reset comparison

The Phase R2 continuation uses the frozen Fixed A checkpoint and the existing PPO learner. A preserves 10% terminal, 45% braking and 45% late-rotation reset probabilities. B transfers 25 percentage points of late rotation to capped-feasible earlier resets. The bank and reserved development variants are frozen before either arm. The experiment driver verifies the archived source contracts and adds scoped observation of the learner and native evaluation. [Configuration](../../configs/rm27_asm2_rotation_bridge_instrumented.json)

Each arm completes 98,304 transitions with learning time measured. The ledger retains complete-update reservations and elapsed time, with transition count as the pilot limit. Resume restores the actor, critic, optimizer, normalization, RNG and sampler, then starts fresh valid simulator episodes. The Docker launcher recognizes this experiment's transition-only authorization.

Regional telemetry captures the band active before each step, the original reward and critic tensors, raw GAE from the learner's existing computation, normalized GAE, sampled actions and exploration statistics. It publishes a compressed archive only after the matching completed-update log row. CPU parity verifies that observation does not change the learner's tensors or RNG. The native evaluator annotates its existing autonomous traces with entry into the frozen transition/braking descriptor before contact or a safety exit.

The readout reports the equal-transition endpoint, development-selected checkpoints, scientific improvement and strict promotion. Episode-start probabilities and transition shares are both measured because longer earlier-reset episodes can dominate PPO batches. [Protocol, outcomes and reproduction](../plans/plan_new_airframe_phase0_01.md#20-instrumented-phase-r2-earlier-reset-pilot)

## 8. Reward and Termination

Reward 分為：

- **Progress shaping**：相對幾何、制動準備、姿態對準、安全距離、控制平滑度等。
- **Qualification event**：只由獨立 contact scorer 決定。

避免：
- 單調鼓勵距離變小而懲罰必要的繞行/旋轉。
- timeout 時仍可取得成功 bonus。
- 提前失敗比繼續控制更有利。
- proximity-only success。
- reward improvement 被誤報為 task success。

Reward 具體形式須在新 contact contract 和 observation 定義後設計，並以固定 evaluator 驗證。

## 9. Contact Geometry and Scoring Architecture

### 9.1 Intended geometry

正式目標為整個機身底部外殼的允許接觸區域。舊 9 mm 球形 fixture 僅保留為 legacy task。

ASM2 integration candidate 使用收到的單剛體 USD `/Drone`，保留 `/Drone/Collision/*` 的 `contact_group` 與 source-part 身分；body frame 為來源推定 FLU、COM origin、metres / Z-up。新的 `src/rm27_asm2/` 與不可覆寫的 `assets/asm2/source/` 分別負責 integration 及來源。可在同一 candidate hierarchy 參照既有 `/Stage1Scene/Field`，但不得繼承舊 Drone 或 sphere。候選 contact events 須保留每個 collider、relative point velocity、normal、force / impulse、signed separation 與 step ID；重複報告不能重複積分。接入 scorer-compatible event record 不代表新 qualification scorer 已定義或凍結。

可獨立引用的 `assets/asm2/candidate/drone.usda` 保留原 USDC，僅以 mesh-local points ×1000 / local scale ×0.001 避免 PhysX small-mesh cooking 失真；不改世界幾何、mass frame 或 collider 語意。候選設定由 `configs/rm27_asm2_collision.json` 固定，與舊 production scene 分離。逐 collider callback 的 force 是 report impulse / dt 的診斷量；在 impulse–momentum consistency 未解決前不得用作已校準物理門檻。驗證結果與限制見 [ASM2_COLLISION_INTEGRATION.md](ASM2_COLLISION_INTEGRATION.md)。

### 9.2 Scorer responsibilities

獨立 scorer 應判定：
- Actual physical contact event。
- First-contact component / region。
- Allowed underside patch membership。
- Local surface normal relationship。
- Projected overlap / contact centroid。
- Relative normal and tangential velocity。
- Angular rate。
- Impulse / penetration / rebound（按可取得的可靠物理量）。
- Forbidden contacts and safety termination。

對非平面底殼，使用局部幾何表示；不得用單一法線掩蓋明顯曲面差異。

### 9.3 Simulator conformance

MuJoCo 是獨立任務評估參考候選；Isaac Lab 是目前高吞吐訓練候選。新底殼必須建立新的 matched-state contact suite。

舊 PGS + 1 µm fixture validation 不自動適用新幾何。

### 9.4 ASM2 Phase 2 contact contract

The Phase 2 evaluator uses the detailed 142 g ASM2 with 14 front patches, one rear patch and the remaining body colliders. The target-centered scene includes 1,822 collision shapes from the frozen 2027 MJB, including all 25 registered target shapes. The native builder verifies the geometry against the archived model and restores per-geom contact parameters including priority and solver mixing. MuJoCo integrates at 0.1 ms for qualification. CTBR commands remain at 5 ms. The matched 1 ms test measures sampling and backend effects.

The scorer records the first manifold with nonpositive signed distance. It rejects initial overlap, body contact or unregistered target contact at first touch or before qualification. The first manifold must satisfy the frozen registered footprint, contact-point velocity and alignment gates. A matching first-touch pair must accumulate the configured compressive load in a physics interval within 1 ms of first touch. Positive-separation reports remain in diagnostic evidence. First qualification terminates the trial. The native contact solver and Isaac contact report interfaces are documented in the [MuJoCo computation reference](https://mujoco.readthedocs.io/en/latest/computation/) and [NVIDIA contact report API](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/extensions/runtime/source/omni.physx/docs/dev_guide/contact_reports.html).

| Provisional gate | Value |
|---|---:|
| Point approach speed along normal | 0.02–0.35 m/s |
| Point tangential speed | ≤0.25 m/s |
| Body, manifold and target normal alignment errors | ≤8° |
| Body rate magnitude | ≤1.5 rad/s |
| Penetration | ≤0.25 mm |
| Registered plane deviation | ≤0.6 mm |
| Compressive load on first-touch pairs | ≥1e-7 N·s within 1 ms |

The configuration records the gentle simulation envelope and source pins. These thresholds carry provisional engineering status. Official competition qualification and hardware limits require separate evidence. Isaac uses per-collider signed events for comparison and reports its impulse data alongside the aircraft momentum change. Native MuJoCo supplies the independent qualification result.

From the project root, choose unused output paths.

```bash
export PYTHONPATH=src OPENBLAS_NUM_THREADS=1
.agents/runs/rm27-stage1/native-env/bin/python -m rm27_asm2.contact_native \
  --output .agents/runs/asm2-contact/my-native.json
.agents/runs/rm27-stage1/native-env/bin/python -m rm27_asm2.contact_witness \
  --output .agents/runs/asm2-contact/my-witness
./run_asm2_flight_viewer.sh .agents/runs/asm2-contact/my-witness.npz \
  --self-test-output .agents/runs/asm2-contact/viewer/my-contact.png
```

The witness starts level and stationary, holds hover for 0.2 s, and follows a smooth gravity-consistent terminal reference using the provisional CTBR plant. The replay includes recorded poses and the registered triangles from the evaluated model. The witness measures one continuous near-field approach.

### 9.5 ASM2 collision proxy

`assets/asm2/proxy/manifest.json` pins a 3,521-hull candidate generated on the RTX 4090 workstation from CAD-derived meshes. CoACD generates the reduced body parts on the host CPU. The build retains exact parts and outer support regions where the coarse decomposition missed geometry. The 15 contact meshes retain their source bytes and identities. Isaac cooks the proxy and detailed model with the same normalized coordinate convention, PGS solver, 1 µm contact offset and zero rest offset. [CoACD source](https://github.com/SarahWeiii/CoACD)

Selection uses sampled directional support, near-patch support, silhouette distance, guard ray classifications, finite-width guard corridors and PhysX contact regressions. The selected proxy retains the 50 µm carrier cut and the four lateral support extrema. The reference guard false positive at ray 198 remains. The proxy's contact envelope is a sampled approximation.

The manifest records the generator hash, source hashes and dependencies. The existing task environment contains CoACD 1.0.14, NumPy 2.5.4, SciPy 1.18.1, trimesh 5.2.0, embreex 4.4.0.post1 and rtree 1.4.1. Run these commands from the project root with fresh output paths.

```bash
OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src \
  .agents/runs/asm2-contact/proxy-env/bin/python -m rm27_asm2.proxy_build \
  --output .agents/runs/asm2-contact/proxy-rebuild
OPENBLAS_NUM_THREADS=2 PYTHONPATH=src \
  .agents/runs/asm2-contact/proxy-env/bin/python -m rm27_asm2.proxy_geometry \
  --output .agents/runs/asm2-contact/geometry-recheck.json
./run_asm2_contact_isaac.sh --geometry proxy --suite fixtures --worlds 8 \
  --output .agents/runs/asm2-contact/my-proxy-fixtures.json
./run_asm2_contact_isaac.sh --geometry proxy --suite field --worlds 8 --layout 1 \
  --output .agents/runs/asm2-contact/my-proxy-field.json
./run_asm2_contact_isaac.sh --geometry proxy --suite bench --worlds 32 \
  --output .agents/runs/asm2-contact/my-proxy-bench.json
```

Use `--geometry detailed` for the matched immutable reference. Benchmarks use a plane fixture, 50 warmup steps and 200 measured physics steps per reporting mode. The Field suite separately checks the registered target at matched starts. Both modes use the same provisional plant.

## 10. Learning Algorithm Strategy

- PPO：第一個 baseline。
- TD3：主要 off-policy challenger。
- SAC：必要時作次要比較。
- Planner/MPC：保留為 feasibility and control baseline。
- Residual RL：當近場擾動/模型殘差被證明重要時再引入。
- Differentiable learning：獨立研究，不阻塞首個可工作的 policy。

演算法比較必須固定其他條件；先驗證同一 task formulation，再比較 algorithm。

## 11. Continuous Contact and Recovery

歷史 contact-only policy／environment 保持首次事件終止與其評分原義。完整任務的隔離連續episode adapter已通過封存資料CPU測試及§6.7記錄的Native工程接線；其後learning pilot／recovery-v1已執行，工程成立與政策能力判定分開。原ContactScorer平行鎖存首次判定而不發出reset。單episode內pose／velocity／attitude／rates／actual motors／held targets及時鐘連續；在contact或recovery開始時沒有控制器切換、隱藏state reset或motor reset。部署估測歷史與跨process物理續跑仍有獨立限制。

`normal_entry.recovery_metrics` 實作**純離線**的 SPEC §4.3 指標。輸入必須完整且等間隔；row i的接觸旗標覆蓋(t[i−1],t[i]]，穩定性檢查兩端，沒有缺失區間插值。signed contact或positive-gap load都中斷free-flight計時；短暫接觸／姿態尖峰不阻止之後的恢復。必須是最後窗口通過，不能以曾經穩定過掩蓋結尾再失控。回傳原native verdict、recovery和qualified-contact+recovery三個獨立欄位。初版synthetic fixtures及後續保存Native記錄的驗證分別見§6.7；觀測工具只展示已保存結果，不再執行此scorer。

空域限制與數值失效仍是失敗；具體碰後終止路徑必須在新adapter中明確測試，不修改舊scorer或把post-touch body loading全判失敗。結構損傷、估計器/VIO失效恢復、runtime導航交回仍UNKNOWN／NOT_IMPLEMENTED。0.5s穩定自由飛行僅是初始研究指標，不能宣稱硬體安全。

## 12. Simulator and Evaluation Flow

The following diagram describes the historical Isaac-training / Native-reference
path. The current full-task workflow in §6.7 trains in detailed Native MuJoCo and
evaluates frozen checkpoints in that same backend. Those saved evaluations are
development results; a separate process or scorer alone does not make them
independent held-out or cross-simulator qualification.

```text
CAD / Physical Characterization
             |
             v
      Frozen Plant v0
             |
       +-----+------+
       |            |
       v            v
   Isaac Lab     MuJoCo
   Training      Independent Evaluation
       |            ^
       v            |
   Checkpoint ------+
       |
       v
  Replays / W&B / Evidence
```

所有 evaluation 必須載入明確 checkpoint，記錄 hash、模型版本和完整 suite denominator。

### 12.1 Saved-data observation

`tools.observation` is a separate consumer of persisted evidence. Its
`snapshot`, `index` and `check` paths use the Python standard library; optional
W&B dependencies live in a separate environment. The observer does not import
the research runner, construct a plant, evaluate a policy or recompute a scorer.
Command setup and environment boundaries are documented in the
[repository guide](../../README.md#observe-saved-experiments).

```text
Native training / fixed checkpoint development evaluator
                         |
                  saved files only
                         v
    study + freeze + ledger + learning/episodes + eval outcomes
                         |
                  tools.observation
                    /           \
           JSON/CSV index     W&B study/arm runs
                                   |
                        dedicated Report + case tables
                                   |
                         existing HTML replay artifact
```

The input is an explicit study root, defaulting to the active approach-v2 study
and the completed recovery-v1 comparison for snapshot/sync. Version identity is
read from the saved study and freeze; viewing a historical run does not require
the current research source to equal that historical version. `check` separately
compares selected study pins against the current tree. Missing or incomplete
records stay visible as diagnostics; they are not replaced by zeros or a newly
computed verdict. The reader waits for complete JSONL records before using them.

The following dimensions remain explicit in local snapshots and W&B:

- Study, arm, reward profile, checkpoint hash and recorded training decisions.
- Stochastic training episodes versus fixed checkpoint development evaluations.
- Exact training reset time, the budget stage at episode end, and separate
  normal/late evaluation suites. The actual stage at reset is unavailable in
  the episode log. The progress table shows the stage for the next reset.
- Consumed, trained and abandoned decisions; charged versus completed evaluations.
- Qualification, recovery, clean full task, body load and different failure
  fields with their own denominators; budget-cut open episodes remain pending.

Each online study/arm has a stable W&B run identity and source-linked events.
Training curves use training decisions and evaluation curves use checkpoint
decisions; reward curves remain arm-specific diagnostics. The observer owns its
sync journal and writer lock. Retry/restart reconciliation checks remote events
before resending uncertain data; this is not a claim of exactly-once network
delivery. Case tables are keyed snapshots, so transport retries do not increase
the scientific numerator or denominator.

Only a new dedicated Report is managed; existing user Workspace layouts are not
replaced. Online publication first verifies access to the configured existing
project. Offline mode creates local SDK evidence and does not publish a Report.
Sync availability, last saved-data update and experiment completion are distinct
states; neither the W&B run state nor file freshness proves a training process
is alive. The CLI records online/offline results in its own output directory.

Replay publication attaches an existing portable HTML file with its source hash
and clip identities. It does not call the legacy replay launcher, run rendering
or add a rollout. Browser interaction is available after downloading the HTML;
the case table marks absent clips instead of implying that every evaluation has
a playable recording. Indexing reports logical file bytes and provenance without
loading checkpoints, moving files or deleting historical evidence.

## 13. Key Architecture Decisions

| ID | Decision | Status | Revisit when |
|---|---|---|---|
| ADR-001 | Navigation → Handover → Agile Policy → Recovery | PROPOSED | Navigation cannot reliably provide handover |
| ADR-002 | New task uses CAD underside regions, not legacy sphere fixture | ASM2 15-PATCH CANDIDATE / CONTRACT-PENDING | CAD intent or official rules clarified |
| ADR-003 | Direct-CTBR is first action candidate | PROVISIONAL | New plant/control response shows limitation |
| ADR-004 | PPO baseline, TD3 challenger | PROPOSED | Controlled comparison evidence |
| ADR-005 | Witness states allowed; teacher actions not required | PROPOSED | Research objective changes |
| ADR-006 | Isaac training candidate, MuJoCo independent evaluation | PROVISIONAL | New conformance / throughput evidence |
| ADR-007 | One Actor continues through contact and recovery; independent scorers | NATIVE ENGINEERING IMPLEMENTED; learned complete-task capability unestablished | Continuous-task capability and deployment evidence; old separate-branch proposal superseded |
| ADR-008 | Consume official 5060 G0 release; RL observation/action/PPO remain local | PUBLISHED BLOBS PINNED; OFFLINE CONSUMER PASS; FORMAL DATASET BLOCKED | Admitted published scenarios and model/observation compatibility verified |
| ADR-009 | N1/R9-A/B fixed-handover first; selector deferred to G3 | CPU PROTOCOL PREPARATION; FORMAL EVALUATION NOT_RUN | Multi-source capability and retention evidence |

## 14. Open Design Questions

- Exact CAD-defined underside contact patch.
- Whether the red/yellow underside structure is itself the full contact shell or a subassembly.
- CAD mass / COM / inertia supplied; physical calibration and thrust / motor response unknown.
- PX4 rate-loop bandwidth and CTBR mapping.
- Research contact surface geometry and official contact judgement details.
- Navigation-achievable handover distribution.
- Deployment-valid history/burn-in and estimated inputs for the implemented 128-unit GRU; existing cold-start simulation evidence does not settle runtime eligibility.
- Whether the selected single-Actor continuous-task design delivers sufficient capability (not yet demonstrated).
- Contact proxy fidelity and PhysX–MuJoCo conformance.

### Regional update balancing experiment

The isolated `regional_update_experiment` continues both arms from Fixed A with the same earlier-reset bank and mixture. Only B's actor/critic scalar loss reductions receive mean-one regional weights; global advantage normalization, ValueNorm, optimizer and minibatch RNG remain unchanged. Missing regions are reported and their target mass normalized over present regions. All-one weighting reproduces the original PPO update exactly. The pinned learner and historical workflow sources remain unmodified. [Protocol and completed evidence](../plans/plan_new_airframe_phase0_01.md#21-regional-ppo-update-balancing)

The completed weighted candidate raised braking loss mass from 20.3% to 46.5%, but produced only two qualifications on one previously successful reserved anchor, with 33/36 earlier envelope exits and no multi-anchor gain. This remains an isolated experimental adapter, not the default learner or a promoted policy. The frozen baseline remains unchanged. A concurrent Docker image tag rename was verified to resolve to the identical immutable image and handled by `regional_update_runtime` without rewriting the frozen experiment or changing training semantics.

### R8 BC initialization experiment

`demonstration_learning.py` extracts exact native45-D observations and inverse-tanh CTBR labels from complete saved successful trajectories. Fixed-variance Gaussian supervised loss changes Actor mean parameters only. Two original-source-excluded validation folds select a bounded epoch count; final refit uses all seven demonstrations and25 successful autonomous retention traces, with equal demo/retention mass and source/trajectory balancing. `r8_experiment.py` replaces only B initial Actor mean weights; both arms restore identical Fixed A critic, ValueNorm, log standard deviation and parent PPO Adam states. BC uses a separate discarded optimizer. Ordinary PPO has no imitation term. Native development selection is frozen before held-out evaluation.

**N1/R9-B-C1 historical execution authorization (closed; completion follows):** 使用者後續明確批准§34.11配對開發試驗；先前PROPOSED/NOT_AUTHORIZED敘述為歷史提案狀態。完整learner transaction與monotonic budget CPU preflight已通過；新run `.agents/runs/n1-r9-b-c1/`按原門檻執行，不等待5060、不代表shared-runtime/full-mission或泛化通過。結果尚待完成。

**N1/R9-B-C1 completed:** [Controlled result](ASM2_R9_B_C1_RETENTION_GATED_PPO.md). 兩次真實reject/restore保留34/36braking，但無earlier新anchor；不把transaction PASS當研究成功。完整五份learner回退與monotonic consumed budget已驗證；原PPO/reward/Actor/plant/scorer未改。總196608transitions與612native已完成並停止，任何後續訓練或評估另須批准。先前AUTHORIZED/RUNNING段落為執行歷史，非現行未完任務。


### V3 M2-R／M3.1 非接觸PPO基線的實際身份（2026-12-03）

本輪復用`simpleflight_lab.__main__.training/evaluate`、`PPO`、`FlightEnv/FlightTask`、`RM27Actuator`。`--airframe rm27`讀Ver2 150g工程估值，非ASM2；不由啟動器讀ASM2設定的image名稱推定物理模型。Actor18D＝當前位置差3、速度3、姿態軸9、角速度3；Critic另有4個重複episode-time值（既有設定，不是本輪新增asymmetry）。MLP三層256，Direct CTBR經rate loop／allocator／40ms motor filter，physics1ms／control5ms。無接觸平台，機身floor collider僅為既有proxy；不評接觸／著陸。

M3.1保持原loss、GAE、time-limit handling、reward及reset，只增加PPO更新。原checkpoint有Actor/Critic/兩Adam/ValueNorm，沒有env/RNG；恢復五者後fresh reset，之後連續訓練。run-owned入口只記錄restore equality、既有checkpoint副本及評估初態，不改learner／物理／scorer。原seed127列development，新seed的同分布抽樣不能稱獨立來源或多訓練seed驗收。此處定義方法邊界，實際進度／分母在ROADMAP與PLAN。
