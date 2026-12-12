# RM27｜飛行控制、敏捷機腹接觸與接觸後恢復：物理—控制—驗收完整導讀

> **用途**：RM27 全專案共用的教學／設計導讀，適用於 **RL、Non-RL、Navigation、Simulation、PX4、Onboard**，用於反覆理解「飛機究竟怎樣飛、為甚麼這樣控制、接觸後如何恢復」。  
> **文件性質**：`EXPLANATORY / RESEARCH GUIDE`；**不是**新的正式 SPEC、Contract、活動 PLAN、可飛行控制命令，也不批准改動任何現行 gate。  
> **編製日期**：2026-11-28；**歷史 RM27 Space 技術基準**：2026-11-17（整理 11-18）。本次核對 `shiuhou/rm27_drones` GitHub `main` 內的既有契約與部分配置，**未讀回 4090/5060 即時工作樹、PX4 韌體、原始 ULog 或最新 run**。  
> **閱讀建議**：第一次讀 §1–§4、§6–§9；想理解 Hopf／CTBR 讀 §5；要研究失敗、回正與退離看 §7–§11；準備實作看 §12–§15。

---

## 目錄

1. [這份手冊的定位與五個結論](#1-這份手冊的定位與五個結論)
2. [RM27 真正要完成的完整任務](#2-rm27-真正要完成的完整任務)
3. [物理狀態、任務階段、控制權與估測健康是四回事](#3-物理狀態任務階段控制權與估測健康是四回事)
4. [統一座標與四旋翼動力學](#4-統一座標與四旋翼動力學)
5. [Hopf fibration、Differential Flatness 與 CTBR](#5-hopf-fibrationdifferential-flatness-與-ctbr)
6. [飛機從正常接近到接觸，實際如何動](#6-飛機從正常接近到接觸實際如何動)
7. [指定接觸點、有限板面與機體掃掠](#7-指定接觸點有限板面與機體掃掠)
8. [碰撞衝量與碰後狀態](#8-碰撞衝量與碰後狀態)
9. [退離、回正、垂直止跌與水平制動](#9-退離回正垂直止跌與水平制動)
10. [可恢復接觸狀態：如何從碰後反推碰前](#10-可恢復接觸狀態如何從碰後反推碰前)
11. [任務狀態機與控制權切換](#11-任務狀態機與控制權切換)
12. [RL、Non-RL 的角色與公平比較](#12-rl-與-non-rl-的角色與公平比較)
13. [RM27 已有證據、數值與不可混淆的範圍](#13-rm27-已有證據數值與不可混淆的範圍)
14. [一個完整動作的物理複盤要怎麼做](#14-一個完整動作的物理複盤要怎麼做)
15. [來源與現有 Repo 文件的分工](#15-來源與現有-repo-文件的分工)
16. [未知事項、待確認與最小驗證順序](#16-未知事項待確認與最小驗證順序)
17. [推導、示例與快速自測](#17-推導示例與快速自測)

---

## 1. 這份手冊的定位與五個結論

**重要提醒：`docs/control/` 不是 `rm27_non_rl` 的私人文件夾。** 它在主 Repo 下，負責跨元件的**共用控制知識與因果說明**。演算法實作、當輪 PLAN、原始實驗與正式 Contracts 仍由各自現有位置管理。

先記住五件事：

1. **速度不是推力方向。** 機體底面轉向直立板時，仍可因剩餘慣性繼續朝板移動；此時推力通常朝離板方向，對前進速度起制動作用。
2. **姿態、速度、高度不能獨立指定。** 大幅傾斜會把向上的推力變成水平推力；要在接觸時到達指定姿態，必須安排好接觸時間、剩餘動量和可損失高度。
3. **接觸點不等於質心。** 接觸點速度包含平移與旋轉；回正過程中最靠板的外殼／槳框，甚至可能比質心更快靠近板面。
4. **碰到板不等於恢復成功。** 衝擊可能造成新的角速度；接觸檢測、退離、角速度制動、回正、止跌、水平制動、穩定保持是不同目標。
5. **真正要找的是「可飛到、可合法接觸、碰後可恢復」的狀態集合。** RL 與 Non-RL 是兩條生成控制動作的方法，不是兩套不同的物理世界與驗收標準。

**不要把本文的解析示例當成 RM27 採用的控制律。** 公式代表特定假設下的機理；部署與認證須以真正的 Repo、型號、電機配置、記錄及實測結果為準。

## 2. RM27 真正要完成的完整任務

RM27 的現行全系統目標（見 [Space 目前狀態與協作](https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf)）為：

```mermaid
flowchart LR
    A[機庫準備與出動] --> B[目標搜尋 / Tracking]
    B --> C[Navigation：帶速接近]
    C --> D{Handover：接管可行嗎？}
    D -->|繼續調整| C
    D -->|不安全| X[已驗證的退出 / 返庫路徑]
    D -->|接受| E[Agile Flight：減速 + 大姿態旋轉]
    E --> F[指定機腹 Qualified Contact]
    F --> G[Separation：完整幾何淨空]
    G --> H[Attitude + Translational Recovery]
    H --> I[Stable Hold + Estimator Recovery]
    I -->|同架次再次任務| B
    I -->|低電或任務退出| J[返庫精降 / 回收輪換]
```

> 圖示是**目標流程與控制責任**，不是「每個方塊都已有最新 ASM2 實機 PASS」。接觸與恢復之間的子目標可以部分重疊，不能把圖的順序理解成固定毫秒時間表。

**任務中的「綠燈」與「板面」不同**：綠燈提供尋找／引導線索；指定接觸位置、板面法向、有限邊界、禁止區域必須由明確的幾何模型／標定求出。看到綠燈 ≠ 知道完整 3D 接觸幾何。

與 Fast-Perching／PerchRL 的關鍵差別：那些研究主要展示**附著／停棲**，而 RM27 的任務是**指定位置接觸後主動退離、恢復飛行，再次執行及返庫**。不能將附著成功直接當作 RM27 的 recovery PASS。

## 3. 物理狀態、任務階段、控制權與估測健康是四回事

| 名稱 | 要回答的問題 | 代表欄位／例子 |
|---|---|---|
| **Physical State** | 現在飛機實際如何運動？ | `p, v, R, omega, rotor_thrust/speed, applied_command` |
| **Mission Phase** | 任務正進行到哪個階段？ | `NAV`, `HANDOVER`, `AGILE_CONTACT`, `SEPARATE`, `RECOVER`, `RETURN` |
| **Control Authority** | 誰現在有權發指令？ | Navigation／RL／Non-RL／Recovery／PX4 safety，含 lease、時間、ACK |
| **Contact / Geometry State** | 已碰到哪裡？還有哪些部位可能回撞？ | native contact pairs、板面間隙、接觸衝量、separated |
| **Estimation Health** | 控制器此刻可相信哪些量？ | sensor timestamp、EstimatedState、covariance、validity、epoch、reset |

**Ground Truth（GT）≠ EstimatedState ≠ PolicyObservation。** GT 可用於獨立評分與產生模擬感測器；如果 Policy 直接吃 GT，就不能稱為已具備真感測閉環自主飛行資格。

若要做接觸後從完整 snapshot 分支的物理研究，單有 `(p,v,R,omega)` 也不夠：還要保留 motor activation、held commands、controller internal state、sensor / estimator history、time/epoch，以及必要的接觸變形或 solver state。分支實驗是 counterfactual，不會自動增加 end-to-end 成功分母。

## 4. 統一座標與四旋翼動力學

### 4.1 本文教學採用的座標

為方便從物理直覺理解，**本文公式**採用世界 `W` 的 **Z-up** 與機體 `B` 的 **FLU（前、左、上）**：

- 世界 `e_z=(0,0,1)` 向上，重力加速度為 `-g e_z`；
- `R = R_WB`：**機體座標 → 世界座標**；
- `b_3 = R e_3`：推力軸世界方向；一般直立四旋翼推力沿機體 `+Z`；
- 板面 outward normal `n` **從板面指向飛機所在的自由空間**；接近板面時 `nᵀ v_rel < 0`；
- `p` 和 `v` 是同一機體原點（理想情況下 COM）在世界座標的位置、速度；`omega` 是**機體座標**角速度；
- `J` 是**慣量矩陣**，`I_3` 是單位矩陣，`P` 或 `𝒫` 是**衝量**，避免混淆。

**與 Repo Contract 的邊界**：本專案 `.agents/docs/contracts/STATE.md` 的**提議中的共享交換表示**是 `NED` 世界／`FRD` 機體／Hamilton `wxyz`；目前原生 Sim／Non-RL 多為 Z-up／FLU。真實 adapter **必須明確轉換**，不能直接把本手冊的 `+Z` 推力當作 PX4 `thrust_body[2]` 的正號。在 NWU↔NED 與 FLU↔FRD 對齊的特定註冊前提下，可使用 `D=diag(1,-1,-1)`；若世界起點與 heading 尚未註冊，光有這個矩陣並不夠。

### 4.2 自由飛行的六自由度模型

忽略空氣阻力與接觸力：

\[
 m\ddot p = F b_3 - mg e_z,\qquad b_3=Re_3,\qquad F=\sum_{i=1}^4f_i.
\]

以 `u=F/m` 表示**質量歸一化推力**（單位 m/s²），則：

\[
 a=\ddot p=u b_3-ge_z.
\]

機體轉動：

\[
 \dot R=R[\omega]_\times,\qquad
 J\dot\omega+\omega\times(J\omega)=\tau.
\]

**欠驅動**表示只有一根主要推力方向；不能獨立指定任意三維平移加速度與任意姿態。機體旋轉與減速必然耦合。

### 4.3 怎樣由四顆電機產生推力與力矩？

對 rotor `i`，位置 `r_i`、推力方向 `a_i`、推力大小 `f_i ≥ 0`：

\[
 F_B=\sum_i a_i f_i,\qquad
 \tau_B=\sum_i\left((r_i-r_{COM})\times a_i f_i+\tau_{reaction,i}\right).
\]

可以整理為四旋翼分配關係 `w=A f`，其中 `w=[F, tau_x, tau_y, tau_z]ᵀ`，但 **`A` 的列與 rotor 順序、位置、旋向、力臂、推力符號、反扭力係數有關**。切勿死背「Motor 1 加速就抬頭」這類未標註座標與順序的語句。

在簡化的對稱機、只看 pitch 的例子裡，令前後**兩顆之合力**為 `F_front`、`F_rear`，有效力臂為 `L`，採 FLU 符號：

\[
 F=F_{front}+F_{rear},\qquad \tau_y=L(F_{rear}-F_{front}).
\]

因此改變前後推力差 → 角加速度；當差動力矩回到零，**已存在的角速度不會立刻歸零**。要在接觸時低角速度，必須在抵達目標姿態前**反向煞轉**。

### 4.4 為甚麼「滿推力」和「快速回正」可能衝突？

假設四顆各有上限 `f_max`、下限零，在對稱 pitch 模型中：

\[
 |\tau_y| \le L\min(F,4f_{max}-F),\qquad 0\le F\le4f_{max}.
\]

當 `F` 接近四顆全部滿推力，無法在**維持相同總推力**時再讓某組電機增加推力製造差動；要得到更大 torque，通常須放棄一部分 collective thrust。實際多軸同時分配、最小怠速、slew/current/voltage 限制只會使可行集合更複雜。**各軸單獨有上限，不等於可以同時達到各自上限。**

### 4.5 馬達指令與真實推力之間有動態

簡化 rotor-speed 模型：

\[
 f_i\approx k_f\Omega_i^2,\qquad \dot\Omega_i\approx(\Omega_{i,cmd}-\Omega_i)/\tau_m.
\]

另一種是 force-lag proxy：

\[
 \tau_f\dot f_i=f_{i,cmd}-f_i.
\]

**兩者不可直接互換**：先過濾 RPM 再平方，不等於先平方再過濾 force。RM27 在目前已讀的 ASM2 proxy 中使用 **force-target + force activation**，歷史 `0.04 s` lag 是假設／代理參數，**不能說實機 RPM 一階響應已量得 40 ms**。電機實際結果還受到電池電壓、ESC、槳葉與上/下轉速反應差異影響。

## 5. Hopf fibration、Differential Flatness 與 CTBR

### 5.1 三者不是三選一

| 名稱 | 是甚麼？ | 它本身**不會**做的事 |
|---|---|---|
| **Differential Flatness** | 用位置、yaw 等平坦輸出及其導數重建姿態、角速度、推力／力矩參考的數學性質 | 不保證參考一定可達或碰後可恢復 |
| **Hopf fibration / HFCA** | 已知**推力軸方向**，再選一個繞推力軸旋轉自由度，構造完整姿態／角速度參考；HFCA 再結合回授控制 | 不自動決定接觸時機、接觸可行性與馬達指令 |
| **CTBR (Collective Thrust + Body Rates)** | 上層對下層的**命令表示**：總推力與三軸 body-rate setpoint | 不告訴你上層如何選推力、如何找軌跡 |

可以組合：`Non-RL Trajectory → Flatness → Hopf/Attitude Reference → Attitude Tracker → CTBR → Rate Controller → Allocator → Motors`。RL 可直接使用 `Observation → Policy → CTBR → 同一/指定低層鏈`。**但這是可行架構示意，不表示現場 RM27 已經全部接成此鏈。**

```mermaid
flowchart TD
    S[Estimated State + Target Geometry] --> SEL{上層方法}
    SEL -->|Non-RL| P[Trajectory Planner / Tracker]
    P --> H[Flatness + Hopf/Attitude Construction<br/>可選參考生成方式]
    H --> AC[Attitude / Rate Setpoint Generator]
    SEL -->|RL| RL[RL Policy]
    AC --> C[Shared Physical CTBR Semantics]
    RL --> C
    C --> AD[Unit / Frame / Thrust Adapter]
    AD --> RC[PX4 Rate Controller]
    RC --> AL[Actual Control Allocation / Mixer]
    AL --> M[ESC + Motors + Propellers]
    M --> PL[Plant + Contact Dynamics]
    PL --> ES[State Estimator]
    ES --> S
```

**關鍵**：某些實際 Non-RL controller 可以直接產生 rate setpoint 而不必使用 Hopf。不要為了名詞漂亮而強行插入沒有收益的姿態構造層。

### 5.2 位置曲線為何能控制姿態？

由 `a=u b_3 - g e_z`，定義 `h=a+g e_z`。在 `u=||h||>0` 下：

\[
 \boxed{u=\|h\|,\qquad b_3=h/\|h\|.}
\]

所以**加速度決定推力大小與推力軸方向**（尚須另一個自由度才是完整姿態）。再對時間微分：

\[
 j=\dot a=\dot u\,b_3+u\dot b_3,\quad
 \boxed{\dot u=b_3^\top j,\qquad \dot b_3={(I_3-b_3b_3^\top)j\over u}.}
\]

- jerk **平行**推力軸的分量：主要改變推力大小；
- jerk **垂直**推力軸的分量：改變推力軸的轉向速度；
- `j=0`：使推力軸瞬時不轉向的充分條件，**不是必要條件**，也**不能**限制繞 `b_3` 的 spin；
- 推力軸轉動速度：`||dot b_3|| = sqrt(omega_x² + omega_y²)`（body `z` 軸自轉不改變這根軸）；
- 下一階 snap `s=dot j` 會影響角加速度／力矩需求，但控制律和 yaw/twist 的導數也必須一併考慮。

若 `u=0`（純自由落體），此 flatness 反推對推力軸失去定義。**接觸期間**另有外部接觸力，不能把接觸加速度直接代進自由飛行的反推式。

### 5.3 Hopf 為甚麼還需要另一個角？

推力方向 `b_3` 只給出兩個自由度。保持同一根 `b_3` 不動，整架機仍能**繞這根軸旋轉**，從而改變機頭、相機、底面邊緣的姿態。Hopf fibration 把單位四元數 `q∈S³` 映到 `b_3∈S²`；同一方向對應一圈剩餘姿態（fiber `S¹`）。

一張局部姿態圖（scalar-first Hamilton quaternion，`d=b_{3,d}`，`d_z != -1`）可寫成：

\[
 q_N={1\over\sqrt{2(1+d_z)}}[1+d_z,-d_y,d_x,0]^\top,
 \qquad q_d=q_N\otimes q_z(\psi_H).
\]

其中 `q_z(ψ_H)` 表示**繞機體推力軸**的剩餘 twist。這個 `ψ_H` **不是**大傾角下的普通世界水平 Euler yaw。`q_N` 在完全向下方向有 chart singularity；完整 HFCA 使用多圖切換，並不表示物理上可以瞬間反轉或無視馬達限制。若 `q_d(t)` 已生成，body-rate feedforward 可從四元數導數取得（明確指定四元數左右乘慣例）。

### 5.4 CTBR 到 PX4 要經過 adapter

在共享 `.agents/docs/contracts/CONTROL.md` **提議中的物理語義**：

`DirectCTBR = [collective_thrust_N, body_rate_sp_B_rad_s]`。

但 PX4 `VehicleRatesSetpoint` 的 `roll/pitch/yaw` 是 **FRD 的 rad/s**，`thrust_body[3]` 是 **normalized body thrust**；普通多旋翼的 `thrust_body[2]` 一般是負的 throttle demand。它**不是**直接以 N 表示的 `F`；也不是 4 顆 rotor 的 force target。需要對應已識別的 thrust curve、PX4 版本、控制模式、座標系、限幅及 time/authority。來源：[PX4 官方 VehicleRatesSetpoint](https://docs.px4.io/main/en/msg_docs/VehicleRatesSetpoint)、[Offboard](https://docs.px4.io/main/en/flight_modes/offboard)。

單一物理 CTBR vector 即使數值相同，在 **Isaac/MuJoCo proxy、PX4 SITL、真實 PX4** 中也不保證輸出相同，因 inner loop、allocation、馬達動態與限幅不同。必須記錄有效 profile、控制版本與 motor response。

## 6. 飛機從正常接近到接觸，實際如何動

假設一個**側視示例**：板在右邊；`+x` 朝板、`+z` 向上，飛機仍以 `v_x>0` 接近；`θ>0` 表示推力軸逐漸從向上轉向左側／離板方向，則：

\[
 \boxed{\ddot x=-u\sin\theta,\qquad \ddot z=u\cos\theta-g.}
\]

```text
側視：
  自由空間                                垂直目標板
      四旋翼 →（速度 vx > 0）                      │
      ↑ 推力（未旋轉）                              │
          ↖ 推力（開始抬頭 / 減速）                 │
             ← 推力（底面正對板）                  │
  ------------------------ 地面 ------------------│
```

實際機動不是固定「第 0.2 秒一定轉 40°」，而是下面這些耦合控制目的：

| 動作目的 | 物理上正在發生甚麼？ | 若時機不對 |
|---|---|---|
| **帶速接近** | 先建立朝板速度與適合的高度；仍由 Navigation 持續調整 | 進場狀態超出後段能力；距離不足 |
| **開始建立姿態** | 前後 rotor 產生力矩，機體開始旋轉；推力軸也開始變 | 太晚會先碰到禁止部位 |
| **協調減速** | 推力軸越朝外，朝板速度越被消耗 | 太早／太強煞車會碰不到板 |
| **煞停旋轉** | 角速度仍可能很高，需提前施加反向力矩 | 姿態剛好對準但底面邊緣高速掃向板 |
| **達到接觸窗口** | 指定接觸點的位置、法／切向速度、全機包絡需同時合格 | 只看質心位置容易錯判 |

直立板前完全底面朝板時 `θ→90°`，推力完全水平：`a_z→-g`。**自由飛行階段不能在這個姿態靠普通單向旋翼保持定高。** 接觸是靠剩餘慣性到達，必須事先預留垂直速度／高度預算。

簡化的最後一小段：假設接觸點速度沿法向、推力軸已固定、持續朝離板方向提供常數減速度 `u`，初速度 `ν_0`、希望的接觸法向速度 `ν_f`，忽略其它運動：

\[
 d={\nu_0^2-\nu_f^2\over2u}, \qquad t={\nu_0-\nu_f\over u}.
\]

這**不是**完整早轉規劃公式；實際 `u(t)`、`θ(t)`、contact-point rotation、延遲與幾何都要算進去。起轉距離應是**整段機動可行性**的結果，不能單靠「距離 0.6 m 就開始」。

## 7. 指定接觸點、有限板面與機體掃掠

### 7.1 底面中心與質心

底面接觸中心若在 COM 沿機體 `-e_3` 的距離 `ℓ`，則：

\[
 \boxed{c=p-\ell b_3.}
\]

當板面目標中心 `p_s`、自由空間法向 `n`，理想姿態 `b_3=n` 且中心接觸 `c=p_s` 時：

\[
 \boxed{p=p_s+\ell n.}
\]

這只是**理想中心幾何**：實際接觸 manifold 可能涉及多個 patch，幾何中心與 COM 不一定重合。

微分：

\[
 v_c=v-\ell\dot b_3.
\]

因此**質心速度 ≠ 底面中心速度**，除非相關旋轉速度為零。

### 7.2 任意接觸點的材料速度

用機體固定位置 `r_c` 表示指定材料點：

\[
 \boxed{p_c=p+Rr_c,\qquad v_c=v+R(\omega\times r_c).}
\]

若板面本身平移與旋轉（平台參考點 `p_s`、速度 `v_s`、角速度 `Ω_s` 均在世界座標），接觸位置的表面速度為：

\[
 v_{surface}=v_s+\Omega_s\times(p_c-p_s),\qquad
 v_{rel}=v_c-v_{surface}.
\]

接觸速度分成：

\[
 \boxed{v_n=n^\top v_{rel},\qquad
 v_t=(I_3-nn^\top)v_{rel}.}
\]

用我們的 normal 定義，**朝板的速度是 `v_n<0`**。不要直接把 COM speed 當作 point normal/tangent speed。

若希望底面中心達成 `v_rel,d = -ν n + w_t`（`ν>0`, `nᵀ w_t=0`），則質心所需速度要加回旋轉補償：

\[
 \boxed{v=v_{surface}-\nu n+w_t+\ell\dot b_3.}
\]

只有 `dot b_3=0` 的固定末端方向情況下，才省略這項。對轉動的板法向若還要跟隨 `dot n`，需滿足 `dot b_3=dot n`；在推力持續有效時：

\[
 j=\dot u\,n+u\dot n.
\]

所以**固定法向的終端 `j=0` 不能作為移動板通用條件**。

### 7.3 為甚麼質心已退離，邊緣仍可能向板掃？

下面是**理想二維圓盤近似**，不是 ASM2 實際機體幾何：

- 底面圓盤半徑 `r`，COM 到底面中心 `ℓ`；
- `δ=0` 表示底面正對直立板；`δ=90°` 表示機體回到水平；
- `D` 是 COM 相對接觸時向外退離距離（正值離板）。

最靠板的圓盤邊緣間隙為：

\[
 \boxed{d_{min}=D+\ell(1-\cos\delta)-r\sin\delta.}
\]

固定 `D` 回正時，最危險的角度未必是 `δ=0` 或 `90°`。若掃過整段 `0…90°`，必要的固定退離量（此圓盤模型）為：

\[
 \boxed{D_* =\sqrt{\ell^2+r^2}-\ell.}
\]

而間隙變化速度：

\[
 \dot d_{min}=\dot D+(\ell\sin\delta-r\cos\delta)\dot\delta.
\]

在剛開始回正時：`dot d_min ≈ dot D - r dot δ`。例如圓盤 `r=0.07m`，向外速度 `0.10m/s`，回正 `dotδ=3rad/s`，會有 `dot d_min≈-0.11m/s`：**COM 正在退開，最靠板邊緣卻在縮短間隙**。這只是說明公式的假設例子。

**實際評估必須用完整幾何**：指定 patches、其他機殼、槳框、相機、板有限邊界、碰撞 masks、全機掃掠，以及是否有多點接觸。無限平面距離、渲染影像、單點 COM gap 與 native physical contact event 是不同層級。

## 8. 碰撞衝量與碰後狀態

在極短、理想剛性衝擊近似下，可認為位置與姿態瞬時連續、速度跳變：

\[
 p^+=p^-,\ R^+=R^-,\quad
 \boxed{m(v^+-v^-)=\mathcal P,\qquad
 J(\omega^+-\omega^-)=r_c\times(R^\top\mathcal P).}
\]

注意 `J, ω, r_c` 在**機體座標**，`𝒫` 在**世界座標**；完整模型中可能有多個接觸點、摩擦、柔性和有限長度的碰撞，不能只用一個法向脈衝代替。

**接觸位置偏離重心的有效衝量作用線**，就可能引入額外角速度。即便碰前已煞停角速度，碰後也不保證仍是零。

單點、無摩擦、法向恢復係數 `e` 的理想模型中，令 `r_W=R r_c`、`J_W=RJRᵀ`，單位法向為 `n`，接近時 `v_n^-<0`，法向衝量大小可寫成：

\[
 \boxed{P_n=\frac{-(1+e)v_n^-}
 {\frac1m+(r_W\times n)^\top J_W^{-1}(r_W\times n)}}.
\]

它說明衝量除了質量，還取決於**偏心距及轉動慣量**；不能把所有碰撞都當作 `P_n=m|v_n^-|`。若是精確穿過 COM 的無摩擦法向衝量，理想角衝量為零；實際多點 patch、摩擦與偏心仍可產生旋轉。

接觸期間正確平移模型含外力：

\[
 ma=F b_3-mg e_z+F_{contact}.
\]

所以**接觸期間不能直接使用自由飛行 `b_3=(a+ge_z)/||a+ge_z||` 將加速度反解為姿態**。馬達 activation、控制器 hold target、估測時間則會在接觸前後連續演化，不能「撞到就把機體 reset 成水平／零速」再宣稱恢復成功。

## 9. 退離、回正、垂直止跌與水平制動

這是 RM27 比停棲任務多出的核心動作。不要將以下幾個目的理解成固定排序的三條 open-loop 命令：

| 目的 | 需要發生的物理改變 | 典型風險 |
|---|---|---|
| **建立淨空** | 解除不允許接觸，讓全機邊緣有向外間隙 | 只看 COM、邊緣掃板、事件太晚 |
| **回正與煞角速度** | 由當前 `omega⁺` 安排可行 torque，轉到受控姿態 | 大 collective 把差動餘量吃掉；回正時擦板 |
| **止住下落** | 向上的有效推力超過重力、消耗已積累下落速度 | 機腹朝板時上推力幾乎為零、落高不足 |
| **水平速度制動** | 推力產生與當前退離速度相反的水平分量 | 回正後水平加速度接近零，退離速度仍存在 |
| **穩定保持** | 位置、速度、姿態、角速度、估測有效性持續合格 | 一幀滿足不等持續 hold |

側視定義令 `δ=0` 是**推力水平向外**、`δ=90°` 是**推力向上**：

\[
 \boxed{a_{out}=u\cos\delta,\quad a_z=u\sin\delta-g.}
\]

- `δ≈0`：朝外分離能力較強，但向上支撐近乎零，可能繼續下墜；
- `δ` 逐步增大：向上分量恢復，向外加速度減少；
- `δ≈90°`：可以支撐／止跌，但**原有的向外速度不會自動消失**；若要水平煞車，仍要在安全間隙內安排推力朝反方向傾斜。

要**開始減少下落速度**的必要條件（忽略空阻、接觸）為 `u sin δ > g`；有了向上加速度後，還要消耗現有下落速度。理想制動高度為：

\[
 h_{brake}\approx\frac{v_{down}^2}{2a_{up,available}}.
\]

加上事件感測、指令生效、motor lag、回正期間的高度損失，才是恢復所需的真實高度預算。

**危險的直覺做法**：接觸→最大 collective→突然回正。它可能使退離速度超限、回正 torque 被夾限、邊緣掃向板，同時仍止不住下落。是否需要先退、邊退邊轉、何時開始水平煞車，只能由**實際接觸後的速度、角速度、間隙、空間、高度、電機狀態**決定。

**事件延遲限制**：若禁碰在首觸後不到一個高層控制週期內發生，不能假定「先檢測到接觸、再等下一拍發出全新命令」總來得及。可研究的方向是事先選擇可恢復的 terminal state、連續 pre-contact actuator state、合理 contact guard、必要時被動機構／接觸順應性；但它們都需要實際證據。

### 9.1 這與 RM27 正式工程評估如何對應？

依現有 [Evaluation Contract](../../.agents/docs/contracts/EVALUATION.md) 的提議語義，同一次、同模型、同 profile、同完整物理 rollout 的接觸／恢復驗收是：

\[
\boxed{Q_{complete}=Q_{contact}\land Q_{clearance}\land Q_{separation}\land Q_{stable}.}
\]

- `Q_contact`：指定 patch 在正確板面取得合格 first contact，**先前或同時的禁止首觸不能用稍後的合法觸碰補救**。
- `Q_clearance`：在定義的窗口內，沒有禁止接觸，且指定幾何淨空滿足條件；只是沒有接觸事件或 COM 已退離，不足以自動 PASS。
- `Q_separation`：達到定義的離板距離與 no-contact dwell；某個排程命令已發出不等於物理已分離。
- `Q_stable`：在分離後滿足姿態、角速度、速度、高度、估測條件並**連續維持**指定 hold。

四項必須在相同 profile 下各自 PASS，完整任務才 PASS；不可讓 RL reward、Non-RL solver return 或單幀近似分數代替 scorer，也不因後來重新恢復就抹去已發生的正式 FAIL。此處為**研究工程 scorer**，不是官方競賽判傷規則。歷史 Non-RL 另記錄過 **5 mm estimated recovery clearance** gate；須按當輪實際 profile 確認，不能把它與 `contact_plane_error_m=0.005` 無條件視為同一欄位。

## 10. 可恢復接觸狀態：如何從碰後反推碰前

**原則：先理解碰後甚麼狀態能救回，再讓進場控制器把飛機帶到合理的碰前集合。**

給定一個恢復控制器 `π`、控制限制和保護邊界，定義其碰後可恢復集合：

\[
 K_\pi^+=\{x^+: \pi\text{ 在指定模型/觀測/延遲下，能滿足恢復與安全限制}\}.
\]

撞擊狀態轉換 `x⁺ = Δ(x⁻, ξ)`，`ξ` 包含接觸偏移、摩擦、反彈、板面與模型不確定性。任務合法接觸集合 `C_task` 下，可考慮：

\[
 C_\pi^-=\left\{x^-\in C_{task}:\forall\xi\in\Xi,\ \Delta(x^-,\xi)\in K_\pi^+\right\}.
\]

最後與導航／機動實際可達集合取交集：

\[
 \boxed{C_{usable}^-=C_\pi^-\cap ReachableFromApproach.}
\]

三個**不能混為一談**的問題：

1. **物理可行**：是否存在某種控制器能在理想或有界模型中完成？
2. **控制器可行**：指定 RL／Non-RL 及其感測與動態，是否能完成？
3. **實際已驗證**：給定測試條件、run 與分母，是否真的做到了？

**有限 sampled trials 全過 ≠ 連續不確定範圍的安全證書；單一 controller 失敗 ≠ 物理不可能。** `UNKNOWN` 比憑感覺稱 `FEASIBLE/INFEASIBLE` 更誠實。這也是 RM27 後續 Recoverability Assessor 的研究方向，不能寫成已部署功能。

## 11. 任務狀態機與控制權切換

任務 phase、並行恢復子目標、controller ownership、estimator health **應分開建模**，避免把幾十種組合塞進一個巨大的 enum。

```mermaid
stateDiagram-v2
    [*] --> Docked
    Docked --> Navigation: launch / valid state
    Navigation --> HandoverEvaluate: viable candidate region
    HandoverEvaluate --> Navigation: ADJUST
    HandoverEvaluate --> SafeExit: ABORT or stale
    HandoverEvaluate --> AgileContact: ACCEPT + ACK + revalidate
    AgileContact --> ContactTransient: physical first contact
    ContactTransient --> SeparateRecover: causal continuation
    SeparateRecover --> Stable: clearance + separation + recovery gates
    SeparateRecover --> SafeExit: violation / safety decision
    Stable --> Navigation: repeat task
    Stable --> ReturnLand: low energy / mission end
    ReturnLand --> Docked: landed / disarmed
```

這張圖只表達**階段與控制權轉移概念**；回正、退離、止跌、水平制動在 `SeparateRecover` 中可以部分並行，並不是一組固定 tick 序列。

| Mission Phase（概念） | 主控制目標 | 可能的控制 owner | 進入／退出需驗證的事件或條件 |
|---|---|---|---|
| `DOCKED / PREPARE` | 機體、安全、估測健康自檢 | 地面任務管理／PX4 | 真正 armed / launch eligibility；不可把物理出庫當 reset |
| `TAKEOFF / SEARCH` | 起飛、建立可信姿態／位置、取得目標 | PX4 + Navigation | estimated state valid；目標檢出品質 |
| `TRACK / NAV_APPROACH` | 帶速導航與幾何配準 | Navigation / high-level guidance | 進場狀態對接觸方法可行；非只看距離 |
| `HANDOVER_EVALUATE` | `ACCEPT / ADJUST / ABORT` | 前段控制器持權，候選只預測 | state age、frame、motor history、candidate validity |
| `AGILE_CONTACT` | 同步減速、早轉、接觸點對準、角速度制動 | RL 或 Non-RL 之一 | native first contact／可用 detection；禁止部位與控制限制 |
| `CONTACT_TRANSIENT` | 保留衝擊前後物理歷史；接觸與模式事件 | 連續現有命令，已設的安全機制 | impact/detection 不同時間；不能虛構即時 reset |
| `SEPARATE / RECOVER` | 淨空、回正、止跌、水平制動，可部分並行 | event-conditioned recovery controller 或經驗證 policy | clearance、speed、height、rate、estimator validity |
| `STABLE / REACQUIRE` | 持續保持、恢復估測與下一次任務資格 | Navigation / PX4，按有效權限轉移 | 1s hold 僅在對應 profile 下；重新獲取目標 |
| `RETURN / LAND` | 低電退出、返庫精降、停槳、輪換 | Navigation / landing control / PX4 | 機位／電量／幾何／實際停轉 |
| `SAFE_EXIT / FAIL` | 根據當下高度與狀態使用已驗證安全行為 | 有效 safety owner / PX4 | 不假設高層失聯就自動懸停 |

**不要用按時間固定切換取代因果事件。** 特別是 `planned_release_time`、`physical_first_contact_time`、`detector_delivery_time`、`control_apply_time` 都可能不同。不能在實際接觸前開始分離卻仍宣稱完整指定接觸有效。

控制權轉移還應保留 request/accept、有效期、ACK、old owner 持權到指定時刻、epoch reset 撤銷權限、失效後處理等現有 `G0_HANDOVER` 語義。單一有效控制出口避免兩個 controller 同時下 CTBR。

## 12. RL 與 Non-RL 的角色與公平比較

| 問題 | Non-RL 路線 | RL 路線 | 共用要求 |
|---|---|---|---|
| 怎樣產生接觸動作？ | model-based trajectory + terminal-state/duration search + feedback tracking | observation → policy action（如 Direct-CTBR） | 同一物理模型／幾何／馬達語義 |
| 怎樣減速、轉姿？ | 由規劃的加速度/jerk、tracker 與 torque/CTBR 產生 | 從觀測的速度／姿態／相對板面狀態學習 CTBR | 最終實際角速度、推力與 motor constraints 要驗證 |
| 接觸目標 | 接觸位置、法切向速度、完整幾何、recoverability validator | Reward/Observation 可訓練行為，但 native scorer 獨立驗收 | 不能只靠 COM、reward 或 solver flag |
| 碰後怎麼辦？ | event-conditioned feedback recovery，按當前狀態與幾何重算 | 可獨立研究 recovery policy，但不能以首觸 policy 冒稱可恢復 | actual motor、碰後估測與原 gate 連續 |
| 方法能力評估 | solver feasible、tracking、full native 不同 | action imitation、training reward、native outcome 不同 | 同模型、同起點 source family、同 evaluator |

必須分開兩種試驗：

- **Fixed-Handover Capability**：兩邊拿同一凍結完整 state/history（含 motor、估測來源、時鐘），比較指定控制器本身的能力。
- **End-to-End**：從同一類導航開始，保留每個合法 navigation attempt、reject、abort；不只報 `success | accepted`。

定義：

\[
 P(\mathrm{full})=\frac{N_{full\_success}}{N_{all\_legal\_navigation\_attempts}}.
\]

同時分報 `qualified_contact`、`separated | contact`、`stable_recovery | separated`、`full`。同 seed、同 navigation family 相鄰 frame、重播或延長觀測不算新獨立分母。

**Hopf vs CTBR** 不應列為架構 A/B 選型；若需要比較，真正的對比是 `Trajectory→Attitude/Rate Ref→CTBR` 與 `Policy→CTBR` 的閉環效果，底層 allocator/profile 則必須宣告版本。

## 13. RM27 已有證據、數值與不可混淆的範圍

**來源分三層**：Repo 確切文件／配置是「該 repo 分支/檔案的證據」；Space 是有日期的專案整合快照；未重新取得的 run/log 是**歷史報告**，不被本手冊升格為最新實測。 狀態分別使用 `PASS / FAIL / NOT_RUN / BLOCKED / UNKNOWN`，且必須附模型／run／原始門檻；`UNKNOWN` 不可改寫為 `PASS`。

### 13.1 可直接核對的 Repo 項目（本輪 `main` 讀取）

| 項目 | 值或規格 | 如何理解 |
|---|---|---|
| ASM2 研究模型 | `0.142 kg`（資料 metadata 認定來自使用者量測，原始稱重未在本輪核對） | **不是** 2026-11-16 回報的約 `145 g` 實體機重新辨識 |
| 原生 proxy motor lag | `0.04 s` force activation | `ASSUMED`，不是確證的實機 RPM SysID |
| 原生 proxy per-rotor cap | `1.103625 N` | `ASSUMED`，不是現有電池電壓下實機可用上限 |
| `asm2_contact_recovery.json` | contact normal speed ≤ `0.40 m/s`、tangent speed ≤ `0.25 m/s`；`maximum_speed_m_s=0.95` | **該離線 benchmark 工程配置**，不是官方接觸力／傷害規則 |
| 同一 config 的 recovery | `separation_m=0.08`、`recovery_hold_s=1.0`、`recovery_speed_m_s=0.30`、`recovery_deadline_s=2.0` | 要保留 profile identity，不能跨模型／舊實驗替換 |
| 其他配置項 | `maximum_tilt_deg=46`、`maximum_rate_rad_s=6`、`controller_rate_limit_rad_s=3.2` | 可能分屬 flight gate、controller 限幅；**不是同一種 limit** |
| Control contract | `ReferenceTrajectory`、`DirectCTBR`、`MotorAllocation` 三層；`DirectCTBR` 的 collective 為實體 N | 契約 `0.1.0-draft PROPOSED`，不是已全系統採用的 wire schema |

從 `[Dynamics](../../.agents/docs/contracts/DYNAMICS.md)` 與 `[Config](../../components/rm27_non_rl/configs/asm2_contact_recovery.json)` 實際內容讀取。若當前 5060/4090 的檔案與 `main` 不同，**以實際 model/profile/run/source-lock 認定測試身份，不強行覆蓋。**

### 13.2 歷史研究報告的範圍（非本輪新實驗）

- **RL**：代表性 PPO／Direct-CTBR 在 ASM2 局部 terminal 已有合格首觸；較早正常進場、多起點泛化與完整分離恢復仍有重大缺口。11/17 Space 所載 R8/R9/R9.1 No-Go 需按各自 checkpoint、模型、seed 保留；不能因 terminal 成功宣稱 full success。部分 `45D` observation 來自 simulator GT，也不是可直接部署的可靠 EstimatedState。
- **Non-RL**：特定 GT 名義案例及兩條合成感測 nominal witness 曾完成接觸、分離、hold；新的 held-out 與自主起點仍未獲穩健完整閉環。`straight_contact_03–08` 同一 development seed 的多個變體雖合格首觸，後續超 `0.95 m/s`；`09` 是延長診斷，原 FAIL 不變。**不要說 ASM2 從未有任何完整 witness，也不能說已有可靠完整任務。**
- **時間／事件**：歷史 G3.1.2 記錄有首觸後不足高層控制週期即承載禁碰的案例；這支持必須提前安排 recovery margin，但**不代表所有接觸物理上不可恢復**。
- **現行進度限制**：本輪未讀回兩台主機的最新活動 PLAN、run manifest、native scorer hash、真機 ULog；以上仍是 **Space 2026-11-17 技術快照／相關歷史文件**的範圍。

> 不得因研究文件更新、報告清理或新增單元測試而抹去舊 PASS/FAIL；不同機體（142g ASM2、145g 實體、150g/180g proxy）不可加總成功率。

## 14. 一個完整動作的物理複盤要怎麼做

### 14.1 最重要的同一時間軸

單次 run 應保存：

```text
NAV ────── Handover ───── Agile Contact ─── Physical First Touch ─── Separation ─── Recovery ─── Stable Hold
                  ↑                ↑                     ↑                  ↑                  ↑
              lease/ACK      motor/CTBR             event+impulse     full clearance       brake/hold
```

所有事件用**可比對時鐘及 timestamp 來源**表示：sensor acquisition → estimator state time → received → computation → command apply → actual motor response → native physical event。若沒有 clock mapping，標示 UNKNOWN，而不是假裝在同一時鐘。

### 14.2 最少三組同步曲線／圖

| 圖組 | 必須看到的變數 | 對應物理問題 |
|---|---|---|
| **Kinematics / Geometry** | `p, v, R, omega`、board normal、底面材料點 `v_n/v_t`、各禁止 hull 最近間隙 | 何時開始轉？姿態是否已煞住？是不是邊緣掃板？ |
| **Controller / Motors** | 參考／commanded／applied CTBR、actual rate、要求／分配 torque、各 motor request/applied/actual、clip/lag | 動作要求是否可執行？有無總推力與差動力矩互搶？ |
| **Impact / Recovery** | physical first contact、detected timestamp、衝量、`v⁺,ω⁺`、分離距離、垂直速度、退離速度、hold margin | 是碰後反彈問題、事件太晚、落高不足，還是制動時機錯？ |

### 14.3 建議的因果診斷順序

1. **先看最早一個違規。** 是 handover 無效？candidate 不可飛？reference 不連續？first touch 部位錯？還是碰後才出事？
2. 若 first-contact 已錯，**先不要修改 Recovery Controller**；若首觸合法但碰後 0.1–1 ms 禁碰，分析全幾何／碰前準備與 motor state。
3. 若已安全分離卻超速，先分解 `normal/tangent/vertical velocity` 與 thrust direction，再看 rate/torque/allocator clipping，不要盲目提高推力。
4. 若姿態回正但仍失敗，檢查垂直止跌與水平剩餘動量；回正 ≠ 速度歸零。
5. 用同 source、同模型、同 scorer、同原始 gate 的 matched test 檢查修正；保留先前 FAIL。

### 14.4 需要的實測與不同級別的驗證

- **分析性／離線**：公式單位、座標轉換、控制分配正負號、接觸幾何、jerk/snap 接縫。
- **單元與整合**：state timestamp/epoch、CTBR adapter、control lease、late/stale rejection、最小間隙與事件分類。
- **Native Sim**：含同一 motor activation、完整 contact manifold、同一 causal controller、相同 hold 與 episode deadline。
- **PX4 SITL**：真正 rate loop、allocator、normalized thrust mapping、synthetic estimator 的區別。
- **實體硬體**：封閉安全環境、個別獲批准的測試計畫、實際 ULog、SysID、失效保護與幾何／材料量測；不可把純 SITL 代表成實機通過。

## 15. 來源與現有 Repo 文件的分工

**規範優先權**：正式 `SPEC`／已被批准的契約與測試 profile ＞ 有日期的 run/commit/原始資料 ＞ 本手冊中的研究推論／教學示例。若衝突，本手冊不得自行更新正式介面或調低 gate。

### 15.1 現有 Repo 權威入口

| 主題 | Repo 內相對路徑 | 本手冊的關係 |
|---|---|---|
| Repo 工作規則 | [`AGENTS.md`](../../AGENTS.md) | 適用專案指示；不以本手冊代替 |
| State | [`.agents/docs/contracts/STATE.md`](../../.agents/docs/contracts/STATE.md) | frame、truth/estimate、時鐘與 state 欄位 |
| Dynamics | [`.agents/docs/contracts/DYNAMICS.md`](../../.agents/docs/contracts/DYNAMICS.md) | rotors、慣量、motor profile 與來源 |
| Geometry | [`.agents/docs/contracts/GEOMETRY.md`](../../.agents/docs/contracts/GEOMETRY.md) | 全機碰撞、patch、有限板面與法向 |
| Control | [`.agents/docs/contracts/CONTROL.md`](../../.agents/docs/contracts/CONTROL.md) | Reference/CTBR/Allocation/authority/units |
| Evaluation | [`.agents/docs/contracts/EVALUATION.md`](../../.agents/docs/contracts/EVALUATION.md) | 共同 native 評分語義，不准 RL 或 Non-RL 私自改成功定義 |
| Feasibility | [`.agents/docs/contracts/FEASIBILITY.md`](../../.agents/docs/contracts/FEASIBILITY.md) | screening、預測、continuation 與 uncertainty |
| 契約索引 | [`.agents/docs/contracts/README.md`](../../.agents/docs/contracts/README.md) | 六份草案身份、owner 和 status |
| Handover | [`.agents/docs/G0_HANDOVER.md`](../../.agents/docs/G0_HANDOVER.md) | snapshot、control authority、ACK、Scenario Set |
| Onboard 設計 | [`onboard/.agents/docs/DESIGN.md`](../../onboard/.agents/docs/DESIGN.md) | RK3576 與 PX4 分工；不是算法 source |
| Non-RL 實際候選配置 | [`components/rm27_non_rl/configs/asm2_contact_recovery.json`](../../components/rm27_non_rl/configs/asm2_contact_recovery.json) | 數值需按 profile 身份解讀，不是 universal constants |

**Owner 不變**：主 Repo 管 shared contracts 與整合；`rm27_sim` 管 canonical physics、contact scorer、replay；`rm27_non_rl` 管規劃／追蹤／恢復與 controller adapter；`rm27_RL` 管 policy／訓練與 action adapter；`rm27_drone_px4` 管實際 flight allocation。不要在 `docs/control/` 寫第二套獨立命令 schema。

### 15.2 論文與官方文件

| 證據 | 可借鑑的機制 | 不應誇大的範圍 |
|---|---|---|
| [Fast-Perching / Ji et al. 2022](https://arxiv.org/abs/2203.01061)；[作者 Repo](https://github.com/ZJU-FAST-Lab/Fast-Perching) | flexible terminal states、duration、tangent relative velocity、SE(3) 幾何規劃 | perching/attachment 不是 RM27 touch–leave–recover 全鏈證明 |
| [PerchRL / Lu et al. 2026](https://arxiv.org/abs/2606.03441) | PPO、state → vision fine-tune、歷史／active perception、CTBR agile perching | 主要是附著任務；本輪未核實有完整可重現官方 trainer 或 RM27 recovery |
| [Powerline Perching / Paneque et al. 2022](https://arxiv.org/abs/2202.06434)；[作者 Repo](https://github.com/grvcPerception/pa_powerline_perching) | individual rotor thrust 與 recovery-aware trajectory planning | 已規劃 recovery ≠ 已驗證真實 impact 後閉環恢復 |
| [Watterson & Kumar, Hopf Fibration Control](https://doi.org/10.1007/978-3-030-28619-4_20) | 推力方向 + 剩餘 twist，透過多圖建立姿態控制 | 不是接觸規劃器／CTBR 命令層 |
| [Mellinger & Kumar, Minimum Snap](https://doi.org/10.1109/ICRA.2011.5980409) | differential flatness、minimum snap trajectory | 需檢查馬達動態與 contact hybrid dynamics |
| [PX4 VehicleRatesSetpoint](https://docs.px4.io/main/en/msg_docs/VehicleRatesSetpoint) | FRD rate + normalized thrust | 不是以 N 直接代表 collective thrust |
| [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard) | position/velocity/attitude/body-rate 等模式、估測需求 | 不代表特定 firmware/config 已經現場驗收 |
| [RM27 Space / 最新狀態](https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf)、[研究頁](https://chatgpt.com/space/page_0a564a87a108819181a5e0f450e3283b)、[完整交接](https://chatgpt.com/space/page_00cd7d6cc7648191a12b9ae354d8caca) | 2026-11-17 的任務、研究與進度上下文 | 不能代替 2026-11-28 主機讀回與最新 run |

來源性質：本手冊中的微分公式與單點碰撞推導為**在明示假設下的力學推論**，不是由原論文逐句照抄；論文條目只支持其自身宣稱的任務與方法。`PerchRL`、`Fast-Perching` 的原始程式可用程度與 RM27 正式移植分開記錄。

## 16. 未知事項、待確認與最小驗證順序

以下不是阻止本手冊成立的問題，而是**真正落地前需要先釐清**的參數／接口：

| 優先 | 欠缺的證據或決定 | 若未知會影響甚麼？ |
|---|---|---|
| P0 | 現在 5060／4090 哪個 branch、HEAD、dirty、source-lock、native config？ | 歷史成果是否仍是目前採用基線，避免錯誤宣稱已完成 |
| P0 | 實際 COM、底部有效 contact patches、碰撞 hull、板有限幾何與禁止部位 | 中心對齊、接觸點速度、邊緣掃掠與安全間隙 |
| P0 | 正式 PX4 版本、FRD/NED 轉換、thrust adapter、rate loop 和 allocator profile | Hopf/CTBR reference 能否變成期望 rotor output |
| P1 | 真機 motor/prop/ESC 推力曲線、時間常數、上下轉速不對稱、電壓變化 | 減速、轉姿態、退離與止跌可行性 |
| P1 | 真相機／IMU 時間、標定、估測健康與碰後重初始化 | 接觸後是否仍有可信可用 state |
| P1 | Contact material、反彈/摩擦/柔性／多點接觸與 solver 有效性 | 從碰前狀態推算可靠碰後分布 |
| P1 | 實際可用高度、板側空間、速度／位置框、正式 contact 的合法速度區間 | 可恢復集合與真機安全退出 |

**推薦的研究順序（不自動授權執行）**：

1. 找一條已知成功 witness 與一條代表性 FAIL，固定模型、配置、scorer 與原始歷史。
2. 做 *paper physics audit*：全過程畫 `F, b3, omega, motor, point velocity, min-clearance, z`；先解釋發生了甚麼。
3. 確認能穩定重現 baseline；分離 physical model、controller delay、event detector、estimator 問題。
4. 比較至少兩個明確候選的 recoverable-contact state / handover choices；不靠降低 gate 讓結果轉綠。
5. 才決定何時擴 RL observation/reward/reset，或 Non-RL terminal/time/recovery planner；重大接口／架構改動與實飛先取得確認。

## 17. 推導、示例與快速自測

### 17.1 快速例子：為甚麼早轉時仍能撞到板？

一個**簡化物理示例**，假設接近速度 `ν0=0.60 m/s`、接觸速度 `νf=0.10 m/s`、末段恆定向外制動加速度 `u=2.0 m/s²`，則：

\[
 d=\frac{0.60^2-0.10^2}{2(2.0)}=0.0875\ \mathrm m,\quad
 t=\frac{0.60-0.10}{2.0}=0.25\ \mathrm s.
\]

這說明速度**仍朝板**，推力／加速度**已朝外**，可以正好在板面碰到。若最後 `0.25s` 沒有向上推力、初始垂直速度為零，理想落高約 `0.5*g*0.25²≈0.307m`，強調需提前預留高度；這**不是**宣稱 RM27 允許這種落高或應採用這組參數。

### 17.2 快速例子：回正中途比最後更危險

若只是圓盤示意 `ℓ=0.04m`、`r=0.07m`，不動質心完成 `0→90°` 回正所需固定向外間隙為：

\[
 D_* = \sqrt{0.04^2+0.07^2}-0.04 \approx0.04062\ \mathrm m.
\]

最後水平姿態僅需 `D≥r-ℓ=0.03m`，所以單看開始／結束 pose 都安全，仍可能在**中間角度**碰撞。實際外殼應由完整 sweep validation 處理。

### 17.3 十個判斷題（附答案）

| 問題 | 正確判斷 |
|---|---|
| Hopf 是 PX4 物理命令介面嗎？ | **否**，主要是姿態構造／控制方法；CTBR 才是命令抽象。 |
| 已有 CTBR 就完全不需姿態控制嗎？ | **否**，上層仍需決定動作；低層仍需 rate feedback 與分配。 |
| `j=0` 表示飛機三軸角速度都為 0？ | **否**，不能限制繞推力軸 spin。 |
| 質心速度很小就代表接觸點速度小？ | **否**，還有 `R(ω×r)`。 |
| 底面中心對準就保證全機不碰板？ | **否**，有 finite board、forbidden hull 與 swept geometry。 |
| 碰前 `ω=0` 就保證碰後 `ω=0`？ | **否**，偏心／切向／多點衝量會改變它。 |
| 回到水平姿態就等於停住下落或退離速度？ | **否**，仍需平移制動。 |
| 集體推力越大，回正差動力矩一定越大？ | **否**，接近所有 rotor 飽和會減少差動空間。 |
| PerchRL 附著成功代表 RM27 復飛成功？ | **否**，兩者終端任務不同。 |
| 重播成功、solver success 或 PPO reward 上升可等於 Native full PASS？ | **否**，驗收必須在同一連續物理 rollout 下按原 gate 判定。 |

---

### 文件維護規則

- **工程事實**：Repo、Commit、實際配置、run manifest、原始 ULog/telemetry、native scorer 是主要證據。
- **專案決策與研究史**：RM27 Space 與 Obsidian Vault；要附事件日期與來源身份。
- **研究教學**：本手冊；容許清楚標註的推導和示例，不直接改寫正式契約。
- 當新證據否定舊結論，應寫明「舊結論、條件、新證據與更新日期」，不要清除可重現的 FAIL/witness。
- 若需要把本手冊轉成正式接口或控制器實作，先核對實際 `AGENTS.md`、活動 PLAN、branch/dirty 與 Contracts，並取得重大變更的確認。
