# RM27｜飛行、末端姿態調整、接觸與恢復：物理、控制及研究手冊

> **用途**：RM27 全專案共用的教學／設計導讀，適用於 **RL、Non-RL、Navigation、Simulation、PX4、Onboard**，用於反覆理解「飛機究竟怎樣飛、為甚麼這樣控制、接觸後如何恢復」。  
> **文件性質**：`EXPLANATORY / RESEARCH GUIDE`；**不是**新的正式 SPEC、Contract、活動 PLAN、可飛行控制命令，也不批准改動任何現行 gate。  
> **版本**：2026-11-28 文獻整合版 v3；以 20 章增補版 v2 為基礎，新增 §21 與獨立文獻深讀報告索引。Notion RL 研究方案、Plan A/B/C 及原覆蓋表均保留。  
> **v3 新增證據範圍**：實讀使用者上傳的 [RM27 文獻逐篇深讀 v2](literature/RM27-literature-deep-read-v2.md)，保持其原編號、內容、核查邊界與失敗證據；本輪未重新查閱 36 篇論文原件或上游程式，未重跑工程試驗。以下為 v2 的來源核查紀錄。  
> **v2 證據範圍**：本輪實讀 Notion 正文與原報告附錄、三份方案附件、RM27 Space「目前狀態與協作」及「RL、Non-RL 與恢復研究」正文，並在 GitHub commit `40ebadfc9c14c25d7f0837bed256259eb798d216` 讀取八份相關檔案。歷史實驗主要仍是 2026-11-17 技術基準及其後交接的**文件回報**；沒有登入 4090／5060、重跑訓練／飛行、取得最新 ULog 或查閱實際 Obsidian Vault。  
> **閱讀建議**：先讀 §1–§4、§6–§10，建立整套動作的物理理解；Hopf／CTBR 看 §5；論文怎樣產生動作看 §18；RL 研究方案與 Plan A/B/C 看 §19；是否覆蓋本次討論看 §20。  
> **插圖**：全文的公式、解釋及 Mermaid 圖均在此 MD。ZIP 另附四組精確靜態圖與離線互動頁；圖中數字是教學示例，並非 RM27 已測參數或真實 telemetry。

---

## 目錄

1. [這份手冊的定位與五個結論](#s1)
2. [RM27 真正要完成的完整任務](#s2)
3. [物理狀態、任務階段、控制權、接觸與估測健康](#s3)
4. [統一座標與四旋翼動力學](#s4)
5. [Hopf fibration、Differential Flatness 與 CTBR](#s5)
6. [飛機從正常接近到接觸，實際如何動](#s6)
7. [指定接觸點、有限板面與機體掃掠](#s7)
8. [碰撞衝量與碰後狀態](#s8)
9. [退離、回正、垂直止跌與水平制動](#s9)
10. [可恢復接觸狀態：如何從碰後反推碰前](#s10)
11. [任務狀態機與控制權切換](#s11)
12. [RL 與 Non-RL 的角色與公平比較](#s12)
13. [RM27 已有證據、數值與不可混淆的範圍](#s13)
14. [一個完整動作的物理複盤要怎麼做](#s14)
15. [來源與現有 Repo 文件的分工](#s15)
16. [未知事項、待確認與最小驗證順序](#s16)
17. [推導、示例與快速自測](#s17)
18. [原始論文究竟怎樣令飛機飛成那樣？](#s18)
19. [納入你的 RL 研究方案：把物理理解接到學習與控制選型](#s19)
20. [本次討論的覆蓋對照、修訂紀錄與查閱方式](#s20)
21. [36 篇文獻深讀報告與研究證據索引](#s21)

---

<a id="s1"></a>

## 1. 這份手冊的定位與五個結論

**重要提醒：`docs/control/` 不是 `rm27_non_rl` 的私人文件夾。** 它在主 Repo 下，負責跨元件的**共用控制知識與因果說明**。演算法實作、當輪 PLAN、原始實驗與正式 Contracts 仍由各自現有位置管理。

先記住五件事：

1. **速度不是推力方向。** 機體底面轉向直立板時，仍可因剩餘慣性繼續朝板移動；此時推力通常朝離板方向，對前進速度起制動作用。
2. **姿態、速度、高度不能獨立指定。** 大幅傾斜會把向上的推力變成水平推力；要在接觸時到達指定姿態，必須安排好接觸時間、剩餘動量和可損失高度。
3. **接觸點不等於質心。** 接觸點速度包含平移與旋轉；回正過程中最靠板的外殼／槳框，甚至可能比質心更快靠近板面。
4. **碰到板不等於恢復成功。** 衝擊可能造成新的角速度；接觸檢測、退離、角速度制動、回正、止跌、水平制動、穩定保持是不同目標。
5. **真正要找的是「可飛到、可合法接觸、碰後可恢復」的狀態集合。** RL 與 Non-RL 是兩條生成控制動作的方法，不是兩套不同的物理世界與驗收標準。

**不要把本文的解析示例當成 RM27 採用的控制律。** 公式代表特定假設下的機理；部署與認證須以真正的 Repo、型號、電機配置、記錄及實測結果為準。

<a id="s2"></a>

## 2. RM27 真正要完成的完整任務

RM27 要研究的是：**從導航實際能到達的帶速狀態，自主選擇接管時機，完成指定機腹接觸、安全分離、恢復飛行及重新取得任務能力。** 要先弄清這套運動，再比較 RL 與 Non-RL 如何產生它。

任務範圍必須帶日期。11/17 歷史目標還包含低電返庫精降與輪換；[Space 目前狀態與協作](https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf) 的 **11/28 更新**記錄，依總倉交接，返航入塢、舊精準降落與多機排程已延後。這是最新已讀的交接回報，並非本輪直接核對遠端主機所得的驗收。不要把長期目標當成目前全部已實作或本季必交範圍。

```mermaid
flowchart TD
    N["搜尋與帶速導航"] --> H{"狀態適合接管嗎"}
    H -->|調整| N
    H -->|接受| A["減速與末端姿態調整"]
    H -->|退出| X["已驗證的退出動作"]
    A --> C["指定部位合格接觸"]
    C --> R["建立淨空與恢復飛行"]
    R --> S["持續穩定與估測有效"]
    S --> N
```

箭頭表示因果依賴；退離、回正、止跌、制動可以部分同時發生。流程中的任何階段都不因畫在圖上就成為已驗證能力。`Q_complete` 通過後能否重新導航、再次執行，還要另查 continuation；一次保持成功不等於同架次循環已完成。

**綠燈與板面是兩個幾何目標。** 綠燈可提供搜尋、追蹤或視線方向；接觸需要板面位置、法向、有限邊界與禁止區域，須靠明確幾何／標定或可用估測。單點影像通常不能獨自決定完整三維板姿態。

Fast-Perching、PerchRL 的主要終點是附著／停棲；RM27 還要求在接觸後繼續飛行。其方法可提供進場與姿態調整的線索，但附著成功不構成 RM27 的分離、恢復與後續導航證據。詳見 §18。

<a id="s3"></a>

## 3. 物理狀態、任務階段、控制權、接觸與估測健康

| 名稱 | 要回答的問題 | 代表欄位／例子 |
|---|---|---|
| **Physical State** | 現在飛機實際如何運動？ | `p, v, R, omega, rotor_thrust/speed, applied_command` |
| **Mission Phase** | 任務正進行到哪個階段？ | `NAV`, `HANDOVER`, `AGILE_CONTACT`, `SEPARATE`, `RECOVER`, `RETURN` |
| **Control Authority** | 誰現在有權發指令？ | Navigation／RL／Non-RL／Recovery／PX4 safety，含 lease、時間、ACK |
| **Contact / Geometry State** | 已碰到哪裡？還有哪些部位可能回撞？ | native contact pairs、板面間隙、接觸衝量、separated |
| **Estimation Health** | 控制器此刻可相信哪些量？ | sensor timestamp、EstimatedState、covariance、validity、epoch、reset |

**Ground Truth（GT）≠ EstimatedState ≠ PolicyObservation。** GT 可用於獨立評分與產生模擬感測器；如果 Policy 直接吃 GT，就不能稱為已具備真感測閉環自主飛行資格。

若要做接觸後從完整 snapshot 分支的物理研究，單有 `(p,v,R,omega)` 也不夠：還要保留 motor activation、held commands、controller internal state、sensor / estimator history、time/epoch，以及必要的接觸變形或 solver state。分支實驗是 counterfactual，不會自動增加 end-to-end 成功分母。

<a id="s4"></a>

## 4. 統一座標與四旋翼動力學

### 4.1 本文教學採用的座標

為方便從物理直覺理解，**本文公式**採用世界 `W` 的 **Z-up** 與機體 `B` 的 **FLU（前、左、上）**：

- 世界 `e_z=(0,0,1)` 向上，重力加速度為 `-g e_z`；
- `R = R_WB`：**機體座標 → 世界座標**；
- `b_3 = R e_3`：推力軸世界方向；一般直立四旋翼推力沿機體 `+Z`；
- 板面 outward normal `n` **從板面指向飛機所在的自由空間**；接近板面時 `nᵀ v_rel < 0`；
- **本文推導明確以質心 COM 為原點**：`p`、`v` 是 COM 的世界位置與速度；所有 `r_c` 從 COM 量起；`omega` 是**機體座標**角速度。若 Repo State 登記的是另一個 body origin，必須先按 §4.6 轉換，不能只改欄位名稱。
- `J` 是**慣量矩陣**，`I_3` 是單位矩陣，`P` 或 `𝒫` 是**衝量**，避免混淆。

**與 Repo Contract 的邊界**：本專案 `.agents/docs/contracts/STATE.md` 的**提議中的共享交換表示**是 `NED` 世界／`FRD` 機體／Hamilton `wxyz`；目前原生 Sim／Non-RL 多為 Z-up／FLU。真實 adapter **必須明確轉換**，不能直接把本手冊的 `+Z` 推力當作 PX4 `thrust_body[2]` 的正號。在 NWU↔NED 與 FLU↔FRD 對齊的特定註冊前提下，可使用 `D=diag(1,-1,-1)`；若世界起點與 heading 尚未註冊，光有這個矩陣並不夠。

### 4.2 自由飛行的六自由度模型

忽略空氣阻力與接觸力：

$$
 m\ddot p = F b_3 - mg e_z,\qquad b_3=Re_3,\qquad F=\sum_{i=1}^4f_i.
$$

以 `u=F/m` 表示**質量歸一化推力**（單位 m/s²），則：

$$
 a=\ddot p=u b_3-ge_z.
$$

機體轉動：

$$
 \dot R=R[\omega]_\times,\qquad
 J\dot\omega+\omega\times(J\omega)=\tau.
$$

**欠驅動**表示只有一根主要推力方向；不能獨立指定任意三維平移加速度與任意姿態。機體旋轉與減速必然耦合。

### 4.3 怎樣由四顆電機產生推力與力矩？

對 rotor `i`，位置 `r_i`、推力方向 `a_i`、推力大小 `f_i ≥ 0`：

$$
 F_B=\sum_i a_i f_i,\qquad
 \tau_B=\sum_i\left((r_i-r_{COM})\times a_i f_i+\tau_{reaction,i}\right).
$$

本式允許 `r_i` 與 `r_COM` 從同一任意 body 原點量起；沿本文 COM 原點慣例時 `r_COM=0`，不要重複扣除偏移。

可以整理為四旋翼分配關係 `w=A f`，其中 `w=[F, tau_x, tau_y, tau_z]ᵀ`，但 **`A` 的列與 rotor 順序、位置、旋向、力臂、推力符號、反扭力係數有關**。切勿死背「Motor 1 加速就抬頭」這類未標註座標與順序的語句。

在簡化的對稱機、只看 pitch 的例子裡，令前後**兩顆之合力**為 `F_front`、`F_rear`，有效力臂為 `L`，採 FLU 符號：

$$
 F=F_{front}+F_{rear},\qquad \tau_y=L(F_{rear}-F_{front}).
$$

因此改變前後推力差 → 角加速度；當差動力矩回到零，**已存在的角速度不會立刻歸零**。要在接觸時低角速度，必須在抵達目標姿態前**反向煞轉**。

### 4.4 為甚麼「滿推力」和「快速回正」可能衝突？

假設四顆各有上限 `f_max`、下限零，在對稱 pitch 模型中：

$$
 |\tau_y| \le L\min(F,4f_{max}-F),\qquad 0\le F\le4f_{max}.
$$

當 `F` 接近四顆全部滿推力，無法在**維持相同總推力**時再讓某組電機增加推力製造差動；要得到更大 torque，通常須放棄一部分 collective thrust。實際多軸同時分配、最小怠速、slew/current/voltage 限制只會使可行集合更複雜。**各軸單獨有上限，不等於可以同時達到各自上限。**

### 4.5 馬達指令與真實推力之間有動態

簡化 rotor-speed 模型：

$$
 f_i\approx k_f\Omega_i^2,\qquad \dot\Omega_i\approx(\Omega_{i,cmd}-\Omega_i)/\tau_m.
$$

另一種是 force-lag proxy：

$$
 \tau_f\dot f_i=f_{i,cmd}-f_i.
$$

**兩者不可直接互換**：先過濾 RPM 再平方，不等於先平方再過濾 force。RM27 在目前已讀的 ASM2 proxy 中使用 **force-target + force activation**，歷史 `0.04 s` lag 是假設／代理參數，**不能說實機 RPM 一階響應已量得 40 ms**。電機實際結果還受到電池電壓、ESC、槳葉與上/下轉速反應差異影響。

### 4.6 原點、符號與可量測狀態：避免把正確公式套錯資料

| 符號 | 本文定義 | 單位／重要限制 |
|---|---|---|
| $p,v,a,j,s$ | COM 位置、速度、加速度、jerk、snap | m、m/s、m/s²、m/s³、m/s⁴；自由飛行分段內求導 |
| $R,q$ | body → world 旋轉；Hamilton scalar-first 四元數 | $R\in SO(3)$；$q=[w,x,y,z]$，不是 Euler angles |
| $\omega,\tau,J$ | body frame 角速度、力矩、COM 慣量 | rad/s、N·m、kg·m² |
| $F,u$ | 總推力、質量歸一化推力 $u=F/m$ | N、m/s²；與 normalized throttle 分開 |
| $n,p_s$ | 指向自由空間的板法向、板上目標點 | $\|n\|=1$；點與法向所用 frame 必須一致 |
| $v_n,\nu$ | 有號法向相對速度、正的接近速率 | $v_n=n^Tv_{rel}$；接近時 $\nu=-v_n>0$ |
| $r_c,\ell$ | COM 到材料點的 body 向量、底面中心偏移 | m；只有指定幾何成立才可用 $r_c=-\ell e_3$ |
| $\mathcal P$ | 世界座標碰撞衝量 | N·s，不是接觸力 N |

若 State 使用原點 $O$，COM 在 body 固定偏移 $r_{OC}$：

$$
p_C=p_O+Rr_{OC},\qquad
v_C=v_O+R(\omega\times r_{OC}).
$$

若一個材料點從 $O$ 量起為 $r_{OP}$，改用 COM 公式時應取 $r_{CP}=r_{OP}-r_{OC}$。兩種寫法都可得到相同點速度；不能把 COM 速度和從 $O$ 量起的力臂混用。轉動方程的 $J$ 也必須對應 COM；實際 proxy 用對角慣量，不代表原生剛體的完整慣量沒有非對角項。[R-STATE] [R-DYN]

同一個「狀態」還有資訊來源差別：轉速感測值、由已生效命令積分的 motor estimate、simulator actual activation，是三種不同資料。估測器若不知道碰撞後的真實速度，控制器也不會因物理公式寫得完整就立刻知道它。記錄 `source、timestamp、frame、validity`，和數值本身同樣重要。

接觸瞬間，理想剛體的 $p,R$ 連續，$v,\omega$ 可跳變；馬達轉速不會因無限短的法向衝量直接變成另一個目標值。這正是碰前 motor state 必須成為恢復研究條件的原因。

<a id="s5"></a>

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
    S["Estimated State + Target Geometry"] --> SEL{"上層方法"}
    SEL -->|Non-RL| P["Trajectory Planner / Tracker"]
    P --> H["Flatness 與可選 Hopf 姿態構造"]
    H --> AC["Attitude / Rate Setpoint Generator"]
    SEL -->|RL| RL["RL Policy"]
    AC --> C["Shared Physical CTBR Semantics"]
    RL --> C
    C --> AD["Unit / Frame / Thrust Adapter"]
    AD --> RC["PX4 Rate Controller"]
    RC --> AL["Actual Control Allocation / Mixer"]
    AL --> M["ESC + Motors + Propellers"]
    M --> PL["Plant + Contact Dynamics"]
    PL --> ES["State Estimator"]
    ES --> S
```

**關鍵**：某些實際 Non-RL controller 可以直接產生 rate setpoint 而不必使用 Hopf。不要為了名詞漂亮而強行插入沒有收益的姿態構造層。

### 5.2 位置曲線為何能控制姿態？

由 `a=u b_3 - g e_z`，定義 `h=a+g e_z`。在 `u=||h||>0` 下：

$$
 \boxed{u=\|h\|,\qquad b_3=h/\|h\|.}
$$

所以**加速度決定推力大小與推力軸方向**（尚須另一個自由度才是完整姿態）。再對時間微分：

$$
 j=\dot a=\dot u\,b_3+u\dot b_3,\quad
 \boxed{\dot u=b_3^\top j,\qquad \dot b_3={(I_3-b_3b_3^\top)j\over u}.}
$$

- jerk **平行**推力軸的分量：主要改變推力大小；
- jerk **垂直**推力軸的分量：改變推力軸的轉向速度；
- `j=0`：使推力軸瞬時不轉向的充分條件，**不是必要條件**，也**不能**限制繞 `b_3` 的 spin；
- 推力軸轉動速度：`||dot b_3|| = sqrt(omega_x² + omega_y²)`（body `z` 軸自轉不改變這根軸）；
- 下一階 snap `s=dot j` 會影響角加速度／力矩需求，但控制律和 yaw/twist 的導數也必須一併考慮。

若 `u=0`（純自由落體），此 flatness 反推對推力軸失去定義。**接觸期間**另有外部接觸力，不能把接觸加速度直接代進自由飛行的反推式。

### 5.3 Hopf 為甚麼還需要另一個角？

推力方向 `b_3` 只給出兩個自由度。保持同一根 `b_3` 不動，整架機仍能**繞這根軸旋轉**，從而改變機頭、相機、底面邊緣的姿態。Hopf fibration 把單位四元數 `q∈S³` 映到 `b_3∈S²`；同一方向對應一圈剩餘姿態（fiber `S¹`）。

一張局部姿態圖（scalar-first Hamilton quaternion，`d=b_{3,d}`，`d_z != -1`）可寫成：

$$
 q_N={1\over\sqrt{2(1+d_z)}}[1+d_z,-d_y,d_x,0]^\top,
 \qquad q_d=q_N\otimes q_z(\psi_H).
$$

其中 `q_z(ψ_H)` 表示**繞機體推力軸**的剩餘 twist。這個 `ψ_H` **不是**大傾角下的普通世界水平 Euler yaw。`q_N` 在完全向下方向有 chart singularity；完整 HFCA 使用多圖切換，並不表示物理上可以瞬間反轉或無視馬達限制。若 `q_d(t)` 已生成，body-rate feedforward 可從四元數導數取得；§5.5 明定左右乘與計算式。

### 5.4 CTBR 到 PX4 要經過 adapter

在共享 `.agents/docs/contracts/CONTROL.md` **提議中的物理語義**：

`DirectCTBR = [collective_thrust_N, body_rate_sp_B_rad_s]`。

但 PX4 `VehicleRatesSetpoint` 的 `roll/pitch/yaw` 是 **FRD 的 rad/s**，`thrust_body[3]` 是 **normalized body thrust**；普通多旋翼的 `thrust_body[2]` 一般是負的 throttle demand。它**不是**直接以 N 表示的 `F`；也不是 4 顆 rotor 的 force target。需要對應已識別的 thrust curve、PX4 版本、控制模式、座標系、限幅及 time/authority。來源：[PX4 官方 VehicleRatesSetpoint](https://docs.px4.io/main/en/msg_docs/VehicleRatesSetpoint)、[Offboard](https://docs.px4.io/main/en/flight_modes/offboard)。

單一物理 CTBR vector 即使數值相同，在 **Isaac/MuJoCo proxy、PX4 SITL、真實 PX4** 中也不保證輸出相同，因 inner loop、allocation、馬達動態與限幅不同。必須記錄有效 profile、控制版本與 motor response。

### 5.5 Hopf 的完整計算：方向、twist、角速度各是甚麼？

先不要把「Hopf 控制器」想成另一種電機命令格式。它要解決的是：**已知希望的推力軸 $d=b_{3,d}$，怎樣選出完整且能平順追蹤的姿態？** $d$ 有兩個自由度；還缺一個繞自身推力軸的轉角。以下是我們以已聲明四元數慣例重建的教學推導，HFCA 的多圖背景見 [P-HOPF]；不是宣稱 RM27 已採用此控制器。

令 $d=(a,b,c)$、$a^2+b^2+c^2=1$。北圖的基底與剩餘 twist 為：

$$
q_N(d)=\frac{[1+c,-b,a,0]^T}{\sqrt{2(1+c)}},\quad c\ne-1,
$$

$$
q_z(\psi_H)=[\cos(\psi_H/2),0,0,\sin(\psi_H/2)]^T,
\qquad q_d=q_N(d)\otimes q_z(\psi_H).
$$

右乘 $q_z$，表示先在 body 軸定義剩餘旋轉，再由 $q_N$ 放到指定世界方向。這保留 $R(q_d)e_3=d$，但會旋轉機頭／相機／底面邊的方向。因此，接觸中心與法向都對上時，仍可能因 twist 不同而越出有限板邊界。

![推力方向與 Hopf twist](assets/02-hopf-direction-twist.png)

圖是單一姿態族的幾何示例；相同推力軸可以對應很多完整姿態。離線互動頁可調方向與 twist，另顯示機頭的水平投影 heading。

**一個可手算的反例。** 取 $d=(\sqrt{3/8},\sqrt{3/8},1/2)$、$\psi_H=0$，得到

$$
q_d=(0.8660254,-0.3535534,0.3535534,0),
\quad
R_d=\begin{bmatrix}
0.75&-0.25&0.612372\\
-0.25&0.75&0.612372\\
-0.612372&-0.612372&0.5
\end{bmatrix}.
$$

機頭 $b_1=R_de_1$ 的水平投影 heading 是 $\operatorname{atan2}(-0.25,0.75)=-18.435^\circ$，並非零。只有在相應特殊姿態／定義下，$\psi_H$ 才會與常用水平 yaw 相同；機頭垂直時，水平 heading 本身就可能沒有定義。

對 Hamilton、body→world 四元數，

$$
\dot q_d=\tfrac12 q_d\otimes[0,\omega_d]^T,
\qquad
\boxed{\omega_d=2\operatorname{vec}(q_d^{-1}\otimes\dot q_d).}
$$

所以要先有**隨時間連續的** $d(t)$ 與 $\psi_H(t)$，才能產生角速度參考。北圖的軸向角速度還有方向改變造成的一項：

$$
\omega_{d,3}=\dot\psi_H+\frac{b\dot a-a\dot b}{1+c}.
$$

例如推力方向在固定傾角 $\theta$ 上以方位角 $\phi$ 繞行，$\omega_{d,3}=\dot\psi_H-(1-\cos\theta)\dot\phi$。因此，**固定 Hopf twist 參數不一定等於 body yaw rate 為零**。反過來，固定推力方向且 $\dot\psi_H=0$ 時，才可由這組參考得到全角速度為零。

北圖在完全倒置 $c=-1$ 不定義；一個可用的南圖為：

$$
q_S(d)=\frac{[-b,1-c,0,a]^T}{\sqrt{2(1-c)}},\quad c\ne1.
$$

在兩圖重疊且 $(a,b)\ne(0,0)$ 時，為保持同一姿態，可用

$$
\psi_S=\psi_N+2\operatorname{atan2}(a,b)\pmod{2\pi}.
$$

這個轉換式由上述兩個自選基底直接推出。真正實作需處理角度 unwrap、$q$ 與 $-q$ 的同姿態符號、twist 及其導數轉換與切圖 hysteresis；只切 quaternion 而不維持 rate 連續，仍會製造命令跳變。多圖避免表示法在特定方向退化，**不增加實體機的推力或力矩**。$u=0$ 時無法從加速度反推推力方向，是另一個不同問題。

### 5.6 從位置曲線一路到四顆馬達，中間還缺哪些環節？

對自由飛行參考，二階導數提供推力方向；三階導數提供轉軸速度；四階導數與 twist 導數影響力矩。完整關係是：

$$
\dot b_3=R(\omega\times e_3),\qquad
\ddot b_3=R\big[\dot\omega\times e_3+\omega\times(\omega\times e_3)\big],
$$

$$
s=\ddot u\,b_3+2\dot u\,\dot b_3+u\ddot b_3,
\qquad
\tau=J\dot\omega+\omega\times J\omega.
$$

![加速度與 jerk 的幾何分工](assets/01-flatness-jerk.png)

圖中 $j_\parallel$ 改推力大小，$j_\perp$ 轉動推力方向。$j=0$ 足以讓推力軸瞬時不轉，但不能獨自指定整機的 twist。位置、速度甚至加速度連續，並不保證 rate／torque 需求在拼接處可實現：垂直於推力軸的 jerk 分量跳變可要求 rate 跳變，較大的 snap 可要求很大的角加速度。

實際飛機偏離參考時，tracker 還要回授修正。例如一種常見的平移設計先形成

$$
h_{cmd}=a_d+ge_z+K_p(p_d-p)+K_v(v_d-v),
$$

再由它形成期望方向。當實際 $b_3$ 還未轉到位，當下可產生的力仍沿**實際**軸；某些控制器取推力投影，某些採不同分配與飽和處理，不能一律把 $F=m\|h_{cmd}\|$ 當成實機已完成所需三維加速度。

| 層級 | 輸入 → 輸出 | 需要驗證甚麼 |
|---|---|---|
| Planner／Policy | 任務、可用狀態 → 軌跡或 action | 接觸與碰後目標是否可達 |
| Flatness／Hopf（可選） | 軌跡導數、twist → $R_d,\omega_d,F_d$ | 非零推力、表示連續、rate／torque 可行 |
| Attitude tracking（若存在） | 姿態誤差、feedforward → body-rate 或 torque | 誤差回授、耦合、限幅 |
| Rate loop | body-rate setpoint 與估測 → torque demand | 跟蹤帶寬、積分器、anti-windup |
| Allocation | collective 與 torque → rotor demands | 多軸耦合飽和、優先級、馬達順序 |
| Motor dynamics | 有效命令 → 實際 rotor thrust | 電壓、延遲、slew、實測推力曲線 |

RL 直接輸出 CTBR 時，可以沒有獨立的顯式 attitude controller；policy 自己根據姿態與速度決定 rate setpoint，但 body-rate feedback、分配和馬達物理仍存在。HFCA 類控制器也可能直接輸出 torque，不必強制繞經 CTBR。比較方法時應比較完整閉環及其低層版本，不能把 Hopf 與 CTBR 當作互斥算法。[R-CONTROL] [P-PX4]

<a id="s6"></a>

## 6. 飛機從正常接近到接觸，實際如何動

假設一個**側視示例**：板在右邊；`+x` 朝板、`+z` 向上，飛機仍以 `v_x>0` 接近；`θ>0` 表示推力軸逐漸從向上轉向左側／離板方向，則：

$$
 \boxed{\ddot x=-u\sin\theta,\qquad \ddot z=u\cos\theta-g.}
$$

此示例中，速度箭頭朝右、推力箭頭可以朝左，兩者並不矛盾。推力決定加速度；當前速度由此前整段加速度積分而來。四旋翼以剩餘動量靠近板，並同時用朝外推力消耗該動量。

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

$$
 d={\nu_0^2-\nu_f^2\over2u}, \qquad t={\nu_0-\nu_f\over u}.
$$

這**不是**完整早轉規劃公式；實際 `u(t)`、`θ(t)`、contact-point rotation、延遲與幾何都要算進去。起轉距離應是**整段機動可行性**的結果，不能單靠「距離 0.6 m 就開始」。

### 6.1 推廣到斜板：真正重要的是法向，不是單一角度名字

垂直板側視圖只是容易理解的例子。對任意固定板，當 $b_3=n$，令 $n_z=e_z^Tn$：

$$
\boxed{a_n=n^Ta=u-gn_z,\qquad a_z=e_z^Ta=un_z-g.}
$$

同時，板面切向加速度是

$$
a_t=(I_3-nn^T)a=-g(I_3-nn^T)e_z.
$$

**方向完全對準板法向時，調 collective 只能改法向那一個方向的力；不能再任意指定板面內的加速度。** 這就是末端切向速度有時需要保留為優化自由度的物理背景。

| 接觸幾何 | $n_z$ | 對齊時的垂直加速度 | 對動作的含義 |
|---|---:|---|---|
| 向上水平面 | $1$ | $u-g$ | 可以用 $u=g$ 支撐重量，但還需消除速度 |
| 朝上斜面 | $0<n_z<1$ | $un_z-g$ | 同樣推力的向上支撐比水平姿態小；切向仍受重力 |
| 垂直面 | $0$ | $-g$ | 正向單軸推力沒有垂直支撐 |
| 頭頂、法向朝下的面 | $n_z<0$ | 小於或等於 $-g$ | 對齊時正推力向下，脫離與回正的高度預算不同 |

若板面與水平面的夾角為 $\alpha$，且取朝上的自由空間法向，才有 $n_z=\cos\alpha$。**使用者提供的名義 27.5° 尚需核對它究竟是板對水平、板對垂直、法向對某軸，還是機體姿態角。** 本手冊不據此猜測 RM27 應轉 27.5° 或 62.5°。

### 6.2 一次寫清楚終端條件：從接觸幾何到平坦輸出

以下都指接觸前的左極限 $t_f^-$，因為碰撞可能使速度跳變；不是把自由飛行導數強行延伸穿過衝擊。

**固定法向、接觸時推力軸不轉的特殊情況。** 若底面中心接觸目標 $p_s$、板面速度為 $v_s$，令 $V=[t_1,t_2]$ 是板面正交切向基底、$\eta\in\mathbb R^2$ 是可調切向速度：

$$
\boxed{\begin{aligned}
p_f&=p_s(t_f)+\ell n,\\
b_{3,f}&=n,\\
v_f&=v_s(t_f)-\bar v_n n+V\eta,\\
a_f&=u_fn-ge_z,\qquad u_f>0,\\
j_f&=0.
\end{aligned}}
$$

$\bar v_n>0$ 是朝板接近的速率。這組式子呈現 Fast-Perching 的核心終端設計思想：接觸位置與法向受到幾何約束，切向速度、末端推力和到達時間保留調整空間；切向速度要付出代價，不必在所有情況硬設為零。正號 $+\ell n$ 是由 $c=p-\ell b_3$ 直接推出，也與作者程式的末端位置處理一致；不要混抄原文中與此幾何不一致的符號。[P-FAST] [P-FAST-CODE]

這仍**不是完整接觸狀態規格**：$j_f=0$ 沒有限制繞 $b_3$ 的 spin，還要指定／評估剩餘 twist、全角速度、實際馬達、板邊餘量與容許撞擊分布。真實跟蹤也不會只因 reference 滿足等式就自動滿足它們。

**一般材料點速度條件。** 底面中心有 $v_c=v-\ell\dot b_3$。若希望 $v_{rel,d}=-\nu n+w_t$、$n^Tw_t=0$，則

$$
\boxed{v_f=v_{surface}(c_f)-\nu n+w_t+\ell\dot b_{3,f}.}
$$

對在一段時間內跟隨轉動法向的情況，還要有 $\dot b_{3,f}=\dot n_f$，因此

$$
j_f=\dot u_f n+u_f\dot n_f.
$$

僅在一個時刻 $b_3=n$，並不自動意味兩者導數相等。要對轉動平台跟隨，不可直接沿用固定法向 $j_f=0$；yaw／twist 還需要與期望接觸幾何相容。

**很容易忽略的一個特例。** 在底面中心、且恰好 $b_3=n$ 時，$n^T\dot b_3=0$，所以該中心的旋轉速度項只沿板面切向；此瞬間其法向速度可與 COM 的相同。但偏離中心的邊緣、姿態還未對齊時的材料點，仍可有很大的旋轉法向速度。這不推翻 §7 的點速度分析，而是幫助定位究竟哪個點先撞上。

### 6.3 電機究竟怎麼輸出：理解相位與反向煞轉，不背固定曲線

沿本章板在右、世界 $+x$ 朝板的側視例，機體最初前方朝 $+x$，body 為 FLU。把推力軸由上轉向左，需要負的 body $\omega_y$。§4.3 的 $\tau_y=L(F_{rear}-F_{front})$ 便給出以下**理想符號關係**：

| 當下控制目的 | 所需角運動改變 | 前後兩組合力的典型關係 |
|---|---|---|
| 開始把底面轉向右側板 | 建立負 $\omega_y$ | $F_{front}>F_{rear}$，產生負 $\tau_y$ |
| 接觸前煞住原有負角速度 | 需要正角加速度 | $F_{rear}>F_{front}$；此時機體可能仍在原方向轉 |
| 已對準且角速度接近零 | 維持當下方向 | 對稱理想無擾動時差動可接近零；collective 仍決定減速與落高 |
| 碰後由壁面姿態回到水平 | 從實際 $\omega^+$ 建立／調整正向回轉 | 常需正 $\tau_y$，但衝擊若已造成很大正角速度，可能應立即煞轉 |
| 快到水平，避免轉過頭 | 降低正 $\omega_y$ | 通常需負 $\tau_y$，即前組較大 |
| 已回正但還向外滑 | 改變水平速度 | 在有足夠淨空後再次傾斜推力方向；姿態水平本身沒有水平制動力 |

這裡比較的是**前兩顆之和與後兩顆之和**，不是未核對的 motor 1／2／3／4 編號。偏航反扭力、roll 修正與非對稱幾何會進一步改變各顆需求。

其因果鏈是：**推力差 → 力矩 → 角加速度 → 角速度積分 → 姿態 → 推力方向 → 平移加速度 → 速度與位置。** 改 thrust difference 並不等於立即改角度；把差動歸零也不等於停止旋轉。需要提前反向施加力矩，並計入 motor lag。固定成功曲線的數值只能對應某個起點與模型，閉環控制器每拍仍應根據實際狀態重算。

單軸、固定可用反向角加速度 $\alpha$ 的理想煞轉估算是 $\Delta\theta_{stop}\approx\omega^2/(2\alpha)$。它只說明為何要提前煞轉：真實 $\alpha$ 會隨 collective、其他軸、慣量與飽和改變，不能當成獨立於推力分配的通用角度門檻。

<a id="s7"></a>

## 7. 指定接觸點、有限板面與機體掃掠

### 7.1 底面中心與質心

底面接觸中心若在 COM 沿機體 `-e_3` 的距離 `ℓ`，則：

$$
 \boxed{c=p-\ell b_3.}
$$

當板面目標中心 `p_s`、自由空間法向 `n`，理想姿態 `b_3=n` 且中心接觸 `c=p_s` 時：

$$
 \boxed{p=p_s+\ell n.}
$$

這只是**理想中心幾何**：實際接觸 manifold 可能涉及多個 patch，幾何中心與 COM 不一定重合。

微分：

$$
 v_c=v-\ell\dot b_3.
$$

因此**質心速度 ≠ 底面中心速度**，除非相關旋轉速度為零。

### 7.2 任意接觸點的材料速度

用機體固定位置 `r_c` 表示指定材料點：

$$
 \boxed{p_c=p+Rr_c,\qquad v_c=v+R(\omega\times r_c).}
$$

若板面本身平移與旋轉（平台參考點 `p_s`、速度 `v_s`、角速度 `Ω_s` 均在世界座標），接觸位置的表面速度為：

$$
 v_{surface}=v_s+\Omega_s\times(p_c-p_s),\qquad
 v_{rel}=v_c-v_{surface}.
$$

接觸速度分成：

$$
 \boxed{v_n=n^\top v_{rel},\qquad
 v_t=(I_3-nn^\top)v_{rel}.}
$$

用我們的 normal 定義，**朝板的速度是 `v_n<0`**。不要直接把 COM speed 當作 point normal/tangent speed。

若希望底面中心達成 `v_rel,d = -ν n + w_t`（`ν>0`, `nᵀ w_t=0`），則質心所需速度要加回旋轉補償：

$$
 \boxed{v=v_{surface}-\nu n+w_t+\ell\dot b_3.}
$$

只有 `dot b_3=0` 的固定末端方向情況下，才省略這項。對轉動的板法向若還要跟隨 `dot n`，需滿足 `dot b_3=dot n`；在推力持續有效時：

$$
 j=\dot u\,n+u\dot n.
$$

所以**固定法向的終端 `j=0` 不能作為移動板通用條件**。

### 7.3 為甚麼質心已退離，邊緣仍可能向板掃？

下面是**理想二維圓盤近似**，不是 ASM2 實際機體幾何：

- 底面圓盤半徑 `r`，COM 到底面中心 `ℓ`；
- `δ=0` 表示底面正對直立板；`δ=90°` 表示機體回到水平；
- `D` 是 COM 相對接觸時向外退離距離（正值離板）。

最靠板的圓盤邊緣間隙為：

$$
 \boxed{d_{min}=D+\ell(1-\cos\delta)-r\sin\delta.}
$$

固定 `D` 回正時，最危險的角度未必是 `δ=0` 或 `90°`。若掃過整段 `0…90°`，必要的固定退離量（此圓盤模型）為：

$$
 \boxed{D_* =\sqrt{\ell^2+r^2}-\ell.}
$$

而間隙變化速度：

$$
 \dot d_{min}=\dot D+(\ell\sin\delta-r\cos\delta)\dot\delta.
$$

在剛開始回正時：`dot d_min ≈ dot D - r dot δ`。例如圓盤 `r=0.07m`，向外速度 `0.10m/s`，回正 `dotδ=3rad/s`，會有 `dot d_min≈-0.11m/s`：**COM 正在退開，最靠板邊緣卻在縮短間隙**。這只是說明公式的假設例子。

**實際評估必須用完整幾何**：指定 patches、其他機殼、槳框、相機、板有限邊界、碰撞 masks、全機掃掠，以及是否有多點接觸。無限平面距離、渲染影像、單點 COM gap 與 native physical contact event 是不同層級。

### 7.4 更完整的運動學：旋轉板、接觸點加速度與有限板邊

剛體上固定材料點的加速度為：

$$
a_c=a+R\big[\dot\omega\times r_c+\omega\times(\omega\times r_c)\big].
$$

第一個旋轉項來自角加速度，第二個是向心項。即使當下 $v_c$ 合格，也還要看下一小段會不會因轉動、衝量或命令延遲而重新掃板。

對旋轉平面，選板上固定參考點 $q_s$，其速度為 $v_s$、角速度為世界向量 $\Omega_s$，有 $\dot n=\Omega_s\times n$。任意機體點的有號間隙

$$
d_j=n^T(p+Rr_j-q_s)
$$

求導得到

$$
\dot d_j=\dot n^T(p+Rr_j-q_s)+n^T\big[v+R(\omega\times r_j)-v_s\big].
$$

把法向的轉動代入，等價於用該位置板材料點的速度做相對運動：

$$
\dot d_j=n^T\left[v+R(\omega\times r_j)-\big(v_s+\Omega_s\times(p+Rr_j-q_s)\big)\right].
$$

這說明「轉動板 frame 中的位置座標導數」與「兩個碰撞材料點的相對速度」需要明確定義，不能看到名稱都是 relative velocity 就混用。[R-STATE] [R-EVAL]

對半徑 $r$、位於 COM 下方 $\ell$ 的理想圓盤，無限平面的最小間隙也可寫成三維形式：

$$
d_{min}=n^T(p-q_s)-\ell n^Tb_3-r\sqrt{1-(n^Tb_3)^2}.
$$

這是圓盤的支撐幾何，不是完整飛機／有限板的碰撞檢測。當機體已越過有限板投影，無限平面近似可能太保守；反過來，它也沒有處理板厚、側緣、周邊結構或凸出的槳框。

若板是矩形，可用切向基底 $t_1,t_2$ 檢查接觸點投影 $\eta_i=t_i^T(c-p_s)$；中心在矩形內，只回答中心問題。整片有效接觸結構與禁止 hull 的投影、姿態及掃掠仍要檢查。非圓對稱機體的 twist 會改變板邊餘量。

![退離與回正過程的邊緣掃掠](assets/03-swept-clearance.png)

圖中的 $\ell=40$ mm、$r=70$ mm 是教學數字。在固定退離量的圓盤例子，最危險角度為

$$
\delta_* = \arctan(r/\ell)=60.255^\circ,\qquad
D_* =40.623\text{ mm}.
$$

這**不是「RM27 一定先退 4 cm 才能轉」**的結論。真實運動中 $D(t)$ 和 $\delta(t)$ 同時變化，完整幾何、估測誤差與速度也不同；可邊退邊轉，但必須驗證整段掃掠。

若只在離散時刻取樣間隙，取樣點皆正仍不能保證中間沒有碰撞。可用連續碰撞檢測，或有明確速度／曲率上界的保守界，才能對取樣間隔內做更強結論。單純減小 timestep 有助研究，但不自動變成解析安全證明。

<a id="s8"></a>

## 8. 碰撞衝量與碰後狀態

在極短、理想剛性衝擊近似下，可認為位置與姿態瞬時連續、速度跳變：

$$
 p^+=p^-,\ R^+=R^-,\quad
 \boxed{m(v^+-v^-)=\mathcal P,\qquad
 J(\omega^+-\omega^-)=r_c\times(R^\top\mathcal P).}
$$

注意 `J, ω, r_c` 在**機體座標**，`𝒫` 在**世界座標**；完整模型中可能有多個接觸點、摩擦、柔性和有限長度的碰撞，不能只用一個法向脈衝代替。

**接觸位置偏離重心的有效衝量作用線**，就可能引入額外角速度。即便碰前已煞停角速度，碰後也不保證仍是零。

**靜止、無限質量的剛性板面**，單點、無摩擦、法向恢復係數 `e` 的理想模型中，令 `r_W=R r_c`、`J_W=RJRᵀ`，單位法向為 `n`，接近時 `v_n^-<0`，法向衝量大小可寫成：

$$
 \boxed{P_n=\frac{-(1+e)v_n^-}
 {\frac1m+(r_W\times n)^\top J_W^{-1}(r_W\times n)}}.
$$

它說明衝量除了質量，還取決於**偏心距及轉動慣量**；不能把所有碰撞都當作 `P_n=m|v_n^-|`。若是精確穿過 COM 的無摩擦法向衝量，理想角衝量為零；實際多點 patch、摩擦與偏心仍可產生旋轉。若板本身會因撞擊加速／旋轉，分母還需加入板的逆質量與逆慣量項；這條式子不能直接代替雙剛體碰撞。

接觸期間正確平移模型含外力：

$$
 ma=F b_3-mg e_z+F_{contact}.
$$

所以**接觸期間不能直接使用自由飛行 `b_3=(a+ge_z)/||a+ge_z||` 將加速度反解為姿態**。實際馬達轉速／activation 在理想瞬時衝擊處不會突然跳成新值；command 可以在控制更新時改變，held command、控制器內部狀態與估測歷史須照實延續，不能「撞到就把機體 reset 成水平／零速」再宣稱恢復成功。

### 8.1 偏心碰撞的數值例子：接觸點停住，COM 卻還在朝板移動

採世界 $+x$ 朝右側垂直板、$+z$ 向上，$n=(-1,0,0)$。以下是假設**只有一個凸出的材料點接觸**，不是整個平底面同時貼板。本例僅考慮繞共同 $y$ 軸的平面運動，$J_y$ 是該軸慣量，忽略其餘軸與慣量耦合。取

$$
m=0.15\text{ kg},\quad J_y=10^{-4}\text{ kg·m}^2,\quad
r_W=(\ell,0,h),\quad \ell=0.04\text{ m},\ h=0.01\text{ m},
$$

$$
v_x^-=0.20\text{ m/s},\quad\omega_y^-=0,\quad e=0.
$$

碰撞法向的有效逆質量為 $1/m+h^2/J_y$，因此

$$
P_n=\frac{0.20}{1/0.15+0.01^2/10^{-4}}=0.02608696\text{ N·s},
$$

$$
v_x^+=0.20-P_n/m=0.02608696\text{ m/s},\qquad
\omega_y^+=-hP_n/J_y=-2.608696\text{ rad/s}.
$$

COM 還往板移動，但這個接觸點的法向速度已由旋轉項抵消：

$$
v_{c,x}^+=v_x^++\omega_y^+h=0.
$$

它並沒有完全靜止；無摩擦模型容許切向速度，這裡 $v_{c,z}^+=-\omega_y^+\ell=0.104348$ m/s。不能把「法向不再接近」誤稱為「接觸點速度全為零」或「機體已離開」。

![單點偏心衝量如何改變平移與轉動](assets/04-offset-impact.png)

把 $h$ 改成零，法向衝量作用線穿過 COM，這個理想例子便沒有 pitch 角衝量；把 $h$ 換號，角速度方向也換號。這是為何恢復控制不能僅根據接觸前預期姿態給固定回正命令：同樣的進場，稍有接觸偏移就可能得到不同 $\omega^+$。

這個瞬時模型只解釋第一個速度跳變。之後是否持續接觸、另一條邊是否掃板、摩擦是否帶來切向衝量、柔性是否回彈，仍要用相應模型繼續積分。以上質量與慣量全為解析示例，不是 ASM2 參數辨識。

<a id="s9"></a>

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

$$
 \boxed{a_{out}=u\cos\delta,\quad a_z=u\sin\delta-g.}
$$

- `δ≈0`：朝外分離能力較強，但向上支撐近乎零，可能繼續下墜；
- `δ` 逐步增大：向上分量恢復，向外加速度減少；
- `δ≈90°`：可以支撐／止跌，但**原有的向外速度不會自動消失**；若要水平煞車，仍要在安全間隙內安排推力朝反方向傾斜。

要**開始減少下落速度**的必要條件（忽略空阻、接觸）為 `u sin δ > g`；有了向上加速度後，還要消耗現有下落速度。理想制動高度為：

$$
 h_{brake}\approx\frac{v_{down}^2}{2a_{up,available}}.
$$

加上事件感測、指令生效、motor lag、回正期間的高度損失，才是恢復所需的真實高度預算。

**危險的直覺做法**：接觸→最大 collective→突然回正。它可能使退離速度超限、回正 torque 被夾限、邊緣掃向板，同時仍止不住下落。是否需要先退、邊退邊轉、何時開始水平煞車，只能由**實際接觸後的速度、角速度、間隙、空間、高度、電機狀態**決定。

**事件延遲限制**：若禁碰在首觸後不到一個高層控制週期內發生，不能假定「先檢測到接觸、再等下一拍發出全新命令」總來得及。可研究的方向是事先選擇可恢復的 terminal state、連續 pre-contact actuator state、合理 contact guard、必要時被動機構／接觸順應性；但它們都需要實際證據。

### 9.1 這與 RM27 共同評估草案及歷史 scorer 如何對應？

依現有 [Evaluation Contract](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/EVALUATION.md) 的提議語義，同一次、同模型、同 profile、同完整物理 rollout 的接觸／恢復驗收是：

$$
\boxed{Q_{complete}=Q_{contact}\land Q_{clearance}\land Q_{separation}\land Q_{stable}.}
$$

- `Q_contact`：指定 patch 在正確板面取得合格 first contact，**先前或同時的禁止首觸不能用稍後的合法觸碰補救**。
- `Q_clearance`：在定義的窗口內，沒有禁止接觸，且指定幾何淨空滿足條件；只是沒有接觸事件或 COM 已退離，不足以自動 PASS。
- `Q_separation`：達到定義的離板距離與 no-contact dwell；某個排程命令已發出不等於物理已分離。
- `Q_stable`：在分離後滿足姿態、角速度、速度、高度、估測條件並**連續維持**指定 hold。

**這是共同評估契約的提議語義，不表示目前所有 consumer 都已輸出四份獨立證據。** 歷史 S15 loop 的 `joint_success = qualified_contact and recovered` 並不發布完整四項 Q 記錄，不能直接重命名成 `Q_complete`。四項必須在相同 profile 下各自 PASS，完整接觸恢復才 PASS；不可讓 RL reward、Non-RL solver return 或單幀近似分數代替 scorer，也不因後來重新恢復就抹去已發生的正式 FAIL。此處為**研究工程 scorer**，不是官方競賽接觸判定規則。歷史 Non-RL 另記錄過 **5 mm estimated recovery clearance** gate；須按當輪實際 profile 確認，不能把它與 `contact_plane_error_m=0.005` 無條件視為同一欄位。

### 9.2 「先退還是先轉」要同時解三個時間問題

第一個是**幾何時間**：當前邊緣間隙能容許多少旋轉？第二個是**角運動時間**：已有的 $\omega^+$ 要先煞住還是加速？第三個是**落高及平移時間**：等到有向上推力時，還剩多少高度與離板側空間？三者共用同一組電機，不能各自要求一個最短時間再簡單疊加。

對照兩種碰後狀態就容易理解：

- 若全機仍貼近板、回正會掃入板邊，而 outward speed 很小，先增加可用淨空可能有利；但它消耗高度並增加待制動的 outward momentum。
- 若碰撞已給很大向外速度與角速度，繼續加大 outward collective 可能只讓超速更嚴重；可能應先調整力矩煞角速度，並儘早在合法淨空內建立向上與制動分量。

這些是狀態條件下的推論，不是兩套已驗證 RM27 動作程式。需要同時觀察 $d_j,\dot d_j,v_z,v_{out},\omega,f_i$，而不是靠 phase 名稱決定一個固定 thrust 值。

**一個方便看清高度預算的解析式。** 令當下向下速度 $w_0\ge0$；在偵測、控制生效與姿態尚不足以止跌的一段有效時間 $t_d$ 中，向下加速度近似 $a_d\ge0$；其後可提供向上淨加速度 $a_b>0$。則

$$
h_{need}\approx w_0t_d+\tfrac12a_dt_d^2+
\frac{(w_0+a_dt_d)^2}{2a_b}+h_{margin}.
$$

前兩項是等待／轉姿期間失去的高度，第三項是消耗下落速度所需的制動高度。$t_d$ 要依實際時間線定義，重疊的感測、計算和回正過程不能重複計算。若 $a_d$ 不是已證明的上界、$a_b$ 不是可保證的下界，這只是估算，不能稱安全界；它也沒有代替幾何掃掠、水平空間與 actuator feasibility。

### 9.3 感測到撞擊、確認分離、恢復估測，是不同的問題

理想加速度計量測的是 specific force，忽略 bias／noise 時

$$
f_{IMU,B}=R^T(a+ge_z).
$$

它不是直接量測世界座標的 $a$。純自由落體時可接近零；接觸衝擊、馬達振動與機體旋轉也會影響訊號。IMU 不在 COM 時還有安裝力臂的旋轉加速度項。因此「峰值超過某值」能否可靠辨識接觸，取決於安裝、頻寬、飽和、濾波及材料，不能把別篇論文的閾值直接搬來。

| 訊號／事件 | 能回答甚麼 | 仍不能單獨回答甚麼 |
|---|---|---|
| IMU 突變或接觸開關 | 可能發生了接觸，附帶延遲與誤檢率 | 是否指定 patch 首觸、全幾何是否安全 |
| Native contact manifold | 在該模擬模型內何處受力／碰撞 | 真機 controller 此時是否已知道事件 |
| 正的估測間隙 | 估測幾何傾向離開 | 估測誤差下全機掃掠是否安全 |
| No-contact dwell | 在所定時間內未再記到接觸 | 觀測缺失時不能證明沒有接觸 |
| 姿態回正 | 推力方向恢復到支撐條件附近 | 垂直／水平速度是否已消除 |
| VIO／tracking 重獲 | 指定感知通道重新有效 | 控制已穩定、位置無跳變或下一任務已合格 |

恢復飛行時也可能需要處理 VIO reset／epoch、視覺失鎖與 covariance；目標固定，不表示自機轉動造成的觀測中斷不存在。這也是 §19 研究可部署 history、motor state estimate 與 estimator health 的物理理由。

<a id="s10"></a>

## 10. 可恢復接觸狀態：如何從碰後反推碰前

**原則：先理解碰後甚麼狀態能救回，再讓進場控制器把飛機帶到合理的碰前集合。**

這裡的狀態 `x` 不只是 `(p,v,R,omega)`；它還包括實際／估測馬達狀態、已生效命令、估測器與控制器歷史、接觸模式、板狀態、可用觀測及時間。只有這些足以決定後續運動與資訊的條件固定，才適合談某個集合。

指定控制器 `π`、模型與控制上限、安全集合 `S`、穩定目標集合 `G`、期限 `T`，以及未來擾動／估測誤差集合 `W`。定義：

$$
K_\pi^+=\left\{x^+:\ \forall w(\cdot)\in\mathcal W,\quad
x_\pi(t)\in\mathcal S\text{ throughout},\quad
\text{在期限內進入 }\mathcal G\text{ 並完成指定 hold}\right\}.
$$

`π` 必須是**因果策略**：只能使用當時已收到的資訊，不可先看未來撞擊／擾動再選控制。真值可以供獨立 scorer 使用，不能因此成為 runtime 觀測。

令碰前到碰後轉換為 `x⁺ = Δ(x⁻, ξ)`，其中 `ξ` 包含接觸偏移、摩擦、反彈、板面誤差等。若用「接觸釋放時刻」定義 `x⁺`，則接觸持續期與偵測延遲必須包含在 `Δ` 及其安全檢查中；不能跳過最危險的前幾毫秒。

$$
C_\pi^- = \left\{x^-\in C_{task}:\ \forall\xi\in\Xi,
\Delta(x^-,\xi)\in K_\pi^+,\quad
\text{轉換期間也滿足安全條件}\right\}.
$$

$$
\boxed{C_{usable}^-=C_\pi^-\cap\operatorname{ReachableFromApproach}.}
$$

這是研究定義，並非已算出的 RM27 安全集。若問「是否存在任何可恢復策略」，量詞是存在一個因果 `π`、對所有允許的不確定性滿足條件；不同於替每個已知未來各選一條控制曲線。只保證一直不撞的 viability，也不同於期限內到達穩定目標的 reach-avoid。概念背景見 [Margellos & Lygeros](https://arxiv.org/abs/0911.4625)。

三個**不能混為一談**的問題：

1. **物理可行**：是否存在某種控制器能在理想或有界模型中完成？
2. **控制器可行**：指定 RL／Non-RL 及其感測與動態，是否能完成？
3. **實際已驗證**：給定測試條件、run 與分母，是否真的做到了？

**有限 sampled trials 全過 ≠ 連續不確定範圍的安全證書；單一 controller 失敗 ≠ 物理不可能。** `UNKNOWN` 比憑感覺稱 `FEASIBLE/INFEASIBLE` 更誠實。這也是 RM27 後續 Recoverability Assessor 的研究方向，不能寫成已部署功能。

<a id="s11"></a>

## 11. 任務狀態機與控制權切換

任務 phase、並行恢復子目標、controller ownership、estimator health **應分開建模**，避免把幾十種組合塞進一個巨大的 enum。

```mermaid
stateDiagram-v2
    [*] --> Navigation
    Navigation --> Handover: 評估當下狀態
    Handover --> Navigation: ADJUST
    Handover --> SafeExit: ABORT
    Handover --> AgileContact: ACCEPT 與有效 ACK
    AgileContact --> SeparateRecover: 可用事件或已宣告連續控制邏輯
    SeparateRecover --> Stable: 分離後持續合格
    SeparateRecover --> SafeExit: 保護條件觸發
    Stable --> Navigation: 通過後續任務資格
```

**物理事件與控制器知道事件的時刻分開。** Native evaluator 可記錄真正的 first contact；實機 controller 只能使用感測器／估測器實際送達的事件。圖中的切換不授予 controller 即時 GT。若是依 reference 排程分離，必須寫成 scheduled release，不能稱為已驗證接觸偵測。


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
| `RETURN / LAND`（延後範圍） | 長期返庫精降與輪換 | 待現行計畫重新確認 | 與目前接觸恢復驗收分開；低電保護仍按現場有效規則 |
| `SAFE_EXIT / FAIL` | 根據當下高度與狀態使用已驗證安全行為 | 有效 safety owner / PX4 | 不假設高層失聯就自動懸停 |

**不要用按時間固定切換取代因果事件。** 特別是 `planned_release_time`、`physical_first_contact_time`、`detector_delivery_time`、`control_apply_time` 都可能不同。不能在實際接觸前開始分離卻仍宣稱完整指定接觸有效。

控制權轉移還應保留 request/accept、有效期、ACK、old owner 持權到指定時刻、epoch reset 撤銷權限、失效後處理等現有 `G0_HANDOVER` 語義。單一有效控制出口避免兩個 controller 同時下 CTBR。

<a id="s12"></a>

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

$$
 P(\mathrm{full})=\frac{N_{full\_success}}{N_{all\_legal\_navigation\_attempts}}.
$$

同時分報 `qualified_contact`、`separated | contact`、`stable_recovery | separated`、`full`。同 seed、同 navigation family 相鄰 frame、重播或延長觀測不算新獨立分母。

**Hopf vs CTBR** 不應列為架構 A/B 選型；若需要比較，真正的對比是 `Trajectory→Attitude/Rate Ref→CTBR` 與 `Policy→CTBR` 的閉環效果，底層 allocator/profile 則必須宣告版本。

<a id="s13"></a>

## 13. RM27 已有證據、數值與不可混淆的範圍

**來源分三層**：Repo 確切文件／配置是「該 repo 分支/檔案的證據」；Space 是有日期的專案整合快照；未重新取得的 run/log 是**歷史報告**，不被本手冊升格為最新實測。 狀態分別使用 `PASS / FAIL / NOT_RUN / BLOCKED / UNKNOWN`，且必須附模型／run／原始門檻；`UNKNOWN` 不可改寫為 `PASS`。

### 13.1 可直接核對的 Repo 項目（本輪固定 commit 讀取）

| 項目 | 值或規格 | 如何理解 |
|---|---|---|
| ASM2 研究模型 | `0.142 kg`（資料 metadata 認定來自使用者量測，原始稱重未在本輪核對） | **不是** 2026-11-16 回報的約 `145 g` 實體機重新辨識 |
| 原生 proxy motor lag | `0.04 s` force activation | `ASSUMED`，不是確證的實機 RPM SysID |
| 原生 proxy per-rotor cap | `1.103625 N` | `ASSUMED`，不是現有電池電壓下實機可用上限 |
| `asm2_contact_recovery.json` | contact normal speed ≤ `0.40 m/s`、tangent speed ≤ `0.25 m/s`；`maximum_speed_m_s=0.95` | **該離線 benchmark 工程配置**，不是官方接觸力／傷害規則 |
| 同一 config 的 recovery | `separation_m=0.08`、`recovery_hold_s=1.0`、`recovery_speed_m_s=0.30`、`recovery_deadline_s=2.0` | 要保留 profile identity，不能跨模型／舊實驗替換 |
| 其他配置項 | `maximum_tilt_deg=46`、`maximum_rate_rad_s=6`、`controller_rate_limit_rad_s=3.2` | 可能分屬 flight gate、controller 限幅；**不是同一種 limit** |
| Control contract | `ReferenceTrajectory`、`DirectCTBR`、`MotorAllocation` 三層；`DirectCTBR` 的 collective 為實體 N | 契約 `0.1.0-draft PROPOSED`，不是已全系統採用的 wire schema |

本輪在 commit `40ebadfc9c14c25d7f0837bed256259eb798d216` 重新讀取 [Dynamics](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/DYNAMICS.md) 與 [Config](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/components/rm27_non_rl/configs/asm2_contact_recovery.json) 正文；§15 給出可離線查閱身份及固定版本連結。若當前 5060/4090 的檔案與 `main` 不同，**以實際 model/profile/run/source-lock 認定測試身份，不強行覆蓋。**

### 13.2 歷史研究報告的範圍（非本輪新實驗）

- **RL**：代表性 PPO／Direct-CTBR 在 ASM2 局部 terminal 已有合格首觸；較早正常進場、多起點泛化與完整分離恢復仍有重大缺口。11/17 Space 所載 R8/R9/R9.1 No-Go 需按各自 checkpoint、模型、seed 保留；不能因 terminal 成功宣稱 full success。部分 `45D` observation 來自 simulator GT，也不是可直接部署的可靠 EstimatedState。
- **Non-RL**：特定 GT 名義案例及兩條合成感測 nominal witness 曾完成接觸、分離、hold；新的 held-out 與自主起點仍未獲穩健完整閉環。`straight_contact_03–08` 同一 development seed 的多個變體雖合格首觸，後續超 `0.95 m/s`；`09` 是延長診斷，原 FAIL 不變。**不要說 ASM2 從未有任何完整 witness，也不能說已有可靠完整任務。**
- **時間／事件**：歷史 G3.1.2 記錄有首觸後不足高層控制週期即承載禁碰的案例；這支持必須提前安排 recovery margin，但**不代表所有接觸物理上不可恢復**。
- **現行進度限制**：本輪未讀回兩台主機的最新活動 PLAN、run manifest、native scorer hash、真機 ULog；以上仍是 **Space 2026-11-17 技術快照、11/28 交接回報及相應歷史文件**的範圍；11/28 已讀頁面也明確表示未直連主機，不將公開主分支當成 dirty 工作樹。

> 不得因研究文件更新、報告清理或新增單元測試而抹去舊 PASS/FAIL；不同機體（142g ASM2、145g 實體、150g/180g proxy）不可加總成功率。

### 13.3 保留具體歷史結果，但不更換其分母與任務

下表摘錄已讀 Space 研究頁與 11/28 Notion 校訂版；屬**歷史文件回報**，不是本輪重新執行，也不把不同 checkpoint 的局部成績合成完整成功率。[S-RESEARCH] [N-RL]

| 歷史項目 | 原結果／範圍 | 可以說明甚麼 |
|---|---|---|
| Fixed A Terminal | selected qualified 30/30，局部末端 | 特定末端分布的合格首觸能力，不含碰後恢復 |
| R8 BC 示範起點 | 0/3 qualified，全為 forbidden first touch | action imitation loss 與閉環接觸能力不是一回事 |
| R8 Fresh Earlier | 0/36，Scientific／Promotion No-Go | earlier 接觸能力未成立；保留負結果 |
| R9 Fresh Earlier | 0/36，11/15 使用者執行回報 | 原始 freeze／checkpoint 仍需現場核對；11/15 是日期 |
| R9 Braking／Terminal | 各自 25/36、30/30 | 兩種局部評估，不能當完整任務的條件概率相乘 |
| R9.1 Corrective Pilot | 0/9；refit／PPO NOT_RUN | 是研究 pilot，不是人類飛行員的實機試驗 |
| Terminal-set prefix + Fixed A | 7/12，另有三 seeds／兩 families 身份 | 有些連續 action sequence 可行；不是已學會的 t0 autonomous policy |
| Non-RL R3 witness | 兩條 synthetic estimate、runtime 無 GT，hold 約 1.005 s | 特定條件下存在完整 witness；不代表新分布可靠 |
| Non-RL R3.2 新留出 | 固定與自主完整各 0/6 | witness 重現與分布拓展分開記錄 |
| straight_contact_03–08 | 同一 dev seed 的六個變體，首觸合格後超速 | 有助定位碰後動量問題，不是六個獨立成功起點 |
| straight_contact_09 | peak 1.032029 m/s；達 8 cm，hold 約 0.2556 s | 延長診斷保留原 FAIL，不能因稍後穩定而翻案 |

R8／R9 Earlier 主要回答「能否從更早正常進場擴展到合格接觸」。它們沒有提供證據說明已完整訓練、測完一個 post-contact recovery policy；不能把失敗階段錯置到碰後，再據此選算法。

### 13.4 幾個容易混讀的 gate 與版本細節

- 已讀契約中的歷史 S15 分離採 **COM 到平面的投影減 pad-height 近似**，閾值 0.08 m，並配 0.03 s no-contact dwell。這不是全 hull 最小距離。[R-EVAL]
- 同一歷史穩定條件為 tilt 10°、body rate 0.5235987756 rad/s、speed 0.3 m/s、height loss 0.3 m、hold 1 s；2 s deadline 是**穩定區間開始**相對 recovery start 的期限，hold 可以在其後完成。不要改成「2 s 內必須全部 hold 完」。[R-EVAL]
- 歷史 **5 mm estimated recovery clearance** 與 `contact_plane_error_m=0.005`／penetration allowance 不是同一物理量，數字相等不等於語義相同。[S-RESEARCH] [PLAN-A] [PLAN-B]
- 本文 $v_n=n^Tv_{rel}$ 朝板為負；共享 evaluator 的 `normal_speed=-n^Tv_rel` 朝板為正。接入速度 gate 前必須轉符號，不能誤把向外速度判成合格接近。[R-EVAL]
- `maximum_tilt`、姿態對板誤差、body-rate 上限、controller-rate limit 與 jerk feedforward clip 可能屬不同層級。只有讀到 profile 的適用窗口及實作，才能判斷是否矛盾。[R-CFG]
- 15 個指定 contact patches 不是 15 個實體壓力感測器。詳細 CAD、collision-enabled geoms、render meshes 的數量口徑不同；不能用一個總數宣稱跨模擬器幾何已等價。[R-GEOM]

### 13.5 用 ASM2 已登記模型讀懂 mixer：模型示例，非真機 motor 編號表

已讀 Dynamics 契約把下列量登記為 ASM2 v1.0.0／proxy 0.1.0 的 native FLU 模型。COM 原點與位置為 CAD-derived；推力軸、反扭力比例、cap、lag 與 rate gain 各有假設，不能因寫進表格就升格成 SysID。[R-DYN]

| Native index | 位置 $(x,y,z)$ m，顯示值四捨五入 | 假設推力軸 | 假設 reaction torque／thrust |
|---|---|---|---:|
| 0，前左 | $(0.0275,0.041,0.00144473)$ | $+e_3$ | $+0.018$ m |
| 1，前右 | $(0.0275,-0.041,0.00144473)$ | $+e_3$ | $-0.018$ m |
| 2，後右 | $(-0.0275,-0.041,0.00144473)$ | $+e_3$ | $+0.018$ m |
| 3，後左 | $(-0.0275,0.041,0.00144473)$ | $+e_3$ | $-0.018$ m |

**以這個登記模型推導**，當 COM 為零且全部推力沿 $+z$，有

$$
\begin{bmatrix}F\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}
=
\begin{bmatrix}
1&1&1&1\\
0.041&-0.041&-0.041&0.041\\
-0.0275&-0.0275&0.0275&0.0275\\
0.018&-0.018&0.018&-0.018
\end{bmatrix}
\begin{bmatrix}f_0\\f_1\\f_2\\f_3\end{bmatrix}.
$$

第一列產生 N，其餘列係數為 m、結果為 N·m。這解釋了前後差如何形成 pitch、左右差如何形成 roll；yaw 列來自假設的反扭力符號，**不能由此推斷真機槳葉旋轉方向或 PX4 輸出腳位**。更換 motor order 或 frame 就必須重建／轉換矩陣。

登記的完整 COM 慣量以 kg·m² 表示，這裡採足以閱讀的有效數位，完整值以 [R-DYN] 為準：

$$
J_B=\begin{bmatrix}
1.11502578\times10^{-4}&1.03505127\times10^{-7}&-4.83224202\times10^{-6}\\
1.03505127\times10^{-7}&1.04557065\times10^{-4}&1.15618949\times10^{-7}\\
-4.83224202\times10^{-6}&1.15618949\times10^{-7}&1.87093388\times10^{-4}
\end{bmatrix}.
$$

契約指出部分 native proxy／tracker 預測使用 `diag(J)`，但 XML 保留完整慣量。這是一個已指出的模型近似，不是本手冊已修好的程式問題。已登記的 rate proxy gain 17 s⁻¹ 也不是實機 PX4 PID 已驗收的帶寬。

由連續一階 force lag 的假設 $\tau_f=0.04$ s 做示例估算，5 ms 後只完成 step 變化量的 $1-e^{-0.005/0.04}\approx11.75\%$。它有助理解命令和實際輸出為何不同；原生 `filterexact`、`actearly` 及 solver 的確切取樣時序仍要以實作為準，不能把這個解析比例冒稱實測。

<a id="s14"></a>

## 14. 一個完整動作的物理複盤要怎麼做

### 14.1 最重要的同一時間軸

單次 run 應保存：

| 同一 run 的事件 | 必須保留的時間與狀態 |
|---|---|
| Navigation／Handover | 來源 state time、接管請求、ACK、實際持權切換 |
| Agile Contact | 參考、送出／生效 CTBR、實際馬達與角速度 |
| First Contact | native 物理事件區間、接觸點、衝量、碰前後 state |
| Detector Delivery | 感測採樣、事件判定、送達 controller 的時刻 |
| Separation／Recovery | 真正分離、幾何淨空、止跌及水平制動 |
| Stable Hold | 合格區間起點、連續保持長度、deadline 與估測健康 |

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

<a id="s15"></a>

## 15. 來源與現有 Repo 文件的分工

**要求與事實分開認定。** 使用者已確認的決策及適用 SPEC／已批准契約決定「應做到甚麼」；實際 commit、配置、原始 log／telemetry／測試產物決定「實際做到了甚麼」。未驗收的需求不是成功證據，歷史助手報告也不能覆蓋原始結果。本手冊負責解釋與整合，不自行改正式介面或 gate。

### 15.1 現有 Repo 權威入口

| 主題 | Repo 內相對路徑 | 本手冊的關係 |
|---|---|---|
| Repo 工作規則 | [`AGENTS.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/AGENTS.md) | 適用專案指示；不以本手冊代替 |
| State | [`.agents/docs/contracts/STATE.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/STATE.md) | frame、truth/estimate、時鐘與 state 欄位 |
| Dynamics | [`.agents/docs/contracts/DYNAMICS.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/DYNAMICS.md) | rotors、慣量、motor profile 與來源 |
| Geometry | [`.agents/docs/contracts/GEOMETRY.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/GEOMETRY.md) | 全機碰撞、patch、有限板面與法向 |
| Control | [`.agents/docs/contracts/CONTROL.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/CONTROL.md) | Reference/CTBR/Allocation/authority/units |
| Evaluation | [`.agents/docs/contracts/EVALUATION.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/EVALUATION.md) | 共同 native 評分語義，不准 RL 或 Non-RL 私自改成功定義 |
| Feasibility | [`.agents/docs/contracts/FEASIBILITY.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/FEASIBILITY.md) | screening、預測、continuation 與 uncertainty |
| 契約索引 | [`.agents/docs/contracts/README.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/README.md) | 六份草案身份、owner 和 status |
| Handover | [`.agents/docs/G0_HANDOVER.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/G0_HANDOVER.md) | snapshot、control authority、ACK、Scenario Set |
| Onboard 設計 | [`onboard/.agents/docs/DESIGN.md`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/onboard/.agents/docs/DESIGN.md) | RK3576 與 PX4 分工；不是算法 source |
| Non-RL 實際候選配置 | [`components/rm27_non_rl/configs/asm2_contact_recovery.json`](https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/components/rm27_non_rl/configs/asm2_contact_recovery.json) | 數值需按 profile 身份解讀，不是 universal constants |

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

### 15.3 本版來源地圖：哪種來源支持哪種結論？

| 來源組 | 本版實際使用方式 | 證據上限 |
|---|---|---|
| 使用者的本次對話與兩份 Project Sources | 整理問題、統一符號、保留原研究目標 | 可說明需求和研究想法，不能代替實驗 |
| Notion 主頁與原報告附錄 | 本輪讀正文；主頁校訂優先，附錄保留研究史身份 | 2026-11-28 研究建議，未批准實施，非最新實機驗收 |
| 使用者附上的 Plan A/B/C | 本輪讀檔；整合主線、候選、對照與 scope | 三份都是 proposal，不能當活動 PLAN 或執行授權 |
| Space 目前狀態／研究頁 | 本輪讀正文；比較事件日期和更新範圍 | 11/28 交接仍是文件回報；研究表主要是 11/17 技術基準 |
| GitHub 固定 commit 下八份文件 | 本輪讀正文並保存 blob 身份 | 能確認公開版本文字／配置，不能代表現場 dirty worktree 或運行成功 |
| 原始論文／作者程式／PX4 官方文件 | 核對方法層級、版本、終端條件與實驗邊界 | 各自平台的 paper-reported 或 code-inspected 證據 |
| 本文的力學推導與圖 | 明示假設，做代數／數值一致性驗算 | 教學與假設分析，非 ASM2 原生碰撞或實機驗收 |

**本輪固定 Repo 版本**：`shiuhou/rm27_drones@40ebadfc9c14c25d7f0837bed256259eb798d216`。以下短 SHA 只供閱讀辨識；ZIP 中 `source_manifest.json` 保存完整值。正文的 Repo 超連結也固定到此 commit，避免日後 main 變動造成引用漂移。

| ID | 已讀檔案 | Blob SHA 前 12 位 |
|---|---|---|
| R-STATE | `.agents/docs/contracts/STATE.md` | `162f379f6e7a` |
| R-CONTROL | `.agents/docs/contracts/CONTROL.md` | `6a2b900116f5` |
| R-DYN | `.agents/docs/contracts/DYNAMICS.md` | `61000c9a0194` |
| R-EVAL | `.agents/docs/contracts/EVALUATION.md` | `7acb2b8fab66` |
| R-GEOM | `.agents/docs/contracts/GEOMETRY.md` | `4ebfeb2874be` |
| R-CONTRACTS | `.agents/docs/contracts/README.md` | `9d07b93961b6` |
| R-SPEC | `onboard/.agents/docs/SPEC.md` | `a62e093babac` |
| R-CFG | `components/rm27_non_rl/configs/asm2_contact_recovery.json` | `5861db661933` |

本輪沒有把 Repo 寫入使用者遠端主機，也沒有把本手冊建成第二套 STATE／CONTROL schema。八份原件均是來源；它們對既有程式的回報也仍需要與實際 run 分開理解。

### 15.4 引用索引與版本

| ID | 來源與版本 | 主要對應 |
|---|---|---|
| N-RL | [使用者 Notion 研究方案](https://app.notion.com/p/42612e53b51181c5946ce1a35fe520b1)，頁內整理日 2026-11-28，本輪讀取時 last-edited `2026-11-28T10:27:18.157Z` | §19，PPO／觀測／phase／Hybrid／roadmap |
| N-RAW | [Notion 原始 Deep Research 附錄](https://app.notion.com/p/42612e53b51181ddb352f256fae1f0d2) | 校訂來源，不能跳過父頁的錯誤更正 |
| PLAN-A／B／C | 使用者附件 `planA(1).md`、`planB(1).md`、`planC(1).md`，2026-11-28 | 三線研究提案，原文快照附於 ZIP 的 `sources/` |
| S-NOW | [目前狀態與協作](https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf)，11/28 更新 | 現行範圍及交接的證據限制 |
| S-RESEARCH | [RL、Non-RL 與恢復研究](https://chatgpt.com/space/page_0a564a87a108819181a5e0f450e3283b)，11/17 技術基準 | 歷史能力、失敗、分母及 source 身份 |
| P-FAST | [Ji 等，Fast-Perching v2](https://arxiv.org/pdf/2203.01061v2)，2022-07-19，§III–V | 終端自由度、MINCO、附著任務 |
| P-FAST-CODE | [作者程式固定 commit](https://github.com/ZJU-FAST-Lab/Fast-Perching/tree/d4c0a7e66d9fa9939171b01b96fb4a4fb7cb577b) | 終端符號、可視化 demo、未完成 yaw-rate cost |
| P-PERCH3 | [PerchRL v3](https://arxiv.org/html/2606.03441v3)，2026-09-19，§III–IV | PPO／TCN／CTBR，vision fine-tuning 與實驗來源 |
| P-PERCH1 | [PerchRL v1](https://arxiv.org/html/2606.03441v1)，2026-06-02，§3.2、Appendix A.3/A.8 | H=30 及舊版 tolerance／部署設定，不移作 v3 或 RM27 配置 |
| P-HOPF | [Watterson & Kumar 官方章節頁](https://doi.org/10.1007/978-3-030-28619-4_20)，ISRR 2017 工作、書籍 2020，2019-11-28 online | 多圖 HFCA 的思想；本輪官方頁取得摘要與書目，非完整付費章節 |
| P-ACRORL | [Rodriguez 等作者公開稿](https://rislab.org/papers/RodSayRat260526.pdf)，§3.3 | Hopf 構造核對；雙向推力能力不能當 RM27 能力 |
| P-RECOVERY | [Jiang 等，IROS 2015](https://bdml.stanford.edu/pmwiki/uploads/Main/PerchingPublications/IROS_2015_Recovery.pdf)，§IV、Fig.10 | 偵測、回正、止跌時間分開的實驗證據 |
| P-POWERLINE | [Paneque 等，arXiv 2202.06434v1](https://arxiv.org/html/2202.06434v1)，§V-B、§VI-B | rotor thrust dynamics 與名義 recovery 規劃 |
| P-REACH | [Margellos & Lygeros，reach-avoid formulation](https://arxiv.org/abs/0911.4625) | 因果策略、安全與到達目標的區別 |
| P-PX4 | [PX4 VehicleRatesSetpoint](https://docs.px4.io/main/en/msg_docs/VehicleRatesSetpoint)，本輪讀 main 文件 | FRD body-rate、normalized thrust；實機韌體另核 |

Notion 主文與原附錄的文字本輪可讀，工具未回報 `truncated`／`unknown_block_count` 欄位；已取得各自正文結尾。此處不宣稱讀取了所有嵌入 HTML 的程式內容。本版物理插圖是重新製作的解析示例，不把 Notion 嵌圖或論文圖片當成 RM27 telemetry。

<a id="s16"></a>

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

<a id="s17"></a>

## 17. 推導、示例與快速自測

### 17.1 快速例子：為甚麼早轉時仍能撞到板？

一個**簡化物理示例**，假設接近速度 `ν0=0.60 m/s`、接觸速度 `νf=0.10 m/s`、末段恆定向外制動加速度 `u=2.0 m/s²`，則：

$$
 d=\frac{0.60^2-0.10^2}{2(2.0)}=0.0875\ \mathrm m,\quad
 t=\frac{0.60-0.10}{2.0}=0.25\ \mathrm s.
$$

這說明速度**仍朝板**，推力／加速度**已朝外**，可以正好在板面碰到。若最後 `0.25s` 沒有向上推力、初始垂直速度為零，理想落高約 `0.5*g*0.25²≈0.307m`，強調需提前預留高度；這**不是**宣稱 RM27 允許這種落高或應採用這組參數。

### 17.2 快速例子：回正中途比最後更危險

若只是圓盤示意 `ℓ=0.04m`、`r=0.07m`，不動質心完成 `0→90°` 回正所需固定向外間隙為：

$$
 D_* = \sqrt{0.04^2+0.07^2}-0.04 \approx0.04062\ \mathrm m.
$$

最後水平姿態僅需 `D≥r-ℓ=0.03m`，所以單看開始／結束 pose 都安全，仍可能在**中間角度**碰撞。實際外殼應由完整 sweep validation 處理。

### 17.3 十個判斷題（附答案）

| 問題 | 正確判斷 |
|---|---|
| Hopf 是 PX4 物理命令介面嗎？ | **否**，主要是姿態構造／控制方法；CTBR 才是命令抽象。 |
| 已有 CTBR 就完全不需姿態控制嗎？ | **要分層回答**：不一定有獨立顯式 attitude loop，RL 可直接學出 rate setpoint；但姿態調整責任仍存在，且標準 CTBR 執行鏈需要 rate feedback 與分配。 |
| `j=0` 表示飛機三軸角速度都為 0？ | **否**，不能限制繞推力軸 spin。 |
| 質心速度很小就代表接觸點速度小？ | **否**，還有 `R(ω×r)`。 |
| 底面中心對準就保證全機不碰板？ | **否**，有 finite board、forbidden hull 與 swept geometry。 |
| 碰前 `ω=0` 就保證碰後 `ω=0`？ | **否**，偏心／切向／多點衝量會改變它。 |
| 回到水平姿態就等於停住下落或退離速度？ | **否**，仍需平移制動。 |
| 集體推力越大，回正差動力矩一定越大？ | **否**，接近所有 rotor 飽和會減少差動空間。 |
| PerchRL 附著成功代表 RM27 復飛成功？ | **否**，兩者終端任務不同。 |
| 重播成功、solver success 或 PPO reward 上升可等於 Native full PASS？ | **否**，驗收必須在同一連續物理 rollout 下按原 gate 判定。 |


<a id="s18"></a>

## 18. 原始論文究竟怎樣令飛機飛成那樣？

> **v3 補充**：更完整的文獻方法、圖表、消融、分母與限制請另讀 [逐篇深讀 v2](literature/RM27-literature-deep-read-v2.md) 及 [索引](literature/README.md)。下文保留 v2 的原件核查語境，不將新報告的結果視為本輪新增實驗。

本章把可讀原件和 §4–§10 的物理關係連起來。每篇的成功終點、機體、觀測與版本獨立；論文已完成的事與我們對 RM27 的推論分開。

### 18.1 Fast-Perching：規劃軌跡，也就在安排推力方向與轉動時機

**論文／程式已核對。** Fast-Perching v2 用 MINCO 的 $s=4$ 軌跡族優化路徑與時間，允許末端切向相對速度及推力調整，並把終端 jerk 設零；原文實驗採 Hopf 控制。移動平台重規劃為 10 Hz，這不等於 rate loop 或馬達頻率。360 g 機體使用磁鐵與黏著材料、VICON 狀態來源，任務終點是附著。[P-FAST]

**用本手冊的物理來理解。** 軌跡的加速度方向決定所需 $b_3$，jerk 決定它怎樣轉；控制器再跟蹤姿態和角速度。規劃器調整起轉時間、軌跡時長、剩餘切向速度等，才能協調減速、落高與有限幾何。它沒有在每個位置獨立指定一個任意姿態。§6.2 給出統一符號後的末端等式；§5 解釋中間的控制橋樑。

本輪讀取作者 Repo commit `d4c0a7e66d9fa9939171b01b96fb4a4fb7cb577b`，得到以下程式證據：[P-FAST-CODE]

| 檔案／部分 | 實際可證明的內容 |
|---|---|
| `src/traj_opt/include/traj_opt/minco.hpp` | `MINCO_S4` 每段八個係數，最高七次多項式 |
| `src/traj_opt/src/traj_opt_perching.cc` 的 `tailS` | $p_s+\ell n$，可調切向速度與末端推力，零 jerk |
| `grad_cost_omega_yaw` | 存在 TODO 並直接回傳 false，不能宣稱完整 spin cost 已實現 |
| `src/planning/src/planning_nodelet.cpp` | 由軌跡重建姿態並發布 Odometry 作視覺化，這段 demo 不是 motor–contact 閉環仿真 |

原文當時實作另有完全倒置的限制；一般多圖 HFCA 能表示倒置姿態，不等於這個實作已支援所有情況。作者真實四馬達 log、低層 gains／allocator 身份本輪不可核對，因此手冊給出電機輸出的物理因果，沒有補造「論文實際 RPM 曲線」。[P-FAST]

### 18.2 PerchRL：policy 直接決定每拍 CTBR，低層仍要完成轉動

**v3 原文。** PerchRL 採 PPO、TCN 與 MLP，先 state-based pretraining 再 vision fine-tuning；輸出 collective thrust 和 body rates。Actor 看自機資訊、平台歷史、previous action 等，critic 可使用額外未來平台資訊。Vision 部分使用 CTRV–EKF 外推、可靠度提示與 active-perception reward；policy 輸入為狀態／估測，並非 raw-pixel policy。[P-PERCH3]

**物理上的理解。** Policy 學的是「在此刻觀測下發甚麼控制要求」，不是直接把飛機瞬移到末端姿態。Pitch-rate setpoint 透過低層力矩改變姿態，推力方向隨之改變；太早減速會碰不到，太晚煞轉會讓材料點高速掃板。這與 Non-RL 面臨同一物理問題，差別在動作由學得的映射或顯式規劃生成。

| 概念 | 如何正確理解 |
|---|---|
| $H$／TCN | 歷史是有不同時間戳的樣本；沿時間卷積提取變化。重複當前位置不是歷史 |
| CTRV | Constant Turn Rate and Velocity，用來短時間外推；不是預知真實未來 |
| $\rho$ | 視覺可靠度提示；需依其實際定義解讀，不能自行當校準的成功機率 |
| Dense shaping／terminal reward | 前者幫助探索靠近任務目標，後者對終止事件評分；兩者皆不能代替另一任務的 native scorer |
| 隨機平台軌跡 | 改變訓練情境，減少只記住一條運動的可能；不保證未見分布一定成功 |
| Visibility recovery | 重新取得視野中的目標；與碰後止跌、退離及穩定飛行分開 |

以上名詞表是理解控制與資訊的通用說明；不是為 RM27 指定 TCN、CTRV 或新 reward。對固定板而言，平台運動預測的需求較少，自機轉姿、遮擋、訊號過期和延遲仍存在。

**版本／機體分開。** v3 的 vision 系統為 610.2 g、PX4、磁吸，機載 policy 100 Hz，自機 odometry 由 MoCap 提供；另有 31.1 g Crazyflie、Velcro、static 90° 的 state-based 實驗。不能把兩套當成同一機體的全機載自主定位證據。其接觸終止條件與 RM27 接觸後持續復飛不同。[P-PERCH3]

| 舊版數字 | 原始位置 | 適用邊界 |
|---|---|---|
| $H=30$ | v1 §3.2 | v3 本文只保留 H 符號；不是 RM27 history 長度 |
| privileged future $N=15$ | v1 §3.2；v3 也描述該 critic 機制 | 只供訓練 critic，不能讓部署 actor 預知未來 |
| 4.8–14.8 m/s²、3.5 rad/s | v1 Appendix A.8 | custom vision deployment 的 control／safety 設定，不概括為全部 training bounds |
| 0.2 m、0.6 m/s、0.2 rad | v1 Appendix A.3.2 | 切向位置／速度與 normal angle 的該版 tolerance，不是 RM27 gate |

舊版數值的原件是 [P-PERCH1]。若每次 observation 間隔為 $\Delta t$，30 個樣本第一個至最後一個相差 $29\Delta t$；還要看是否含當前樣本與重取樣規則，不能只用「30」猜確切時間窗。

### 18.3 2015 Recovery：偵測、回正和止住下降不是同一時刻

Jiang 等的 IROS 2015 工作以機載加速度計辨識黏附成功／失敗。偵測到撞擊先啟動轉子準備恢復；若確認成功附著，便停轉；失敗時利用內建穩定控制回到水平。感測在機上，計算在附近 laptop 經無線連接，不應稱整套算法板上運算。該 20 g Crazyflie 使用特定黏附／回彈機構。[P-RECOVERY]

原文 Fig.10 報告的平均 ± 標準差為：

| 量 | 原文數字 |
|---|---:|
| 撞擊後偵測時間 | $45\pm14$ ms |
| 撞擊後到 zero pitch | $310\pm60$ ms |
| 撞擊後到 full recovery | $660\pm170$ ms |
| 完整恢復前下降距離 | $0.8\pm0.4$ m |

這組實驗有 20 次嘗試，其中 15 次附著失敗、5 次成功；其時序與高度是特定平台的統計，不是 RM27 的最低高度、最差界或成功率。[P-RECOVERY]

**我們可借鑑的物理解讀**是：先偵測到問題，之後才把推力方向轉回能支撐重量，再花時間消耗下降速度。這正是 §9 把 detection、attitude correction 和 translational braking 分開的原因。能知道「撞了」不等於已經有可立即阻止下一次禁碰的 actuator authority。

### 18.4 Powerline Perching：把恢復放入規劃，但仍要看初態是否是真碰後狀態

Paneque 等把 rotor thrust 納入 state，以其時間導數為控制並施加限制；先解 perching 軌跡，再從其名義終點接 recovery 優化，並以 1 ms RK4 重積分檢查 shooting nodes 之間的碰撞。實驗沒有實作抓取器失效撞擊流程，而是到達目標姿態後復飛。[P-POWERLINE]

對 RM27 的借鑑是：末端狀態要為下一段保留可行性，不能只把最後姿態對好。但**名義終點**和**實際受衝量後的狀態**不同；要把這個思想用於本任務，還須評估 §8 的碰撞映射、持續接觸、不確定性、馬達與估測歷史。先有一條後續軌跡，也不等於對所有撞擊擾動都有恢復保證。

### 18.5 Hopf 與 RL 可以同時存在

Hopf 的方向／twist 分解與多圖構造已在 §5 詳解。[P-HOPF] 支持這種姿態表示與控制思想；作者公開的 ACRORL 稿件另提供 RL 調整參考、再經 HFCA 與受限 actuator allocation 的例子。[P-ACRORL]

因此應問的是「policy／planner 改哪一層、實際輸入集合是甚麼」，而不是把 Hopf、CTBR、RL 當成三選一。尤其雙向推力平台能在倒置時向另一方向出力；RM27 本文模型假設 $f_i\ge0$，不能沿用雙向機體的可恢復範圍。

### 18.6 文獻比較最後要回到同一張因果表

| 要解釋的現象 | 需查的真正證據 | 不能拿甚麼代替 |
|---|---|---|
| 影片中快速轉姿 | 實際姿態／rate／torque、tracker、輸入限制 | 只看末端 pose |
| 正好撞到板 | 接觸點速度、完整幾何、物理 first contact | COM 到目標距離或 goal event |
| 碰後回正 | 實際 $\omega^+$、有效 torque、落高 | 略過衝擊的平滑 reference |
| 安全恢復 | 全段淨空、分離、平移制動、持續穩定 | 附著成功或視覺重獲 |
| 可部署 | actor 資料來源、真低層、延遲、現場版本 | GT 輸入、RViz 播放或僅算法名稱 |

<a id="s19"></a>

## 19. 納入你的 RL 研究方案：把物理理解接到學習與控制選型

本章整合使用者提供的 [Notion 研究方案](https://app.notion.com/p/42612e53b51181c5946ce1a35fe520b1)、已讀原報告附錄，以及三份 2026-11-28 Plan A/B/C。方案是研究建議；歷史表是文件回報；本章的物理映射是分析。它們各自的身份不因放入同一本手冊而改變。[N-RL] [N-RAW] [PLAN-A] [PLAN-B] [PLAN-C]

### 19.1 這份方案補充了甚麼？

物理章節回答「必須產生甚麼力、力矩與運動，才可能完成接觸和恢復」。這份研究方案回答「用甚麼方法產生那些動作，以及如何判斷方法有沒有真的進步」。兩者接起來後，研究問題不再只是選 PPO、MPC 或 GRU，而是：**控制器在現有觀測、馬達動態、機體幾何和估測延遲下，能否從可達進場狀態產生可恢復的接觸狀態？**

方案保留三條身份清楚的路線。這是研究方向與候選的分工，不是三種已完成的飛控系統。[Notion §01、§03；Plan A/B/C §0]

| 路線 | 方法如何決定動作 | 目前文件身份 | 與另外兩條的關係 |
|---|---|---|---|
| A：4090 / RL | 保留 PPO + Direct-CTBR + 現有 MLP 基線；研究真實 History、phase conditioning、GRU、asymmetric actor-critic | 主研究線；新增方法仍為提案，未因此取得訓練／部署授權 | 不依賴 B 作 Teacher；不以 C 的成果回填 A 的成績 |
| B：5060 / Non-RL | 由模型、軌跡及末端條件優化產生參考，再由 feedback tracking 與恢復控制執行 | 獨立主研究線；既有 tracker 優先保護，候選替換需證據 | 與 A 共用評估身份，不必共用演算法 |
| C：Hybrid | 分別研究 residual policy、residual dynamics 或 differentiable learning | 獨立、待批准候選；不能因列入手冊就視為已啟動 | 不自動合併 A/B，不自動共享專家資料、checkpoint 或控制權 |

`docs/control/` 可以保存三條路線共同需要的物理、觀測、命令、狀態轉移與驗收理解；各自訓練腳本、演算法實作、活動 PLAN 和實驗 ledger 仍留在既有 owner 位置。

### 19.2 技術名詞先分層，避免把不同問題混在一起

| 名稱 | 所屬層級 | 在任務中回答的問題 |
|---|---|---|
| RL / Non-RL | 控制方法或學習範式 | 控制策略如何取得？ |
| PPO / SAC / TD3 | 學習演算法 | 如何利用資料更新策略參數？ |
| MLP / GRU / TCN | 函數與記憶表示 | 策略如何處理當前資訊和時間關係？ |
| Curriculum | 訓練分布與難度安排 | 訓練時見到哪些狀態、按甚麼次序？ |
| Phase-conditioned policy | 任務條件表示 | 同一觀測附近，不同任務階段如何選不同動作？ |
| Asymmetric actor-critic | 訓練資訊配置 | 哪些額外資訊只供訓練中的 critic 使用？ |
| Differential flatness / Hopf | 動力學反推／姿態構造與控制工具 | 如何由軌跡與推力方向產生姿態、角速度參考？ |
| CTBR | 控制命令抽象 | 上層向低層要求多少總推力及三軸 body rate？ |
| Rate controller / allocator | 飛控低層 | 如何把 rate 誤差轉成力矩及各電機可執行的輸出？ |
| Independent scorer | 驗收 | 連續實際運動是否滿足原任務條件？ |

因此「Hopf 與 CTBR 哪個較好」不是完整的架構比較；「PPO 與 GRU 哪個較好」也把不同層混在一起。PPO 可以訓練 GRU policy，Non-RL 可以透過 Hopf 產生 rate 參考，兩者都可能對下層發 CTBR。是否採用任何組合，仍須比較具體閉環及其成本。[Notion §03、§04、§06；主手冊控制層推導]

### 19.3 RL 最後是怎樣使飛機那樣飛？

令物理及控制所需的擴充狀態為

$$
\chi_k=(p_k,v_k,R_k,\omega_k,f_k,\eta_{\mathrm{est},k},\eta_{\mathrm{ctrl},k},z_{\mathrm{mode},k}),
$$

其中 `f` 表示實際 rotor thrust／等效 actuator state；`η` 表示估測器、控制器及必要歷史。這是教學上的狀態分類，不是新增 RM27 wire schema。

控制器實際取得的是觀測 `o_k`，未必是完整 `χ_k`。Policy 依據可用的當前觀測、歷史或 hidden state，輸出命令

$$
\mathbf c_k=\pi_\theta(o_k,h_k),\qquad
\mathbf c_k=[F_{\mathrm{sp}},\omega_{x,\mathrm{sp}},\omega_{y,\mathrm{sp}},\omega_{z,\mathrm{sp}}]^\top.
$$

這裡 `F_sp` 的物理單位、frame、頻率和 normalized action 的轉換必須由具體接口定義；不能把 policy 輸出的 `[-1,1]` 數字直接當作 N 或 rad/s。`c` 使用另一個符號，是為了不與物理章節的加速度 `a`、質量歸一化推力 `u` 混淆。

在接近板面時，policy 若要求某方向的 pitch rate，rate controller 便根據 rate 誤差和自身狀態要求力矩，allocator 再改變前後電機推力差。角速度累積後機體傾斜，推力方向隨之改變，飛機開始改變法向速度與高度。接近目標姿態時，policy 必須減小或反向調整 rate setpoint，使低層產生制動力矩；單純把 rate 命令歸零，也仍需足夠時間及 torque 才能停轉。接觸後再依估測的速度、角速度、淨空和 actuator 狀態選擇後續 CTBR。

**Policy 的輸出是對低層的要求，不是飛機瞬間已達到的狀態。** 接觸造成的衝量不會等待 policy 下一次推理；馬達也不會因 phase 改了就瞬間換成新的推力。這是要把 contact state 和 motor state 一起考慮的原因。[物理推論；Notion §02、§06；Plan A §4.1]

直接 CTBR 的 policy 不必另有一個名為 attitude controller 的軟體模組：姿態修正可以隱含在 policy 的 state-to-rate 映射中。但角速度追蹤、分配和 actuator dynamics 仍然存在，不能因此忽略姿態誤差或當作電機已直接受控。

### 19.4 為何真實 History、Motor State 和 previous actions 會重要？

考慮兩個瞬間具有相同 `p,v,R,ω` 的狀態。第一個狀態的電機剛從高推力往下降，第二個剛從低推力往上升。如果致動器有滯後，此刻的實際 thrust 及下一段加速度可能不同。對只看到 `p,v,R,ω` 的 policy，兩個不同物理狀態會看起來一樣，卻可能需要不同命令。相同問題也出現在感測資料過期、接觸檢測尚未送達、VIO 失效或 rate integrator 不同時。

這支持檢查部分可觀測性，**尚未證明 GRU 一定優於 MLP**。研究方案先保護 MLP，再比較有意義的資訊差別。[Notion §05–§06；Plan A §2.2、§4.1]

| 輸入設計 | 真正提供甚麼 | 必須核對的風險 |
|---|---|---|
| 當前位置複製十次 | 同一瞬間的重複數值 | 不包含速度變化、延遲或 actuator 歷史 |
| 真實 history stack | 不同 acquisition time 的觀測序列 | 每筆 timestamp、取樣間隔、失效／缺失標誌、reset 和延遲 |
| Previous requested actions | Policy 原先要求的控制 | 若經 clipping、lease rejection 或延遲，並不等於真正 applied command |
| Previous applied actions | 已經送到有效低層的控制歷史 | 還不等於實際 rotor output；需明確「applied」在哪一層 |
| Motor state estimate | 對 actuator 現在狀態的估計 | 來源、模型、估計誤差、電壓與可部署性；仿真 `data.act` 不自動是真機可觀測量 |
| GRU hidden state | 學得的資訊壓縮與記憶 | 訓練序列、初始化、warm-up、reset／epoch、狀態交接 |
| TCN | 固定時間窗的時序特徵 | 樣本數與取樣間隔共同決定時間跨度（連續 H 點首尾通常為 (H−1)/f_s）；窗口過期處理 |

歷史 RM27 的 45D 被回報為：相對位置 3D 重複十次，加 world velocity 3D、rotation matrix 9D、body rates 3D。這是 `30+3+9+3=45`，不是十個時間步。現行 Repo 可能已修改，需以實際版本重新確認；不能因「45D」這個名稱就推斷有時序建模。[Notion §06；Plan A §0.2、§4.1]

候選 observation 應逐欄記錄 `source / frame / unit / timestamp / age / validity / deployability`。需要的資訊可能包含相對板面位姿、線速度、姿態、body rate、previous applied control、actuator estimate、接觸階段及估測品質；是否新增、如何編碼和取樣，仍是待驗證方案，不是已凍結接口。

### 19.5 Asymmetric actor-critic：可以用真值幫助訓練，但不能替 actor 偷看答案

方案提出的 asymmetric actor-critic，是讓 actor 使用未來能從機上取得的觀測，而 critic 在訓練中使用額外資訊評估回報。例如 critic 可在明確設定下讀取 simulator state、模型參數或其他 privileged quantities；actor 部署時仍只讀取 `o_k`。[Notion §06；Plan A §3、§4.1]

需要查的不是只有 actor 第一層輸入。若 observation normalization、歷史構造、contact phase、reset selection 或評估控制流程含有部署時無法取得的真值，也可能形成資訊洩漏。獨立 scorer 可以用 GT 判定真實碰撞；runtime policy 的事件判斷則必須來自聲明的可用感測或估測。兩者的權限不同。

訓練環境使用 GT 建立 curriculum 或 reset 分布，本身不等於 actor 資訊洩漏；需要避免的是 GT 成為部署時不存在的 runtime 切換訊號，或使評估分布與能力宣稱不一致。

這種訓練架構不會自行補出缺失感測器，也不保證碰撞後估測可用。若 actor 在接觸後一段時間只剩 IMU 或過期視覺，必須把這段可觀測性和恢復／重新接管條件明確納入研究。

### 19.6 Phase conditioning 的物理理由與邊界

接近、轉姿、角速度制動、碰撞過渡、分離、止跌與平移制動，對命令的要求不同。例如在板附近，增加沿法向向外的推力可有助分離；在已充分分離時繼續相同動作，卻可能造成過大的退離速度。已回正後仍有下降速度時，需要的上推力也不同於已懸停時。

Phase conditioning 的候選價值，是給策略一個可解讀的任務條件，減少同一策略同時追逐不同目標的混淆；不是把六個動作切成互不相干的固定秒數腳本。可先比較「單一 policy + phase observation」與原基線，再判斷是否值得研究多 policy。[Notion §06；Plan A §5.1]

| 問題 | 正確研究方式 |
|---|---|
| phase 從哪裡來？ | 明確說明來自 estimator、contact detector、幾何條件或任務管理器，不能偷偷使用未來或 oracle contact |
| 何時切換？ | 依當下幾何、運動與事件的可用性；分清物理碰撞時間、檢測時間、命令生效時間 |
| 分階段成功怎樣接起來？ | 在同一連續 rollout 中保留速度、馬達、估測器與 controller state；不能在每個階段 reset 成理想狀態 |
| 多 policy 是否等於多個控制出口？ | 否。有效 control authority 和命令出口仍須一致，不可同時向同一低層競爭 |
| recover phase 是否保證可恢復？ | 否。若碰前狀態已使全機淨空或落高條件無解，改 phase 名稱不能創造物理餘量 |

### 19.7 Curriculum、reward 與末端狀態：把物理理解變成可驗證的學習問題

#### 19.71 Curriculum 應改變狀態分布，保留物理一致性

較接近目標的局部任務可以幫助分析末段能力，但一個末段起點是否有效，不只由位置和姿態決定。其速度、角速度、馬達推力、previous applied command、估測歷史及剩餘高度，要與該情境一致。若直接在近板處放入「已對準、零角速度、理想 actuator」狀態，policy 的局部成功可能不能由正常進場達到。

因此應區分：

- **局部能力測試**：在聲明的凍結狀態下，指定 controller 能完成哪一段。
- **可連接性測試**：前段連續運動能否產生下一段需要的完整狀態分布。
- **完整任務測試**：從合法進場開始，連續完成接觸、淨空、分離與穩定保持。

方案中的 state-conditioned curriculum 是候選機制，歷史 curriculum 的存在並不證明它已解決 earlier distribution。也不能把局部 `30/30` 或若干序列連接結果相乘，當作完整任務成功率。[Notion §05–§06、§09；Plan A §2.1]

#### 19.72 Reward 是訓練訊號，scorer 是任務判定

可討論的物理特徵包含接觸位置誤差、法向與切向接觸點速度、推力軸／完整姿態、角速度、板邊餘量、全機淨空、actuator clipping、剩餘高度、分離速度和穩定保持。這些特徵的優先順序應跟任務階段一致；本手冊不指定新的 reward 係數。[Notion §05、§09；物理章節推論]

例如：只獎勵 COM 接近板，未必會產生合法底部首觸；只獎勵姿態回正，未必會制動下落和退離速度；過強的傾斜或 action-rate 懲罰，可能壓制完成機動所需要的動作。這些是需要用實際 trace 驗證的可能機制，不能直接認定為目前唯一根因。

PPO 的 reward／loss 改善是學習診斷，獨立 scorer 仍應保留原本的接觸、禁止碰撞、包絡、分離及 hold 條件。若 native task 指標沒有改善，不能因 reward 變高而宣稱任務能力進步。改 reward、observation、reset、network、physics 和 scorer 若同時發生，也很難知道哪一項造成結果。[Notion §09；Plan A §1.4、§5.1–§5.2]

### 19.8 三類 Hybrid 方法各自學甚麼？

| 候選 | 概念式 | 要證明的價值 | 不等於甚麼 |
|---|---|---|---|
| Residual policy | `c = c_base + Δcθ`，實際還有明確的單位、限制及介面映射 | 在凍結 baseline 的工作區域，補償行為是否提升獨立閉環表現 | 不等於可靠 controller 或安全保證 |
| Residual dynamics | `χ_next ≈ f_nominal(χ,c) + Δfφ(χ,c)`，只是局部表示概念 | 原名義模型的單步／多步預測誤差能否在 heldout 減少 | 不等於控制動作殘差，也不等於完整任務成功 |
| Differentiable learning | 利用可微模型對策略／參數計算梯度 | 模型與梯度在聲明有效域內是否正確、是否有成本／性能收益 | 不等於一套固定 policy 架構，也不與 RL 互斥 |

對 residual policy，把修正量限制得很小，也未必使碰撞附近安全：基準已靠近 forbidden geometry 或可恢復邊界時，小命令差可能仍有大影響。對 residual dynamics，降低訓練預測誤差不能直接證明 OOD 或碰撞模式有效。對 differentiable learning，平滑自由飛行子問題與接觸／摩擦／模式切換的梯度品質必須分開檢查。[Notion §07；Plan C §2.1、§3–§5]

Plan C 把三條分支命名為 C-R、C-D、C-G，並明確不要求同時導入。先建立可信基準與資料，再由瓶頸選擇候選；可以否決全部候選，不必為了有 Hybrid 結果而疊加方法。Plan C 的這個命名，也與歷史 Non-RL 實驗中的候選 C/D 無關。[Plan B §2；Plan C §2.1、§5]

### 19.9 受控對照、資料切分與完整分母

從方案可整理出以下研究判別，而不是立即啟動的實驗指令。[Notion §09；Plan A §5；Plan B §5；Plan C §5]

| 問題 | 合理的對照 | 必須保持可比的條件 |
|---|---|---|
| 是否缺時間資訊？ | 當前觀測 vs 真實 history | 演算法、觀測來源、資料身份、budget 和 evaluator；架構容量差異另報 |
| 記憶結構是否有用？ | 在相同可用資訊下比較 History MLP 與 GRU | 取樣頻率、窗口／warm-up、reset、推理成本、seed |
| 是否有階段干擾？ | 原基線 vs phase conditioning | 相同任務／資料與回饋條件，保留每階段退化結果 |
| Privileged critic 是否有益？ | actor-visible 資訊一致的對照 | 不洩漏真值，不同 critic 設定單獨記錄 |
| 模型式候選是否較好？ | 原 tracker vs 指定 geometric/MPC 候選 | 實際 actuator chain、模型、狀態來源、deadline、場景 |
| Residual 是否值得？ | frozen base vs 同一 base 加單一 residual | base 不同時修改，資料與評估獨立 |

以原始 navigation trajectory／source family 切分 train、dev、heldout；不能把同一 seed 的相鄰 frame 拆到訓練和測試再宣稱泛化。模型選擇用 dev，heldout 不反覆調參。曾觀看或用來選參數的資料，不應重新命名為 fresh heldout。

固定交接研究可比較控制器對同一完整 snapshot 的能力；完整導航研究則要把所有合法嘗試保留在分母，包括拒絕接管、退出、失敗及成功。只報 `success | accepted` 會漏掉前端可用性。重播、延長同一 run 或同一 source 的變體也不是新增獨立成功樣本。[Notion §09；Plan A/B/C §1.2、§1.4]

### 19.10 歷史結果如何限制本次研究解讀

具體數字與範圍集中在 §13.3，避免在方案章複製出另一組不一致的歷史成績表。保留四個判斷：terminal 局部成功不等於 earlier autonomous 成功；可行序列不等於 policy 已學會；合格首觸不等於碰後恢復；較低 loss 或同一 run 較長重播不會增加獨立完整成功分母。

R8／R9 Earlier 負結果支持繼續檢查資料分布、時序、可觀測性與物理可連接性，但沒有證明唯一根因，也不能冒稱已完成獨立 recovery-policy 訓練。原始 run 身份未取得時，維持歷史回報標記。[S-RESEARCH] [N-RL]

### 19.11 與原手冊必須對齊的六項語義

| 項目 | 整合後的寫法 | 來源與理由 |
|---|---|---|
| 任務範圍 | 核心接觸恢復流程到穩定恢復／重新獲取；返航入塢、舊精準降落、多機排程作歷史／長期願景，不再寫成當前必交付 | 已讀 Space「目前狀態」11/28 段落與 Plan A/B/C §0.2 一致；不要把頁頂 11/17 歷史流程誤認為新的範圍決定 |
| 完整成功 | 保留 `Q_contact ∧ Q_clearance ∧ Q_separation ∧ Q_stable` 的分項 | Notion 的三項簡寫沒有取消禁止碰撞及淨空要求；不能用文字簡寫改 scorer |
| 5 mm | 保留其來源中的 `estimated recovery clearance` 語義、時段及 profile | Plan A/B/C §1.1；不是接觸點誤差，也不是全幾何 swept clearance 的保證 |
| 8 cm | 依原 scorer 的具體距離定義、contact-free 時間與閾值判定 | 不能改稱任意「全機各點至少離板 8 cm」；也不是物理推導得到的通用回正距離 |
| 雙向推力研究 | 可借鑑 recurrent、部分可觀測與恢復思路；機體輸入集合另核 | Notion §08、§11；不能把能輸出負推力的研究結論移植到現有單向推力機 |
| 三份 plan 的 scope | 較窄的現階段審查／通用穩定性與離線研究提案；主手冊仍保留完整接觸恢復的知識解釋 | Plan A/B/C §0–§1；方案的 scope 不等於重新定義整個 RM27 任務，引用也不構成啟動實驗的授權 |

### 19.12 Roadmap 和未知：先辨認瓶頸，再決定改哪一層

Notion 的 Roadmap 是提案：Baseline/Physics Audit → 分項能力 → Learning Mechanism → 連續整合 → Advanced Methods → Robustness/Sim-to-Real。附上的 Plan A/B/C 進一步限制其當前可討論的工作範圍，並提供各自的 evidence gates。手冊只解釋這些步驟的依賴，不把它們改成已批准的排程。[Notion §09；Plan A/B/C §5]

首先需要的證據是現行 Repo/HEAD/dirty、checkpoint、normalizer、observation 資料流、actuator 模型、完整幾何、scorer identity 和原 run。觀測或模型尚不明時，同時升級網絡、reward、curriculum、motor model 及 solver，很難解釋改進來自哪裡。

目前未凍結或未實測的項目包括：真實 history 長度與頻率、GRU hidden size、actor/critic 欄位、reward 權重、部署延遲、實機推力響應、摩擦／柔順接觸參數、平台 27.5° 的參考平面與法向、可用高度和完整碰後估測恢復條件。原報告的兩層 256 單元 MLP、JAX、30% 停止示例均不能當作 RM27 已批准配置。[Notion §11；Plan A/B/C §0]

停止或否決候選的依據包括：資料身份對不上、GT 洩漏、超出事前預算、獨立能力沒有改善、基線退化或新增限制違反。若只改善 reward、loss 或 development 重播，應保留結果但不能宣稱任務前進；同樣不能修改 scorer 或重定義分母來製造進展。

### 19.13 原始 Deep Research 校訂與來源對照

原附錄應作研究史保留，與已校訂內容分開。它並不是更新主手冊時可直接照搬的權威實驗報告。以下校訂均來自父頁及附上方案的明文說明。

| 原文容易誤導的說法 | 應保留的校訂 |
|---|---|
| 「R8/R9 測試接觸後恢復都未完成」 | Earlier 接觸能力拓展與碰後恢復訓練是不同問題 |
| 「R9.1 糾正飛行員操作」 | corrective pilot 不是人工真機飛行試驗 |
| 「45D 複製的時間窗口」 | 歷史位置複製不是時間序列 |
| 「先在平台保持接觸」 | RM27 以指定首觸後安全分離為任務語義，附著／保持不是可替換的成功條件 |
| 「雙向推力倒置恢復可直接借用」 | 輸入集合、硬體和可觀測性不同，不能直接轉移能力結論 |
| 「2×256 MLP、JAX、30%」 | 論文或原文示例，不是批准設定與門檻 |
| 「SAC/TD3 必然較好，或 IRL/GAIL 能解決分布偏移」 | 只能當候選；需本任務的資料覆蓋、專家品質及閉環對照證據 |
| 「142 g 與 145 g 是可合併的同一機體證據」 | ASM2 研究模型與歷史實體回報分開識別 |

### 19.14 為何這份方案沒有直接全面換算法？

Notion 的排序是**研究投入建議**，不是在 RM27 上已完成的算法排名。它首先保護 PPO 與既有局部能力，並檢查 observation、物理模型、訓練分布和評分是否對齊；Non-RL 仍有獨立研究價值。[N-RL §04、§10]

| 方法／工作 | 方案中的定位 | 要先有甚麼證據 |
|---|---|---|
| PPO、model-based optimal control、SysID | 核心 | 可重現的基線、模型／資料／控制語義 |
| Phase conditioning、真 history、GRU | 優先機制候選 | 階段干擾或部分可觀測性是否實際影響結果 |
| Curriculum／domain randomization | 候選訓練策略 | 起點物理一致、隨機範圍有依據，避免只學孤立末段 |
| SAC／TD3 | 條件式替代對照 | 相同任務、資訊、預算、scorer 下是否有收益 |
| Model-based RL | 中、條件式 | 可信模型、模型誤差分析與真正閉環收益 |
| DAgger | 條件式 | 專家能否在 learner 實際走到的狀態給可靠閉環標註 |
| BC | 保留歷史負結果，不原樣重複 | 示範覆蓋、閉環誤差與接觸幾何問題是否被釐清 |
| Offline RL（CQL／IQL） | 較低、條件式 | 資料是否涵蓋成功與失敗、動作支持域及可用 reward |
| IRL／AIRL／GAIL | 較低 | 明確物理任務是否真的缺 reward；示範與分布偏移是否可處理 |
| Residual policy／dynamics | 條件式進階候選 | frozen baseline、資料品質、模型誤差與獨立閉環收益 |
| Differentiable learning | 條件式進階候選 | 自由飛行梯度可信；接觸非光滑處另驗 |
| ACT／Diffusion Policy | 暫不優先 | 低維高頻控制是否確實需要生成式動作序列及其推理成本 |
| Transformer／VLA | 暫不優先 | 是否有足夠資料、任務需求及板端收益支持增加規模 |

Model-based RL 仍是學習方法，不等於 B 路線的 Non-RL model-based optimal control。

**最實用的研究順序**是先找到哪一層出錯，再改那一層。若 allocator 已飽和而 reference 不可飛，單純換網絡不會增加實體力矩；若 actuator history 使同一 observation 對應不同後續動態，加入有意義的時間資訊就值得對照；若首觸已合格但碰後超速，應先研究 terminal state 與分離制動，不能只提高接觸 reward。

### 19.15 方案中的補充文獻：保留線索，也保留查證狀態

> **v3 文獻補充**：以下表格保留 v2 編製時的查證狀態。新附的深讀報告另有 #14 REFLEX、#20 Inclined Quadrotor Landing、#23 SimpleFlight、#28 Flightning、#30 Learning Agile Quadrotor Flight in the Real World 等正文分析；原件版本、試驗限制及缺件以該 [報告](literature/RM27-literature-deep-read-v2.md) 的相應條目為準。這不代表本輪完成 paper-to-code 或新實驗。

以下是 Notion 方案列出的其他研究入口，**本版沒有逐篇重做其全部 paper-to-code／實驗核對**。列入此表不等於認可原報告的所有敘述，更不構成 RM27 已採用的架構。[N-RL §08]

| 文獻入口 | 方案想借鑑的方向 | 尚需核對的適用邊界 |
|---|---|---|
| [SimpleFlight](https://arxiv.org/abs/2412.11764) | PPO、SysID、飛行控制工程 | Tracking 與指定首觸／恢復的任務差異 |
| [Flightning](https://arxiv.org/abs/2410.15979) | Differentiable learning | 動力學及梯度有效域、接觸是否適用 |
| [Inclined Quadrotor Landing](https://arxiv.org/abs/2103.09043) | PPO、curriculum、傾斜目標 | goal／landing event 與 native 物理首觸不同 |
| [REFLEX](https://arxiv.org/abs/2610.15867) | 擾動後恢復 | 原文版本、輸入集合、接觸幾何及機體；本輪原件未成功取得 |
| [Agile Fall Recovery](https://arxiv.org/abs/2606.16513) | Recurrent policy、asymmetric actor-critic | 原件本輪未成功取得；方案提到的雙向推力需原件再核，不當成已驗證 RM27 能力 |
| [Learning Agile Quadrotor Flight in the Real World](https://arxiv.org/abs/2602.10111) | residual dynamics／可微策略優化 | 自由飛行證據如何與接觸任務分開 |
| [Differentiable quadruped locomotion](https://proceedings.mlr.press/v270/song25a.html) | 可微仿真的研究方法 | 四足接觸及作動器不可直接外推四旋翼 |
| [GAIL](https://arxiv.org/abs/1606.03476) | 對抗式模仿 | 專家品質、資料支持域、reward ambiguity 與閉環失敗 |

這份手冊完整保留方案想問的研究問題；對沒有原件的新論文，正確做法是標待核對，而不是為了填滿比較表補出不存在的數值。

### 19.16 本次文件工作與後續工程工作的接點

目前交付是知識整合與來源核對，適合在 ChatGPT 中完成。進入真實 Repo 的改動時，再用 Codex 的 Plan、High／Extra High 推理與只讀 subagents 分工檢查 4090 和 5060；若真的並行實作，才用獨立 worktree，先對齊共用介面與整合驗證。這次沒有需要 GUI 觀察的 live flight，因此未用 Computer Use 代替 telemetry。

三份 Plan 的較窄研究 scope 原樣保留，不由本手冊放寬；本手冊也不把那些舊提案當作正在執行的命令。將來需要動控制器時，先讀實際 Repo／Vault、baseline 與最新 PLAN，再決定具體方法、預算和驗證，而不是以本文的教學示例直接產生飛控參數。

<a id="s20"></a>

## 20. 本次討論的覆蓋對照、修訂紀錄與查閱方式

### 20.1 「包括所有」在這份文件中的可核對範圍

本版以**本次可見的對話、使用者提供的舊手冊、Notion 方案、三份附件及已取得的相關原件**作範圍，逐項補回先前只有簡述或遺漏的核心主題。它是可反覆閱讀的整合手冊，不是逐字聊天記錄；未取得的其他對話、主機工作樹、Vault 與原始實驗 log 不宣稱已收錄。

| 對話／方案中的問題 | 對應章節 | 本版內容與邊界 |
|---|---|---|
| `docs/control/` 只給 Non-RL 用嗎？ | §1、§12、§15、§19.1 | 跨 RL／Non-RL／Sim／PX4 的共用知識；實作 owner 分開 |
| 要把每個狀態拆成不同 MD 嗎？ | §3、§11、§15、§20.3 | 先用一份主手冊區分物理、phase、authority、contact、health；既有正式契約仍各司其職 |
| 整個 RM27 飛行任務與現在範圍 | §2、§11、§19.11 | 核心接觸恢復、continuation；保留返庫／輪換的歷史與延後狀態 |
| 機體為何能轉向板、仍繼續接近？ | §4、§6、§17.1 | 速度與加速度方向不同；剩餘動量、起轉與煞車距離 |
| 姿態、高度、速度的耦合 | §4.2、§6.1、§9 | 欠驅動、重力投影、斜板／垂直／頭頂幾何 |
| 接觸前怎樣煞停旋轉？ | §4.3–4.5、§6.3 | 差動力矩、角速度慣性、反向煞轉與 motor lag |
| 四顆馬達怎樣形成動作？ | §4.3–4.5、§6.3、§13.5 | 組合力矩因果、ASM2 模型 mixer、推力／力矩耦合飽和；未造實際 RPM log |
| 終端 $p,v,a,j$ 關係 | §6.2 | 完整固定法向式及轉動法向擴充；碰前左極限 |
| 為甚麼加速度／jerk 決定姿態／rate？ | §5.2、§5.6 | 明確微分推導、平行／垂直分量、snap、零推力退化 |
| Hopf fibration 控制器是甚麼？ | §5.3、§5.5、§18.5 | 方向與 fiber、north／south charts、控制方法與參考構造 |
| Hopf 與 CTBR 的差別 | §5.1、§5.4–5.6、§19.2 | 方法層、命令層、可共存架構與低層依賴 |
| Hopf twist 是 yaw 嗎？ | §5.5 | quaternion 組合、heading 反例、軸向 rate 與 chart transition |
| 接觸點速度為何不同於 COM？ | §7.1–7.2、§6.2 | $R(\omega\times r)$、理想中心對齊的特例、表面相對速度 |
| 移動／旋轉板怎樣處理？ | §6.2、§7.4 | 板材料速度、法向導數、完整 gap derivative |
| 質心退開仍可能擦板？ | §7.3–7.4、§17.2 | 二維及三維圓盤、完整掃掠、板邊、連續與取樣檢查 |
| 碰撞怎樣改變速度與角速度？ | §8、§8.1 | 衝量、偏心有效質量、持續接觸邊界、單點數值示例 |
| 回正、止跌和水平停住為何不同？ | §9、§9.2 | 平移制動、高度／空間預算、不能固定「加滿再回正」 |
| 接觸事件與恢復延遲 | §9.3、§11、§14 | specific force、detector／physical event／apply time、估測恢復 |
| 可恢復接觸狀態如何定義？ | §10 | 因果策略、碰撞不確定性、future disturbances、可達交集與證明邊界 |
| Fast-Perching 如何實際產生動作？ | §6.2、§18.1 | 原文、固定程式版本、MINCO、terminal freedom、demo 與實機邊界 |
| PerchRL 如何產生動作？ | §18.2、§19.3 | PPO／TCN／CTBR 因果、v1／v3、MoCap／視覺來源、附著終點 |
| H／TCN／CTRV／可靠度／reward 是甚麼？ | §18.2、§19.4–19.7 | 時間資訊與估測含義；不照搬數值、不把視覺 recovery 當復飛 |
| 有哪些碰後恢復實驗可參考？ | §18.3–18.4 | 2015 時序／高度、Powerline 名義恢復；不同任務與模型 |
| 新 RL 方案的 A／B／C 怎樣組合？ | §19.1、§19.8、§19.11–19.16 | 獨立主線與候選、當前 scope、未批准狀態、roadmap |
| History、GRU、Asymmetric Actor-Critic | §19.4–19.5 | 時間戳、motor estimate、previous actions、hidden state、GT 邊界 |
| Phase、curriculum 與 reset | §19.6–19.7 | 物理一致性、可連接性、連續 rollout，不拼接成功 |
| Residual／differentiable 方法有何差別？ | §19.8 | 控制殘差、動力學殘差、模型梯度，非同一層 |
| 為何不是直接換 SAC／GAIL／大模型？ | §19.14–19.15 | 方法層級、條件式候選、文獻待核對範圍 |
| RL／Non-RL 如何公平比較？ | §12、§19.9 | fixed-handover vs E2E、source-family split、完整分母 |
| 成功的真正定義與舊 scorer 差別 | §9.1、§13.4 | 四項 Q、legacy joint_success、持續 hold、5mm／8cm／deadline 語義 |
| 已有成果與 No-Go 如何保存？ | §13、§19.10–19.13 | 同模型／checkpoint／scorer，保留 witness 與 FAIL，不混分母 |
| 完整動作如何物理複盤？ | §14、§16 | 同步狀態／電機／接觸曲線、先找最早違規、按實際證據驗證 |
| 專案參數還有哪些未知？ | §16、§19.12 | 27.5° 定義、實機 SysID、幾何、感測延遲、live version |
| 圖示與可反覆操作的可視化 | §5、§7、§8；`interactive.html` | 四組精確圖與離線滑桿，所有數值標示教學假設 |

### 20.2 相對舊版的主要更正

1. 把「現行全系統必含返庫」改成帶日期的任務範圍，保留 11/17 舊目標及 11/28 延後回報。
2. 明定推導以 COM 為原點，補 body-origin 的位置／速度轉換。
3. 補完整 terminal constraints、轉動板例外、Hopf quaternion／body-rate／chart，以及電機起轉和煞轉的因果。
4. 補四組精確圖、離線互動、偏心衝擊例子、Recovery 文獻時序及逐篇控制機制。
5. 把 legacy `joint_success` 與共同四項 Q 分開，修正 normal-speed 正負號、8 cm 距離及 2 s deadline 的讀法。
6. 補因果策略與未來擾動，使「可恢復集合」不再被誤讀成 sampled pass 的安全保證。
7. 加入 Notion 全面研究方案與 Plan A/B/C 的方法／物理對應，校訂 45D、R9.1 pilot、R8/R9 失敗階段及未批准配置。
8. 將 Repo 引用固定到可追溯版本，增加主題覆蓋表；明列原件不可得和本輪未做的工程驗證。

### 20.3 怎樣放入 `rm27_drones/docs/control/`？

ZIP 的頂層就是 `docs/control/`，便於在 Repo 根目錄下比對後放入。**主手冊只有一份**：`FLIGHT_CONTACT_RECOVERY_GUIDE.md`。`README.md` 提供讀法；`assets/` 保存 PNG／SVG；`interactive.html` 用瀏覽器開啟即可操作；`sources/` 保存這次使用者方案的參考快照，並非活動 PLAN；`source_manifest.json` 記錄來源身份。 v3 另增加 `literature/`，用於獨立收錄原始文獻深讀報告及跨文件閱讀索引。

如果只下載單一 `RM27_FLIGHT_CONTACT_RECOVERY_GUIDE.md`，所有解釋、推導、表格與 Mermaid 仍在同一檔；四張圖片及離線控件需要 ZIP 的相鄰資產。文字不依賴互動頁才成立。這套檔案可以服務 RL 和 Non-RL；不必按每一個姿態／phase 各寫一份重複的 MD。

日後值得拆開的內容，是有獨立 owner 和版本生命週期的正式 STATE／CONTROL／EVALUATION contract、具體控制器設計、當輪實驗及實測報告。那些已經有既有位置，本手冊引用它們，而不重新發明另一份規範。

### 20.4 v2 做了哪些驗證？

本版的驗證限於**文件與解析示例**：來源／版本核對、公式與數值一致性、四圖視覺檢查、互動計算與控制元件的離線執行檢查、Markdown 連結／章節／數學格式、ZIP 完整性及主文件一致性。這些結果不能升格為 Native contact、PX4 SITL 或實機 PASS。

實際 RM27 的 full rollout、motor SysID、現場感測、最新 4090 policy 與 5060 controller 均沒有在本次重跑。對它們仍保留歷史來源身份及 UNKNOWN／NOT_RUN，待相應工程工作取得原始證據。
---

<a id="s21"></a>

## 21. 36 篇文獻深讀報告與研究證據索引

### 21.1 為甚麼分開保存？

本手冊是控制理論與工程概念的共用導讀；逐篇文獻報告是學術證據的獨立來源；Plan A/B/C 是研究方案。各自有不同更新頻率與證據身份，不能互相取代。為減少重複維護，v3 保留既有 §1–20，並新增：

- [文獻深讀報告 v2（2026-11-28，原文）](literature/RM27-literature-deep-read-v2.md)：36 條，原清單 32 篇及 4 篇補充；保留原編號、正文、圖表分析與限制。
- [文獻索引](literature/README.md)：按原 A–F 分類及主手冊概念導航，並列出 36 個條目的原文行號；可返回主手冊、Plan A/B/C。
- [Plan A](sources/PLAN_A_REFERENCE.md)、[Plan B](sources/PLAN_B_REFERENCE.md)、[Plan C](sources/PLAN_C_REFERENCE.md)：原有方案快照，保留其待批准及未執行身份。

### 21.2 文獻覆蓋與證據邊界

依使用者新上傳報告的開頭，36 篇都有條目，34 篇以可讀正文／原文 PDF 為基礎；#12、#15 僅取得原始摘要及作者補充資訊。#29 依作者預印本，未逐頁比對 Nature 正式版；#6 使用原文鏡像；#4 的數值綁定 v1；#35、#36 依專案縮寫與作者來源定位。這是報告本身記載的核查範圍，不是本次整合重新讀取所有論文的聲明。

| 原報告分類 | 原編號 | 內容範圍 |
|---|---|---|
| A | #1–8 | 停棲、軌跡生成與控制 |
| B | #9–14 | 碰撞、防護、估測與恢復 |
| C | #15–17 | 模型式控制、辨識與視覺 |
| D | #18–27 | 強化學習、感知與飛行 |
| E | #28–32 | 可微模擬與世界模型 |
| F | #33–36 | 四篇補充（Powerline、s-ARQ、HybridRoA、IDTO） |

### 21.3 如何使用這份新增文獻資料

原報告開頭列出六項有實質變化的校訂，末尾列出跨篇判讀方式。閱讀時尤其注意實驗分母、失敗樣本是否納入、比較條件同時改變幾項，以及感測真值是閉環輸入還是僅供評估。原報告的「recovery」在各研究中不一定表示相同能力，模擬與真機證據亦不得混合。研究方法的存在、求解耗時或成功影片不能單獨作為本專案能力證據。

本輪只進行文件編排及來源保全；不新增實施方案、控制設定、硬體資格、活動 PLAN、驗收條件或飛行結果。主手冊過去章節中的原件閱讀紀錄保持 v2 歷史身份；新報告的校訂不得被理解為對本機任何配置的實驗證明。

### 21.4 v3 更新紀錄

- 基於上一版實際 ZIP 與獨立 MD 一致的 20 章主手冊，而非更早的 17 章快照。
- 增加獨立文獻報告原文、索引、主手冊 §21 及少量交叉連結；既有圖像、離線互動頁、Notion 及 A/B/C 原文快照保持原字節。
- `source_manifest.json` 記錄原報告 SHA-256、原包身份及此次更新範圍；`verification.json` 記錄本次文件驗證，並保留上一版的驗證報告作歷史對照。
- 不更改 RM27 Repo、Notion、控制程式、實驗 gate 或歷史 PASS／FAIL。

---

### 文件維護規則

- **工程事實**：Repo、Commit、實際配置、run manifest、原始 ULog/telemetry、native scorer 是主要證據。
- **專案決策與研究史**：RM27 Space 與 Obsidian Vault；要附事件日期與來源身份。
- **研究教學**：本手冊；容許清楚標註的推導和示例，不直接改寫正式契約。
- 當新證據否定舊結論，應寫明「舊結論、條件、新證據與更新日期」，不要清除可重現的 FAIL/witness。
- 若需要把本手冊轉成正式接口或控制器實作，先核對實際 `AGENTS.md`、活動 PLAN、branch/dirty 與 Contracts，並取得重大變更的確認。

[R-STATE]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/STATE.md
[R-CONTROL]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/CONTROL.md
[R-DYN]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/DYNAMICS.md
[R-EVAL]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/EVALUATION.md
[R-GEOM]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/GEOMETRY.md
[R-CONTRACTS]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/.agents/docs/contracts/README.md
[R-SPEC]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/onboard/.agents/docs/SPEC.md
[R-CFG]: https://github.com/shiuhou/rm27_drones/blob/40ebadfc9c14c25d7f0837bed256259eb798d216/components/rm27_non_rl/configs/asm2_contact_recovery.json
[N-RL]: https://app.notion.com/p/42612e53b51181c5946ce1a35fe520b1
[N-RAW]: https://app.notion.com/p/42612e53b51181ddb352f256fae1f0d2
[PLAN-A]: https://chatgpt.com/library?file_id=libfile_33b0b8494b308191953fac3b1f6b4621&account_id=personal
[PLAN-B]: https://chatgpt.com/library?file_id=libfile_b0ef6b8c2ae48191bbeedcb7e06472e8&account_id=personal
[PLAN-C]: https://chatgpt.com/library?file_id=libfile_e497981bb5848191842aa72c360cf72a&account_id=personal
[S-NOW]: https://chatgpt.com/space/page_f96f8243df8c819192f839fffd5108cf
[S-RESEARCH]: https://chatgpt.com/space/page_0a564a87a108819181a5e0f450e3283b
[P-FAST]: https://arxiv.org/pdf/2203.01061v2
[P-FAST-CODE]: https://github.com/ZJU-FAST-Lab/Fast-Perching/tree/d4c0a7e66d9fa9939171b01b96fb4a4fb7cb577b
[P-PERCH3]: https://arxiv.org/html/2606.03441v3
[P-PERCH1]: https://arxiv.org/html/2606.03441v1
[P-HOPF]: https://doi.org/10.1007/978-3-030-28619-4_20
[P-ACRORL]: https://rislab.org/papers/RodSayRat260526.pdf
[P-RECOVERY]: https://bdml.stanford.edu/pmwiki/uploads/Main/PerchingPublications/IROS_2015_Recovery.pdf
[P-POWERLINE]: https://arxiv.org/html/2202.06434v1
[P-REACH]: https://arxiv.org/abs/0911.4625
[P-PX4]: https://docs.px4.io/main/en/msg_docs/VehicleRatesSetpoint
