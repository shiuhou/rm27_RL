"""
contact_scorer_reward_template.py
27.5° 接觸面 / 機腹短暫接觸：成功評分器 + reward v0 的示意範本。

重要：
- 這是範本，不是你 Repo 的實作。所有門檻數值都是占位值，必須由你在 M0 填寫並凍結。
- 評分器（evaluate_episode）與 reward（RewardCfg / reward_step）刻意分開，
  訓練程式只能 import reward，不應能改動評分器門檻。
- 座標約定：世界座標 z 向上；R 為機體→世界旋轉矩陣；omega_b 為機體座標角速度。
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np


# --------------------------------------------------------------------------- #
# 1. 規格（M0 由使用者凍結）
# --------------------------------------------------------------------------- #
@dataclass
class ContactSpec:
    # 幾何
    n: np.ndarray                 # 接觸面外法向（世界座標，指向自由空間，單位向量）
    belly_normal_b: np.ndarray    # 機腹外法向（機體座標，單位向量）
    patch_center: np.ndarray      # 有效區域中心（世界座標）
    patch_u: np.ndarray           # 區域平面內單位向量 1
    patch_w: np.ndarray           # 區域平面內單位向量 2
    half_u: float = 0.10          # [占位] 區域半長 (m)
    half_w: float = 0.10          # [占位] 區域半寬 (m)

    # 合格接觸門檻（在接觸前一個物理步判定）— 全部為占位值
    delta_theta: float = np.deg2rad(10.0)  # 對齊容許
    s_n_min: float = 0.2                   # 接近速度下限 (m/s)，s_n = -n·v_c
    s_n_max: float = 1.0                   # 接近速度上限 (m/s)
    v_t_max: float = 0.5                   # 切向速度上限 (m/s)
    omega_max: float = 3.0                 # 角速度上限 (rad/s)
    edge_margin: float = 0.03              # 離區域邊緣的最小餘量 (m)

    # 事件確認與觀察
    F_min: float = 0.5                     # 機腹法向力門檻 (N)
    k_confirm: int = 3                     # 連續幾個物理步超過 F_min 才算事件
    t_end: float = 2.0                     # 觀察截止 (s)


# --------------------------------------------------------------------------- #
# 2. 幾何與運動學小工具
# --------------------------------------------------------------------------- #
def align_angle(R: np.ndarray, spec: ContactSpec) -> float:
    """機腹外法向與 -n 的夾角（0 表示完全貼合方向）。"""
    b = R @ spec.belly_normal_b
    return float(np.arccos(np.clip(np.dot(b, -spec.n), -1.0, 1.0)))


def contact_point_velocity(v: np.ndarray, R: np.ndarray, omega_b: np.ndarray,
                           r_world: np.ndarray) -> np.ndarray:
    """v_c = v + omega_world × r_world；r_world 為質心到接觸點的世界向量。"""
    return v + np.cross(R @ omega_b, r_world)


def patch_margin(point: np.ndarray, spec: ContactSpec) -> float:
    """接觸點離有效區域邊緣的餘量；負值表示在區域外。"""
    d = point - spec.patch_center
    du, dw = abs(np.dot(d, spec.patch_u)), abs(np.dot(d, spec.patch_w))
    return float(min(spec.half_u - du, spec.half_w - dw))


def pre_contact_metrics(p, v, R, omega_b, c_world, spec: ContactSpec) -> dict:
    """在『接觸前一步』的狀態上計算所有門檻量（不可用碰後狀態）。"""
    r_world = c_world - p
    v_c = contact_point_velocity(v, R, omega_b, r_world)
    v_n = float(np.dot(spec.n, v_c))
    return dict(
        theta=align_angle(R, spec),
        s_n=-v_n,                                   # 接近速度（正值=朝板）
        v_t=float(np.linalg.norm(v_c - v_n * spec.n)),
        omega=float(np.linalg.norm(omega_b)),
        margin=patch_margin(c_world, spec),
    )


def check_thresholds(m: dict, spec: ContactSpec) -> list[str]:
    """回傳未通過的項目；空列表代表合格。"""
    fails = []
    if m["theta"] > spec.delta_theta:
        fails.append("alignment")
    if not (spec.s_n_min <= m["s_n"] <= spec.s_n_max):
        fails.append("normal_speed")
    if m["v_t"] > spec.v_t_max:
        fails.append("tangential_speed")
    if m["omega"] > spec.omega_max:
        fails.append("angular_rate")
    if m["margin"] < spec.edge_margin:
        fails.append("patch_position")
    return fails


# --------------------------------------------------------------------------- #
# 3. 評分器（與 reward 無關；只看物理結果）
# --------------------------------------------------------------------------- #
def find_contact_onsets(F_belly: np.ndarray, spec: ContactSpec) -> list[int]:
    """回傳每段『連續 k_confirm 步 F>F_min』的起始 index。"""
    on = F_belly > spec.F_min
    onsets, i, T = [], 0, len(on)
    while i < T:
        if on[i]:
            j = i
            while j < T and on[j]:
                j += 1
            if j - i >= spec.k_confirm:
                onsets.append(i)
            i = j
        else:
            i += 1
    return onsets


def evaluate_episode(log: dict, spec: ContactSpec) -> dict:
    """
    log 需要的欄位（每步一筆）：
      t (T,), p (T,3), v (T,3), R (T,3,3), omega_b (T,3),
      F_belly (T,)    機腹-接觸面法向力
      c_world (T,3)   機腹接觸點世界座標（無接觸時可填任意值）
      crash (T,) bool 硬失敗代理（越界、槳碰板、衝擊過大、翻覆…）
      invalid (bool)  數值失效／資料截斷（不算 Crash，另列）
    回傳：outcome ∈ {SUCCESS, MISS, CRASH, INVALID} 與診斷資訊。
    """
    if log.get("invalid", False):
        return dict(outcome="INVALID", reasons=["numerical_or_data_error"])

    in_window = log["t"] <= spec.t_end
    if np.any(log["crash"][in_window]):
        return dict(outcome="CRASH", reasons=["hard_failure"])

    onsets = [i for i in find_contact_onsets(log["F_belly"], spec) if in_window[i]]
    if not onsets:
        return dict(outcome="MISS", reasons=["no_belly_contact"])

    best_fail = None
    for i0 in onsets:
        k = max(i0 - 1, 0)                          # 接觸前一個物理步
        m = pre_contact_metrics(log["p"][k], log["v"][k], log["R"][k],
                                log["omega_b"][k], log["c_world"][i0], spec)
        fails = check_thresholds(m, spec)
        if not fails:
            return dict(outcome="SUCCESS", reasons=[], metrics=m, t_c=float(log["t"][i0]))
        best_fail = best_fail or dict(reasons=fails, metrics=m)
    return dict(outcome="MISS", **best_fail)


# --------------------------------------------------------------------------- #
# 4. Reward v0（只給學習訊號；不得拿來當成功判定）
# --------------------------------------------------------------------------- #
@dataclass
class RewardCfg:
    gamma: float = 0.99
    R_success: float = 10.0
    R_crash: float = 10.0
    step_cost: float = 0.02      # 必須 >= (1-gamma)*|Phi| 的懸停量級，見下方說明
    w_d: float = 1.0
    w_theta: float = 1.0
    w_v: float = 0.5
    w_omega: float = 0.1
    d0: float = 0.5              # 鄰近權重尺度 g(d)=exp(-d/d0)
    k_v: float = 0.5             # 期望接近速度隨距離增加的斜率
    s_far: float = 2.0           # 遠處期望接近速度上限


def quality(m: dict, spec: ContactSpec) -> float:
    """成功時的品質係數 q∈(0,1]；各項餘量越好越接近 1。"""
    s_mid = 0.5 * (spec.s_n_min + spec.s_n_max)
    s_half = 0.5 * (spec.s_n_max - spec.s_n_min)
    q_th = np.exp(-(m["theta"] / spec.delta_theta) ** 2)
    q_v = np.exp(-((m["s_n"] - s_mid) / s_half) ** 2)
    q_w = np.exp(-(m["omega"] / spec.omega_max) ** 2)
    return float(q_th * q_v * q_w)


def potential(p, v, R, omega_b, spec: ContactSpec, cfg: RewardCfg,
              r_belly_b: np.ndarray) -> float:
    """
    Phi(s)：越接近『合格接觸狀態』越大（取負的代價）。
    只在近處要求對準與減速（g(d)）；遠處不壓制轉姿。
    """
    c = p + R @ r_belly_b                              # 機腹名義接觸點
    d = float(np.linalg.norm(c - spec.patch_center))
    g = np.exp(-d / cfg.d0)
    s_mid = 0.5 * (spec.s_n_min + spec.s_n_max)
    s_star = np.clip(s_mid + cfg.k_v * d, s_mid, cfg.s_far)   # 期望接近速度，不是 0
    v_c = contact_point_velocity(v, R, omega_b, R @ r_belly_b)
    s_n = -float(np.dot(spec.n, v_c))
    theta = align_angle(R, spec)
    cost = (cfg.w_d * d
            + g * (cfg.w_theta * theta ** 2
                   + cfg.w_v * (s_n - s_star) ** 2
                   + cfg.w_omega * float(omega_b @ omega_b)))
    return -float(cost)


def reward_step(prev, nxt, done: bool, event: dict | None,
                spec: ContactSpec, cfg: RewardCfg, r_belly_b: np.ndarray) -> float:
    """
    prev / nxt：dict(p, v, R, omega_b)
    event：None，或 {"type": "success", "metrics": m} / {"type": "crash"}
    勢函數 shaping：F = gamma*Phi(s')*(1-done) - Phi(s)，終止狀態的 Phi 取 0。
    """
    phi0 = potential(**prev, spec=spec, cfg=cfg, r_belly_b=r_belly_b)
    phi1 = 0.0 if done else potential(**nxt, spec=spec, cfg=cfg, r_belly_b=r_belly_b)
    r = cfg.gamma * phi1 - phi0 - cfg.step_cost
    if event is not None:
        if event["type"] == "success":
            r += cfg.R_success * quality(event["metrics"], spec)
        elif event["type"] == "crash":
            r -= cfg.R_crash
    return float(r)


def contact_cost(m: dict, spec: ContactSpec) -> float:
    """約束式 RL 用：接觸瞬間超過安全上限記 1，否則 0（期望值須 <= d）。"""
    return float(m["s_n"] > spec.s_n_max or m["omega"] > spec.omega_max
                 or m["v_t"] > spec.v_t_max)


# --------------------------------------------------------------------------- #
# 5. 反例檢查的最小示範（用腳本化軌跡比較累積回報）
# --------------------------------------------------------------------------- #
def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _demo():
    alpha = np.deg2rad(27.5)
    n = np.array([-np.sin(alpha), 0.0, np.cos(alpha)])
    u = np.array([np.cos(alpha), 0.0, np.sin(alpha)])
    spec = ContactSpec(n=n, belly_normal_b=np.array([0, 0, -1.0]),
                       patch_center=np.zeros(3), patch_u=u,
                       patch_w=np.array([0, 1.0, 0]))
    cfg = RewardCfg()
    r_belly = np.array([0, 0, -0.03])
    R_aligned = _rot_y(-alpha)       # 令 R@[0,0,-1] = -n，需要時再核對符號

    # 先確認約定：機腹法向與 -n 對齊
    assert align_angle(R_aligned, spec) < 1e-6, "請核對旋轉約定"

    def final_event(last_state):
        """接觸事件一律交給評分規則判定：不合格就沒有成功獎勵（等同 Miss）。"""
        c_world = last_state["p"] + last_state["R"] @ r_belly
        m = pre_contact_metrics(last_state["p"], last_state["v"], last_state["R"],
                                last_state["omega_b"], c_world, spec)
        fails = check_thresholds(m, spec)
        return ({"type": "success", "metrics": m} if not fails else None), fails

    def run(states, terminate_with_contact=False):
        G, disc, fails = 0.0, 1.0, []
        for i in range(len(states) - 1):
            done = terminate_with_contact and (i == len(states) - 2)
            ev = None
            if done:
                ev, fails = final_event(states[i])      # 用接觸前一步的狀態判定
            G += disc * reward_step(states[i], states[i + 1], done, ev, spec, cfg, r_belly)
            disc *= cfg.gamma
        return G, fails

    d_hover = 0.30
    zero = np.zeros(3)
    hover = [dict(p=n * d_hover, v=zero, R=R_aligned, omega_b=zero)] * 300
    G_hover, _ = run(hover)
    phi_h = potential(**hover[0], spec=spec, cfg=cfg, r_belly_b=r_belly)
    print(f"懸停每步 shaping 增益約 {(1 - cfg.gamma) * abs(phi_h):.4f}，step_cost = {cfg.step_cost}")

    steps = 60
    ds = np.linspace(d_hover, 0.0, steps)
    # 兩種策略從同一個起始狀態出發（v = 0.5 m/s 朝板），之後一個維持慢速、一個加速撞板
    s0 = dict(p=n * d_hover, v=-n * 0.5, R=R_aligned, omega_b=zero)
    slow = [s0] + [dict(p=n * d, v=-n * 0.5, R=R_aligned, omega_b=zero) for d in ds[1:]]
    fast = [s0] + [dict(p=n * d, v=-n * 3.0, R=R_aligned, omega_b=zero) for d in ds[1:]]
    G_slow, f_slow = run(slow, terminate_with_contact=True)
    G_fast, f_fast = run(fast, terminate_with_contact=True)

    print(f"懸停 300 步       累積回報: {G_hover:8.3f}")
    print(f"慢速合格接觸      累積回報: {G_slow:8.3f}  未通過項目: {f_slow}")
    print(f"高速撞板（同起點）累積回報: {G_fast:8.3f}  未通過項目: {f_fast}")
    print("懸停不比合格接觸划算:", G_hover < G_slow)
    print("高速撞板不比慢速合格划算:", G_fast < G_slow)


if __name__ == "__main__":
    _demo()
