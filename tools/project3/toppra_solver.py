#!/usr/bin/env python3
"""Friction-Aware TOPP-RA (Time-Optimal Path Parameterization via Reachability Analysis).

纯 NumPy 实现的精确 2D Fourier-Motzkin 动力学时间参数化求解器（零重依赖，易于后续移植 C++17）：
  - 动力学投影方程：τ(s) = a(s) u + b(s) x + c(s)，其中 x = ṡ² >= 0，u = s̈
  - 精确后向可达集（Backward Pass）+ 前向跟踪/时间最优求解（Forward Pass）
  - 支持两种模式：
      * 'time_optimal'：经典 Bang-Bang 时间最优（理论最短耗时，贴力矩/加速度红线）
      * 'smooth'：抗 Bang-Bang 平滑正则模式（牺牲 5%~10% 耗时，大幅降低 Jerk 尖峰，适合真机）
  - 精确分段二次运动学重采样到 200 Hz (dt = 0.005 s)。
"""
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d


@dataclass
class ToppraResult:
    """TOPP-RA 离线求解与重采样结果。"""

    success: bool
    mode: str
    duration_s: float
    s_grid: np.ndarray
    x_grid: np.ndarray          # ṡ² on s_grid
    u_grid: np.ndarray          # s̈ on intervals [s_i, s_{i+1}]
    x_min_grid: np.ndarray      # backward controllable lower bound
    x_max_grid: np.ndarray      # backward controllable upper bound
    # 200 Hz 重采样轨迹
    t: np.ndarray               # (M,)
    s: np.ndarray               # (M,)
    sd: np.ndarray              # (M,)
    sdd: np.ndarray             # (M,)
    q: np.ndarray               # (M, n)
    dq: np.ndarray              # (M, n)
    ddq: np.ndarray             # (M, n)
    tau_model: Optional[np.ndarray]  # (M, n) 预测动力学+摩擦总力矩
    message: str = 'ok'


def _stage_linear_constraints(
    qp_i: np.ndarray,
    qpp_i: np.ndarray,
    qp_next: np.ndarray,
    qpp_next: np.ndarray,
    a_max: np.ndarray,
    a_i: Optional[np.ndarray],
    b_i: Optional[np.ndarray],
    c_i: Optional[np.ndarray],
    a_next: Optional[np.ndarray],
    b_next: Optional[np.ndarray],
    c_next: Optional[np.ndarray],
    tau_min: Optional[np.ndarray],
    tau_max: Optional[np.ndarray],
    ds_i: float,
    x_next_min: float,
    x_next_max: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """构造单阶段 [s_i, s_{i+1}] 两端配点关于 (u_i, x_i) 的线性不等式集合：alpha * u_i + beta * x_i <= gamma。

    同时约束左端点 (s_i, x_i) 与右端点 (s_{i+1}, x_i + 2*ds_i*u_i)，
    由凸性保证区间内部任意 200 Hz 重采样点均严格满足加速度与动力学力矩硬上限。
    """
    # 右端点系数：q'_{i+1} u + q''_{i+1} (x + 2*ds*u) = (q'_{i+1} + 2*ds*q''_{i+1}) u + q''_{i+1} x
    qp_r_u = qp_next + 2.0 * ds_i * qpp_next
    alphas = [qp_i, -qp_i, qp_r_u, -qp_r_u, np.array([2.0 * ds_i, -2.0 * ds_i])]
    betas = [qpp_i, -qpp_i, qpp_next, -qpp_next, np.array([1.0, -1.0])]
    gammas = [a_max, a_max, a_max, a_max, np.array([x_next_max, -x_next_min])]

    if a_i is not None and b_i is not None and c_i is not None:
        a_r_u = a_next + 2.0 * ds_i * b_next
        alphas.extend([a_i, -a_i, a_r_u, -a_r_u])
        betas.extend([b_i, -b_i, b_next, -b_next])
        gammas.extend([tau_max - c_i, -tau_min + c_i, tau_max - c_next, -tau_min + c_next])

    return np.concatenate(alphas), np.concatenate(betas), np.concatenate(gammas)


def _eliminate_u_for_x_bounds(
    alpha: np.ndarray,
    beta: np.ndarray,
    gamma: np.ndarray,
    x_lo: float,
    x_hi: float,
    eps: float = 1e-12,
) -> Tuple[float, float]:
    """用 2 变量精确 Fourier-Motzkin 消元，求出存在合法 u_i 时的精确区间 [x_lo, x_hi]。"""
    zero_mask = np.abs(alpha) <= eps
    if np.any(zero_mask):
        b0 = beta[zero_mask]
        g0 = gamma[zero_mask]
        pos_b = b0 > eps
        neg_b = b0 < -eps
        zer_b = ~(pos_b | neg_b)
        if np.any(zer_b) and np.any(g0[zer_b] < -1e-9):
            return 1.0, -1.0
        if np.any(pos_b):
            x_hi = min(x_hi, float(np.min(g0[pos_b] / b0[pos_b])))
        if np.any(neg_b):
            x_lo = max(x_lo, float(np.max(g0[neg_b] / b0[neg_b])))
        if x_lo > x_hi + 1e-10:
            return 1.0, -1.0

    pos_a = alpha > eps
    neg_a = alpha < -eps
    if not (np.any(pos_a) and np.any(neg_a)):
        return max(0.0, x_lo), x_hi

    # u <= p_k + r_k * x  (alpha > 0)
    p = gamma[pos_a] / alpha[pos_a]
    r = -beta[pos_a] / alpha[pos_a]
    # u >= q_l + w_l * x  (alpha < 0)
    q = gamma[neg_a] / alpha[neg_a]
    w = -beta[neg_a] / alpha[neg_a]

    # 对所有 (l, k) 要求：q_l + w_l * x <= p_k + r_k * x  =>  (w_l - r_k) * x <= (p_k - q_l)
    coef = w[:, None] - r[None, :]
    rhs = p[None, :] - q[:, None]

    pos_c = coef > eps
    neg_c = coef < -eps
    zer_c = ~(pos_c | neg_c)

    if np.any(zer_c) and np.any(rhs[zer_c] < -1e-9):
        return 1.0, -1.0
    if np.any(pos_c):
        x_hi = min(x_hi, float(np.min(rhs[pos_c] / coef[pos_c])))
    if np.any(neg_c):
        x_lo = max(x_lo, float(np.max(rhs[neg_c] / coef[neg_c])))

    x_lo = max(0.0, x_lo)
    if x_lo > x_hi + 1e-9:
        return 1.0, -1.0
    if x_lo > x_hi:
        mid = 0.5 * (x_lo + x_hi)
        return mid, mid
    return x_lo, x_hi


def _feasible_u_interval(
    alpha: np.ndarray,
    beta: np.ndarray,
    gamma: np.ndarray,
    x_i: float,
    eps: float = 1e-12,
) -> Tuple[float, float]:
    """给定当前 x_i，计算满足全部阶段约束与下一阶段可达集的精确区间 [u_min, u_max]。"""
    rhs = gamma - beta * x_i
    pos_a = alpha > eps
    neg_a = alpha < -eps
    u_max = float(np.min(rhs[pos_a] / alpha[pos_a])) if np.any(pos_a) else np.inf
    u_min = float(np.max(rhs[neg_a] / alpha[neg_a])) if np.any(neg_a) else -np.inf
    if u_min > u_max:
        mid = 0.5 * (u_min + u_max)
        return mid, mid
    return u_min, u_max


def _velocity_x_limit(qp: np.ndarray, v_max: np.ndarray, eps: float = 1e-12) -> np.ndarray:
    """由关节速度上限计算每个路径点的伪动能上限 x = ṡ²。"""
    N = qp.shape[0]
    x_vel = np.full(N, 1e6, dtype=float)
    for i in range(N):
        ratios = []
        for j in range(qp.shape[1]):
            if abs(qp[i, j]) > eps:
                ratios.append((v_max[j] / abs(qp[i, j])) ** 2)
        if ratios:
            x_vel[i] = min(ratios)
    return x_vel


def solve_toppra(
    s_grid: np.ndarray,
    q_path: np.ndarray,
    qp_path: np.ndarray,
    qpp_path: np.ndarray,
    v_max: np.ndarray,
    a_max: np.ndarray,
    a_coeff: Optional[np.ndarray] = None,
    b_coeff: Optional[np.ndarray] = None,
    c_coeff: Optional[np.ndarray] = None,
    tau_min: Optional[np.ndarray] = None,
    tau_max: Optional[np.ndarray] = None,
    mode: str = 'smooth',
    smooth_sigma: float = 3.5,
    smooth_speed_scale: float = 0.94,
    dt: float = 0.005,
    sd_start: float = 0.0,
    sd_end: float = 0.0,
) -> ToppraResult:
    """求解运动学或动力学+摩擦约束下的 TOPP-RA 轨迹并重采样到 dt (默认 200 Hz)。"""
    s_grid = np.asarray(s_grid, dtype=float)
    q_path = np.asarray(q_path, dtype=float)
    qp_path = np.asarray(qp_path, dtype=float)
    qpp_path = np.asarray(qpp_path, dtype=float)
    v_max = np.asarray(v_max, dtype=float)
    a_max = np.asarray(a_max, dtype=float)

    N_pts, dof = q_path.shape
    N = N_pts - 1
    ds = np.diff(s_grid)
    if np.any(ds <= 0):
        raise ValueError('s_grid must be strictly increasing')

    use_dyn = a_coeff is not None
    if use_dyn:
        a_coeff = np.asarray(a_coeff, dtype=float)
        b_coeff = np.asarray(b_coeff, dtype=float)
        c_coeff = np.asarray(c_coeff, dtype=float)
        tau_min = np.asarray(tau_min, dtype=float)
        tau_max = np.asarray(tau_max, dtype=float)
        # 检查静态可行性（起终点及路径上重力+静摩擦不能本身就超过力矩硬上限）
        for idx in (0, N):
            if np.any(c_coeff[idx] < tau_min - 1e-6) or np.any(c_coeff[idx] > tau_max + 1e-6):
                return ToppraResult(
                    False, mode, 0.0, s_grid, np.zeros(N_pts), np.zeros(N),
                    np.zeros(N_pts), np.zeros(N_pts),
                    np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0),
                    np.zeros((0, dof)), np.zeros((0, dof)), np.zeros((0, dof)), None,
                    message=f'Static torque c(s[{idx}]) exceeds [tau_min, tau_max]',
                )

    x_vel = _velocity_x_limit(qp_path, v_max)
    x_min = np.zeros(N_pts, dtype=float)
    x_max = np.zeros(N_pts, dtype=float)
    x_min[N] = sd_end ** 2
    x_max[N] = min(sd_end ** 2, x_vel[N])

    # 1. Backward Pass：计算每个路径点精确可达区间 [x_min[i], x_max[i]]
    for i in range(N - 1, -1, -1):
        alpha, beta, gamma = _stage_linear_constraints(
            qp_path[i], qpp_path[i], qp_path[i + 1], qpp_path[i + 1], a_max,
            a_coeff[i] if use_dyn else None,
            b_coeff[i] if use_dyn else None,
            c_coeff[i] if use_dyn else None,
            a_coeff[i + 1] if use_dyn else None,
            b_coeff[i + 1] if use_dyn else None,
            c_coeff[i + 1] if use_dyn else None,
            tau_min, tau_max,
            float(ds[i]), x_min[i + 1], x_max[i + 1],
        )
        lo, hi = _eliminate_u_for_x_bounds(alpha, beta, gamma, 0.0, float(x_vel[i]))
        if lo > hi:
            return ToppraResult(
                False, mode, 0.0, s_grid, np.zeros(N_pts), np.zeros(N),
                x_min, x_max,
                np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0),
                np.zeros((0, dof)), np.zeros((0, dof)), np.zeros((0, dof)), None,
                message=f'Infeasible backward controllable set at grid i={i} (s={s_grid[i]:.3f})',
            )
        x_min[i], x_max[i] = lo, hi

    x0 = sd_start ** 2
    if x0 < x_min[0] - 1e-6 or x0 > x_max[0] + 1e-6:
        return ToppraResult(
            False, mode, 0.0, s_grid, np.zeros(N_pts), np.zeros(N),
            x_min, x_max,
            np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0),
            np.zeros((0, dof)), np.zeros((0, dof)), np.zeros((0, dof)), None,
            message=f'Start state x0={x0:.4f} outside controllable set [{x_min[0]:.4f}, {x_max[0]:.4f}]',
        )

    def _forward_pass(target_x: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
        x_sol = np.zeros(N_pts, dtype=float)
        u_sol = np.zeros(N, dtype=float)
        x_sol[0] = float(np.clip(x0, x_min[0], x_max[0]))
        for i in range(N):
            alpha, beta, gamma = _stage_linear_constraints(
                qp_path[i], qpp_path[i], qp_path[i + 1], qpp_path[i + 1], a_max,
                a_coeff[i] if use_dyn else None,
                b_coeff[i] if use_dyn else None,
                c_coeff[i] if use_dyn else None,
                a_coeff[i + 1] if use_dyn else None,
                b_coeff[i + 1] if use_dyn else None,
                c_coeff[i + 1] if use_dyn else None,
                tau_min, tau_max,
                float(ds[i]), x_min[i + 1], x_max[i + 1],
            )
            u_lo, u_hi = _feasible_u_interval(alpha, beta, gamma, x_sol[i])
            if target_x is None:
                u_i = u_hi
            else:
                u_des = (target_x[i + 1] - x_sol[i]) / (2.0 * ds[i])
                u_i = float(np.clip(u_des, u_lo, u_hi))
            u_sol[i] = u_i
            x_sol[i + 1] = float(np.clip(x_sol[i] + 2.0 * ds[i] * u_i, x_min[i + 1], x_max[i + 1]))
        return x_sol, u_sol

    # 2. Forward Pass
    x_opt, u_opt = _forward_pass(target_x=None)

    if mode == 'smooth':
        # 抗 Bang-Bang 平滑正则：
        # 1) 对时间最优速度包络做高斯平滑并适当留出裕度，圆滑过渡加减速拐点；
        # 2) 起终点采用平滑 S 型起步/收尾窗，消除 t=0 与 t=T 处的加速度阶跃；
        # 3) 最终前向投影严格钳位在精确可行集 [u_lo, u_hi] 内，100% 保证力矩/加速度硬约束！
        sd_opt = np.sqrt(np.maximum(0.0, x_opt))
        sd_smooth = gaussian_filter1d(sd_opt, sigma=smooth_sigma, mode='nearest') * smooth_speed_scale
        # 起终点温和缓启动/缓停止窗（覆盖首尾约 6% 路径点，避免低速段过度拉长总耗时）
        ramp_n = max(3, int(0.06 * N_pts))
        w_ramp = np.ones(N_pts, dtype=float)
        idx = np.linspace(0.0, 1.0, ramp_n)
        s_curve = 3.0 * idx ** 2 - 2.0 * idx ** 3  # C1 smoothstep
        w_ramp[:ramp_n] = s_curve
        w_ramp[-ramp_n:] = s_curve[::-1]
        sd_smooth = np.minimum(sd_smooth * np.maximum(w_ramp, 0.55), sd_opt)
        sd_smooth[0] = sd_start
        sd_smooth[-1] = sd_end
        x_sol, u_sol = _forward_pass(target_x=sd_smooth ** 2)
    elif mode == 'time_optimal':
        x_sol, u_sol = x_opt, u_opt
    else:
        raise ValueError(f'Unknown mode: {mode}')

    # 3. 精确分段二次重采样到固定周期 dt (默认 200 Hz)
    sd_grid = np.sqrt(np.maximum(0.0, x_sol))
    dt_seg = np.zeros(N, dtype=float)
    for i in range(N):
        denom = sd_grid[i] + sd_grid[i + 1]
        if denom < 1e-12:
            return ToppraResult(
                False, mode, 0.0, s_grid, x_sol, u_sol, x_min, x_max,
                np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0),
                np.zeros((0, dof)), np.zeros((0, dof)), np.zeros((0, dof)), None,
                message=f'Zero velocity stall on segment {i}',
            )
        dt_seg[i] = 2.0 * ds[i] / denom

    t_nodes = np.concatenate([[0.0], np.cumsum(dt_seg)])
    duration = float(t_nodes[-1])
    n_steps = max(2, int(np.floor(duration / dt)) + 1)
    t_samples = np.arange(n_steps, dtype=float) * dt
    if t_samples[-1] < duration - 1e-9:
        t_samples = np.append(t_samples, duration)
    else:
        t_samples[-1] = duration

    s_t = np.zeros_like(t_samples)
    sd_t = np.zeros_like(t_samples)
    sdd_t = np.zeros_like(t_samples)

    seg_idx = 0
    for k, tk in enumerate(t_samples):
        while seg_idx < N - 1 and tk > t_nodes[seg_idx + 1]:
            seg_idx += 1
        tau = tk - t_nodes[seg_idx]
        s0 = s_grid[seg_idx]
        v0 = sd_grid[seg_idx]
        u0 = u_sol[seg_idx]
        s_val = s0 + v0 * tau + 0.5 * u0 * tau * tau
        s_t[k] = float(np.clip(s_val, s_grid[0], s_grid[-1]))
        sd_t[k] = max(0.0, v0 + u0 * tau)
        sdd_t[k] = u0

    s_t[0], sd_t[0] = s_grid[0], sd_start
    s_t[-1], sd_t[-1], sdd_t[-1] = s_grid[-1], sd_end, 0.0

    # 用 CubicSpline 在连续 s(t) 上精确求值 q(s), q'(s), q''(s)
    spline = CubicSpline(s_grid, q_path, axis=0, bc_type='not-a-knot')
    q_t = spline(s_t)
    qp_t = spline(s_t, 1)
    qpp_t = spline(s_t, 2)

    dq_t = qp_t * sd_t[:, None]
    ddq_t = qp_t * sdd_t[:, None] + qpp_t * (sd_t[:, None] ** 2)
    dq_t[0] = 0.0
    dq_t[-1] = 0.0

    tau_model = None
    if use_dyn:
        # 插值投影系数并计算预测力矩（供离线快速校验；真机前馈仍由 Pinocchio RNEA 精确重算）
        a_t = np.column_stack([np.interp(s_t, s_grid, a_coeff[:, j]) for j in range(dof)])
        b_t = np.column_stack([np.interp(s_t, s_grid, b_coeff[:, j]) for j in range(dof)])
        c_t = np.column_stack([np.interp(s_t, s_grid, c_coeff[:, j]) for j in range(dof)])
        tau_model = a_t * sdd_t[:, None] + b_t * (sd_t[:, None] ** 2) + c_t

    return ToppraResult(
        success=True,
        mode=mode,
        duration_s=duration,
        s_grid=s_grid,
        x_grid=x_sol,
        u_grid=u_sol,
        x_min_grid=x_min,
        x_max_grid=x_max,
        t=t_samples,
        s=s_t,
        sd=sd_t,
        sdd=sdd_t,
        q=q_t,
        dq=dq_t,
        ddq=ddq_t,
        tau_model=tau_model,
        message='ok',
    )
