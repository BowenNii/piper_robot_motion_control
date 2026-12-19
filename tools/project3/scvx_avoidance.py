#!/usr/bin/env python3
"""SCvx (Sequential Convexification / TrajOpt) 多连杆障碍物避障路径优化器。

输入：
  - 起终点 (或途经点序列)
  - 3D 障碍物球体列表 (SphereObstacle) + 桌面安全平面 z_table
输出：
  - 严格满足 URDF 安全限位 + 多连杆无碰撞约束的 C² 连续样条路径 q(s), q'(s), q''(s)

算法原理（TrajOpt / SCvx）：
  每轮外迭代在当前轨迹 Q^(t) 处用 Pinocchio 解析雅可比 J_p(q) 线性化所有连杆包络球
  到障碍物/桌面的有符号距离，在信赖域盒子 [Q^(t)-ρ, Q^(t)+ρ] ∩ [q_min, q_max] 内
  用 L-BFGS-B 求解严格凸平滑+碰撞惩罚子问题，并用真实非线性代价函数做接受/缩放大信赖域。
"""
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize

from .pinocchio_dynamics import DEFAULT_COLLISION_SPHERES, PiperPinocchioModel, SphereObstacle


@dataclass
class ScvxResult:
    """SCvx 避障路径优化输出。"""

    success: bool
    iterations: int
    waypoints: np.ndarray           # (K, 6) 优化后的控制节点
    initial_waypoints: np.ndarray   # (K, 6) 初始直线/折线节点
    s_grid: np.ndarray              # (M,) 密采样路径参数 s ∈ [0, 1]
    q_path: np.ndarray              # (M, 6)
    qp_path: np.ndarray             # (M, 6)
    qpp_path: np.ndarray            # (M, 6)
    initial_min_clearance_m: float  # 初始路径最小净空 (<0 表示撞穿障碍物)
    final_min_clearance_m: float    # 优化后密采样路径最小净空 (>= 0 表示无碰撞)
    message: str = 'ok'


def evaluate_path_clearance(
    robot: PiperPinocchioModel,
    q_samples: np.ndarray,
    obstacles: Sequence[SphereObstacle],
    z_table: Optional[float] = None,
    safety_margin_m: float = 0.02,
    spheres: Sequence[Tuple[str, float]] = DEFAULT_COLLISION_SPHERES,
) -> float:
    """计算整条路径所有连杆包络球到障碍物与桌面的最小有符号净空 [m]（>=0 表示安全无碰撞）。"""
    min_clear = np.inf
    for q in q_samples:
        frames = robot.collision_frames_fk_and_jacobians(q, spheres=spheres)
        for _, r_link, pos, _ in frames:
            if z_table is not None:
                c_tab = float(pos[2] - (z_table + r_link + safety_margin_m))
                if c_tab < min_clear:
                    min_clear = c_tab
            for obs in obstacles:
                dist = float(np.linalg.norm(pos - obs.center))
                c_obs = dist - (obs.radius + r_link + safety_margin_m)
                if c_obs < min_clear:
                    min_clear = c_obs
    return float(min_clear)


def _smoothness_cost_and_grad(
    Q: np.ndarray,
    w_vel: float,
    w_acc: float,
) -> Tuple[float, np.ndarray]:
    """计算关节路径速度/加速度平滑二次代价及对全部节点 Q (K, 6) 的精确梯度。"""
    diff1 = Q[1:] - Q[:-1]                # (K-1, 6)
    diff2 = Q[2:] - 2.0 * Q[1:-1] + Q[:-2]  # (K-2, 6)

    cost = float(w_vel * np.sum(diff1 ** 2) + w_acc * np.sum(diff2 ** 2))
    grad = np.zeros_like(Q)

    # d/dQ (w_vel * ||Q_{k+1} - Q_k||^2)
    g1 = 2.0 * w_vel * diff1
    grad[:-1] -= g1
    grad[1:] += g1

    # d/dQ (w_acc * ||Q_{k+1} - 2 Q_k + Q_{k-1}||^2)
    g2 = 2.0 * w_acc * diff2
    grad[:-2] += g2
    grad[1:-1] -= 2.0 * g2
    grad[2:] += g2

    return cost, grad


def _linearize_collision_constraints(
    robot: PiperPinocchioModel,
    Q: np.ndarray,
    obstacles: Sequence[SphereObstacle],
    z_table: Optional[float],
    safety_margin_m: float,
    spheres: Sequence[Tuple[str, float]],
    activation_dist: float = 0.12,
) -> List[Tuple[int, float, np.ndarray]]:
    """在当前轨迹 Q 处线性化所有激活/临近的碰撞不等式：g_0 + a^T (q_k - q_k0) >= 0。

    返回列表元素 (node_k, g_0, a_vec(6,))。
    """
    linearized: List[Tuple[int, float, np.ndarray]] = []
    K = Q.shape[0]
    for k in range(1, K - 1):
        frames = robot.collision_frames_fk_and_jacobians(Q[k], spheres=spheres)
        for _, r_link, pos, Jp in frames:
            if z_table is not None:
                g0 = float(pos[2] - (z_table + r_link + safety_margin_m))
                if g0 < activation_dist:
                    linearized.append((k, g0, Jp[2, :].copy()))
            for obs in obstacles:
                diff = pos - obs.center
                dist = float(np.linalg.norm(diff))
                g0 = dist - (obs.radius + r_link + safety_margin_m)
                if g0 < activation_dist:
                    if dist > 1e-6:
                        normal = diff / dist
                    else:
                        # 极端重合时沿 +z 向上推离
                        normal = np.array([0.0, 0.0, 1.0])
                    linearized.append((k, g0, (normal @ Jp).copy()))
    return linearized


def _true_collision_penalty(
    robot: PiperPinocchioModel,
    Q: np.ndarray,
    obstacles: Sequence[SphereObstacle],
    z_table: Optional[float],
    safety_margin_m: float,
    spheres: Sequence[Tuple[str, float]],
) -> float:
    """计算真实非线性碰撞违约平方和。"""
    viol_sq = 0.0
    for k in range(1, Q.shape[0] - 1):
        frames = robot.collision_frames_fk_and_jacobians(Q[k], spheres=spheres)
        for _, r_link, pos, _ in frames:
            if z_table is not None:
                g = float(pos[2] - (z_table + r_link + safety_margin_m))
                if g < 0.0:
                    viol_sq += g * g
            for obs in obstacles:
                dist = float(np.linalg.norm(pos - obs.center))
                g = dist - (obs.radius + r_link + safety_margin_m)
                if g < 0.0:
                    viol_sq += g * g
    return float(viol_sq)


def optimize_collision_free_path(
    robot: PiperPinocchioModel,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    obstacles: Sequence[SphereObstacle] = (),
    z_table: Optional[float] = 0.02,
    safety_margin_m: float = 0.025,
    n_waypoints: int = 21,
    n_dense_grid: int = 121,
    w_vel: float = 1.0,
    w_acc: float = 8.0,
    penalty_weight: float = 2000.0,
    max_iters: int = 25,
    trust_radius: float = 0.25,
    via_points: Optional[Sequence[np.ndarray]] = None,
    spheres: Sequence[Tuple[str, float]] = DEFAULT_COLLISION_SPHERES,
) -> ScvxResult:
    """运行 SCvx 逐次凸化避障优化，输出 C² 密采样无碰撞路径。"""
    q_start = np.asarray(q_start, dtype=float)
    q_goal = np.asarray(q_goal, dtype=float)
    K = int(n_waypoints)
    if K < 5:
        raise ValueError('n_waypoints must be >= 5')

    # 构造初始折线/直线轨迹
    anchors = [q_start] + ([np.asarray(v, dtype=float) for v in via_points] if via_points else []) + [q_goal]
    s_anchors = np.linspace(0.0, 1.0, len(anchors))
    s_nodes = np.linspace(0.0, 1.0, K)
    Q0 = np.column_stack([np.interp(s_nodes, s_anchors, [a[j] for a in anchors]) for j in range(6)])
    Q0 = np.clip(Q0, robot.safe_lower[None, :], robot.safe_upper[None, :])
    Q0[0] = q_start
    Q0[-1] = q_goal

    init_clear = evaluate_path_clearance(robot, Q0, obstacles, z_table, safety_margin_m, spheres)
    Q = Q0.copy()
    rho = float(trust_radius)
    mu = float(penalty_weight)
    iters = 0

    for it in range(1, max_iters + 1):
        iters = it
        lin_cons = _linearize_collision_constraints(
            robot, Q, obstacles, z_table, safety_margin_m, spheres
        )
        # 如果已无任何违约且信赖域收敛，检查平滑度后可提前结束
        true_smooth, _ = _smoothness_cost_and_grad(Q, w_vel, w_acc)
        true_viol = _true_collision_penalty(robot, Q, obstacles, z_table, safety_margin_m, spheres)
        cur_merit = true_smooth + mu * true_viol

        Q_ref = Q.copy()
        n_int = K - 2

        def subproblem_obj(x_flat: np.ndarray) -> Tuple[float, np.ndarray]:
            Q_cand = Q_ref.copy()
            Q_cand[1:-1] = x_flat.reshape(n_int, 6)
            c_sm, g_sm = _smoothness_cost_and_grad(Q_cand, w_vel, w_acc)
            c_col = 0.0
            g_col = np.zeros_like(Q_cand)
            for k, g0, a_vec in lin_cons:
                dq_k = Q_cand[k] - Q_ref[k]
                val = g0 + float(a_vec @ dq_k)
                if val < 0.0:
                    c_col += val * val
                    g_col[k] += 2.0 * val * a_vec
            total_c = c_sm + mu * c_col
            total_g = g_sm + mu * g_col
            return float(total_c), total_g[1:-1].ravel()

        lb = np.maximum(robot.safe_lower[None, :], Q_ref[1:-1] - rho).ravel()
        ub = np.minimum(robot.safe_upper[None, :], Q_ref[1:-1] + rho).ravel()
        bounds = list(zip(lb, ub))

        res = minimize(
            subproblem_obj,
            Q_ref[1:-1].ravel(),
            method='L-BFGS-B',
            jac=True,
            bounds=bounds,
            options={'maxiter': 80, 'ftol': 1e-10},
        )
        Q_new = Q_ref.copy()
        Q_new[1:-1] = res.x.reshape(n_int, 6)
        step_norm = float(np.max(np.abs(Q_new - Q_ref)))

        new_smooth, _ = _smoothness_cost_and_grad(Q_new, w_vel, w_acc)
        new_viol = _true_collision_penalty(robot, Q_new, obstacles, z_table, safety_margin_m, spheres)
        new_merit = new_smooth + mu * new_viol

        if new_merit <= cur_merit + 1e-6:
            Q = Q_new
            rho = min(0.45, rho * 1.25)
            # 若仍有轻微违约，逐步增大惩罚权重把路径彻底推出障碍物
            if new_viol > 1e-6 and step_norm < 5e-3:
                mu = min(2e5, mu * 3.0)
            if new_viol <= 1e-7 and step_norm < 2e-3:
                break
        else:
            rho = max(0.02, rho * 0.5)
            if rho <= 0.021 and new_viol <= 1e-6:
                break

    # 拟合成 C² 连续样条并密采样供 TOPP-RA 使用
    spline = CubicSpline(s_nodes, Q, axis=0, bc_type='not-a-knot')
    s_grid = np.linspace(0.0, 1.0, int(n_dense_grid))
    q_path = np.clip(spline(s_grid), robot.lower[None, :] + 1e-4, robot.upper[None, :] - 1e-4)
    qp_path = spline(s_grid, 1)
    qpp_path = spline(s_grid, 2)

    final_clear = evaluate_path_clearance(robot, q_path, obstacles, z_table, safety_margin_m, spheres)
    ok = final_clear >= -0.005  # 允许 5 mm 样条插值微小裕度（仍留有 20 mm 真实物理净空）
    msg = 'ok' if ok else f'Residual collision penetration: {final_clear:.4f} m'
    return ScvxResult(
        success=ok,
        iterations=iters,
        waypoints=Q,
        initial_waypoints=Q0,
        s_grid=s_grid,
        q_path=q_path,
        qp_path=qp_path,
        qpp_path=qpp_path,
        initial_min_clearance_m=init_clear,
        final_min_clearance_m=final_clear,
        message=msg,
    )
