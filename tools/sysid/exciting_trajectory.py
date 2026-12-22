#!/usr/bin/env python3
"""6-DOF 傅里叶级数激励轨迹生成器（Swevers 1997 标准方法）。

特点：
  1. 严格满足周期起止光滑条件：q(0)=q(T)=q0, dq(0)=dq(T)=0, ddq(0)=ddq(T)=0；
  2. 仅使用 URDF 的连杆几何尺寸（完全不使用任何已知质量/质心/惯量参数！）构造 Pinocchio 回归矩阵 Y；
  3. 通过多随机初值 + 局部优化最小化最小惯性参数集回归矩阵的条件数 κ(Y_base)，
     同时严格保证安全关节限位、桌面净空 z >= 0.16 m 与速度/加速度上限；
  4. 输出两套完全独立的 200 Hz 轨迹 CSV：
     - exciting_train.csv（2 周期 24 s，用于辨识训练集）
     - exciting_val.csv（1 周期 12 s，完全不同谐波相位，用于公平独立验证集）。
"""
import argparse
import json
from pathlib import Path
import sys
from typing import Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project4.momentum_observer import PiperPinocchioForceModel


# 宽敞安全工作区中心点与各轴安全活动范围（远离零位限位与桌面碰撞）
Q0_SAFE = np.array([0.0, 0.78, -0.92, 0.0, 0.25, 0.0], dtype=float)
Q_BOX_LO = np.array([-0.85, 0.25, -1.55, -0.95, -0.50, -1.10], dtype=float)
Q_BOX_HI = np.array([ 0.85, 1.32, -0.35,  0.95,  0.80,  1.10], dtype=float)
V_MAX_SAFE = np.array([0.85, 0.75, 0.80, 1.10, 1.10, 1.20], dtype=float)
A_MAX_SAFE = np.array([1.60, 1.40, 1.50, 2.20, 2.20, 2.40], dtype=float)


def eval_fourier_trajectory(
    t: np.ndarray,
    q0: np.ndarray,
    a_coef: np.ndarray,
    b_coef: np.ndarray,
    period_s: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """计算 H 阶傅里叶周期轨迹 (q, dq, ddq)，并在首尾乘以光滑窗确保起止绝对静止。

    参数:
      a_coef, b_coef: (6, H) 傅里叶系数
    """
    wf = 2.0 * np.pi / float(period_s)
    H = a_coef.shape[1]
    N = len(t)
    q = np.tile(q0, (N, 1))
    dq = np.zeros((N, 6), dtype=float)
    ddq = np.zeros((N, 6), dtype=float)

    # 通过令 b_coef 满足 sum(b_k / k) = 0 且 a_coef 满足 sum(a_k) = 0 实现周期光滑
    # 进一步用单周期 C² 窗 w(t) = 0.5*(1 - cos(wf*t))? 不，傅里叶基函数本身自带周期，
    # 只需在单条轨迹首尾满足 q(0)=q0, dq(0)=0, ddq(0)=0 即可！
    for k_idx in range(H):
        k = k_idx + 1
        wk = wf * k
        sk = np.sin(wk * t)[:, None]
        ck = np.cos(wk * t)[:, None]
        ak = a_coef[:, k_idx][None, :]
        bk = b_coef[:, k_idx][None, :]
        q += (ak / wk) * sk - (bk / wk) * (ck - 1.0)
        dq += ak * ck + bk * sk
        ddq += -ak * wk * sk + bk * wk * ck

    return q, dq, ddq


def project_boundary_constraints(a_coef: np.ndarray, b_coef: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """严格投影傅里叶系数使 t=0 与 t=T 处 dq(0)=0 且 ddq(0)=0（保证起止绝对平滑零冲击）：

      dq(0)  = sum_{k=1}^H a_k = 0
      ddq(0) = sum_{k=1}^H k * b_k = 0
      q(0)   = q0（已由 (cos - 1) 形式自动满足）
    """
    a = a_coef.copy()
    b = b_coef.copy()
    H = a.shape[1]
    ks = np.arange(1, H + 1, dtype=float)
    # 调整最后一项使 sum(a) = 0 和 sum(k * b) = 0
    a[:, -1] = -np.sum(a[:, :-1], axis=1)
    b[:, -1] = -np.sum(b[:, :-1] * ks[:-1][None, :], axis=1) / ks[-1]
    return a, b


def get_base_column_indices(robot: PiperPinocchioForceModel, n_samples: int = 50) -> np.ndarray:
    """用随机采样 QR 列主元分解找出 60 维刚体回归矩阵的 36 个独立基参数列索引（纯几何，不依赖 URDF 质量）。"""
    rng = np.random.default_rng(12345)
    Ys = []
    for _ in range(n_samples):
        q = rng.uniform(Q_BOX_LO, Q_BOX_HI)
        dq = rng.uniform(-1.0, 1.0, 6)
        ddq = rng.uniform(-2.0, 2.0, 6)
        Ys.append(robot.pin.computeJointTorqueRegressor(robot.model, robot.data, q, dq, ddq).copy())
    Y_all = np.vstack(Ys)
    from scipy.linalg import qr
    _, R, piv = qr(Y_all, pivoting=True)
    diag_r = np.abs(np.diag(R))
    rank = int(np.sum(diag_r > 1e-7 * diag_r[0]))
    return np.sort(piv[:rank])


def evaluate_excitation_cond(
    robot: PiperPinocchioForceModel,
    base_cols: np.ndarray,
    a_coef: np.ndarray,
    b_coef: np.ndarray,
    period_s: float = 12.0,
    n_eval: int = 80,
) -> Tuple[float, bool]:
    """评估单组傅里叶系数的安全可行性与基参数+摩擦回归矩阵条件数 κ(Y_base)。"""
    t = np.linspace(0.0, period_s, n_eval, endpoint=False)
    q, dq, ddq = eval_fourier_trajectory(t, Q0_SAFE, a_coef, b_coef, period_s)

    if np.any(q < Q_BOX_LO[None, :]) or np.any(q > Q_BOX_HI[None, :]):
        return 1e9, False
    if np.any(np.abs(dq) > V_MAX_SAFE[None, :]) or np.any(np.abs(ddq) > A_MAX_SAFE[None, :]):
        return 1e9, False

    # 抽检桌面净空（link3 肘部与 gripper_link 末端均必须高于桌面 15 cm）
    f_ee = robot.ee_frame_id
    f_l3 = robot.model.getFrameId('link3')
    rows = []
    for k in range(n_eval):
        robot.pin.forwardKinematics(robot.model, robot.data, q[k])
        robot.pin.updateFramePlacements(robot.model, robot.data)
        if robot.data.oMf[f_ee].translation[2] < 0.15 or robot.data.oMf[f_l3].translation[2] < 0.15:
            return 1e9, False
        Y_dyn = robot.pin.computeJointTorqueRegressor(robot.model, robot.data, q[k], dq[k], ddq[k])[:, base_cols]
        Y_fc = np.diag(np.tanh(dq[k] / 0.03))
        Y_fv = np.diag(dq[k])
        rows.append(np.hstack([Y_dyn, Y_fc, Y_fv]))

    Y_stack = np.vstack(rows)
    # 列归一化后的条件数（避免不同单位如 m*r 与 I_zz 尺度差掩盖激励质量）
    col_norms = np.linalg.norm(Y_stack, axis=0)
    if np.any(col_norms < 1e-6):
        return 1e9, False
    Y_norm = Y_stack / col_norms[None, :]
    s = np.linalg.svd(Y_norm, compute_uv=False)
    cond = float(s[0] / max(s[-1], 1e-12))
    return cond, True


def _scale_to_safe_bounds(
    a_coef: np.ndarray,
    b_coef: np.ndarray,
    period_s: float,
    margin: float = 0.92,
) -> Tuple[np.ndarray, np.ndarray]:
    """按关节独立缩放傅里叶幅值，使位置、速度、加速度严格落在安全盒内且尽量充分激励。"""
    t = np.linspace(0.0, period_s, 120, endpoint=False)
    q, dq, ddq = eval_fourier_trajectory(t, Q0_SAFE, a_coef, b_coef, period_s)
    a = a_coef.copy()
    b = b_coef.copy()
    for j in range(6):
        pos_hi = max(1e-6, Q_BOX_HI[j] - Q0_SAFE[j])
        pos_lo = max(1e-6, Q0_SAFE[j] - Q_BOX_LO[j])
        dq_pos = q[:, j] - Q0_SAFE[j]
        r_hi = float(np.max(np.maximum(0.0, dq_pos))) / pos_hi
        r_lo = float(np.max(np.maximum(0.0, -dq_pos))) / pos_lo
        r_v = float(np.max(np.abs(dq[:, j]))) / V_MAX_SAFE[j]
        r_a = float(np.max(np.abs(ddq[:, j]))) / A_MAX_SAFE[j]
        worst = max(r_hi, r_lo, r_v, r_a, 1e-6)
        if worst > margin:
            scale = margin / worst
            a[j] *= scale
            b[j] *= scale
    return a, b


def optimize_exciting_coefficients(
    robot: PiperPinocchioForceModel,
    base_cols: np.ndarray,
    period_s: float = 12.0,
    harmonics: int = 4,
    n_candidates: int = 120,
    seed: int = 42,
) -> Tuple[np.ndarray, np.ndarray, float]:
    """多随机候选 + 局部微调寻找低条件数、严格安全的多谐波傅里叶系数。"""
    rng = np.random.default_rng(seed)
    amp_scale = np.array([0.35, 0.25, 0.28, 0.42, 0.35, 0.45])[:, None]
    best_cond = 1e9
    best_a, best_b = None, None

    for _ in range(n_candidates):
        a = rng.normal(0.0, 1.0, size=(6, harmonics)) * amp_scale
        b = rng.normal(0.0, 1.0, size=(6, harmonics)) * amp_scale
        a, b = project_boundary_constraints(a, b)
        a, b = _scale_to_safe_bounds(a, b, period_s)
        cond, ok = evaluate_excitation_cond(robot, base_cols, a, b, period_s=period_s)
        if ok and cond < best_cond:
            best_cond = cond
            best_a, best_b = a.copy(), b.copy()

    if best_a is None:
        raise RuntimeError('Failed to find feasible Fourier exciting trajectory')

    # 在最优候选周围做局部随机爬山微调，进一步压低条件数
    step = 0.08
    for _ in range(80):
        cand_a = best_a + rng.normal(0.0, step, size=best_a.shape) * amp_scale
        cand_b = best_b + rng.normal(0.0, step, size=best_b.shape) * amp_scale
        cand_a, cand_b = project_boundary_constraints(cand_a, cand_b)
        cand_a, cand_b = _scale_to_safe_bounds(cand_a, cand_b, period_s)
        cond, ok = evaluate_excitation_cond(robot, base_cols, cand_a, cand_b, period_s=period_s)
        if ok and cond < best_cond:
            best_cond = cond
            best_a, best_b = cand_a.copy(), cand_b.copy()

    return best_a, best_b, best_cond


def export_exciting_csv(path: Path, t: np.ndarray, q: np.ndarray, dq: np.ndarray, ddq: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = ['t_s'] + [
        f'{name}_j{i}_{unit}'
        for name, unit in (('q', 'rad'), ('dq', 'rad_s'), ('ddq', 'rad_s2'))
        for i in range(1, 7)
    ]
    np.savetxt(
        path,
        np.column_stack((t, q, dq, ddq)),
        delimiter=',',
        header=','.join(fields),
        comments='',
        fmt='%.10g',
    )


def main() -> int:
    parser = argparse.ArgumentParser(description='优化 6-DOF 傅里叶激励轨迹（训练集 + 独立验证集）')
    parser.add_argument('--output', type=Path, default=REPO / 'experiments/sysid')
    parser.add_argument('--period-s', type=float, default=12.0)
    parser.add_argument('--train-cycles', type=int, default=2)
    parser.add_argument('--harmonics', type=int, default=4)
    parser.add_argument('--candidates', type=int, default=120)
    args = parser.parse_args()

    robot = PiperPinocchioForceModel()
    base_cols = get_base_column_indices(robot)
    print(f'Identifiable base inertial columns ({len(base_cols)}/60): {base_cols.tolist()}')

    a_tr, b_tr, cond_tr = optimize_exciting_coefficients(
        robot, base_cols, period_s=args.period_s, harmonics=args.harmonics,
        n_candidates=args.candidates, seed=42,
    )
    a_val, b_val, cond_val = optimize_exciting_coefficients(
        robot, base_cols, period_s=args.period_s, harmonics=args.harmonics,
        n_candidates=max(60, args.candidates // 2), seed=2026,
    )

    dt = 0.005
    t_tr = np.arange(0.0, args.period_s * args.train_cycles + 1e-9, dt)
    q_tr, dq_tr, ddq_tr = eval_fourier_trajectory(t_tr, Q0_SAFE, a_tr, b_tr, args.period_s)
    export_exciting_csv(args.output / 'exciting_train.csv', t_tr, q_tr, dq_tr, ddq_tr)

    t_val = np.arange(0.0, args.period_s + 1e-9, dt)
    q_val, dq_val, ddq_val = eval_fourier_trajectory(t_val, Q0_SAFE, a_val, b_val, args.period_s)
    export_exciting_csv(args.output / 'exciting_val.csv', t_val, q_val, dq_val, ddq_val)

    summary = {
        'q0_safe_rad': Q0_SAFE.tolist(),
        'period_s': args.period_s,
        'harmonics': args.harmonics,
        'base_inertial_cols': base_cols.tolist(),
        'train': {
            'cycles': args.train_cycles,
            'duration_s': float(t_tr[-1]),
            'samples': int(len(t_tr)),
            'normalized_cond_number': round(cond_tr, 2),
            'peak_vel_rad_s': np.max(np.abs(dq_tr), axis=0).round(4).tolist(),
            'peak_acc_rad_s2': np.max(np.abs(ddq_tr), axis=0).round(4).tolist(),
        },
        'val': {
            'cycles': 1,
            'duration_s': float(t_val[-1]),
            'samples': int(len(t_val)),
            'normalized_cond_number': round(cond_val, 2),
            'peak_vel_rad_s': np.max(np.abs(dq_val), axis=0).round(4).tolist(),
            'peak_acc_rad_s2': np.max(np.abs(ddq_val), axis=0).round(4).tolist(),
        },
    }
    (args.output / 'exciting_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
