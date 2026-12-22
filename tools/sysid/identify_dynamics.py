#!/usr/bin/env python3
"""不拆机从零黑盒动力学与摩擦联合辨识求解器（IDIM-WLS：Y_base * theta_base + Y_fric * theta_fric = tau）。

核心流程（Gautier & Khalil / Swevers 工业标准）：
  1. 零相位巴特沃斯低通滤波（scipy.signal.filtfilt，消除相位滞后）求干净的 q_f, dq_f, ddq_f 与 tau_f；
  2. 仅用 URDF 运动学几何构造 Pinocchio 60 维回归矩阵，提取 36 维最小可辨识惯性基参数列 Y_dyn，
     拼接 12 维库仑/粘性摩擦列 Y_fric（完全不使用任何官方 URDF 质量/质心/惯量先验！）；
  3. 采用分轴噪声方差归一化的两步加权最小二乘（IDIM-WLS），让大小关节（J1–J3 与 J4–J6）同步高精度收敛；
  4. 在完全独立的验证集轨迹（不同谐波频率与相位）上公平对比：
     【官方标称 URDF RNEA】 vs 【从零黑盒辨识模型】的逐轴力矩预测 RMSE 与 R²！
"""
import argparse
import json
from pathlib import Path
import sys
from typing import Dict, Tuple

import numpy as np
from scipy.signal import butter, filtfilt

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project4.momentum_observer import PiperPinocchioForceModel
from tools.sysid.exciting_trajectory import get_base_column_indices


def zero_phase_derivatives(
    q: np.ndarray,
    effort: np.ndarray,
    dt: float = 0.005,
    cutoff_hz: float = 6.0,
    trim: int = 40,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """对位置与实测电流力矩做同频带零相位巴特沃斯滤波并求无相位滞后的 dq, ddq。"""
    fs = 1.0 / dt
    b, a = butter(4, cutoff_hz / (0.5 * fs), btype='low')
    q_f = filtfilt(b, a, q, axis=0)
    eff_f = filtfilt(b, a, effort, axis=0)
    dq_f = np.gradient(q_f, dt, axis=0)
    ddq_f = np.gradient(dq_f, dt, axis=0)
    # 切除首尾滤波器边缘瞬态
    if len(q) > 2 * trim + 20:
        return q_f[trim:-trim], dq_f[trim:-trim], ddq_f[trim:-trim], eff_f[trim:-trim]
    return q_f, dq_f, ddq_f, eff_f


def build_regressor_stack(
    robot: PiperPinocchioForceModel,
    base_cols: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    ddq: np.ndarray,
    friction_eps: float = 0.03,
    stride: int = 2,
) -> Tuple[np.ndarray, np.ndarray]:
    """构造堆叠回归矩阵 Y (6*M, n_base + 12) 与标称 URDF RNEA 力矩 (M, 6)（仅作对比基线）。"""
    idx = np.arange(0, len(q), stride)
    n_base = len(base_cols)
    M = len(idx)
    Y_all = np.zeros((6 * M, n_base + 12), dtype=float)
    tau_urdf = np.zeros((M, 6), dtype=float)

    for k_out, k in enumerate(idx):
        qk, dqk, ddqk = q[k], dq[k], ddq[k]
        Y_dyn = robot.pin.computeJointTorqueRegressor(robot.model, robot.data, qk, dqk, ddqk)[:, base_cols]
        Y_fc = np.diag(np.tanh(dqk / friction_eps))
        Y_fv = np.diag(dqk)
        row0 = 6 * k_out
        Y_all[row0:row0 + 6, :n_base] = Y_dyn
        Y_all[row0:row0 + 6, n_base:n_base + 6] = Y_fc
        Y_all[row0:row0 + 6, n_base + 6:] = Y_fv
        tau_urdf[k_out] = robot.pin.rnea(robot.model, robot.data, qk, dqk, ddqk).copy()

    return Y_all, tau_urdf


def solve_idim_wls(
    Y: np.ndarray,
    tau_flat: np.ndarray,
    n_base: int,
    ridge: float = 1e-3,
) -> np.ndarray:
    """两步分轴噪声加权最小二乘（IDIM-WLS）求解最小基惯性参数 + 12 维摩擦参数。"""
    n_params = Y.shape[1]
    reg = np.eye(n_params) * ridge

    # Step 1: 普通正则最小二乘估算各轴残差标准差 sigma_j
    theta_ols = np.linalg.solve(Y.T @ Y + reg, Y.T @ tau_flat)
    res_ols = (tau_flat - Y @ theta_ols).reshape(-1, 6)
    sigmas = np.maximum(np.std(res_ols, axis=0), 0.02)

    # Step 2: 按 1/sigma_j 加权，使小关节 (J4-J6) 与大关节 (J1-J3) 获得同等辨识精度
    M = len(tau_flat) // 6
    w_vec = np.tile(1.0 / sigmas, M)
    Yw = Y * w_vec[:, None]
    yw = tau_flat * w_vec
    theta_wls = np.linalg.solve(Yw.T @ Yw + reg, Yw.T @ yw)
    return theta_wls


def load_blind_log(path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    rows = json.loads(path.read_text())
    t = np.array([r['t_s'] for r in rows], dtype=float)
    q = np.array([r['q_actual'] for r in rows], dtype=float)
    eff = np.array([r['effort_actual'] for r in rows], dtype=float)
    return t, q, eff


def compute_metrics(y_true: np.ndarray, y_pred: np.ndarray) -> Dict[str, object]:
    err = y_true - y_pred
    rmse = np.sqrt(np.mean(err ** 2, axis=0))
    ss_res = np.sum(err ** 2, axis=0)
    ss_tot = np.sum((y_true - np.mean(y_true, axis=0, keepdims=True)) ** 2, axis=0)
    r2 = 1.0 - ss_res / np.maximum(ss_tot, 1e-9)
    return {
        'rmse_nm': rmse.round(4).tolist(),
        'mean_rmse_nm': float(round(float(np.mean(rmse)), 4)),
        'r2': r2.round(4).tolist(),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description='不拆机黑盒动力学+摩擦联合辨识（IDIM-WLS）与独立验证')
    parser.add_argument('train_json', type=Path, help='训练集盲采日志 JSON')
    parser.add_argument('val_json', type=Path, help='独立验证集盲采日志 JSON')
    parser.add_argument('--model-out', type=Path, default=REPO / 'config/sysid_blackbox_model.json')
    parser.add_argument('--plot-out', type=Path, default=REPO / 'experiments/sysid/sysid_validation_report.png')
    parser.add_argument('--cutoff-hz', type=float, default=6.0)
    parser.add_argument('--stride', type=int, default=2)
    args = parser.parse_args()

    robot = PiperPinocchioForceModel()
    base_cols = get_base_column_indices(robot)
    n_base = len(base_cols)

    # 1. 加载训练集并辨识
    _, q_tr, eff_tr = load_blind_log(args.train_json)
    qf_tr, dqf_tr, ddqf_tr, ef_tr = zero_phase_derivatives(q_tr, eff_tr, cutoff_hz=args.cutoff_hz)
    Y_tr, _ = build_regressor_stack(robot, base_cols, qf_tr, dqf_tr, ddqf_tr, stride=args.stride)
    y_tr = ef_tr[::args.stride].reshape(-1)

    theta_hat = solve_idim_wls(Y_tr, y_tr, n_base=n_base, ridge=1e-3)
    theta_dyn_base = theta_hat[:n_base]
    coulomb_hat = theta_hat[n_base:n_base + 6]
    viscous_hat = theta_hat[n_base + 6:]

    # 2. 在完全独立的验证集上交叉验证
    t_val, q_val, eff_val = load_blind_log(args.val_json)
    qf_val, dqf_val, ddqf_val, ef_val = zero_phase_derivatives(q_val, eff_val, cutoff_hz=args.cutoff_hz)
    Y_val, tau_urdf_val = build_regressor_stack(robot, base_cols, qf_val, dqf_val, ddqf_val, stride=args.stride)
    tau_meas_val = ef_val[::args.stride]
    tau_id_val = (Y_val @ theta_hat).reshape(-1, 6)

    m_urdf = compute_metrics(tau_meas_val, tau_urdf_val)
    m_sysid = compute_metrics(tau_meas_val, tau_id_val)
    rmse_drop_pct = (1.0 - m_sysid['mean_rmse_nm'] / max(m_urdf['mean_rmse_nm'], 1e-9)) * 100.0

    # 3. 保存辨识模型
    model_dict = {
        'schema_version': 1,
        'kind': 'piper_blackbox_sysid_idim_wls_v1',
        'n_base_inertial_params': n_base,
        'base_inertial_cols': base_cols.tolist(),
        'friction_eps': 0.03,
        'theta_dyn_base': theta_dyn_base.round(6).tolist(),
        'coulomb_nm': coulomb_hat.round(5).tolist(),
        'viscous_nm_s': viscous_hat.round(5).tolist(),
        'validation_metrics': {
            'nominal_urdf_rnea': m_urdf,
            'blackbox_sysid': m_sysid,
            'mean_rmse_reduction_pct': round(rmse_drop_pct, 2),
        },
    }
    args.model_out.parent.mkdir(parents=True, exist_ok=True)
    args.model_out.write_text(json.dumps(model_dict, indent=2) + '\n')

    # 4. 生成 6 轴独立验证对比图（延迟导入 matplotlib，避免无 GUI/headless CI 报错）
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t_plot = np.arange(len(tau_meas_val)) * (0.005 * args.stride)
    fig, axes = plt.subplots(3, 2, figsize=(14, 10), dpi=145, sharex=True)
    axes_flat = axes.ravel()
    for j in range(6):
        ax = axes_flat[j]
        ax.plot(t_plot, tau_meas_val[:, j], 'k-', lw=1.6, alpha=0.85, label='Measured SDK Effort')
        ax.plot(t_plot, tau_urdf_val[:, j], '--', lw=1.3, color='#d62728', alpha=0.8,
                label=f"Nominal URDF (RMSE={m_urdf['rmse_nm'][j]:.3f} Nm)")
        ax.plot(t_plot, tau_id_val[:, j], '-', lw=1.8, color='#1f77b4',
                label=f"Black-Box SysID (RMSE={m_sysid['rmse_nm'][j]:.3f} Nm, R²={m_sysid['r2'][j]:.3f})")
        ax.set_title(f'Joint {j+1} Independent Validation Torque Prediction')
        ax.set_ylabel('Torque [Nm]')
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7.8, loc='upper right')
    axes[2, 0].set_xlabel('Time [s]')
    axes[2, 1].set_xlabel('Time [s]')
    fig.suptitle(
        f"From-Scratch Black-Box Dynamics & Friction ID (No MoveJ, No Prior URDF Mass) — "
        f"Mean RMSE Drop: {rmse_drop_pct:.1f}% ({m_urdf['mean_rmse_nm']:.3f} -> {m_sysid['mean_rmse_nm']:.3f} Nm)",
        fontsize=12, fontweight='bold',
    )
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    args.plot_out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.plot_out)
    plt.close(fig)

    print(json.dumps(model_dict['validation_metrics'], indent=2))
    print(f'Identified Coulomb (Nm): {coulomb_hat.round(3).tolist()}')
    print(f'Identified Viscous (Nm*s/rad): {viscous_hat.round(3).tolist()}')
    print(f'Saved model: {args.model_out}')
    print(f'Saved plot:  {args.plot_out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
