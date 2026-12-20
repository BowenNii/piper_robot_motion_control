#!/usr/bin/env python3
"""利用 Project 3 真机 200 Hz 日志离线标定并验证 Project 4 广义动量观测器（GMO）。

核心思路（白天无真机也能完成高精度标定）：
  1. 读取 Project 3 空载真机日志（baseline / smooth / phase1 / phase2 / phase4），
     用带正则的最小二乘拟合各轴 SDK effort 与刚体 RNEA + 摩擦的映射：
       τ_sdk ≈ scale * τ_rnea + bias + coulomb * tanh(dq / eps) + viscous * dq
  2. 在空载运动轨迹上回放标定后的 GMO，统计各轴残差噪声基线，自动计算零误报碰撞阈值；
  3. 在【携带牛奶（~260g）的真机日志 phase3】上用【空载模型】回放 GMO，
     验证无传感器 GMO 能清晰观测出牛奶负载产生的外部力矩与末端向下外力 F_z！
  4. 输出标定配置 config/project4_gmo_calibration.json 与对比图 experiments/project4/gmo_offline_calibration.png。
"""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project4.momentum_observer import (
    GeneralizedMomentumObserver,
    GmoCalibration,
    PiperPinocchioForceModel,
    estimate_ee_force,
)


def load_trace_arrays(trace_path: Path):
    rows = json.loads(trace_path.read_text())
    seg = max(r['seg_idx'] for r in rows)
    rs = [r for r in rows if r['seg_idx'] == seg]
    t = np.array([r['t_s'] for r in rs], dtype=float)
    t -= t[0]
    q = np.array([r['q_actual'] for r in rs], dtype=float)
    dq = np.array([r['dq_actual'] for r in rs], dtype=float)
    eff = np.array([r['effort_actual'] for r in rs], dtype=float)
    return t, q, dq, eff


def replay_gmo_on_trace(
    robot: PiperPinocchioForceModel,
    cal: GmoCalibration,
    t: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    eff: np.ndarray,
    k_o=(15.0, 15.0, 15.0, 18.0, 18.0, 18.0),
):
    obs = GeneralizedMomentumObserver(k_o=k_o, calibration=cal)
    N = len(t)
    res_tau = np.zeros((N, 6), dtype=float)
    res_force = np.zeros((N, 3), dtype=float)
    for k in range(N):
        dt = float(t[k] - t[k - 1]) if k > 0 else 0.005
        dt = float(np.clip(dt, 0.001, 0.02))
        M, C_T_dq, g, Jp = robot.dynamics_terms(q[k], dq[k])
        r = obs.update(M, C_T_dq, g, dq[k], eff[k], dt)
        res_tau[k] = r
        res_force[k] = estimate_ee_force(Jp, r, damping=0.035)
    return res_tau, res_force


def main() -> int:
    live_dir = REPO / 'experiments/project3/live_logs'
    empty_logs = [
        live_dir / 'trajectory_baseline_20261219_142629.json',
        live_dir / 'trajectory_smooth_20261219_142747.json',
        live_dir / 'phase1_slalom_to_premilk_20261219_172237.json',
        live_dir / 'phase2_descend_grasp_20261219_172244.json',
        live_dir / 'phase4_retreat_up_20261219_172304.json',
    ]
    milk_log = live_dir / 'phase3_lift_carry_and_place_20261219_172258.json'

    robot = PiperPinocchioForceModel()
    eps = 0.03

    # 1. 在所有空载真机日志上收集 (tau_rnea, dq, sdk_effort) 做分轴正则最小二乘标定
    all_rnea = []
    all_dq = []
    all_eff = []
    for p in empty_logs:
        t, q, dq, eff = load_trace_arrays(p)
        # 用中心差分平滑求 ddq（仅用于离线标定拟合，在线 GMO 完全不需要 ddq！）
        ddq = np.gradient(dq, 0.005, axis=0)
        ddq = np.clip(ddq, -5.0, 5.0)
        tau_rnea = np.array([robot.pin.rnea(robot.model, robot.data, q[k], dq[k], ddq[k]).copy()
                             for k in range(len(t))])
        all_rnea.append(tau_rnea)
        all_dq.append(dq)
        all_eff.append(eff)

    RNEA = np.vstack(all_rnea)
    DQ = np.vstack(all_dq)
    EFF = np.vstack(all_eff)

    scale = np.ones(6, dtype=float)
    bias = np.zeros(6, dtype=float)
    coulomb = np.array([0.25, 0.45, 0.40, 0.05, 0.03, 0.07], dtype=float)
    viscous = np.array([0.15, 0.20, 0.20, 0.02, 0.02, 0.02], dtype=float)

    for j in range(6):
        # 模型: eff_j = s_j * rnea_j + b_j + c_j * tanh(dq_j/eps) + v_j * dq_j
        # 对重力大轴 J2/J3，收紧 bias 正则避免与 scale 共线，让 scale 真实吸收电机扭矩常数/夹爪重量比
        r_j = RNEA[:, j]
        dq_j = DQ[:, j]
        y_j = EFF[:, j]
        X = np.column_stack([r_j, np.ones_like(r_j), np.tanh(dq_j / eps), dq_j])
        prior = np.array([1.0, 0.0, coulomb[j], viscous[j]])
        s_reg = 10.0 if np.std(r_j) > 0.35 else 1e5
        b_reg = 5000.0 if j in (1, 2) else 50.0
        W = np.diag([s_reg, b_reg, 30.0, 50.0])
        theta = np.linalg.solve(X.T @ X + W, X.T @ y_j + W @ prior)
        scale[j] = float(np.clip(theta[0], 0.90, 1.50))
        bias[j] = float(np.clip(theta[1], -0.6, 0.6))
        # 注意 GMO 里 friction 是在物理空间 (除以 scale) 扣减的
        coulomb[j] = float(np.clip(theta[2] / scale[j], 0.02, 1.2))
        viscous[j] = float(np.clip(theta[3] / scale[j], 0.0, 1.5))

    cal_init = GmoCalibration(
        scale=scale, bias_nm=bias, coulomb_nm=coulomb, viscous_nm_s=viscous,
        collision_thresh_nm=np.array([2.0, 3.0, 3.0, 0.8, 0.8, 0.8]),
        friction_eps=eps,
    )

    # 2. 在空载运动日志上回放 GMO，统计真实残差噪声基线并定出零误报碰撞阈值
    empty_peaks = np.zeros(6, dtype=float)
    empty_p99 = np.zeros(6, dtype=float)
    sample_empty = None
    for p in empty_logs:
        t, q, dq, eff = load_trace_arrays(p)
        r_tau, r_f = replay_gmo_on_trace(robot, cal_init, t, q, dq, eff)
        # 去掉起步前 0.1s 滤波器瞬态
        valid = r_tau[20:]
        empty_peaks = np.maximum(empty_peaks, np.max(np.abs(valid), axis=0))
        empty_p99 = np.maximum(empty_p99, np.percentile(np.abs(valid), 99, axis=0))
        if p.name.startswith('phase1_'):
            sample_empty = (t, r_tau, r_f)

    # 安全零误报阈值：取 max(1.45 * peak, 1.8 * p99) + 最小安全裕度
    min_floor = np.array([1.2, 2.2, 2.0, 0.55, 0.65, 0.45])
    thresh = np.maximum(min_floor, np.maximum(1.40 * empty_peaks, 1.75 * empty_p99) + 0.25)
    cal = GmoCalibration(
        scale=scale, bias_nm=bias, coulomb_nm=coulomb, viscous_nm_s=viscous,
        collision_thresh_nm=thresh, friction_eps=eps,
    )

    # 3. 在【提着 ~260g 牛奶的真机日志 phase3】上用空载标定回放 GMO，验证真实外力检测能力！
    t_m, q_m, dq_m, eff_m = load_trace_arrays(milk_log)
    r_tau_milk, r_f_milk = replay_gmo_on_trace(robot, cal, t_m, q_m, dq_m, eff_m)

    # 统计空载 vs 携奶的垂直外力 F_z 均值（中间平稳搬运段 2s ~ 6s）
    t_e, r_tau_e, r_f_e = sample_empty
    fz_empty_mean = float(np.mean(r_f_e[40:-40, 2]))
    mask_carry = (t_m >= 1.5) & (t_m <= 6.5)
    fz_milk_mean = float(np.mean(r_f_milk[mask_carry, 2]))
    est_milk_mass_g = abs(fz_milk_mean - fz_empty_mean) / 9.81 * 1000.0

    # 保存标定 JSON
    cal_json = {
        'schema_version': 1,
        'kind': 'project4_gmo_calibration_v1',
        'k_o': [15.0, 15.0, 15.0, 18.0, 18.0, 18.0],
        'scale': scale.round(5).tolist(),
        'bias_nm': bias.round(5).tolist(),
        'coulomb_nm': coulomb.round(5).tolist(),
        'viscous_nm_s': viscous.round(5).tolist(),
        'friction_eps': eps,
        'collision_thresh_nm': thresh.round(4).tolist(),
        'offline_validation': {
            'empty_arm_p99_residual_nm': empty_p99.round(4).tolist(),
            'empty_arm_peak_residual_nm': empty_peaks.round(4).tolist(),
            'empty_arm_mean_fz_n': round(fz_empty_mean, 3),
            'milk_carry_mean_fz_n': round(fz_milk_mean, 3),
            'estimated_milk_delta_mass_g': round(est_milk_mass_g, 1),
        },
    }
    cfg_out = REPO / 'config/project4_gmo_calibration.json'
    cfg_out.write_text(json.dumps(cal_json, indent=2) + '\n')

    # 4. 绘制标定与空载 vs 携奶外力检测验证图
    out_dir = REPO / 'experiments/project4'
    out_dir.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.5), dpi=140)

    # Panel 1: Empty arm GMO residuals vs collision thresholds
    ax = axes[0, 0]
    for j in range(3):
        ax.plot(t_e, r_tau_e[:, j], lw=1.6, label=f'J{j+1} residual')
    ax.axhline(thresh[1], color='r', ls='--', lw=1.1, label=f'J2/J3 thresh (±{thresh[1]:.2f} Nm)')
    ax.axhline(-thresh[1], color='r', ls='--', lw=1.1)
    ax.set_title('Empty-Arm Slalom (Phase 1): GMO Residuals Stay Clean')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Estimated External Torque [Nm]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # Panel 2: Milk-carrying Phase 3 GMO residuals (empty-arm model detects milk!)
    ax = axes[0, 1]
    for j in range(3):
        ax.plot(t_m, r_tau_milk[:, j], lw=1.6, label=f'J{j+1} residual (carrying milk)')
    ax.axhline(0.0, color='k', lw=0.8, alpha=0.5)
    ax.set_title('Carrying Milk (Phase 3): GMO Clearly Detects External Load')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Estimated External Torque [Nm]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # Panel 3: Cartesian Z-force comparison (Empty vs Milk)
    ax = axes[1, 0]
    ax.plot(t_e, r_f_e[:, 2], lw=1.8, color='#1f77b4', label=f'Empty Arm Fz (mean={fz_empty_mean:+.2f} N)')
    ax.plot(t_m, r_f_milk[:, 2], lw=2.0, color='#d62728', label=f'Carrying Milk Fz (mean={fz_milk_mean:+.2f} N)')
    ax.axhline(fz_milk_mean, color='#d62728', ls=':', lw=1.1)
    ax.axhline(fz_empty_mean, color='#1f77b4', ls=':', lw=1.1)
    ax.set_title(f'Sensorless Cartesian Force Fz: Delta Mass ≈ {est_milk_mass_g:.0f} g')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Estimated EE Force Fz [N]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # Panel 4: Calibration bar chart (Noise P99 vs Collision Threshold)
    ax = axes[1, 1]
    x = np.arange(6)
    ax.bar(x - 0.18, empty_p99, 0.35, color='#4c78a8', label='Empty-Arm P99 Residual [Nm]')
    ax.bar(x + 0.18, thresh, 0.35, color='#e45756', label='Zero-False-Positive Threshold [Nm]')
    ax.set_xticks(x)
    ax.set_xticklabels([f'J{i+1}' for i in range(6)])
    ax.set_ylabel('Torque [Nm]')
    ax.set_title('Per-Joint GMO Noise Floor vs Collision Threshold')
    ax.grid(axis='y', alpha=0.3)
    ax.legend(fontsize=8)

    fig.suptitle('Project 4 Offline GMO Calibration & Sensorless Load Detection on Real PiPER 200 Hz Data',
                 fontsize=12.5, fontweight='bold')
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    out_png = out_dir / 'gmo_offline_calibration.png'
    fig.savefig(out_png)
    plt.close(fig)

    print(json.dumps(cal_json, indent=2))
    print(f'Saved calibration: {cfg_out}')
    print(f'Saved plot: {out_png}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
