#!/usr/bin/env python3
"""Project 5 真机笛卡尔空间混合力位控制（恒力擦拭/随形）分析与绘图脚本。

读取 mit_hybrid_wipe_daemon.py 保存的 p5_wipe_*.json 日志，输出：
  1. XY 平面画圆/直线位置跟踪轨迹图；
  2. Z 轴无传感器法向接触力 F_z vs 期望恒力 F_des 跟踪曲线；
  3. Z 轴末端高度自动随形曲线（若有书本/海绵阶跃扰动，直观展示自动爬升）；
  4. 稳态力误差 RMSE 与 XY 跟踪误差 JSON 指标。
"""
import argparse
import json
from pathlib import Path
import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser(description='Analyze Project 5 Hybrid Force-Position live log')
    ap.add_argument('log_json', type=Path)
    ap.add_argument('--out-plot', type=Path, default=Path('experiments/project5/project5_hybrid_wipe_summary.png'))
    ap.add_argument('--out-metrics', type=Path, default=Path('experiments/project5/project5_metrics.json'))
    args = ap.parse_args()

    d = json.loads(args.log_json.read_text())
    frames = d['frames']
    t = np.array([f['t_s'] for f in frames], dtype=float)
    t = t - t[0]
    states = [f['state'] for f in frames]
    f_z = np.array([f['f_z_n'] for f in frames], dtype=float)
    f_des = np.array([f['f_des_n'] for f in frames], dtype=float)
    p_des = np.array([f['p_des'] for f in frames], dtype=float)
    p_act = np.array([f['p_act'] for f in frames], dtype=float)

    wipe_mask = np.array([s == 'WIPE' for s in states], dtype=bool)
    if np.any(wipe_mask):
        f_err_wipe = f_z[wipe_mask] - f_des[wipe_mask]
        xy_err_mm = np.linalg.norm((p_act[wipe_mask, :2] - p_des[wipe_mask, :2]) * 1000.0, axis=1)
        z_span_mm = float((np.max(p_act[wipe_mask, 2]) - np.min(p_act[wipe_mask, 2])) * 1000.0)
        metrics = {
            'wipe_mode': d.get('wipe_mode', 'circle'),
            'f_des_n': float(d.get('f_des_n', 5.0)),
            'wipe_frames': int(np.sum(wipe_mask)),
            'wipe_mean_force_n': round(float(np.mean(f_z[wipe_mask])), 3),
            'wipe_force_rmse_n': round(float(np.sqrt(np.mean(f_err_wipe ** 2))), 3),
            'wipe_xy_rms_err_mm': round(float(np.sqrt(np.mean(xy_err_mm ** 2))), 2),
            'wipe_z_contour_adaptation_mm': round(z_span_mm, 2),
        }
    else:
        metrics = {'wipe_frames': 0}

    args.out_metrics.parent.mkdir(parents=True, exist_ok=True)
    args.out_metrics.write_text(json.dumps(metrics, indent=2) + '\n')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8), dpi=150)

    # Panel 1: XY Trajectory
    ax = axes[0]
    if np.any(wipe_mask):
        ax.plot(p_des[wipe_mask, 0] * 100, p_des[wipe_mask, 1] * 100, 'k--', lw=1.6, label='XY Reference')
        ax.plot(p_act[wipe_mask, 0] * 100, p_act[wipe_mask, 1] * 100, color='#1f77b4', lw=1.8, label='XY Actual')
    else:
        ax.plot(p_act[:, 0] * 100, p_act[:, 1] * 100, color='#1f77b4', lw=1.8, label='XY Actual')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_title(f"XY Position Subspace (RMS={metrics.get('wipe_xy_rms_err_mm', 0):.2f} mm)")
    ax.set_xlabel('X [cm]')
    ax.set_ylabel('Y [cm]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8.5)

    # Panel 2: Z Force Regulation (+ F_xy step-climb detection if present)
    ax = axes[1]
    ax.plot(t, f_z, color='#d62728', lw=1.5, label='Normal Force F_z (GMO)')
    if 'f_xy_n' in frames[0]:
        f_xy = np.array([f.get('f_xy_n', 0.0) for f in frames], dtype=float)
        ax.plot(t, f_xy, color='#ff7f0e', lw=1.2, alpha=0.85, label='Tangential Force F_xy (Step Trigger)')
        ax.axhline(3.2, color='#ff7f0e', ls=':', lw=1.1, alpha=0.8, label='Climb Threshold (3.2 N)')
    ax.plot(t, f_des, 'k--', lw=1.3, label=f"Target F_z ({d.get('f_des_n', 5.0):.1f} N)")
    if np.any(wipe_mask):
        t_w = t[wipe_mask]
        ax.axvspan(t_w[0], t_w[-1], color='#2ca02c', alpha=0.10, label='WIPE Phase')
    ax.set_title(f"3D Force Subspace (Z Climb={metrics.get('wipe_z_contour_adaptation_mm', 0):.1f} mm)")
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Contact Force [N]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=7.2, loc='upper right')

    # Panel 3: Z Contour Following
    ax = axes[2]
    ax.plot(t, p_des[:, 2] * 100, 'k--', lw=1.3, label='Z Admittance Ref')
    ax.plot(t, p_act[:, 2] * 100, color='#2ca02c', lw=1.8, label='Z Actual')
    if np.any(wipe_mask):
        t_w = t[wipe_mask]
        ax.axvspan(t_w[0], t_w[-1], color='#2ca02c', alpha=0.10, label='WIPE Phase')
    ax.set_title(f"Z Surface Adaptation (Span={metrics.get('wipe_z_contour_adaptation_mm', 0):.1f} mm)")
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('TCP Height Z [cm]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8.0)

    fig.suptitle(
        f"Project 5: Sensorless Cartesian Hybrid Force-Position Control ({d.get('wipe_mode', 'circle').upper()} Wipe)",
        fontsize=12, fontweight='bold',
    )
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    args.out_plot.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out_plot)
    plt.close(fig)

    print(json.dumps(metrics, indent=2))
    print(f'Saved plot: {args.out_plot}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
