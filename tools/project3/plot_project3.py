#!/usr/bin/env python3
"""生成 Project 3 离线对比图（力矩红线削平 / 速度包络 / Jerk 消融 / 3D 避障轨迹）。"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot_scenario(data_dir: Path, out_png: Path) -> None:
    d = np.load(data_dir / 'comparison_data.npz')
    summary = json.loads((data_dir / 'summary.json').read_text())
    scenario = summary['scenario']

    fig = plt.figure(figsize=(14, 9), dpi=140)
    has_obs = d['obs_centers'].shape[0] > 0

    # 1. Path Velocity Phase Portrait (s vs s_dot)
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.plot(d['s_grid'], d['sd_bang'], '--', lw=1.8, color='#d62728', label='TOPP-RA Time-Optimal (Bang-Bang)')
    ax1.plot(d['s_grid'], d['sd_smooth'], '-', lw=2.2, color='#1f77b4', label='TOPP-RA Smooth (Real-HW)')
    ax1.set_title('Phase Portrait: Path Velocity $\\dot{s}(s)$')
    ax1.set_xlabel('Path Parameter $s$')
    ax1.set_ylabel('$\\dot{s}$ [1/s]')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8)

    # 2. Dominant Torque Clipping (J3 RNEA + Friction vs Soft Limit)
    ax2 = fig.add_subplot(2, 2, 2)
    tau_lim_j3 = float(d['tau_max'][2])
    ax2.plot(d['t_base'], np.abs(d['tau_base'][:, 2]), ':', lw=1.6, color='#7f7f7f',
             label=f"Baseline ({d['t_base'][-1]:.2f}s)")
    ax2.plot(d['t_bang'], np.abs(d['tau_model_bang'][:, 2]), '--', lw=1.5, color='#d62728',
             label=f"TOPP-RA Bang-Bang ({d['t_bang'][-1]:.2f}s)")
    ax2.plot(d['t_smooth'], np.abs(d['tau_model_smooth'][:, 2]), '-', lw=2.2, color='#1f77b4',
             label=f"TOPP-RA Smooth ({d['t_smooth'][-1]:.2f}s)")
    ax2.axhline(tau_lim_j3, color='black', ls='-.', lw=1.4, label=f'Soft Torque Limit ({tau_lim_j3:.2f} Nm)')
    ax2.set_title('J3 Total Torque (RNEA + Friction) vs Redline')
    ax2.set_xlabel('Time [s]')
    ax2.set_ylabel('|Torque J3| [Nm]')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8)

    # 3. Joint Velocity Profiles (Smooth TOPP-RA)
    ax3 = fig.add_subplot(2, 2, 3)
    for j in range(6):
        ax3.plot(d['t_smooth'], d['dq_smooth'][:, j], lw=1.6, label=f'J{j+1}')
    ax3.set_title('TOPP-RA Smooth 6-DOF Joint Velocities (200 Hz)')
    ax3.set_xlabel('Time [s]')
    ax3.set_ylabel('Velocity [rad/s]')
    ax3.grid(True, alpha=0.3)
    ax3.legend(ncol=3, fontsize=8)

    # 4. 3D End-Effector Path & Obstacle Avoidance (or Jerk comparison)
    if has_obs:
        ax4 = fig.add_subplot(2, 2, 4, projection='3d')
        ee0 = d['ee_init']
        ee1 = d['ee_opt']
        ax4.plot(ee0[:, 0], ee0[:, 1], ee0[:, 2], '--', color='#d62728', lw=1.8, label='Initial (Colliding)')
        ax4.plot(ee1[:, 0], ee1[:, 1], ee1[:, 2], '-', color='#2ca02c', lw=2.5, label='SCvx Collision-Free')
        u = np.linspace(0, 2 * np.pi, 24)
        v = np.linspace(0, np.pi, 16)
        for c, r in zip(d['obs_centers'], d['obs_radii']):
            xs = c[0] + r * np.outer(np.cos(u), np.sin(v))
            ys = c[1] + r * np.outer(np.sin(u), np.sin(v))
            zs = c[2] + r * np.outer(np.ones_like(u), np.cos(v))
            ax4.plot_surface(xs, ys, zs, color='orange', alpha=0.45, linewidth=0)
        ax4.set_title('3D End-Effector Obstacle Avoidance (SCvx)')
        ax4.set_xlabel('X [m]')
        ax4.set_ylabel('Y [m]')
        ax4.set_zlabel('Z [m]')
        ax4.legend(fontsize=8)
    else:
        ax4 = fig.add_subplot(2, 2, 4)
        dt = 0.005
        j_bang = np.linalg.norm(np.diff(d['ddq_bang'], axis=0) / dt, axis=1)
        j_smooth = np.linalg.norm(np.diff(d['ddq_smooth'], axis=0) / dt, axis=1)
        ax4.plot(d['t_bang'][:-1], j_bang, '--', color='#d62728', alpha=0.75, label='Bang-Bang ||Jerk||')
        ax4.plot(d['t_smooth'][:-1], j_smooth, '-', color='#1f77b4', lw=1.8, label='Smooth ||Jerk||')
        ax4.set_title('Anti-Bang-Bang Jerk Suppression')
        ax4.set_xlabel('Time [s]')
        ax4.set_ylabel('||Jerk|| [rad/s$^3$]')
        ax4.grid(True, alpha=0.3)
        ax4.legend(fontsize=8)

    hl = summary['highlights']
    fig.suptitle(
        f"Project 3 [{scenario}] — Speedup vs Baseline: {hl['speedup_vs_baseline_pct']:.1f}% | "
        f"RMS Jerk Drop vs Bang-Bang: {hl['rms_jerk_reduction_vs_bangbang_pct']:.1f}%",
        fontsize=12, fontweight='bold',
    )
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('data_dir', type=Path)
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args()
    out = args.out or (args.data_dir / 'summary_plot.png')
    plot_scenario(args.data_dir, out)
    print(f'Saved plot: {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
