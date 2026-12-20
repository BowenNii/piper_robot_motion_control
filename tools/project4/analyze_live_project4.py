#!/usr/bin/env python3
"""分析 Project 4 真机力控日志（碰撞事件 / 零力拖动与回放 / 柔顺导纳手推回弹），生成高清对比图。"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot_live_log(log_path: Path, out_png: Path | None = None) -> dict:
    rows = json.loads(log_path.read_text())
    if not rows:
        raise ValueError(f'Empty log: {log_path}')

    # 分离正常帧与 COLLISION_TRIGGERED 标记帧
    normal = [r for r in rows if r.get('mode') != 'COLLISION_TRIGGERED']
    events = [r for r in rows if r.get('mode') == 'COLLISION_TRIGGERED']

    t = np.array([r['t_s'] for r in normal], dtype=float)
    q_ref = np.array([r['q_ref'] for r in normal], dtype=float)
    q_act = np.array([r['q_actual'] for r in normal], dtype=float)
    tau_ext = np.array([r['tau_ext'] for r in normal], dtype=float)
    f_ee = np.array([r['f_ee'] for r in normal], dtype=float)
    f_norm = np.linalg.norm(f_ee, axis=1)

    summary = {
        'log_file': str(log_path),
        'mode': normal[0].get('mode', 'unknown') if normal else 'event_only',
        'duration_s': float(round(t[-1] - t[0], 3)) if len(t) > 1 else 0.0,
        'peak_abs_tau_ext_nm': np.max(np.abs(tau_ext), axis=0).round(3).tolist() if len(t) else [],
        'peak_ee_force_n': float(round(float(np.max(f_norm)), 2)) if len(t) else 0.0,
        'max_joint_excursion_rad': (np.max(q_act, axis=0) - np.min(q_act, axis=0)).round(4).tolist() if len(t) else [],
        'collision_events': events,
    }

    if out_png is not None and len(t) > 2:
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), dpi=135, sharex=True)
        for j in range(3):
            axes[0].plot(t, q_act[:, j], lw=1.7, label=f'J{j+1} actual')
            axes[0].plot(t, q_ref[:, j], '--', lw=1.1, alpha=0.7, label=f'J{j+1} ref')
        axes[0].set_ylabel('Joint Angle [rad]')
        axes[0].set_title(f'Project 4 Live Log: {log_path.stem}')
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(ncol=3, fontsize=8)

        for j in range(3):
            axes[1].plot(t, tau_ext[:, j], lw=1.7, label=f'J{j+1} tau_ext')
        for ev in events:
            axes[1].axvline(ev['t_s'], color='r', ls='--', lw=1.6, label=f"COLLISION J{ev['hit_joint']}")
        axes[1].set_ylabel('GMO External Torque [Nm]')
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(fontsize=8)

        axes[2].plot(t, f_ee[:, 0], lw=1.3, label='Fx [N]')
        axes[2].plot(t, f_ee[:, 1], lw=1.3, label='Fy [N]')
        axes[2].plot(t, f_ee[:, 2], lw=1.5, label='Fz [N]')
        axes[2].plot(t, f_norm, 'k-', lw=1.8, alpha=0.8, label='|F_ee| [N]')
        axes[2].set_xlabel('Time [s]')
        axes[2].set_ylabel('Estimated EE Force [N]')
        axes[2].grid(True, alpha=0.3)
        axes[2].legend(ncol=4, fontsize=8)

        fig.tight_layout()
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png)
        plt.close(fig)

    return summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('log_json', type=Path)
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args()
    out = args.out or args.log_json.with_suffix('.png')
    res = plot_live_log(args.log_json, out)
    print(json.dumps(res, indent=2))
    print(f'Saved plot: {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
