#!/usr/bin/env python3
"""分析 Project 3 真机运行日志（由 mit_daemon_node.py --log-dir 生成），输出量化指标与真机对比图。"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def analyze_trace(trace_json: Path, out_png: Path | None = None) -> dict:
    rows = json.loads(trace_json.read_text())
    if not rows:
        raise ValueError(f'Empty trace: {trace_json}')

    # 如果包含多段（例如第 0 段是 approach 到起点，最后一段是主轨迹），默认分析最后一段主运动
    seg_ids = sorted({r['seg_idx'] for r in rows})
    main_seg = seg_ids[-1]
    main_rows = [r for r in rows if r['seg_idx'] == main_seg]

    t = np.array([r['t_s'] for r in main_rows], dtype=float)
    t -= t[0]
    q_ref = np.array([r['q_ref'] for r in main_rows], dtype=float)
    q_act = np.array([r['q_actual'] for r in main_rows], dtype=float)
    dq_ref = np.array([r['dq_ref'] for r in main_rows], dtype=float)
    dq_act = np.array([r['dq_actual'] for r in main_rows], dtype=float)
    ff_ref = np.array([r['ff_ref'] for r in main_rows], dtype=float)
    eff_act = np.array([r['effort_actual'] for r in main_rows], dtype=float)
    states = [r['state'] for r in main_rows]

    move_mask = np.array([s == 'move' for s in states], dtype=bool)
    err = q_ref - q_act
    move_err = err[move_mask] if np.any(move_mask) else err

    summary = {
        'trace_file': str(trace_json),
        'main_segment_idx': int(main_seg),
        'move_duration_s': float(round(t[move_mask][-1] - t[move_mask][0], 3)) if np.any(move_mask) else 0.0,
        'total_duration_s': float(round(t[-1], 3)),
        'move_max_abs_err_rad': np.max(np.abs(move_err), axis=0).round(5).tolist(),
        'move_rms_err_rad': np.sqrt(np.mean(move_err ** 2, axis=0)).round(5).tolist(),
        'final_abs_err_rad': np.abs(err[-1]).round(5).tolist(),
        'peak_abs_effort_nm': np.max(np.abs(eff_act), axis=0).round(4).tolist(),
        'peak_abs_ff_nm': np.max(np.abs(ff_ref), axis=0).round(4).tolist(),
    }

    if out_png is not None:
        fig, axes = plt.subplots(3, 1, figsize=(12, 9), dpi=130, sharex=True)
        for j in range(6):
            axes[0].plot(t, err[:, j], lw=1.4, label=f'J{j+1}')
        axes[0].axhline(0.003, color='k', ls='--', lw=0.9, alpha=0.6)
        axes[0].axhline(-0.003, color='k', ls='--', lw=0.9, alpha=0.6)
        axes[0].set_ylabel('Tracking Error [rad]')
        axes[0].set_title(f'Project 3 Real-Hardware Trace: {trace_json.stem}')
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(ncol=6, fontsize=8)

        axes[1].plot(t, ff_ref[:, 2], '--', lw=1.6, label='J3 RNEA FF [Nm]')
        axes[1].plot(t, eff_act[:, 2], '-', lw=1.8, label='J3 Measured SDK Effort [Nm]')
        axes[1].plot(t, eff_act[:, 1], '-', lw=1.4, alpha=0.8, label='J2 Measured SDK Effort [Nm]')
        axes[1].set_ylabel('Torque / Effort [Nm]')
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(fontsize=8)

        for j in range(6):
            axes[2].plot(t, dq_act[:, j], lw=1.3, label=f'J{j+1}')
        axes[2].set_xlabel('Time [s]')
        axes[2].set_ylabel('Actual Velocity [rad/s]')
        axes[2].grid(True, alpha=0.3)
        axes[2].legend(ncol=6, fontsize=8)

        fig.tight_layout()
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png)
        plt.close(fig)

    return summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('trace_json', type=Path)
    parser.add_argument('--plot', type=Path, default=None)
    args = parser.parse_args()
    out_png = args.plot or args.trace_json.with_suffix('.png')
    res = analyze_trace(args.trace_json, out_png)
    print(json.dumps(res, indent=2))
    print(f'Saved plot: {out_png}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
