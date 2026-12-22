#!/usr/bin/env python3
"""对比 Python 200 Hz 控制循环 vs C++17 rclcpp clock_nanosleep(TIMER_ABSTIME) 实测周期抖动（Jitter）。"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load_python_periods_us(py_json: Path) -> np.ndarray:
    rows = json.loads(py_json.read_text())
    t = np.array([r['t_s'] for r in rows], dtype=float)
    dt_us = np.diff(t) * 1e6
    # 过滤掉不同段之间的跨段间隔
    return dt_us[(dt_us > 1000.0) & (dt_us < 20000.0)]


def load_cpp_csv(cpp_csv: Path):
    periods, computes, errs = [], [], []
    with cpp_csv.open('r', newline='') as f:
        for row in csv.DictReader(f):
            periods.append(float(row['period_us']))
            computes.append(float(row['compute_us']))
            e = [float(row[f'q_ref_j{j}']) - float(row[f'q_act_j{j}']) for j in range(1, 7)]
            errs.append(e)
    return np.array(periods), np.array(computes), np.array(errs)


def jitter_stats(periods_us: np.ndarray, nominal_us: float = 5000.0) -> dict:
    jit = np.abs(periods_us - nominal_us)
    return {
        'samples': int(len(periods_us)),
        'mean_period_us': round(float(np.mean(periods_us)), 2),
        'mean_abs_jitter_us': round(float(np.mean(jit)), 2),
        'p95_jitter_us': round(float(np.percentile(jit, 95)), 2),
        'p99_jitter_us': round(float(np.percentile(jit, 99)), 2),
        'max_jitter_us': round(float(np.max(jit)), 2),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('python_json', type=Path)
    parser.add_argument('cpp_csv', type=Path)
    parser.add_argument('--out-png', type=Path, default=Path('experiments/rt_cpp/python_vs_cpp_jitter_comparison.png'))
    args = parser.parse_args()

    py_p = load_python_periods_us(args.python_json)
    cpp_p, cpp_comp, cpp_err = load_cpp_csv(args.cpp_csv)
    # 跳过首帧过渡
    if len(cpp_p) > 5:
        cpp_p, cpp_comp, cpp_err = cpp_p[2:], cpp_comp[2:], cpp_err[2:]

    st_py = jitter_stats(py_p)
    st_cpp = jitter_stats(cpp_p)
    cpp_rms_mrad = (np.sqrt(np.mean(cpp_err ** 2, axis=0)) * 1e3).round(2).tolist()
    p99_drop_pct = (1.0 - st_cpp['p99_jitter_us'] / max(st_py['p99_jitter_us'], 1e-6)) * 100.0

    summary = {
        'python_200hz': st_py,
        'cpp17_rclcpp_200hz': st_cpp,
        'cpp17_compute_us': {
            'mean': round(float(np.mean(cpp_comp)), 2),
            'p99': round(float(np.percentile(cpp_comp, 99)), 2),
            'max': round(float(np.max(cpp_comp)), 2),
        },
        'cpp17_tracking_rms_mrad': cpp_rms_mrad,
        'p99_jitter_reduction_pct': round(p99_drop_pct, 2),
    }
    args.out_png.parent.mkdir(parents=True, exist_ok=True)
    (args.out_png.parent / 'jitter_benchmark_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8), dpi=145)

    # Panel 1: Period Jitter Histogram
    ax = axes[0]
    py_jit = np.clip(py_p - 5000.0, -1500, 1500)
    cpp_jit = np.clip(cpp_p - 5000.0, -1500, 1500)
    bins = np.linspace(-800, 800, 65)
    ax.hist(py_jit, bins=bins, density=True, alpha=0.55, color='#d62728',
            label=f"Python (P99={st_py['p99_jitter_us']:.0f} μs)")
    ax.hist(cpp_jit, bins=bins, density=True, alpha=0.75, color='#1f77b4',
            label=f"C++17 RT (P99={st_cpp['p99_jitter_us']:.0f} μs)")
    ax.axvline(0.0, color='k', ls='--', lw=0.9)
    ax.set_title('200 Hz Control Period Jitter Distribution')
    ax.set_xlabel('Period Error (dt - 5000 μs) [μs]')
    ax.set_ylabel('Density')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # Panel 2: Period Time Series
    ax = axes[1]
    n_show = min(len(py_p), len(cpp_p), 600)
    ax.plot(np.arange(n_show) * 0.005, py_p[:n_show], lw=1.0, color='#d62728', alpha=0.75, label='Python 200 Hz')
    ax.plot(np.arange(n_show) * 0.005, cpp_p[:n_show], lw=1.2, color='#1f77b4', label='C++17 clock_nanosleep')
    ax.axhline(5000.0, color='k', ls=':', lw=1.0)
    ax.set_title('Loop Period Stability (First 3 Seconds)')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Actual Period [μs]')
    ax.set_ylim(4200, 5800)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # Panel 3: Summary Bar Chart (Mean / P99 / Max Jitter)
    ax = axes[2]
    cats = ['Mean |Jitter|', 'P99 |Jitter|', 'Max |Jitter|']
    py_vals = [st_py['mean_abs_jitter_us'], st_py['p99_jitter_us'], st_py['max_jitter_us']]
    cpp_vals = [st_cpp['mean_abs_jitter_us'], st_cpp['p99_jitter_us'], st_cpp['max_jitter_us']]
    x = np.arange(3)
    ax.bar(x - 0.18, py_vals, 0.35, color='#d62728', label='Python 200 Hz')
    ax.bar(x + 0.18, cpp_vals, 0.35, color='#1f77b4', label='C++17 rclcpp')
    for i in range(3):
        ax.text(x[i] - 0.18, py_vals[i] + 15, f'{py_vals[i]:.0f}', ha='center', fontsize=8, fontweight='bold')
        ax.text(x[i] + 0.18, cpp_vals[i] + 15, f'{cpp_vals[i]:.0f}', ha='center', fontsize=8, fontweight='bold')
    ax.set_xticks(x)
    ax.set_xticklabels(cats)
    ax.set_ylabel('Jitter [μs]')
    ax.set_title(f'P99 Jitter Reduction: {p99_drop_pct:.1f}% (C++ Compute={np.mean(cpp_comp):.1f} μs)')
    ax.grid(axis='y', alpha=0.3)
    ax.legend(fontsize=8)

    fig.suptitle(
        'Real-Hardware 200 Hz Control Loop Jitter: Python rclpy vs C++17 rclcpp (Zero-Heap Hot Loop)',
        fontsize=12, fontweight='bold',
    )
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f'Saved jitter comparison plot: {args.out_png}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
