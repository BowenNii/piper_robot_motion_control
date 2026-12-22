#!/usr/bin/env python3
"""脱离 MoveJ、零先验动力学前馈的盲采数据记录器（纯电机 MIT PD 跑傅里叶激励轨迹）。

设计目的：
  证明在【完全没有 MoveJ、完全不知道机械臂质量/质心/惯量/摩擦】的裸机条件下，
  仅靠电机最基础的本地 MIT PD（torque_ff = 0），即可安全跟踪傅里叶激励轨迹并
  以 200 Hz 采集高质量原始 (q_actual, dq_actual, effort_actual) 供黑盒动力学辨识使用。
"""
import argparse
import csv
import json
import signal
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools' / 'ros2'))

from mit_hold_core import FeedbackGuard, validate_config
from mit_interlock import InterlockedSender
from mit_ros_io import RosIO


def load_exciting_csv(csv_path: Path) -> list[tuple[float, list[float], list[float], list[float]]]:
    rows = []
    with csv_path.open('r', newline='') as f:
        for row in csv.DictReader(f):
            t_val = float(row['t_s'])
            q = [float(row[f'q_j{j}_rad']) for j in range(1, 7)]
            dq = [float(row[f'dq_j{j}_rad_s']) for j in range(1, 7)]
            ddq = [float(row[f'ddq_j{j}_rad_s2']) for j in range(1, 7)]
            rows.append((t_val, q, dq, ddq))
    if len(rows) < 20:
        raise ValueError(f'Exciting CSV too short: {csv_path}')
    return rows


def precompute_feedforward(
    traj: list[tuple[float, list[float], list[float], list[float]]],
    ff_mode: str,
    sysid_model_path: Path,
    ff_limits: list[float],
) -> list[list[float]]:
    if ff_mode == 'zero':
        return [[0.0] * 6 for _ in traj]
    from tools.project4.momentum_observer import PiperPinocchioForceModel
    robot = PiperPinocchioForceModel()
    if ff_mode == 'urdf':
        out = []
        for _, q, dq, ddq in traj:
            tau = robot.pin.rnea(robot.model, robot.data, np.asarray(q), np.asarray(dq), np.asarray(ddq)).copy()
            out.append([float(max(-0.95 * c, min(0.95 * c, v))) for v, c in zip(tau, ff_limits)])
        return out
    if ff_mode == 'sysid':
        m = json.loads(sysid_model_path.read_text())
        base_cols = np.asarray(m['base_inertial_cols'], dtype=int)
        theta_dyn = np.asarray(m['theta_dyn_base'], dtype=float)
        coulomb = np.asarray(m['coulomb_nm'], dtype=float)
        viscous = np.asarray(m['viscous_nm_s'], dtype=float)
        eps = float(m.get('friction_eps', 0.03))
        out = []
        for _, q, dq, ddq in traj:
            qa, dqa, ddqa = np.asarray(q), np.asarray(dq), np.asarray(ddq)
            Y_dyn = robot.pin.computeJointTorqueRegressor(robot.model, robot.data, qa, dqa, ddqa)[:, base_cols]
            tau = Y_dyn @ theta_dyn + coulomb * np.tanh(dqa / eps) + viscous * dqa
            out.append([float(max(-0.95 * c, min(0.95 * c, v))) for v, c in zip(tau, ff_limits)])
        return out
    raise ValueError(f'Unknown ff_mode: {ff_mode}')


def main() -> int:
    parser = argparse.ArgumentParser(description='脱离 MoveJ、零前馈的纯 MIT PD 激励轨迹盲采脚本')
    parser.add_argument('trajectory_csv', type=Path, help='傅里叶激励轨迹 CSV（exciting_train.csv 或 exciting_val.csv）')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/project3_toppra_mit.json')
    parser.add_argument('--ff-mode', choices=('zero', 'urdf', 'sysid'), default='zero',
                        help='前馈模式：zero(纯盲采零前馈) | urdf(官方标称RNEA) | sysid(从零黑盒辨识模型)')
    parser.add_argument('--sysid-model', type=Path, default=ROOT / 'config/sysid_blackbox_model.json')
    parser.add_argument('--output', type=Path, required=True, help='输出原始 200 Hz 采集日志 JSON')
    parser.add_argument('--confirm-real-hardware', action='store_true', required=True)
    args = parser.parse_args()

    traj = load_exciting_csv(args.trajectory_csv)
    cfg = validate_config(json.loads(args.config.read_text()), require_review=True)
    ff_series = precompute_feedforward(traj, args.ff_mode, args.sysid_model, cfg['ff_limit_nm'])
    # 盲采阶段 torque_ff=0（完全不用重力前馈），允许 J2/J3 存在重力静垂 0.14 rad
    blind_cfg = dict(cfg, max_deviation_rad=[0.18, 0.18, 0.18, 0.18, 0.18, 0.18])
    period = float(blind_cfg['period_s'])

    io = RosIO(active=True, require_single_mode=True)
    stop_flag = [False]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda s, f: (stop_flag.__setitem__(0, True), io.request_stop()))

    # 1. 读取当前实测位姿
    t0 = time.monotonic()
    start_q = None
    last_err = None
    while time.monotonic() - t0 < 4.0 and not stop_flag[0]:
        io.spin(0.02)
        try:
            snap = io.snapshot()
        except RuntimeError as exc:
            last_err = str(exc)
            continue
        if snap['joint_age_s'] < 0.2:
            start_q = list(snap['q'])
            break
    if start_q is None:
        io.close()
        raise RuntimeError(f'Could not read initial /feedback/joint_states ({last_err})')

    zeros = [0.0] * 6
    run_cfg = dict(blind_cfg, q_hold_rad=start_q, ff_nm=zeros)
    guard = FeedbackGuard(run_cfg, motion=True)
    last_q = list(start_q)

    def close_gate():
        io.gate(False)

    def safe_lock():
        print(f'[BLIND-COLLECT] Locking safely at {[round(x, 4) for x in last_q]}', flush=True)
        try:
            io.hold_six_axis_goal(last_q, blind_cfg, position_tolerance_rad=0.08)
        except Exception:
            io.hold()

    # 构造前置平滑归位段（3.0 s 从当前位姿平缓移到激励起点 q0）+ 0.5 s 静置 + 主激励段
    q_target0 = traj[0][1]
    ff_target0 = ff_series[0]
    n_app = int(3.0 / period)
    approach = []
    for k in range(n_app):
        s = k / max(1, n_app - 1)
        alpha = 3.0 * s * s - 2.0 * s * s * s
        dalpha = (6.0 * s - 6.0 * s * s) / 3.0
        qk = [a + alpha * (b - a) for a, b in zip(start_q, q_target0)]
        dqk = [dalpha * (b - a) for a, b in zip(start_q, q_target0)]
        ffk = [alpha * f for f in ff_target0]
        approach.append((qk, dqk, ffk, False))
    for _ in range(int(0.5 / period)):
        approach.append((list(q_target0), zeros, list(ff_target0), False))

    schedule = approach + [(q, dq, ff, True) for (_, q, dq, _), ff in zip(traj, ff_series)]
    for _ in range(int(0.4 / period)):
        schedule.append((list(traj[-1][1]), zeros, list(ff_series[-1]), False))

    sender = InterlockedSender(io.publish, close_gate, safe_lock)
    recorded = []
    try:
        close_gate()
        io.start_publisher(dict(run_cfg, kp=list(blind_cfg['kp']), kd=list(blind_cfg['kd']), ff_nm=zeros))
        io.gate(True)
        print(
            f'[BLIND-COLLECT] Running {args.trajectory_csv.name} ({len(traj)} pts, ff_mode={args.ff_mode}, NO MoveJ)...',
            flush=True,
        )

        first_tick = None
        next_tick = None
        rec_t0 = None
        for idx, (q_ref, dq_ref, ff_cmd, is_main) in enumerate(schedule):
            if stop_flag[0] or io.stop_requested():
                break
            now = time.monotonic()
            if first_tick is None:
                first_tick = now
                next_tick = now
            else:
                next_tick += period
                wait = next_tick - now
                if wait > 0.0:
                    io.spin(wait)

            io.spin(0.0)
            sample = io.snapshot()
            now = time.monotonic()
            checked = guard.check(sample, now, elapsed=now - first_tick,
                                  reference=(q_ref, dq_ref), feedforward=ff_cmd, observing=False)
            last_q = list(checked['q'])

            if not sender.send((q_ref, dq_ref, ff_cmd)):
                raise RuntimeError('MIT sender stopped')

            if is_main:
                if rec_t0 is None:
                    rec_t0 = now
                recorded.append({
                    't_s': round(now - rec_t0, 5),
                    'q_ref': [round(x, 6) for x in q_ref],
                    'dq_ref': [round(x, 6) for x in dq_ref],
                    'q_actual': [round(x, 6) for x in last_q],
                    'dq_actual': [round(x, 6) for x in checked['motor_velocity_rad_s']],
                    'effort_actual': [round(x, 5) for x in sample['effort']],
                })
                if len(recorded) % 600 == 0:
                    print(f'[BLIND-COLLECT] Recorded {len(recorded)}/{len(traj)} frames...', flush=True)

        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(recorded))
        print(f'[BLIND-COLLECT] DONE! Saved {len(recorded)} blind MIT frames -> {args.output}', flush=True)
    finally:
        sender.request_stop()
        sender.finish_stop()
        io.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
