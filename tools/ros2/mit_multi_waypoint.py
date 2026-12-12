#!/usr/bin/env python3
"""全程混合 MIT 多点连续轨迹执行器（Ruckig + Pinocchio RNEA + 电机端硬件 PD）。

一次切入 MIT 后，在多个目标位姿间连续在线衔接执行，中间不切 MoveJ（零模式切换抖动），
全部点位完成后才一次性交接回 MoveJ。
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from mit_hold_core import FeedbackGuard, validate_config
from mit_interlock import InterlockedSender
from mit_ros_io import RosIO, joint_limits
from mit_six_axis_trial import load_reference

PINOCCHIO_PY = ROOT / '.venv-pinocchio' / 'bin' / 'python'
RUCKIG_SCRIPT = ROOT / 'tools' / 'mit_sdk' / 'ruckig_six_axis_mit_reference.py'


def plan_segment(base_config: dict, start_q: list[float], goal_q: list[float],
                 max_speed: float, max_accel: float, max_jerk: float,
                 work_dir: Path, idx: int) -> list:
    seg_dir = work_dir / f'seg_{idx:02d}'
    seg_dir.mkdir(parents=True, exist_ok=True)
    seg_cfg_path = seg_dir / 'config.json'
    seg_cfg = dict(base_config, q_hold_rad=[float(x) for x in start_q])
    seg_cfg_path.write_text(json.dumps(seg_cfg, indent=2))
    out_dir = seg_dir / 'ref'
    cmd = [
        str(PINOCCHIO_PY), str(RUCKIG_SCRIPT),
        str(seg_cfg_path), str(out_dir),
        '--goal-rad', *[f'{x:.8f}' for x in goal_q],
        '--max-speed-rad-s', *([f'{max_speed:.6f}'] * 6),
        '--max-accel-rad-s2', *([f'{max_accel:.6f}'] * 6),
        '--max-jerk-rad-s3', *([f'{max_jerk:.6f}'] * 6),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f'Segment {idx} Ruckig planning failed: {proc.stderr or proc.stdout}')
    return load_reference(out_dir / 'reference.csv', base_config['period_s'], joint_limits(),
                          trial='ruckig-clean')


def run_multi_waypoint(io, config: dict, segments: list[list], waypoints: list[list[float]], *,
                       coulomb: list[float], kinetic: list[float], coulomb_eps: float = 0.008,
                       dwell_s: float = 1.0, settle_tol_rad: float = 0.003,
                       max_settle_s: float = 2.5, handover_actual_q: bool = True) -> tuple[dict, list]:
    period = config['period_s']
    start_q = segments[0][0][0]
    start_ff = list(segments[0][0][3])
    run_cfg = dict(config, q_hold_rad=start_q, ff_nm=start_ff)
    guard = FeedbackGuard(run_cfg, motion=True)
    trace = []
    result = {
        'success': False,
        'error': None,
        'mode': 'hybrid_mit_multi_waypoint',
        'waypoint_count': len(waypoints),
        'sent_points': 0,
        'segment_results': [],
        'peak_abs_mit_command_nm': [0.0] * 6,
    }
    gate_closed = False

    def close_gate():
        nonlocal gate_closed
        io.gate(False)
        gate_closed = True

    def finish_hold():
        if result.get('all_settled') and gate_closed and not io.stop_requested():
            try:
                handover_q = result['final_q_rad'] if handover_actual_q else waypoints[-1]
                target = io.hold_six_axis_goal(handover_q, config, position_tolerance_rad=settle_tol_rad)
            except Exception as exc:
                result['error'] = f'MoveJ handover failed: {exc}'
            else:
                result['movej_goal_handover'] = {'acknowledged': True, 'commanded_q_rad': target}
                return
        io.hold()

    sender = InterlockedSender(io.publish, close_gate, finish_hold)
    try:
        close_gate()
        io.start_publisher(dict(run_cfg, kp=list(config['kp']), kd=list(config['kd'])))
        io.gate(True)
        gate_closed = False

        first_tick = None
        next_tick = None
        drive_p_trim = [0.0] * 6
        seg_idx = 0
        ref_idx = 0
        phase = 'entry'  # entry -> move -> settle -> done
        entry_settled_since = None
        entry_start_t = None
        settle_start_t = None
        settled_since = None
        seg_start_t = None
        last_q = list(start_q)

        while True:
            if io.stop_requested():
                raise RuntimeError('Manual stop requested')
            now = time.monotonic()
            if first_tick is None:
                first_tick = now
                next_tick = now
                entry_start_t = now
            else:
                next_tick += period
                wait = next_tick - now
                if wait > 0.0:
                    io.spin(wait)
                now = time.monotonic()
            deadline = next_tick + period

            io.spin(0.0)
            sample = io.snapshot()
            stamp = sample['joint_receive_s']
            seg = segments[seg_idx]
            q_ref, _, dq_ref, ff_ref = seg[ref_idx]

            checked = guard.check(sample, now, elapsed=now - first_tick,
                                  reference=(q_ref, dq_ref), feedforward=ff_ref, observing=False)
            last_q = list(checked['q'])
            speeds_low = (max(map(abs, checked['motor_velocity_rad_s'])) <= 0.060
                          and max(map(abs, checked['estimated_velocity_rad_s'])) <= 0.015)

            if phase == 'entry':
                ok = (guard.mit_seen and speeds_low
                      and max(abs(a - b) for a, b in zip(last_q, start_q)) <= 0.020)
                entry_settled_since = (stamp if entry_settled_since is None else entry_settled_since) if ok else None
                if entry_settled_since is not None and stamp - entry_settled_since >= 0.2:
                    phase = 'move'
                    ref_idx = 0
                    seg_start_t = now
                elif now - entry_start_t > 2.0:
                    raise RuntimeError('MIT did not settle at initial pose within 2.0 s')
            elif phase == 'move':
                if ref_idx < len(seg) - 1:
                    ref_idx += 1
                else:
                    phase = 'settle'
                    settle_start_t = now
                    settled_since = None
            elif phase == 'settle':
                goal_q = waypoints[seg_idx]
                for j in range(6):
                    err_j = goal_q[j] - last_q[j]
                    if abs(err_j) > 0.0020:
                        drive_p_trim[j] = max(-0.02, min(0.02, drive_p_trim[j] + 3.0 * err_j * period))
                max_err = max(abs(a - b) for a, b in zip(last_q, goal_q))
                ok = guard.mit_seen and speeds_low and max_err <= settle_tol_rad
                settled_since = (stamp if settled_since is None else settled_since) if ok else None
                if settled_since is not None and stamp - settled_since >= dwell_s:
                    result['segment_results'].append({
                        'segment': seg_idx,
                        'goal_rad': goal_q,
                        'settled_q_rad': list(last_q),
                        'err_rad': [round(g - a, 5) for g, a in zip(goal_q, last_q)],
                        'duration_s': round(now - seg_start_t, 3),
                    })
                    if seg_idx + 1 < len(segments):
                        seg_idx += 1
                        ref_idx = 0
                        phase = 'move'
                        seg_start_t = now
                        # 保留 drive_p_trim 避免切段瞬间阶跃，在运动中平滑归零
                    else:
                        result['all_settled'] = True
                        result['final_q_rad'] = list(last_q)
                        break
                elif now - settle_start_t > max_settle_s + dwell_s:
                    errs = [round(g - a, 5) for g, a in zip(goal_q, last_q)]
                    raise RuntimeError(f'Segment {seg_idx} did not settle within {max_settle_s}s: err={errs}')

            # 运动过程中平滑衰减 drive_p_trim，防止下一段起点出现位置跳变
            if phase == 'move':
                for j in range(6):
                    drive_p_trim[j] *= 0.96

            # 计算前馈力矩：Pinocchio RNEA + 平滑摩擦前馈
            torque = list(ff_ref)
            for j in range(6):
                if phase == 'move':
                    f_j = kinetic[j] * math.tanh(dq_ref[j] / coulomb_eps)
                elif phase == 'settle':
                    err_j = waypoints[seg_idx][j] - last_q[j]
                    f_j = 0.0 if abs(err_j) <= 0.002 else math.copysign(min(coulomb[j], 0.3 * coulomb[j]), err_j)
                else:
                    f_j = 0.0
                torque[j] += f_j
                result['peak_abs_mit_command_nm'][j] = max(result['peak_abs_mit_command_nm'][j], abs(torque[j]))

            send_q = [qi + ti for qi, ti in zip(q_ref, drive_p_trim)]
            if not sender.send((send_q, dq_ref, torque)):
                raise RuntimeError('Sender stopped')
            result['sent_points'] += 1
            trace.append({
                'elapsed_s': now - first_tick,
                'segment': seg_idx,
                'phase': phase,
                'ref_index': ref_idx,
                'target_rad': q_ref,
                'q_rad': last_q,
                'torque_nm': torque,
                'v_est': checked['estimated_velocity_rad_s'],
            })
            if time.monotonic() - deadline >= period:
                raise RuntimeError('Publish exceeded deadline')

    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        sender.request_stop()
        sender.finish_stop()
        result['last_elapsed_s'] = trace[-1]['elapsed_s'] if trace else 0.0
        if result.get('movej_goal_handover') and not result.get('error'):
            result['success'] = True
    return result, trace


def main():
    parser = argparse.ArgumentParser(description='全程混合 MIT 多点连续轨迹执行器')
    parser.add_argument('config', type=Path, help='混合 MIT 配置文件 (config.json)')
    parser.add_argument('--waypoints', type=str, required=True,
                        help='JSON 格式目标点列表，例如 "[[0.3,0.3,-0.3,0.3,0.5,0.3],[-0.2,0.4,-0.4,-0.2,0.2,-0.2],[0.0,0.03,-0.03,0.0,0.0,0.0]]"')
    parser.add_argument('--max-speed', type=float, default=0.50, help='最大关节速度 (rad/s)')
    parser.add_argument('--max-accel', type=float, default=0.50, help='最大关节加速度 (rad/s^2)')
    parser.add_argument('--max-jerk', type=float, default=2.0, help='最大关节加加速度 (rad/s^3)')
    parser.add_argument('--dwell-s', type=float, default=0.6, help='每个路点 MIT 原地保持时间 (s)')
    parser.add_argument('--coulomb-nm', nargs=6, type=float, default=[0.35, 0.60, 0.50, 0.07, 0.05, 0.09])
    parser.add_argument('--kinetic-nm', nargs=6, type=float, default=[0.25, 0.45, 0.40, 0.05, 0.03, 0.07])
    parser.add_argument('--output', type=Path, required=True, help='输出目录')
    parser.add_argument('--confirm-real-hardware', action='store_true', required=True)
    args = parser.parse_args()

    config = validate_config(json.loads(args.config.read_text()), require_review=True)
    waypoints = json.loads(args.waypoints)
    if not isinstance(waypoints, list) or not waypoints or any(len(w) != 6 for w in waypoints):
        raise ValueError('waypoints must be a non-empty list of 6-float joint poses')

    args.output.mkdir(parents=True, exist_ok=False)
    io = RosIO(active=True, require_single_mode=True)
    try:
        # 读取当前实测位置作为第一段起点
        t0 = time.monotonic()
        start_q = None
        while time.monotonic() - t0 < 2.0:
            io.spin(0.02)
            try:
                snap = io.snapshot()
            except RuntimeError:
                continue
            if snap['joint_age_s'] < 0.2:
                start_q = list(snap['q'])
                break
        if start_q is None:
            raise RuntimeError('Could not read initial /feedback/joint_states')

        # 离线预规划所有段（Ruckig + Pinocchio RNEA）
        segments = []
        cur_q = start_q
        with tempfile.TemporaryDirectory(prefix='mit_multi_') as tmp:
            tmp_dir = Path(tmp)
            for idx, goal_q in enumerate(waypoints):
                seg = plan_segment(config, cur_q, goal_q, args.max_speed, args.max_accel, args.max_jerk, tmp_dir, idx)
                segments.append(seg)
                cur_q = list(goal_q)

        result, trace = run_multi_waypoint(
            io, config, segments, waypoints,
            coulomb=args.coulomb_nm, kinetic=args.kinetic_nm,
            dwell_s=args.dwell_s,
        )
        result['initial_measured_q_rad'] = start_q
        result['max_speed_rad_s'] = args.max_speed
    finally:
        io.close()

    (args.output / 'summary.json').write_text(json.dumps(result, indent=2))
    (args.output / 'trace.json').write_text(json.dumps(trace))
    print(json.dumps({k: result[k] for k in ('success', 'error', 'sent_points', 'last_elapsed_s', 'segment_results')
                      if k in result}, indent=2, ensure_ascii=False))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
