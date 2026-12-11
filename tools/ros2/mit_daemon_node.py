#!/usr/bin/env python3
"""常驻混合 MIT 守护节点（200 Hz 全程 MIT 保持 + 后台在线 Ruckig/Pinocchio 规划 + 异常强制切 MoveJ 保护）。

用法：
  1. 启动常驻守护节点（一次性切入 MIT 并原地保持，不退出）：
     python3 tools/ros2/mit_daemon_node.py \
       experiments/project2/mit/six_axis_ruckig_clean01/step4_hybrid_mit/config.json \
       --max-speed 0.85 --max-accel 0.85 --max-jerk 3.5 --confirm-real-hardware

  2. 在另一个终端发送单点或多点目标（全程保持 MIT，运动结束不切 MoveJ，零抖动）：
     # 单点目标：
     ros2 topic pub --once /mit/goal_joint_state sensor_msgs/msg/JointState \
       "{name: ['joint1','joint2','joint3','joint4','joint5','joint6'], position: [0.3, 0.3, -0.3, 0.3, 0.5, 0.3]}"

     # 多点连续目标（JSON 列表）：
     ros2 topic pub --once /mit/waypoints_json std_msgs/msg/String \
       "{data: '[[0.3, 0.3, -0.3, 0.3, 0.5, 0.3], [-0.25, 0.35, -0.45, -0.2, 0.25, -0.25], [0.0, 0.03, -0.03, 0.0, 0.0, 0.0]]'}"

  3. 仅在出现异常（重力下坠/超差/超速/断联）或人工按 Ctrl+C 退出时，才强制切回 MoveJ 原地锁死机械臂。
"""
import argparse
import json
import math
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from mit_hold_core import FeedbackGuard, validate_config
from mit_interlock import InterlockedSender
from mit_multi_waypoint import PINOCCHIO_PY, plan_segment
from mit_ros_io import RosIO, joint_limits


def compute_gravity_ff(q: list[float]) -> list[float]:
    """用 Pinocchio 计算给定关节位姿的静态重力前馈力矩（Nm）。"""
    code = (
        "import json, sys, numpy as np, pinocchio as pin\n"
        f"model = pin.buildModelFromUrdf('{ROOT / 'models/assemblies/piper_with_gripper.urdf'}')\n"
        "data = model.createData()\n"
        "q = np.zeros(model.nq)\n"
        "q[:6] = json.loads(sys.argv[1])\n"
        "tau = pin.rnea(model, data, q, np.zeros(model.nv), np.zeros(model.nv))\n"
        "print(json.dumps([float(x) for x in tau[:6]]))\n"
    )
    proc = subprocess.run([str(PINOCCHIO_PY), '-c', code, json.dumps(q)],
                          capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f'Pinocchio gravity computation failed: {proc.stderr or proc.stdout}')
    return json.loads(proc.stdout.strip())


class MitDaemon:
    def __init__(self, io: RosIO, config: dict, *, max_speed: float, max_accel: float,
                 max_jerk: float, dwell_s: float, coulomb: list[float], kinetic: list[float]):
        self.io = io
        self.config = config
        self.max_speed = max_speed
        self.max_accel = max_accel
        self.max_jerk = max_jerk
        self.dwell_s = dwell_s
        self.coulomb = coulomb
        self.kinetic = kinetic
        self.coulomb_eps = 0.008
        self.limits = joint_limits()

        self._lock = threading.Lock()
        self._pending_plan = None  # (segments, waypoints)
        self._planning = False
        self._plan_error = None
        self._stop_event = threading.Event()
        self._current_hold_q = None
        self._state = 'idle'  # idle | move | settle

        self._sub_goal = io.node.create_subscription(
            JointState, '/mit/goal_joint_state', self._on_goal_msg, 10)
        self._sub_wps = io.node.create_subscription(
            String, '/mit/waypoints_json', self._on_waypoints_msg, 10)

    def _validate_pose(self, pose: list[float]) -> list[float]:
        if len(pose) != 6:
            raise ValueError(f'Expected 6 joint values, got {len(pose)}')
        out = [float(x) for x in pose]
        for j, (val, (lo, hi)) in enumerate(zip(out, self.limits)):
            if not (lo + 0.005 <= val <= hi - 0.005):
                raise ValueError(f'J{j+1}={val:.4f} too close to/outside URDF limits [{lo:.4f}, {hi:.4f}]')
        return out

    def _start_async_plan(self, waypoints: list[list[float]]):
        with self._lock:
            if self._planning or self._state != 'idle':
                print('[MIT-DAEMON] Busy (planning or moving), ignoring new goal.', flush=True)
                return
            if self._current_hold_q is None:
                return
            start_q = list(self._current_hold_q)
            self._planning = True
            self._plan_error = None

        def worker():
            try:
                validated = [self._validate_pose(w) for w in waypoints]
                segs = []
                cur = start_q
                with tempfile.TemporaryDirectory(prefix='mit_daemon_') as tmp:
                    tmp_dir = Path(tmp)
                    for idx, goal_q in enumerate(validated):
                        seg = plan_segment(self.config, cur, goal_q,
                                           self.max_speed, self.max_accel, self.max_jerk,
                                           tmp_dir, idx)
                        segs.append(seg)
                        cur = goal_q
                with self._lock:
                    self._pending_plan = (segs, validated)
                    self._planning = False
                print(f'[MIT-DAEMON] Planned {len(validated)} waypoint(s), executing in full MIT...', flush=True)
            except Exception as exc:
                with self._lock:
                    self._plan_error = str(exc)
                    self._planning = False
                print(f'[MIT-DAEMON] Planning rejected: {exc}', flush=True)

        threading.Thread(target=worker, daemon=True).start()

    def _on_goal_msg(self, msg: JointState):
        if len(msg.position) == 6:
            self._start_async_plan([list(msg.position)])

    def _on_waypoints_msg(self, msg: String):
        try:
            wps = json.loads(msg.data)
            if isinstance(wps, list) and wps and isinstance(wps[0], list):
                self._start_async_plan(wps)
        except Exception as exc:
            print(f'[MIT-DAEMON] Invalid waypoints_json: {exc}', flush=True)

    def request_stop(self):
        self._stop_event.set()
        self.io.request_stop()

    def run(self):
        period = self.config['period_s']
        # 1. 读取当前实测位姿并计算重力前馈
        t0 = time.monotonic()
        start_q = None
        while time.monotonic() - t0 < 3.0 and not self._stop_event.is_set():
            self.io.spin(0.02)
            try:
                snap = self.io.snapshot()
            except RuntimeError:
                continue
            if snap['joint_age_s'] < 0.2:
                start_q = list(snap['q'])
                break
        if start_q is None:
            raise RuntimeError('Could not read initial /feedback/joint_states')

        hold_q = list(start_q)
        hold_ff = compute_gravity_ff(hold_q)
        with self._lock:
            self._current_hold_q = list(hold_q)

        run_cfg = dict(self.config, q_hold_rad=hold_q, ff_nm=hold_ff)
        guard = FeedbackGuard(run_cfg, motion=True)
        gate_closed = False
        last_q = list(hold_q)

        def close_gate():
            nonlocal gate_closed
            self.io.gate(False)
            gate_closed = True

        def emergency_movej_lock():
            """仅在异常或退出时强制切回 MoveJ 原地锁死机械臂，防止重力下坠。"""
            print(f'[MIT-DAEMON] Safe shutdown / fault -> locking in MoveJ at {[round(x, 4) for x in last_q]}', flush=True)
            try:
                self.io.hold_six_axis_goal(last_q, self.config, position_tolerance_rad=0.05)
            except Exception as exc:
                print(f'[MIT-DAEMON] MoveJ lock fallback failed ({exc}), calling io.hold()', flush=True)
                self.io.hold()

        sender = InterlockedSender(self.io.publish, close_gate, emergency_movej_lock)
        try:
            close_gate()
            self.io.start_publisher(dict(run_cfg, kp=list(self.config['kp']), kd=list(self.config['kd'])))
            self.io.gate(True)
            gate_closed = False
            print(f'[MIT-DAEMON] Active & holding in MIT at {[round(x, 4) for x in hold_q]} '
                  f'(max_speed={self.max_speed} rad/s). Waiting for /mit/goal_joint_state or /mit/waypoints_json...',
                  flush=True)

            first_tick = None
            next_tick = None
            drive_p_trim = [0.0] * 6
            segments = []
            waypoints = []
            seg_idx = 0
            ref_idx = 0
            settled_since = None
            settle_start_t = None
            zeros = [0.0] * 6

            while not self._stop_event.is_set() and not self.io.stop_requested():
                now = time.monotonic()
                if first_tick is None:
                    first_tick = now
                    next_tick = now
                else:
                    next_tick += period
                    wait = next_tick - now
                    if wait > 0.0:
                        self.io.spin(wait)
                    now = time.monotonic()

                self.io.spin(0.0)
                sample = self.io.snapshot()
                stamp = sample['joint_receive_s']

                # 检查后台规划器是否提交了新任务
                with self._lock:
                    if self._state == 'idle' and self._pending_plan is not None:
                        segments, waypoints = self._pending_plan
                        self._pending_plan = None
                        seg_idx = 0
                        ref_idx = 0
                        self._state = 'move'
                    state = self._state

                if state == 'idle':
                    q_ref = hold_q
                    dq_ref = zeros
                    ff_ref = hold_ff
                else:
                    seg = segments[seg_idx]
                    q_ref, _, dq_ref, ff_ref = seg[ref_idx]

                # 实时安全护栏检测（超差/超速/超力矩/断联自动抛异常触发 MoveJ 锁死）
                checked = guard.check(sample, now, elapsed=now - first_tick,
                                      reference=(q_ref, dq_ref), feedforward=ff_ref, observing=False)
                last_q = list(checked['q'])
                speeds_low = (max(map(abs, checked['motor_velocity_rad_s'])) <= 0.060
                              and max(map(abs, checked['estimated_velocity_rad_s'])) <= 0.015)

                if state == 'idle':
                    # 原地 MIT 保持：轻微积分微调消除重力静差，永不切 MoveJ
                    for j in range(6):
                        err_j = hold_q[j] - last_q[j]
                        if abs(err_j) > 0.0020:
                            drive_p_trim[j] = max(-0.02, min(0.02, drive_p_trim[j] + 2.0 * err_j * period))
                    torque = list(hold_ff)
                elif state == 'move':
                    for j in range(6):
                        drive_p_trim[j] *= 0.96
                    torque = [ff_ref[j] + self.kinetic[j] * math.tanh(dq_ref[j] / self.coulomb_eps)
                              for j in range(6)]
                    if ref_idx < len(segments[seg_idx]) - 1:
                        ref_idx += 1
                    else:
                        with self._lock:
                            self._state = 'settle'
                        settle_start_t = now
                        settled_since = None
                elif state == 'settle':
                    goal_q = waypoints[seg_idx]
                    for j in range(6):
                        err_j = goal_q[j] - last_q[j]
                        if abs(err_j) > 0.0020:
                            drive_p_trim[j] = max(-0.02, min(0.02, drive_p_trim[j] + 3.0 * err_j * period))
                    torque = [
                        ff_ref[j] + (0.0 if abs(goal_q[j] - last_q[j]) <= 0.002
                                     else math.copysign(0.3 * self.coulomb[j], goal_q[j] - last_q[j]))
                        for j in range(6)
                    ]
                    max_err = max(abs(a - b) for a, b in zip(last_q, goal_q))
                    ok = guard.mit_seen and speeds_low and max_err <= 0.003
                    settled_since = (stamp if settled_since is None else settled_since) if ok else None
                    if settled_since is not None and stamp - settled_since >= self.dwell_s:
                        errs = [round(g - a, 5) for g, a in zip(goal_q, last_q)]
                        print(f'[MIT-DAEMON] Waypoint {seg_idx + 1}/{len(waypoints)} settled: err={errs}', flush=True)
                        if seg_idx + 1 < len(segments):
                            seg_idx += 1
                            ref_idx = 0
                            with self._lock:
                                self._state = 'move'
                        else:
                            # 全部点位完成 -> 直接切回原地 MIT 保持（绝不切 MoveJ！）
                            hold_q = list(goal_q)
                            hold_ff = list(ff_ref)
                            with self._lock:
                                self._current_hold_q = list(hold_q)
                                self._state = 'idle'
                            print('[MIT-DAEMON] All waypoints done! Holding smoothly in MIT (zero MoveJ switch).',
                                  flush=True)
                    elif now - settle_start_t > 3.5 + self.dwell_s:
                        errs = [round(g - a, 5) for g, a in zip(goal_q, last_q)]
                        print(f'[MIT-DAEMON] Waypoint {seg_idx + 1} settle soft-timeout (err={errs}), '
                              f'holding in MIT.', flush=True)
                        hold_q = list(goal_q)
                        hold_ff = list(ff_ref)
                        with self._lock:
                            self._current_hold_q = list(hold_q)
                            self._state = 'idle'

                send_q = [qi + ti for qi, ti in zip(q_ref, drive_p_trim)]
                if not sender.send((send_q, dq_ref, torque)):
                    raise RuntimeError('MIT sender stopped')

        except Exception as exc:
            print(f'[MIT-DAEMON] SAFETY TRIGGERED: {type(exc).__name__}: {exc}', flush=True)
            raise
        finally:
            sender.request_stop()
            sender.finish_stop()


def main():
    parser = argparse.ArgumentParser(description='常驻混合 MIT 守护节点（全程 MIT，异常/退出时强制切 MoveJ 保护）')
    parser.add_argument('config', type=Path, help='混合 MIT 配置文件')
    parser.add_argument('--max-speed', type=float, default=0.85, help='最大关节速度 (rad/s)')
    parser.add_argument('--max-accel', type=float, default=0.85, help='最大关节加速度 (rad/s^2)')
    parser.add_argument('--max-jerk', type=float, default=3.5, help='最大关节加加速度 (rad/s^3)')
    parser.add_argument('--dwell-s', type=float, default=0.5, help='多点路径每点停稳时间 (s)')
    parser.add_argument('--coulomb-nm', nargs=6, type=float, default=[0.35, 0.60, 0.50, 0.07, 0.05, 0.09])
    parser.add_argument('--kinetic-nm', nargs=6, type=float, default=[0.25, 0.45, 0.40, 0.05, 0.03, 0.07])
    parser.add_argument('--confirm-real-hardware', action='store_true', required=True)
    args = parser.parse_args()

    config = validate_config(json.loads(args.config.read_text()), require_review=True)
    io = RosIO(active=True, require_single_mode=True)
    daemon = MitDaemon(io, config, max_speed=args.max_speed, max_accel=args.max_accel,
                       max_jerk=args.max_jerk, dwell_s=args.dwell_s,
                       coulomb=args.coulomb_nm, kinetic=args.kinetic_nm)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: daemon.request_stop())

    try:
        daemon.run()
    finally:
        io.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
