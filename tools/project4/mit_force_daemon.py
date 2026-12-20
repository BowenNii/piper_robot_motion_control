#!/usr/bin/env python3
"""Project 4 常驻无传感器力感知与柔顺控制守护节点（200 Hz 进程内 Pinocchio GMO）。

一套节点支持 4 种模式在线无抖动切换（通过 /mit/force_mode 话题）：
  1. hold                ：混合 MIT 原地保持 + 实时发布 GMO 外力矩/末端3D外力
  2. collision_demo      ：往复扫描运动 + 200 Hz 碰撞检测（手轻挡即毫秒级急停并柔顺退让）
  3. drag                ：重力+部分摩擦补偿零力拖动示教（kp=0 丝滑拖动，自动录制轨迹）
  4. playback            ：平滑回放刚才零力拖动录制的示教轨迹
  5. admittance[:soft|medium|stiff] ：柔顺导纳控制（手推丝滑让位，松手如弹簧优雅回弹）

安全护栏：
  - 全程 200 Hz FeedbackGuard 保护（URDF限位/超速/超力矩/断联）
  - 异常或 Ctrl+C 退出时自动切回 MoveJ 原地锁死防掉臂
  - 实时热路径零磁盘 I/O（模式切换/碰撞触发后后台线程异步落盘日志）
"""
import argparse
import json
import math
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from std_msgs.msg import Float64MultiArray, String

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools' / 'ros2'))

from mit_hold_core import FeedbackGuard, validate_config
from mit_interlock import InterlockedSender
from mit_ros_io import RosIO
from tools.project4.momentum_observer import (
    GeneralizedMomentumObserver,
    GmoCalibration,
    JointAdmittanceController,
    PiperPinocchioForceModel,
    estimate_ee_force,
)


def load_gmo_calibration(cal_path: Path) -> tuple[list[float], GmoCalibration]:
    d = json.loads(cal_path.read_text())
    cal = GmoCalibration(
        scale=np.asarray(d['scale'], dtype=float),
        bias_nm=np.asarray(d['bias_nm'], dtype=float),
        coulomb_nm=np.asarray(d['coulomb_nm'], dtype=float),
        viscous_nm_s=np.asarray(d['viscous_nm_s'], dtype=float),
        collision_thresh_nm=np.asarray(d['collision_thresh_nm'], dtype=float),
        friction_eps=float(d.get('friction_eps', 0.03)),
    )
    return list(d.get('k_o', [15.0, 15.0, 15.0, 18.0, 18.0, 18.0])), cal


class MitForceDaemon:
    """200 Hz 常驻力控/柔顺守护节点。"""

    def __init__(
        self,
        io: RosIO,
        config: dict,
        gmo_k_o: list[float],
        gmo_cal: GmoCalibration,
        log_dir: Path | None = None,
        collision_scale: float = 1.0,
    ):
        self.io = io
        self.config = config
        self.log_dir = log_dir
        self.collision_scale = float(collision_scale)

        self.robot = PiperPinocchioForceModel(joint_margin_rad=0.04)
        self.gmo = GeneralizedMomentumObserver(k_o=gmo_k_o, calibration=gmo_cal)
        self.cal = gmo_cal

        self.kp_hold = [float(x) for x in config['kp']]
        self.kd_hold = [float(x) for x in config['kd']]
        self.kp_drag = [0.0] * 6
        # 拖动模式轻阻尼防飞车，同时保持丝滑轻盈手感
        self.kd_drag = [0.25, 0.40, 0.40, 0.12, 0.10, 0.10]

        self._lock = threading.Lock()
        self._requested_mode = None
        self._stop_event = threading.Event()

        # 录制拖动示教点 [(t, q_6), ...]
        self._taught_points: list[tuple[float, list[float]]] = []

        self._sub_mode = io.node.create_subscription(
            String, '/mit/force_mode', self._on_mode_msg, 10
        )
        self._pub_ext_tau = io.node.create_publisher(Float64MultiArray, '/mit/external_torque', 10)
        self._pub_ext_force = io.node.create_publisher(Float64MultiArray, '/mit/external_force', 10)

    def _on_mode_msg(self, msg: String):
        cmd = (msg.data or '').strip().lower()
        if not cmd:
            return
        with self._lock:
            self._requested_mode = cmd
        print(f'[FORCE-DAEMON] Mode command received: "{cmd}"', flush=True)

    def request_stop(self):
        self._stop_event.set()
        self.io.request_stop()

    def _calibrated_gravity_ff(self, q: np.ndarray) -> list[float]:
        """计算与真机重力精确匹配的补偿前馈（含标定 scale 与微偏）。"""
        g_nom = self.robot.gravity(q)
        # 在纯力控拖动/导纳下用标定后的物理重力矩作为前馈，手松开原地悬停更稳
        tau_g = self.cal.scale * g_nom + self.cal.bias_nm
        return [float(x) for x in tau_g]

    def _build_playback_trajectory(self, period: float) -> list[tuple[list[float], list[float], list[float]]]:
        """把拖动示教录制的稀疏点拟合成 200 Hz 平滑样条并计算 RNEA 前馈。"""
        if len(self._taught_points) < 10:
            raise ValueError('Not enough recorded drag-teaching points (drag for >= 1s first)')
        ts = np.array([p[0] for p in self._taught_points], dtype=float)
        ts -= ts[0]
        qs = np.array([p[1] for p in self._taught_points], dtype=float)
        # 确保时间戳严格递增
        keep = np.concatenate([[True], np.diff(ts) > 1e-3])
        ts, qs = ts[keep], qs[keep]
        if len(ts) < 6 or ts[-1] < 0.4:
            raise ValueError('Recorded drag trajectory too short')

        sp = CubicSpline(ts, qs, axis=0, bc_type='clamped')
        dur = float(ts[-1])
        t_dense = np.arange(0.0, dur + 1e-9, period)
        q_d = np.clip(sp(t_dense), self.robot.safe_lower[None, :], self.robot.safe_upper[None, :])
        dq_d = np.clip(sp(t_dense, 1), -1.2, 1.2)
        ddq_d = np.clip(sp(t_dense, 2), -3.0, 3.0)
        dq_d[0] = 0.0
        dq_d[-1] = 0.0

        # 只存储 (q, dq, ddq)，耗时 < 1 ms，不阻塞 200 Hz 循环；RNEA 前馈在播放时按 9 μs/拍实时计算！
        return [(q_d[k].tolist(), dq_d[k].tolist(), ddq_d[k].tolist()) for k in range(len(t_dense))]

    def _save_trace_async(self, label: str, trace: list[dict]):
        if self.log_dir is None or not trace:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ts_tag = time.strftime('%Y%m%d_%H%M%S')
        out_path = self.log_dir / f'{label}_{ts_tag}.json'
        data_copy = list(trace)
        threading.Thread(
            target=lambda p=out_path, d=data_copy: p.write_text(json.dumps(d)),
            daemon=True,
        ).start()
        print(f'[FORCE-DAEMON] Saving {len(data_copy)} frames -> {out_path}', flush=True)

    def run(self):
        period = float(self.config['period_s'])

        # 1. 读取初始姿态
        t0 = time.monotonic()
        start_q = None
        last_snap_err = None
        while time.monotonic() - t0 < 4.0 and not self._stop_event.is_set():
            self.io.spin(0.02)
            try:
                snap = self.io.snapshot()
            except RuntimeError as exc:
                last_snap_err = str(exc)
                continue
            if snap['joint_age_s'] < 0.2:
                start_q = list(snap['q'])
                break
        if start_q is None:
            raise RuntimeError(f'Could not read initial /feedback/joint_states (last error: {last_snap_err})')

        hold_q = list(start_q)
        hold_ff = self.robot.gravity(np.asarray(hold_q)).tolist()
        run_cfg = dict(self.config, q_hold_rad=hold_q, ff_nm=hold_ff)
        guard = FeedbackGuard(run_cfg, motion=True)
        last_q = list(hold_q)

        def close_gate():
            self.io.gate(False)

        def emergency_movej_lock():
            print(f'[FORCE-DAEMON] Safe shutdown / fault -> locking in MoveJ at {[round(x, 4) for x in last_q]}', flush=True)
            try:
                self.io.hold_six_axis_goal(last_q, self.config, position_tolerance_rad=0.05)
            except Exception as exc:
                print(f'[FORCE-DAEMON] MoveJ lock fallback failed ({exc}), calling io.hold()', flush=True)
                self.io.hold()

        sender = InterlockedSender(self.io.publish, close_gate, emergency_movej_lock)
        admittance = JointAdmittanceController(
            hold_q,
            lower_limits=self.robot.safe_lower,
            upper_limits=self.robot.safe_upper,
        )

        try:
            close_gate()
            self.io.start_publisher(dict(run_cfg, kp=list(self.kp_hold), kd=list(self.kd_hold)))
            self.io.gate(True)

            print(
                f'[FORCE-DAEMON] Ready in HOLD at {[round(x, 4) for x in hold_q]}. '
                f'Publish /mit/force_mode: "hold" | "weigh" | "collision_demo" | "drag" | "playback" | '
                f'"admittance:soft" | "admittance:medium" | "admittance:stiff"',
                flush=True,
            )

            mode = 'hold'
            mode_t0 = time.monotonic()
            first_tick = None
            next_tick = None
            last_print_t = 0.0
            last_drag_rec_t = 0.0
            collision_streak = 0
            sweep_center_q = list(hold_q)
            playback_traj = []
            playback_idx = 0
            drive_p_trim = [0.0] * 6
            active_trace: list[dict] = []
            zeros = [0.0] * 6
            prev_stamp = None
            kp_cur = list(self.kp_hold)
            kd_cur = list(self.kd_hold)
            tare_samples: list[float] = []
            tare_fz = None
            filt_mass_g = 0.0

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

                self.io.spin(0.0)
                sample = self.io.snapshot()
                now = time.monotonic()
                dt_gmo = period if prev_stamp is None else float(np.clip(sample['joint_receive_s'] - prev_stamp, 0.001, 0.02))
                prev_stamp = sample['joint_receive_s']

                # 读取外部模式切换请求
                req_cmd = None
                with self._lock:
                    if self._requested_mode is not None:
                        req_cmd = self._requested_mode
                        self._requested_mode = None

                if req_cmd is not None:
                    # 切模式前先异步落盘上一段日志
                    if active_trace:
                        self._save_trace_async(f'p4_{mode}', active_trace)
                        active_trace = []

                    if req_cmd == 'hold':
                        mode = 'hold'
                        hold_q = list(last_q)
                        drive_p_trim = [0.0] * 6
                        self.gmo.reset()
                    elif req_cmd == 'weigh':
                        mode = 'weigh'
                        hold_q = list(last_q)
                        drive_p_trim = [0.0] * 6
                        tare_samples = []
                        tare_fz = None
                        filt_mass_g = 0.0
                        self.gmo.reset()
                        print('[WEIGH] Auto-taring for 1.2s... Keep gripper EMPTY!', flush=True)
                    elif req_cmd == 'collision_demo':
                        mode = 'collision_demo'
                        sweep_center_q = list(last_q)
                        collision_streak = 0
                        drive_p_trim = [0.0] * 6
                        self.gmo.reset()
                    elif req_cmd == 'drag':
                        mode = 'drag'
                        self._taught_points = []
                        last_drag_rec_t = 0.0
                        drive_p_trim = [0.0] * 6
                        self.gmo.reset()
                        print('[FORCE-DAEMON] DRAG TEACHING ACTIVE! Grab arm gently and move it freely.', flush=True)
                    elif req_cmd == 'playback':
                        try:
                            playback_traj = self._build_playback_trajectory(period)
                            # 若当前不在示教起点，先平滑插值 1.5s 移回起点
                            q_start_pb = playback_traj[0][0]
                            if max(abs(a - b) for a, b in zip(last_q, q_start_pb)) > 0.02:
                                n_app = int(1.8 / period)
                                app = []
                                for k in range(n_app):
                                    s = k / max(1, n_app - 1)
                                    alpha = 3 * s * s - 2 * s * s * s
                                    dalpha = (6 * s - 6 * s * s) / 1.8
                                    qk = [a + alpha * (b - a) for a, b in zip(last_q, q_start_pb)]
                                    dqk = [dalpha * (b - a) for a, b in zip(last_q, q_start_pb)]
                                    app.append((qk, dqk, [0.0] * 6))
                                playback_traj = app + playback_traj
                            playback_idx = 0
                            mode = 'playback'
                            drive_p_trim = [0.0] * 6
                            self.gmo.reset()
                            for _ in range(6):
                                self.io.spin(0.002)
                            sample = self.io.snapshot()
                            now = time.monotonic()
                            next_tick = now
                            print(f'[FORCE-DAEMON] PLAYBACK started ({len(playback_traj)} frames).', flush=True)
                        except Exception as exc:
                            print(f'[FORCE-DAEMON] Playback rejected: {exc}', flush=True)
                    elif req_cmd.startswith('admittance'):
                        prof = req_cmd.split(':', 1)[1] if ':' in req_cmd else 'medium'
                        try:
                            admittance.set_stiffness_profile(prof)
                            admittance.reset(last_q)
                            mode = 'admittance'
                            drive_p_trim = [0.0] * 6
                            self.gmo.reset()
                            print(f'[FORCE-DAEMON] ADMITTANCE ({prof}) ACTIVE! Push arm and release to watch spring rebound.', flush=True)
                        except ValueError as exc:
                            print(f'[FORCE-DAEMON] {exc}', flush=True)
                    else:
                        print(f'[FORCE-DAEMON] Unknown mode: {req_cmd}', flush=True)
                    mode_t0 = now

                # 实时 200 Hz Pinocchio GMO 计算（~9 μs）
                q_act = np.asarray(sample['q'], dtype=float)
                dq_act = np.asarray(sample['motor_velocity_rad_s'], dtype=float)
                eff_act = np.asarray(sample['effort'], dtype=float)
                M, C_T_dq, g_nom, Jp = self.robot.dynamics_terms(q_act, dq_act)
                tau_ext = self.gmo.update(M, C_T_dq, g_nom, dq_act, eff_act, dt_gmo)
                f_ee = estimate_ee_force(Jp, tau_ext, damping=0.035)
                f_norm = float(np.linalg.norm(f_ee))

                # 依据当前模式计算 (kp_target, kd_target, q_ref, dq_ref, torque_cmd)
                elapsed_mode = now - mode_t0
                if mode in ('hold', 'weigh'):
                    kp_tgt, kd_tgt = self.kp_hold, self.kd_hold
                    q_ref = hold_q
                    dq_ref = zeros
                    for j in range(6):
                        err_j = hold_q[j] - float(q_act[j])
                        if abs(err_j) > 0.0020:
                            drive_p_trim[j] = max(-0.02, min(0.02, drive_p_trim[j] + 2.0 * err_j * period))
                    torque_cmd = self.robot.gravity(np.asarray(hold_q)).tolist()
                    guard_ref = (q_ref, dq_ref)
                    if mode == 'weigh':
                        if elapsed_mode < 1.2:
                            if elapsed_mode > 0.25:
                                tare_samples.append(float(f_ee[2]))
                        elif tare_fz is None:
                            tare_fz = float(np.mean(tare_samples)) if tare_samples else float(f_ee[2])
                            print(f'[WEIGH] Tare DONE (Fz0={tare_fz:+.2f} N)! Hang payload on gripper now!', flush=True)
                        else:
                            raw_mass_g = max(0.0, -(float(f_ee[2]) - tare_fz) / 9.81 * 1000.0)
                            filt_mass_g = 0.85 * filt_mass_g + 0.15 * raw_mass_g

                elif mode == 'collision_demo':
                    kp_tgt, kd_tgt = self.kp_hold, self.kd_hold
                    # 温和往复正弦摆动（J1 ±0.45 rad, J2 ±0.12 rad，周期 ~6s，方便安全手挡演示）
                    omega = 1.05
                    amp = [0.45, 0.12, -0.10, 0.0, 0.0, 0.0]
                    # 前 1.0s 缓启动窗
                    ramp = min(1.0, elapsed_mode / 1.0)
                    q_ref = [
                        float(np.clip(sweep_center_q[j] + ramp * amp[j] * math.sin(omega * elapsed_mode),
                                      self.robot.safe_lower[j], self.robot.safe_upper[j]))
                        for j in range(6)
                    ]
                    dq_ref = [ramp * amp[j] * omega * math.cos(omega * elapsed_mode) for j in range(6)]
                    ff_nom = self.robot.pin.rnea(
                        self.robot.model, self.robot.data,
                        np.asarray(q_ref), np.asarray(dq_ref), np.zeros(6)
                    ).copy()
                    torque_cmd = [
                        float(ff_nom[j] + 0.35 * self.cal.coulomb_nm[j] * math.tanh(dq_ref[j] / 0.02))
                        for j in range(6)
                    ]
                    guard_ref = (q_ref, dq_ref)

                    # 200 Hz 碰撞检测（起步 0.35s 后激活，连续 3 帧超阈触发，避免单帧毛刺）
                    if elapsed_mode > 0.35:
                        hit, hit_j, hit_ratio = self.gmo.check_collision(tau_ext, scale_factor=self.collision_scale)
                        collision_streak = collision_streak + 1 if hit else 0
                        if collision_streak >= 3:
                            print(
                                f'[COLLISION DETECTED!] J{hit_j} |r|={abs(tau_ext[hit_j-1]):.2f} Nm '
                                f'(ratio={hit_ratio:.2f}x), |F_ee|={f_norm:.1f} N -> Compliant Back-Off & HOLD!',
                                flush=True,
                            )
                            # 直接锁定在当前实测角（零位置阶跃、零急停响声、不触发力矩尖峰！）
                            hold_q = np.clip(q_act, self.robot.safe_lower, self.robot.safe_upper).tolist()
                            # 记录碰撞事件后立刻切回 hold
                            active_trace.append({
                                't_s': round(elapsed_mode, 4), 'mode': 'COLLISION_TRIGGERED',
                                'hit_joint': hit_j, 'tau_ext': tau_ext.round(4).tolist(),
                                'f_ee': f_ee.round(3).tolist(), 'q_actual': q_act.round(5).tolist(),
                            })
                            self._save_trace_async('p4_collision_event', active_trace)
                            active_trace = []
                            mode = 'hold'
                            drive_p_trim = [0.0] * 6
                            q_ref = hold_q
                            dq_ref = zeros
                            torque_cmd = self.robot.gravity(np.asarray(hold_q)).tolist()
                            guard_ref = (q_ref, dq_ref)

                elif mode == 'drag':
                    kp_tgt, kd_tgt = self.kp_drag, self.kd_drag
                    # 拖动模式：目标跟踪当前实测角（kp=0），前馈 = 标定重力 + 50% 动摩擦助力
                    # 留 50% 被动静摩擦让机械臂松手后稳稳停在任意位置不飘走！
                    q_ref = q_act.tolist()
                    dq_ref = zeros
                    tau_g = self._calibrated_gravity_ff(q_act)
                    # 提升动摩擦助力至 72% 让拖动手感轻盈一倍，保留 28% 静摩擦确保松手稳稳悬停
                    assist = 0.72 * self.cal.coulomb_nm * np.tanh(dq_act / 0.04)
                    # 工业级虚拟关节软限位墙：离 URDF 限位 < 0.12 rad 时自动产生柔和回推力，防手拖超限！
                    wall_margin = 0.12
                    wall_k = np.array([12.0, 15.0, 15.0, 6.0, 6.0, 5.0])
                    wall_tau = np.zeros(6, dtype=float)
                    for j in range(6):
                        lo_w = self.robot.lower[j] + wall_margin
                        hi_w = self.robot.upper[j] - wall_margin
                        if q_act[j] < lo_w:
                            wall_tau[j] = wall_k[j] * (lo_w - q_act[j])
                        elif q_act[j] > hi_w:
                            wall_tau[j] = wall_k[j] * (hi_w - q_act[j])
                    torque_cmd = [float(tau_g[j] + assist[j] + wall_tau[j]) for j in range(6)]
                    guard_ref = (q_ref, zeros)

                    # 以 20 Hz 录制拖动示教轨迹
                    if now - last_drag_rec_t >= 0.05:
                        self._taught_points.append((elapsed_mode, q_act.tolist()))
                        last_drag_rec_t = now

                elif mode == 'playback':
                    kp_tgt, kd_tgt = self.kp_hold, self.kd_hold
                    q_ref, dq_ref, ddq_ref = playback_traj[playback_idx]
                    ff_pb = self.robot.pin.rnea(
                        self.robot.model, self.robot.data,
                        np.asarray(q_ref), np.asarray(dq_ref), np.asarray(ddq_ref),
                    ).copy()
                    torque_cmd = [
                        float(ff_pb[j] + 0.35 * self.cal.coulomb_nm[j] * math.tanh(dq_ref[j] / 0.02))
                        for j in range(6)
                    ]
                    guard_ref = (q_ref, dq_ref)
                    if playback_idx < len(playback_traj) - 1:
                        playback_idx += 1
                    else:
                        print('[FORCE-DAEMON] Playback completed -> Holding smoothly in MIT.', flush=True)
                        hold_q = list(q_ref)
                        mode = 'hold'
                        self._save_trace_async('p4_playback', active_trace)
                        active_trace = []

                elif mode == 'admittance':
                    kp_tgt, kd_tgt = self.kp_hold, self.kd_hold
                    # 虚拟弹簧-阻尼-质量导纳方程：外力推偏 -> 平滑让位；松手 -> 弹回 q_eq！
                    q_c, dq_c = admittance.step(tau_ext, period)
                    q_ref = q_c.tolist()
                    dq_ref = dq_c.tolist()
                    torque_cmd = self.robot.gravity(q_c).tolist()
                    guard_ref = (q_ref, dq_ref)

                # 最终力矩前馈严格钳位在配置 ff_limit_nm 的 95% 以内，防止拖动/导纳时触碰前馈限幅
                ff_caps = self.config['ff_limit_nm']
                torque_cmd = [float(max(-0.95 * cap, min(0.95 * cap, val)))
                              for val, cap in zip(torque_cmd, ff_caps)]

                # 安全护栏每 5 ms 必检
                checked = guard.check(sample, now, elapsed=now - first_tick,
                                      reference=guard_ref, feedforward=torque_cmd, observing=False)
                last_q = list(checked['q'])

                # 平滑过渡 kp/kd（~0.15s 渐变，防止切入/切出 drag 时力矩阶跃！）
                blend = 0.08
                kp_cur = [kp_cur[j] + blend * (kp_tgt[j] - kp_cur[j]) for j in range(6)]
                kd_cur = [kd_cur[j] + blend * (kd_tgt[j] - kd_cur[j]) for j in range(6)]
                self.io.message.kp = kp_cur
                self.io.message.kd = kd_cur

                send_q = [qi + ti for qi, ti in zip(q_ref, drive_p_trim)]
                if not sender.send((send_q, dq_ref, torque_cmd)):
                    raise RuntimeError('MIT sender stopped')

                # 20 Hz 发布实时外力矩/外力话题 + 2 Hz 终端状态输出
                if now - last_print_t >= 0.5:
                    last_print_t = now
                    msg_t = Float64MultiArray(data=[float(x) for x in tau_ext])
                    msg_f = Float64MultiArray(data=[float(f_ee[0]), float(f_ee[1]), float(f_ee[2]), f_norm])
                    self._pub_ext_tau.publish(msg_t)
                    self._pub_ext_force.publish(msg_f)
                    if mode == 'weigh' and tare_fz is not None:
                        delta_fz = float(f_ee[2]) - tare_fz
                        print(
                            f'[WEIGH         ] Delta_Fz={delta_fz:+.2f} N  ==>  Estimated Payload = {filt_mass_g:6.1f} g',
                            flush=True,
                        )
                    else:
                        print(
                            f'[{mode.upper():14s}] tau_ext={[round(x, 2) for x in tau_ext[:3]]} Nm | '
                            f'F_ee=({f_ee[0]:+.1f}, {f_ee[1]:+.1f}, {f_ee[2]:+.1f}) N (|F|={f_norm:.1f}N)',
                            flush=True,
                        )

                if self.log_dir is not None and mode != 'hold':
                    active_trace.append({
                        't_s': round(elapsed_mode, 4),
                        'mode': mode,
                        'q_ref': [round(x, 5) for x in q_ref],
                        'q_actual': [round(x, 5) for x in q_act],
                        'dq_actual': [round(x, 4) for x in dq_act],
                        'effort_actual': [round(x, 4) for x in eff_act],
                        'tau_ext': [round(x, 4) for x in tau_ext],
                        'f_ee': [round(x, 3) for x in f_ee],
                    })

        except Exception as exc:
            print(f'[FORCE-DAEMON] SAFETY TRIGGERED: {type(exc).__name__}: {exc}', flush=True)
            raise
        finally:
            if active_trace:
                self._save_trace_async(f'p4_{mode}_exit', active_trace)
            sender.request_stop()
            sender.finish_stop()


def main() -> int:
    parser = argparse.ArgumentParser(description='Project 4 常驻无传感器力感知与柔顺控制守护节点')
    parser.add_argument('config', type=Path, help='混合 MIT 配置文件 (config/project3_toppra_mit.json)')
    parser.add_argument('--gmo-cal', type=Path, default=ROOT / 'config/project4_gmo_calibration.json')
    parser.add_argument('--collision-scale', type=float, default=1.0, help='碰撞阈值缩放系数（<1更灵敏，>1更保守）')
    parser.add_argument('--log-dir', type=Path, default=ROOT / 'experiments/project4/live_logs')
    parser.add_argument('--confirm-real-hardware', action='store_true', required=True)
    args = parser.parse_args()

    config = validate_config(json.loads(args.config.read_text()), require_review=True)
    k_o, cal = load_gmo_calibration(args.gmo_cal)
    io = RosIO(active=True, require_single_mode=True)
    daemon = MitForceDaemon(io, config, k_o, cal, log_dir=args.log_dir,
                            collision_scale=args.collision_scale)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, frame: daemon.request_stop())

    try:
        daemon.run()
    finally:
        io.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
