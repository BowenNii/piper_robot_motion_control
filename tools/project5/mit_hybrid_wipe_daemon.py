#!/usr/bin/env python3
"""Project 5 真机 200 Hz 无传感器笛卡尔空间混合力位控制守护节点。

无需六维力传感器！直接融合：
  - 进程内 Pinocchio 动力学 + GMO 广义动量外力观测（~9 μs/拍）
  - 悬停自动去皮（0.6 s 归零静态残差 < 0.15 N）
  - 5 阶段工业恒力贴面状态机：
      HOLD -> TARE (0.6s) -> SEARCH (-1.2 cm/s 轻触桌面) -> SETTLE (1.2s 建力)
           -> WIPE (XY 平滑画圆/往复擦拭 + Z 轴恒力导纳随形) -> RETRACT (抬起回悬停)
  - 6-DOF 阻尼最小二乘闭环逆运动学（DLS-CLIK）+ 混合 MIT 电机本地硬件 PD 闭环。

终端 2 启动：
  python3 tools/project5/mit_hybrid_wipe_daemon.py config/project3_toppra_mit.json \
    --confirm-real-hardware

终端 3 发送命令：
  # 恒力 5.0 N 贴面画圆擦拭（可中途在下方垫 1~1.5 cm 书本/海绵验证自动随形！）
  ros2 topic pub --once /mit/wipe_cmd std_msgs/msg/String "{data: 'circle:5.0'}"
  # 恒力 5.0 N 左右直线往复擦拭
  ros2 topic pub --once /mit/wipe_cmd std_msgs/msg/String "{data: 'line:5.0'}"
  # 立即安全抬起回悬停
  ros2 topic pub --once /mit/wipe_cmd std_msgs/msg/String "{data: 'retract'}"
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Dict, List, Optional

import numpy as np
from std_msgs.msg import String as RosString

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'tools' / 'ros2'))

from mit_hold_core import FeedbackGuard, validate_config
from mit_interlock import InterlockedSender
from mit_ros_io import RosIO
from tools.project4.momentum_observer import (
    GeneralizedMomentumObserver,
    GmoCalibration,
    PiperPinocchioForceModel,
    estimate_ee_force,
)
from tools.project5.hybrid_force_position import (
    DlsClikSolver,
    ZForceAdmittanceConfig,
    ZForceAdmittanceController,
    eval_xy_wipe_trajectory,
)


def load_gmo_calibration(path: Path) -> tuple[list[float], GmoCalibration]:
    d = json.loads(path.read_text())
    cal = GmoCalibration(
        scale=np.asarray(d['scale'], dtype=float),
        bias_nm=np.asarray(d['bias_nm'], dtype=float),
        coulomb_nm=np.asarray(d['coulomb_nm'], dtype=float),
        viscous_nm_s=np.asarray(d['viscous_nm_s'], dtype=float),
        collision_thresh_nm=np.asarray(d['collision_thresh_nm'], dtype=float),
        friction_eps=float(d.get('friction_eps', 0.03)),
    )
    return list(d.get('k_o', [16.0, 16.0, 16.0, 18.0, 18.0, 18.0])), cal


class HybridWipeDaemon:
    def __init__(
        self,
        io: RosIO,
        cfg: dict,
        gmo_k_o: list[float],
        gmo_cal: GmoCalibration,
        log_dir: Path,
        radius_m: float = 0.045,
        wipe_duration_s: float = 14.0,
        wipe_period_s: float = 7.0,
    ):
        self.io = io
        self.cfg = cfg
        self.gmo_cal = gmo_cal
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.radius_m = float(radius_m)
        self.wipe_duration_s = float(wipe_duration_s)
        self.wipe_period_s = float(wipe_period_s)

        self.pin_model = PiperPinocchioForceModel(joint_margin_rad=0.04)
        self.gmo = GeneralizedMomentumObserver(k_o=gmo_k_o, calibration=gmo_cal)
        self.clik = DlsClikSolver(
            kp_pos=8.0,
            kp_ori=5.0,
            damping=0.035,
            max_dq_rad_s=0.85,
            lower_limits=self.pin_model.safe_lower,
            upper_limits=self.pin_model.safe_upper,
        )

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._pending_cmd: Optional[str] = None
        self._sub_cmd = self.io.node.create_subscription(
            RosString, '/mit/wipe_cmd', self._on_cmd, 10
        )

        self.state = 'HOLD'
        self.wipe_mode = 'circle'
        self.f_des_n = 5.0
        self.phase_t = 0.0
        self.f_bias_xyz = np.zeros(3, dtype=float)
        self.f_xyz_filt = np.zeros(3, dtype=float)
        self._contact_ticks = 0
        self._tare_samples: List[np.ndarray] = []
        self.wipe_clock = 0.0
        self.q_cmd = np.zeros(6, dtype=float)
        self.dq_cmd = np.zeros(6, dtype=float)
        self.p_hover = np.zeros(3, dtype=float)
        self.R_lock = np.eye(3, dtype=float)
        self.xy_center = np.zeros(2, dtype=float)
        self.z_search = 0.15
        self.z_contact_init = 0.12
        self.z_retract_start = 0.12
        self.z_adm = ZForceAdmittanceController(z_init=0.15)
        self.trace: List[Dict] = []

        self.kp_hold = [float(v) for v in cfg['kp']]
        self.kd_hold = [float(v) for v in cfg['kd']]
        self.kinetic_ff = np.array([0.40, 0.55, 0.62, 0.07, 0.10, 0.08], dtype=float)

    def request_stop(self) -> None:
        self._stop_event.set()
        self.io.request_stop()

    def _on_cmd(self, msg: RosString) -> None:
        cmd = (msg.data or '').strip().lower()
        if not cmd:
            return
        with self._lock:
            self._pending_cmd = cmd
        print(f'[P5-WIPE] Command received: "{cmd}"', flush=True)

    def _fk_and_j6(self, q: np.ndarray):
        pin = self.pin_model.pin
        pin.forwardKinematics(self.pin_model.model, self.pin_model.data, q)
        pin.computeJointJacobians(self.pin_model.model, self.pin_model.data, q)
        pin.updateFramePlacements(self.pin_model.model, self.pin_model.data)
        oMf = self.pin_model.data.oMf[self.pin_model.ee_frame_id]
        J6 = pin.getFrameJacobian(
            self.pin_model.model,
            self.pin_model.data,
            self.pin_model.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        return oMf.translation.copy(), oMf.rotation.copy(), J6.copy()

    def _save_trace(self, tag: str) -> None:
        if len(self.trace) < 20:
            self.trace.clear()
            return
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        out = self.log_dir / f'p5_{tag}_{ts}.json'
        out.write_text(json.dumps({
            'tag': tag,
            'wipe_mode': self.wipe_mode,
            'f_des_n': self.f_des_n,
            'radius_m': self.radius_m,
            'frames': self.trace,
        }))
        print(f'[P5-WIPE] Saved {len(self.trace)} frames -> {out}', flush=True)
        self.trace.clear()

    def run(self) -> int:
        period = float(self.cfg['period_s'])

        # 1. 读取初始反馈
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

        self.q_cmd = np.asarray(start_q, dtype=float).copy()
        self.p_hover, self.R_lock, _ = self._fk_and_j6(self.q_cmd)
        hold_ff = self.pin_model.gravity(self.q_cmd).tolist()
        run_cfg = dict(self.cfg, q_hold_rad=list(start_q), ff_nm=hold_ff)
        guard = FeedbackGuard(run_cfg, motion=True)
        last_q = list(start_q)
        self.gmo.reset()

        def close_gate():
            self.io.gate(False)

        def emergency_movej_lock():
            print(f'[P5-WIPE] Safe shutdown / fault -> locking in MoveJ at {[round(x, 4) for x in last_q]}', flush=True)
            try:
                self.io.hold_six_axis_goal(last_q, self.cfg, position_tolerance_rad=0.05)
            except Exception as exc:
                print(f'[P5-WIPE] MoveJ lock fallback failed ({exc}), calling io.hold()', flush=True)
                self.io.hold()

        sender = InterlockedSender(self.io.publish, close_gate, emergency_movej_lock)

        try:
            close_gate()
            self.io.start_publisher(dict(run_cfg, kp=list(self.kp_hold), kd=list(self.kd_hold)))
            self.io.gate(True)

            print(
                f'[P5-WIPE] Active in HOLD at p=({self.p_hover[0]*100:.1f}, '
                f'{self.p_hover[1]*100:.1f}, {self.p_hover[2]*100:.1f}) cm. '
                f'Waiting for /mit/wipe_cmd (circle:5.0 | line:5.0 | retract)...',
                flush=True,
            )

            first_tick = None
            prev_tick = None
            last_print = 0.0

            while not self._stop_event.is_set():
                t_loop = time.monotonic()
                for _ in range(6):
                    self.io.spin(0.0)
                sample = self.io.snapshot()
                now = time.monotonic()
                if first_tick is None:
                    first_tick = now
                    prev_tick = now
                dt = float(np.clip(now - prev_tick, 0.002, 0.020))
                prev_tick = now

                q_act = np.asarray(sample['q'], dtype=float)
                dq_act = np.asarray(sample['motor_velocity_rad_s'], dtype=float)
                eff_act = np.asarray(sample['effort'], dtype=float)

                # 动力学与 GMO 外力观测（~9 μs）
                M, C_T_dq, g_act, J_pos = self.pin_model.dynamics_terms(q_act, dq_act)
                tau_ext = self.gmo.update(M, C_T_dq, g_act, dq_act, eff_act, dt)
                f_ee_raw = estimate_ee_force(J_pos, tau_ext, damping=0.03)
                f_xyz_cal = f_ee_raw - self.f_bias_xyz
                # 3D 轻量低通滤波（~12 Hz）：Z 轴控恒力，XY 水平切向力检测直角障碍物（书本侧面）触发自动爬升！
                self.f_xyz_filt = 0.72 * self.f_xyz_filt + 0.28 * f_xyz_cal
                f_z_cal = float(f_xyz_cal[2])
                f_z_filt = float(self.f_xyz_filt[2])
                f_xy_filt = float(np.hypot(self.f_xyz_filt[0], self.f_xyz_filt[1]))

                # 硬接触过载保护（>22 N 立即抬起）
                if self.state in ('SEARCH', 'SETTLE', 'WIPE') and f_z_cal > 22.0:
                    print(f'[P5-WIPE] SAFETY OVERFORCE F_z={f_z_cal:.1f} N > 22 N -> RETRACT!', flush=True)
                    p_cur, _, _ = self._fk_and_j6(self.q_cmd)
                    self.z_retract_start = float(p_cur[2])
                    self.state = 'RETRACT'
                    self.phase_t = 0.0

                # 处理外部模式命令
                cmd = None
                with self._lock:
                    if self._pending_cmd is not None:
                        cmd = self._pending_cmd
                        self._pending_cmd = None

                if cmd is not None:
                    if cmd.startswith('circle') or cmd.startswith('line'):
                        parts = cmd.split(':')
                        self.wipe_mode = parts[0]
                        self.f_des_n = float(parts[1]) if len(parts) > 1 else 5.0
                        self.f_des_n = float(np.clip(self.f_des_n, 2.0, 10.0))
                        self.p_hover, self.R_lock, _ = self._fk_and_j6(self.q_cmd)
                        self.xy_center = self.p_hover[:2].copy()
                        self._tare_samples = []
                        self.trace = []
                        self.state = 'TARE'
                        self.phase_t = 0.0
                    elif cmd == 'retract':
                        p_cur, _, _ = self._fk_and_j6(self.q_cmd)
                        self.z_retract_start = float(p_cur[2])
                        self.state = 'RETRACT'
                        self.phase_t = 0.0
                    elif cmd == 'hold':
                        self._save_trace(f'{self.wipe_mode}_abort')
                        self.state = 'HOLD'
                        self.dq_cmd = np.zeros(6)

                # 状态机执行
                self.phase_t += dt
                p_cur, R_cur, J6_cur = self._fk_and_j6(self.q_cmd)
                p_des = p_cur.copy()
                v_des = np.zeros(3, dtype=float)

                if self.state == 'HOLD':
                    self.dq_cmd = np.zeros(6)

                elif self.state == 'TARE':
                    self._tare_samples.append(f_ee_raw.copy())
                    self.dq_cmd = np.zeros(6)
                    if self.phase_t >= 0.6:
                        self.f_bias_xyz = np.mean(np.asarray(self._tare_samples), axis=0)
                        self.f_xyz_filt = np.zeros(3, dtype=float)
                        self._contact_ticks = 0
                        self.z_search = float(self.p_hover[2])
                        self.state = 'SEARCH'
                        self.phase_t = 0.0
                        print(
                            f'[P5-WIPE] 3D Tare done (bias=({self.f_bias_xyz[0]:+.2f}, '
                            f'{self.f_bias_xyz[1]:+.2f}, {self.f_bias_xyz[2]:+.2f}) N). '
                            f'Descending gently to touch surface (target F_z={self.f_des_n:.1f} N)...',
                            flush=True,
                        )

                elif self.state == 'SEARCH':
                    vz_search = -0.015
                    self.z_search += vz_search * dt
                    z_floor = max(0.05, float(self.p_hover[2] - 0.22))
                    if self.z_search <= z_floor:
                        print('[P5-WIPE] Reached search floor without contact -> RETRACT.', flush=True)
                        self.z_retract_start = self.z_search
                        self.state = 'RETRACT'
                        self.phase_t = 0.0
                    else:
                        p_des = np.array([self.xy_center[0], self.xy_center[1], self.z_search])
                        v_des = np.array([0.0, 0.0, vz_search])
                        self.q_cmd, self.dq_cmd = self.clik.step(
                            self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                        )
                        if f_z_filt >= 2.6:
                            self._contact_ticks += 1
                        else:
                            self._contact_ticks = 0
                        if self._contact_ticks >= 15:
                            self.z_contact_init = float(p_cur[2])
                            # 一阶近似纯阻尼导纳（M_z/D_z = 7.8 ms，d*dt/m = 0.64 显式欧拉绝对稳定，无积分滞后，硬桌面零弹跳！）
                            cfg_z = ZForceAdmittanceConfig(
                                f_des_n=self.f_des_n,
                                m_z=3.5,
                                d_z=450.0,
                                k_pf=1.0,
                                k_if=0.0,
                                deadband_n=0.50,
                                max_vz_m_s=0.035,
                                z_min_m=max(0.01, self.z_contact_init - 0.05),
                                z_max_m=min(0.35, self.p_hover[2] + 0.05),
                            )
                            self.z_adm = ZForceAdmittanceController(self.z_contact_init, cfg_z)
                            self.state = 'SETTLE'
                            self.phase_t = 0.0
                            print(
                                f'[P5-WIPE] Solid contact detected at z={self.z_contact_init*100:.2f} cm '
                                f'(F_z={f_z_filt:.2f} N) -> Engaging constant-force SETTLE!',
                                flush=True,
                            )

                elif self.state == 'SETTLE':
                    z_c, vz_c, _ = self.z_adm.step(f_z_filt, dt)
                    p_des = np.array([self.xy_center[0], self.xy_center[1], z_c])
                    v_des = np.array([0.0, 0.0, vz_c])
                    self.q_cmd, self.dq_cmd = self.clik.step(
                        self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                    )
                    if self.phase_t >= 1.5:
                        self.state = 'WIPE'
                        self.phase_t = 0.0
                        self.wipe_clock = 0.0
                        print(
                            f'[P5-WIPE] Force settled (F_z={f_z_filt:.2f} N) -> '
                            f'Starting {self.wipe_mode.upper()} wipe + 3D Step-Climbing ({self.wipe_duration_s:.0f}s)!',
                            flush=True,
                        )

                elif self.state == 'WIPE':
                    # 3D 切向碰壁自动爬阶梯耦合：
                    # 当水平移动撞到直角书本侧面（F_xy > 3.2 N）时，立刻放慢 XY 推进并主动抬升 Z，
                    # 直到翻过台阶高度（F_xy 回落）后再恢复正常平移并贴着书皮恒力擦拭！
                    f_xy_thresh = 3.2
                    if f_xy_filt > f_xy_thresh:
                        clock_scale = 0.12
                        vz_climb = float(min(0.038, 0.009 * (f_xy_filt - 2.6)))
                        self.z_adm.z_c = float(min(self.z_adm.cfg.z_max_m, self.z_adm.z_c + vz_climb * dt))
                        self.z_adm.vz_c = vz_climb
                        z_c, vz_c = self.z_adm.z_c, vz_climb
                    else:
                        clock_scale = 1.0
                        z_c, vz_c, _ = self.z_adm.step(f_z_filt, dt)

                    self.wipe_clock += dt * clock_scale
                    xy_des, vxy_des = eval_xy_wipe_trajectory(
                        self.wipe_clock,
                        self.xy_center,
                        mode=self.wipe_mode,
                        radius_m=self.radius_m,
                        period_s=self.wipe_period_s,
                        total_duration_s=self.wipe_duration_s,
                        ramp_s=1.5,
                    )
                    vxy_des = vxy_des * clock_scale
                    p_des = np.array([xy_des[0], xy_des[1], z_c])
                    v_des = np.array([vxy_des[0], vxy_des[1], vz_c])
                    self.q_cmd, self.dq_cmd = self.clik.step(
                        self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                    )
                    if self.wipe_clock >= self.wipe_duration_s or self.phase_t >= self.wipe_duration_s + 8.0:
                        self.z_retract_start = float(p_cur[2])
                        self.state = 'RETRACT'
                        self.phase_t = 0.0
                        print('[P5-WIPE] Wipe complete -> Smooth RETRACT to hover.', flush=True)

                elif self.state == 'RETRACT':
                    s = min(1.0, self.phase_t / 1.8)
                    alpha = 3.0 * s * s - 2.0 * s * s * s
                    dalpha = (6.0 * s - 6.0 * s * s) / 1.8 if s < 1.0 else 0.0
                    z_target = float(self.p_hover[2])
                    z_c = self.z_retract_start + alpha * (z_target - self.z_retract_start)
                    vz_c = dalpha * (z_target - self.z_retract_start)
                    p_des = np.array([self.xy_center[0], self.xy_center[1], z_c])
                    v_des = np.array([0.0, 0.0, vz_c])
                    self.q_cmd, self.dq_cmd = self.clik.step(
                        self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                    )
                    if s >= 1.0:
                        self._save_trace(f'wipe_{self.wipe_mode}')
                        self.state = 'HOLD'
                        self.dq_cmd = np.zeros(6)
                        print('[P5-WIPE] Back in safe HOLD.', flush=True)

                # 计算重力 + 粘滑摩擦前馈并严格钳位
                g_cmd = self.pin_model.gravity(self.q_cmd)
                tau_ff = g_cmd + self.kinetic_ff * np.tanh(self.dq_cmd / 0.01)
                ff_caps = self.cfg['ff_limit_nm']
                torque_cmd = [
                    float(max(-0.95 * cap, min(0.95 * cap, val)))
                    for val, cap in zip(tau_ff, ff_caps)
                ]

                q_ref_list = self.q_cmd.tolist()
                dq_ref_list = self.dq_cmd.tolist()
                checked = guard.check(
                    sample,
                    now,
                    elapsed=now - first_tick,
                    reference=(q_ref_list, dq_ref_list),
                    feedforward=torque_cmd,
                    observing=False,
                )
                last_q = list(checked['q'])

                if not sender.send((q_ref_list, dq_ref_list, torque_cmd)):
                    raise RuntimeError('MIT sender stopped')

                if self.state in ('SEARCH', 'SETTLE', 'WIPE', 'RETRACT'):
                    p_act, _, _ = self._fk_and_j6(q_act)
                    self.trace.append({
                        't_s': round(now - first_tick, 5),
                        'state': self.state,
                        'f_z_n': round(f_z_filt, 3),
                        'f_xy_n': round(f_xy_filt, 3),
                        'f_des_n': round(self.f_des_n, 3),
                        'p_des': [round(float(v), 5) for v in p_des],
                        'p_act': [round(float(v), 5) for v in p_act],
                        'q_act': [round(float(v), 5) for v in q_act],
                    })

                if now - last_print >= 0.35:
                    last_print = now
                    climb_tag = ' [CLIMB!]' if (self.state == 'WIPE' and f_xy_filt > 3.2) else ''
                    print(
                        f'[{self.state:7s}] p=({p_cur[0]*100:5.1f},{p_cur[1]*100:5.1f},{p_cur[2]*100:5.2f}) cm '
                        f'| F_z={f_z_filt:+5.2f} N | F_xy={f_xy_filt:4.2f} N{climb_tag}',
                        flush=True,
                    )

                sleep_s = period - (time.monotonic() - t_loop)
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

        except Exception as exc:
            print(f'[P5-WIPE] SAFETY/FAULT TRIGGERED: {type(exc).__name__}: {exc}', flush=True)
            self._save_trace(f'fault_{self.wipe_mode}')
            raise
        finally:
            self._save_trace(f'exit_{self.wipe_mode}')
            sender.request_stop()
            sender.finish_stop()
        return 0


def main() -> int:
    ap = argparse.ArgumentParser(description='Project 5: 200 Hz Sensorless Cartesian Hybrid Force-Position Daemon')
    ap.add_argument('config', type=Path)
    ap.add_argument('--gmo-cal', type=Path, default=REPO / 'config' / 'project4_gmo_calibration.json')
    ap.add_argument('--log-dir', type=Path, default=REPO / 'experiments' / 'project5' / 'live_logs')
    ap.add_argument('--radius-m', type=float, default=0.045)
    ap.add_argument('--wipe-duration-s', type=float, default=14.0)
    ap.add_argument('--confirm-real-hardware', action='store_true')
    args = ap.parse_args()

    if not args.confirm_real_hardware:
        raise SystemExit('Refusing to run on real hardware without --confirm-real-hardware')

    cfg = validate_config(json.loads(args.config.read_text()), require_review=True)
    gmo_k_o, gmo_cal = load_gmo_calibration(args.gmo_cal)

    io = RosIO(active=True, require_single_mode=True)
    daemon = HybridWipeDaemon(
        io,
        cfg,
        gmo_k_o,
        gmo_cal,
        log_dir=args.log_dir,
        radius_m=args.radius_m,
        wipe_duration_s=args.wipe_duration_s,
    )

    def _sig(_signum, _frame):
        daemon.request_stop()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        return daemon.run()
    finally:
        io.close()


if __name__ == '__main__':
    raise SystemExit(main())
