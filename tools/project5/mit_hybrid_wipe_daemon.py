#!/usr/bin/env python3
"""Project 5 真机 200 Hz 无传感器笛卡尔空间混合力位控制守护节点。

无需六维力传感器！直接融合：
  - 进程内 Pinocchio 动力学 + GMO 广义动量外力观测（~9 μs/拍）
  - 悬停自动去皮（0.6 s 归零静态残差 < 0.15 N）
  - 5 阶段工业恒力贴面状态机：
      HOLD -> TARE (0.6s) -> SEARCH (-1.2 cm/s 轻触桌面) -> SETTLE (1.0s 建力)
           -> WIPE (XY 平滑画圆/往复擦拭 + Z 轴恒力导纳随形) -> RETRACT (抬起回悬停)
  - 6-DOF 阻尼最小二乘闭环逆运动学（DLS-CLIK）+ 混合 MIT 电机本地硬件 PD 闭环。

终端 2 启动：
  python3 tools/project5/mit_hybrid_wipe_daemon.py config/project3_toppra_mit.json \
    --confirm-real-hardware

终端 3 发送命令：
  # 恒力 5.0 N 贴面画圆擦拭（可中途在下方垫 1~2 cm 书本/海绵验证自动随形！）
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
import time
from typing import Dict, List, Optional

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'tools' / 'ros2'))

from mit_hold_core import MitGuard, load_config, validate_config
from mit_ros_io import MitRosIO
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


def load_gmo_calibration(path: Path) -> GmoCalibration:
    d = json.loads(path.read_text())
    return GmoCalibration(
        scale=np.asarray(d['scale'], dtype=float),
        bias_nm=np.asarray(d['bias_nm'], dtype=float),
        coulomb_nm=np.asarray(d['coulomb_nm'], dtype=float),
        viscous_nm_s=np.asarray(d['viscous_nm_s'], dtype=float),
        collision_thresh_nm=np.asarray(d['collision_thresh_nm'], dtype=float),
        friction_eps=float(d.get('friction_eps', 0.03)),
    )


class HybridWipeDaemon:
    def __init__(
        self,
        cfg: dict,
        gmo_cal: GmoCalibration,
        log_dir: Path,
        radius_m: float = 0.045,
        wipe_duration_s: float = 14.0,
        wipe_period_s: float = 7.0,
    ):
        self.cfg = cfg
        self.gmo_cal = gmo_cal
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.radius_m = float(radius_m)
        self.wipe_duration_s = float(wipe_duration_s)
        self.wipe_period_s = float(wipe_period_s)

        self.pin_model = PiperPinocchioForceModel(joint_margin_rad=0.04)
        self.gmo = GeneralizedMomentumObserver(
            k_o=(16.0, 16.0, 16.0, 18.0, 18.0, 18.0),
            calibration=gmo_cal,
        )
        self.clik = DlsClikSolver(
            kp_pos=8.0,
            kp_ori=5.0,
            damping=0.035,
            max_dq_rad_s=0.85,
            lower_limits=self.pin_model.safe_lower,
            upper_limits=self.pin_model.safe_upper,
        )

        self.io = MitRosIO(cfg)
        self._stop = False
        self._pending_cmd: Optional[str] = None

        from std_msgs.msg import String as RosString

        self._sub_cmd = self.io.node.create_subscription(
            RosString, '/mit/wipe_cmd', self._on_cmd, 10
        )

        # 状态机变量
        self.state = 'HOLD'
        self.wipe_mode = 'circle'
        self.f_des_n = 5.0
        self.phase_t = 0.0
        self.f_bias_z = 0.0
        self._tare_samples: List[float] = []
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

        # MIT 增益（位置偏刚性 + 适度阻尼，保证导纳外环柔顺、内环不漂移）
        self.kp = [float(v) for v in cfg['mit']['kp']]
        self.kd = [float(v) for v in cfg['mit']['kd']]
        self.kinetic_ff = np.array([0.40, 0.55, 0.62, 0.07, 0.10, 0.08], dtype=float)

    def _on_cmd(self, msg) -> None:
        self._pending_cmd = str(msg.data).strip().lower()

    def _fk_and_j6(self, q: np.ndarray):
        """基于当前 q 计算末端位置 p(3,), 姿态 R(3,3) 与 6x6 雅可比。"""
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
        def _sig(_signum, _frame):
            self._stop = True

        signal.signal(signal.SIGINT, _sig)
        signal.signal(signal.SIGTERM, _sig)

        # 读取初始反馈
        sample = None
        last_err = None
        for _ in range(150):
            self.io.spin(0.02)
            try:
                sample = self.io.snapshot()
                break
            except Exception as e:
                last_err = e
        if sample is None:
            raise RuntimeError(f'Could not read initial /feedback/joint_states: {last_err}')

        guard = MitGuard(self.cfg, sample['joint']['position'], sample['status']['code'])
        self.q_cmd = np.asarray(sample['joint']['position'], dtype=float).copy()
        self.p_hover, self.R_lock, _ = self._fk_and_j6(self.q_cmd)
        self.gmo.reset()

        print(
            f'[P5-WIPE] Active in HOLD at p=({self.p_hover[0]*100:.1f}, '
            f'{self.p_hover[1]*100:.1f}, {self.p_hover[2]*100:.1f}) cm. '
            f'Waiting for /mit/wipe_cmd (circle:5.0 | line:5.0 | retract)...',
            flush=True,
        )

        dt_nom = 0.005
        first_tick = time.monotonic()
        prev_tick = first_tick
        last_print = first_tick
        last_q = self.q_cmd.copy()

        try:
            while not self._stop:
                t_start = time.monotonic()
                for _ in range(6):
                    self.io.spin(0.0)
                sample = self.io.snapshot()
                now = time.monotonic()
                dt = float(np.clip(now - prev_tick, 0.002, 0.020))
                prev_tick = now

                q_act = np.asarray(sample['joint']['position'], dtype=float)
                dq_act = np.asarray(sample['joint']['velocity'], dtype=float)
                eff_act = np.asarray(sample['joint']['effort'], dtype=float)
                last_q = q_act.copy()

                # 动力学与 GMO 外力观测（~9 μs）
                M, C_T_dq, g_act, J_pos = self.pin_model.dynamics_terms(q_act, dq_act)
                tau_ext = self.gmo.update(M, C_T_dq, g_act, dq_act, eff_act, dt)
                f_ee_raw = estimate_ee_force(J_pos, tau_ext, damping=0.03)
                f_z_cal = float(f_ee_raw[2] - self.f_bias_z)

                # 硬接触过载保护（>22 N 立即抬起停机）
                if self.state in ('SEARCH', 'SETTLE', 'WIPE') and f_z_cal > 22.0:
                    print(f'[P5-WIPE] SAFETY OVERFORCE F_z={f_z_cal:.1f} N > 22 N -> RETRACT!', flush=True)
                    p_cur, _, _ = self._fk_and_j6(self.q_cmd)
                    self.z_retract_start = float(p_cur[2])
                    self.state = 'RETRACT'
                    self.phase_t = 0.0

                # 处理外部模式命令
                if self._pending_cmd is not None:
                    cmd = self._pending_cmd
                    self._pending_cmd = None
                    print(f'[P5-WIPE] Command received: "{cmd}"', flush=True)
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
                    # 悬停 0.6s 自动去皮，归零 Z 轴外力残差
                    self._tare_samples.append(float(f_ee_raw[2]))
                    self.dq_cmd = np.zeros(6)
                    if self.phase_t >= 0.6:
                        self.f_bias_z = float(np.mean(self._tare_samples))
                        self.z_search = float(self.p_hover[2])
                        self.state = 'SEARCH'
                        self.phase_t = 0.0
                        print(
                            f'[P5-WIPE] Tare done (bias_z={self.f_bias_z:+.2f} N). '
                            f'Descending gently to touch surface (target F_z={self.f_des_n:.1f} N)...',
                            flush=True,
                        )

                elif self.state == 'SEARCH':
                    # 以 -1.2 cm/s 极轻缓下降直到轻触桌面（F_z >= 2.0 N）
                    vz_search = -0.012
                    self.z_search += vz_search * dt
                    z_floor = float(self.p_hover[2] - 0.14)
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
                        if f_z_cal >= 2.0:
                            self.z_contact_init = float(p_cur[2])
                            cfg_z = ZForceAdmittanceConfig(
                                f_des_n=self.f_des_n,
                                z_min_m=max(0.01, self.z_contact_init - 0.035),
                                z_max_m=min(0.35, self.p_hover[2] + 0.03),
                            )
                            self.z_adm = ZForceAdmittanceController(self.z_contact_init, cfg_z)
                            self.state = 'SETTLE'
                            self.phase_t = 0.0
                            print(
                                f'[P5-WIPE] Contact detected at z={self.z_contact_init*100:.2f} cm '
                                f'(F_z={f_z_cal:.2f} N) -> Engaging constant-force SETTLE!',
                                flush=True,
                            )

                elif self.state == 'SETTLE':
                    z_c, vz_c, _ = self.z_adm.step(f_z_cal, dt)
                    p_des = np.array([self.xy_center[0], self.xy_center[1], z_c])
                    v_des = np.array([0.0, 0.0, vz_c])
                    self.q_cmd, self.dq_cmd = self.clik.step(
                        self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                    )
                    if self.phase_t >= 1.2:
                        self.state = 'WIPE'
                        self.phase_t = 0.0
                        print(
                            f'[P5-WIPE] Force settled (F_z={f_z_cal:.2f} N) -> '
                            f'Starting {self.wipe_mode.upper()} wipe ({self.wipe_duration_s:.0f}s)!',
                            flush=True,
                        )

                elif self.state == 'WIPE':
                    xy_des, vxy_des = eval_xy_wipe_trajectory(
                        self.phase_t,
                        self.xy_center,
                        mode=self.wipe_mode,
                        radius_m=self.radius_m,
                        period_s=self.wipe_period_s,
                        total_duration_s=self.wipe_duration_s,
                        ramp_s=1.5,
                    )
                    z_c, vz_c, _ = self.z_adm.step(f_z_cal, dt)
                    p_des = np.array([xy_des[0], xy_des[1], z_c])
                    v_des = np.array([vxy_des[0], vxy_des[1], vz_c])
                    self.q_cmd, self.dq_cmd = self.clik.step(
                        self.q_cmd, p_cur, R_cur, J6_cur, p_des, self.R_lock, v_des, None, dt
                    )
                    if self.phase_t >= self.wipe_duration_s:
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

                # 计算重力 + 粘滑摩擦前馈并下发 200 Hz MIT 指令
                g_cmd = self.pin_model.gravity(self.q_cmd)
                tau_ff = g_cmd + self.kinetic_ff * np.tanh(self.dq_cmd / 0.01)

                # 安全护栏检查（放宽启动包络以支持笛卡尔大范围擦拭，保留速度/力矩/限位护栏）
                guard.check(
                    sample,
                    now,
                    elapsed=now - first_tick,
                    check_envelope=False,
                    target_positions=self.q_cmd.tolist(),
                )
                self.io.send_mit(
                    self.q_cmd.tolist(),
                    self.dq_cmd.tolist(),
                    self.kp,
                    self.kd,
                    tau_ff.tolist(),
                )

                # 记录遥测（仅在任务激活阶段）
                if self.state in ('SEARCH', 'SETTLE', 'WIPE', 'RETRACT'):
                    p_act, _, _ = self._fk_and_j6(q_act)
                    self.trace.append({
                        't_s': round(now - first_tick, 5),
                        'state': self.state,
                        'f_z_n': round(f_z_cal, 3),
                        'f_des_n': round(self.f_des_n, 3),
                        'p_des': [round(float(v), 5) for v in p_des],
                        'p_act': [round(float(v), 5) for v in p_act],
                        'q_act': [round(float(v), 5) for v in q_act],
                    })

                if now - last_print >= 0.25:
                    last_print = now
                    print(
                        f'[{self.state:7s}] p=({p_cur[0]*100:5.1f},{p_cur[1]*100:5.1f},{p_cur[2]*100:5.2f}) cm '
                        f'| F_z={f_z_cal:+5.2f} N (des={self.f_des_n:.1f} N)',
                        flush=True,
                    )

                sleep_s = dt_nom - (time.monotonic() - t_start)
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

        except Exception as exc:
            print(f'[P5-WIPE] SAFETY/FAULT TRIGGERED: {type(exc).__name__}: {exc}', flush=True)
            self._save_trace(f'fault_{self.wipe_mode}')
            raise
        finally:
            self._save_trace(f'exit_{self.wipe_mode}')
            print(f'[P5-WIPE] Safe shutdown -> MoveJ hold at {np.round(last_q, 4).tolist()}', flush=True)
            try:
                self.io.hold()
            except Exception:
                pass
            self.io.close()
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

    cfg = load_config(args.config)
    validate_config(cfg)
    gmo_cal = load_gmo_calibration(args.gmo_cal)
    daemon = HybridWipeDaemon(
        cfg,
        gmo_cal,
        log_dir=args.log_dir,
        radius_m=args.radius_m,
        wipe_duration_s=args.wipe_duration_s,
    )
    return daemon.run()


if __name__ == '__main__':
    raise SystemExit(main())
