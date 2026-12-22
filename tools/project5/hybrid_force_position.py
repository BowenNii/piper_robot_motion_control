#!/usr/bin/env python3
"""Project 5: 笛卡尔空间混合力位控制核心模块（纯 NumPy，零 ROS 依赖，可直接进 CI）。

经典 Raibert & Craig (1981) 任务空间力/位正交解耦 + 谐波臂专用的导纳力外环：
  1. 任务空间正交选择矩阵 S = diag(0, 0, 1, 0, 0, 0)（基坐标系下）：
     - 位置控制子空间 (I - S)：XY 平面轨迹（圆周/往复擦拭）+ 末端 3D 姿态锁定（始终垂直压向桌面）；
     - 力控制子空间 S：Z 轴无传感器恒力导纳调节器：
         M_z * z̈_c + D_z * ż_c = K_pf * deadband(F_z - F_des) + K_if * ∫(F_z - F_des) dt
       物理符号约定（与 Project 4 GMO 实测一致）：
         桌面向上顶夹爪的反作用力 F_z > 0；
         若 F_z < F_des（压得不够紧或悬空）-> 误差 < 0 -> z_c 向下压；
         若 F_z > F_des（压得过重或碰到垫高书本/海绵）-> 误差 > 0 -> z_c 自动抬起随形！
  2. 6-DOF 阻尼最小二乘闭环逆运动学（DLS-CLIK）：
       q̇_c = J^T (J J^T + λ² I_6)^(-1) [v_des + K_p e_p; ω_des + K_o e_o]
     将笛卡尔期望位置/姿态/速度实时无奇异地映射为关节空间期望 (q_c, q̇_c)，
     再叠加重力/摩擦前馈直接驱动 PiPER 电机本地 kHz 硬件 MIT 内环。
"""
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np


def rotation_error_world(R_cur: np.ndarray, R_des: np.ndarray) -> np.ndarray:
    """计算世界坐标系下的 3D 姿态误差向量 e_o（旋转轴 × 角度），小角度下精确线性且无万向节锁。

    使用经典叉积公式：e_o = 0.5 * sum_i (R_cur[:, i] x R_des[:, i])
    当 R_cur -> R_des 时 e_o -> 0，方向指向将 R_cur 旋转至 R_des 的世界系角速度方向。
    """
    return 0.5 * (
        np.cross(R_cur[:, 0], R_des[:, 0])
        + np.cross(R_cur[:, 1], R_des[:, 1])
        + np.cross(R_cur[:, 2], R_des[:, 2])
    )


@dataclass
class ZForceAdmittanceConfig:
    """Z 轴恒力导纳控制器参数（面向无六维力传感器的谐波机械臂）。"""

    f_des_n: float = 5.0        # 期望桌面向上反作用力（即下压力大小）[N]
    m_z: float = 12.0           # 虚拟质量 [kg]（抑制 GMO 观测高频噪声）
    d_z: float = 95.0           # 虚拟阻尼 [N·s/m]（临界/过阻尼防接触弹跳）
    k_pf: float = 1.0           # 比例力增益
    k_if: float = 0.65          # 积分力增益（消除接触面高度变化/静摩擦引起的稳态力差）
    deadband_n: float = 0.35    # 力误差死区 [N]
    max_vz_m_s: float = 0.045   # 最大法向随形速度 [m/s]
    z_min_m: float = 0.04       # 绝对安全 Z 下限 [m]（硬防撞桌）
    z_max_m: float = 0.32       # 绝对安全 Z 上限 [m]
    int_limit_n_s: float = 8.0  # 积分抗饱和限幅 [N·s]


class ZForceAdmittanceController:
    """Z 轴无传感器恒力导纳调节器（支持接触面阶跃/斜坡自动随形）。"""

    def __init__(self, z_init: float, cfg: Optional[ZForceAdmittanceConfig] = None):
        self.cfg = cfg if cfg is not None else ZForceAdmittanceConfig()
        self.z_c = float(z_init)
        self.vz_c = 0.0
        self.int_err = 0.0

    def reset(self, z_init: float, f_des_n: Optional[float] = None) -> None:
        self.z_c = float(z_init)
        self.vz_c = 0.0
        self.int_err = 0.0
        if f_des_n is not None:
            self.cfg.f_des_n = float(f_des_n)

    def step(self, f_z_meas: float, dt: float) -> Tuple[float, float, float]:
        """单拍更新期望法向位置 z_c 与速度 vz_c，返回 (z_c, vz_c, f_err)。"""
        c = self.cfg
        f_err = float(f_z_meas) - c.f_des_n
        # 连续软死区
        if abs(f_err) <= c.deadband_n:
            f_eff = 0.0
        else:
            f_eff = float(np.sign(f_err) * (abs(f_err) - c.deadband_n))

        # 条件积分（防饱和：仅在未顶到限位时积分）
        tentative_int = np.clip(self.int_err + f_eff * dt, -c.int_limit_n_s, c.int_limit_n_s)
        drive_f = c.k_pf * f_eff + c.k_if * tentative_int

        az = (drive_f - c.d_z * self.vz_c) / c.m_z
        vz_new = float(np.clip(self.vz_c + az * dt, -c.max_vz_m_s, c.max_vz_m_s))
        z_new = self.z_c + vz_new * dt

        if z_new < c.z_min_m:
            z_new = c.z_min_m
            vz_new = max(0.0, vz_new)
        elif z_new > c.z_max_m:
            z_new = c.z_max_m
            vz_new = min(0.0, vz_new)
        else:
            self.int_err = float(tentative_int)

        self.z_c = float(z_new)
        self.vz_c = float(vz_new)
        return self.z_c, self.vz_c, f_err


def eval_xy_wipe_trajectory(
    t: float,
    xy_center: Sequence[float],
    mode: str = 'circle',
    radius_m: float = 0.045,
    period_s: float = 6.0,
    total_duration_s: float = 12.0,
    ramp_s: float = 1.5,
) -> Tuple[np.ndarray, np.ndarray]:
    """生成平滑起止的 XY 平面擦拭/打磨轨迹，返回 (xy_des(2,), vxy_des(2,))。

    - mode == 'circle'：以 xy_center 为圆心、半径 radius_m 的光滑圆周（起止半径平滑渐入渐出，零速度跳变）
    - mode == 'line'：沿 Y 轴（桌面左右方向）往复直线擦拭（起止平滑余弦包络）
    """
    c = np.asarray(xy_center, dtype=float)
    if t <= 0.0 or t >= total_duration_s:
        return c.copy(), np.zeros(2, dtype=float)

    # 平滑包络 env(t) in [0, 1] 与导数 denv(t)
    if t < ramp_s:
        s = t / ramp_s
        env = 0.5 * (1.0 - np.cos(np.pi * s))
        denv = 0.5 * (np.pi / ramp_s) * np.sin(np.pi * s)
    elif t > total_duration_s - ramp_s:
        s = (total_duration_s - t) / ramp_s
        env = 0.5 * (1.0 - np.cos(np.pi * s))
        denv = -0.5 * (np.pi / ramp_s) * np.sin(np.pi * s)
    else:
        env = 1.0
        denv = 0.0

    omega = 2.0 * np.pi / period_s
    theta = omega * t

    if mode == 'circle':
        # (cos(theta) - 1, sin(theta)) 保证 t=0 时严格在圆心，且 env=1 后走完整圆
        dx = radius_m * np.sin(theta)
        dy = radius_m * (1.0 - np.cos(theta)) - radius_m
        # 居中圆：直接用 env * [R cos(theta), R sin(theta)]，t=0 时 env=0 -> 严格在圆心平滑螺旋展开！
        ux = radius_m * np.cos(theta)
        uy = radius_m * np.sin(theta)
        dux = -radius_m * omega * np.sin(theta)
        duy = radius_m * omega * np.cos(theta)
        pos = c + env * np.array([ux, uy])
        vel = denv * np.array([ux, uy]) + env * np.array([dux, duy])
        return pos, vel
    elif mode == 'line':
        uy = radius_m * np.sin(theta)
        duy = radius_m * omega * np.cos(theta)
        pos = c + np.array([0.0, env * uy])
        vel = np.array([0.0, denv * uy + env * duy])
        return pos, vel
    else:
        raise ValueError(f'Unknown wipe mode: {mode}')


class DlsClikSolver:
    """6-DOF 阻尼最小二乘闭环逆运动学（DLS-CLIK）单步求解器。"""

    def __init__(
        self,
        kp_pos: float = 8.0,
        kp_ori: float = 5.0,
        damping: float = 0.035,
        max_dq_rad_s: float = 0.9,
        lower_limits: Optional[Sequence[float]] = None,
        upper_limits: Optional[Sequence[float]] = None,
    ):
        self.kp_pos = float(kp_pos)
        self.kp_ori = float(kp_ori)
        self.damping = float(damping)
        self.max_dq = float(max_dq_rad_s)
        self.lower = np.full(6, -np.inf) if lower_limits is None else np.asarray(lower_limits, dtype=float)
        self.upper = np.full(6, np.inf) if upper_limits is None else np.asarray(upper_limits, dtype=float)

    def step(
        self,
        q_cur: np.ndarray,
        p_cur: np.ndarray,
        R_cur: np.ndarray,
        J6: np.ndarray,
        p_des: np.ndarray,
        R_des: np.ndarray,
        v_des: np.ndarray,
        w_des: Optional[np.ndarray],
        dt: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """单步闭环 IK：输入当前正运动学与 6x6 雅可比，输出安全限幅后的 (q_next, dq_cmd)。"""
        e_p = np.asarray(p_des, dtype=float) - np.asarray(p_cur, dtype=float)
        e_o = rotation_error_world(R_cur, R_des)
        w_ff = np.zeros(3, dtype=float) if w_des is None else np.asarray(w_des, dtype=float)

        twist_cmd = np.concatenate([
            np.asarray(v_des, dtype=float) + self.kp_pos * e_p,
            w_ff + self.kp_ori * e_o,
        ])

        # DLS: dq = J^T (J J^T + lambda^2 I_6)^(-1) twist_cmd
        JJT = J6 @ J6.T + (self.damping ** 2) * np.eye(6)
        dq = J6.T @ np.linalg.solve(JJT, twist_cmd)
        dq = np.clip(dq, -self.max_dq, self.max_dq)

        q_next = np.clip(np.asarray(q_cur, dtype=float) + dq * dt, self.lower, self.upper)
        # 顶到限位时清零对应速度
        dq = np.where((q_next == self.lower) | (q_next == self.upper), 0.0, dq)
        return q_next, dq
