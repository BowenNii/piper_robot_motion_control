#!/usr/bin/env python3
"""广义动量观测器（Generalized Momentum Observer, GMO）与柔顺导纳控制器核心模块。

核心原理（De Luca & Mattone 2005）：
  1. 广义动量 p = M(q) q̇（完全不需要对噪声极大的 q̈ 求二阶微分！）
  2. 动力学动量守恒：ṗ = τ_motor + C(q,q̇)^T q̇ - g(q) - τ_friction + τ_ext
  3. 观测器残差（对外力矩 τ_ext 的精确一阶低通滤波）：
       r(t) = K_O * ( p(t) - p(0) - ∫ [τ_motor + C^T q̇ - g(q) - τ_friction + r] dt )
     在频域上满足 r(s) = K_O / (s + K_O) * τ_ext(s)，稳态精确收敛至真实外力矩！
  4. 末端 3D 外力映射（阻尼雅可比转置伪逆）：
       F_ext = (J_p J_p^T + λ² I)^(-1) J_p r
  5. 柔顺导纳控制（Admittance Control，专治谐波减速器大静摩擦）：
       M_d q̈_c + D_d q̇_c + K_d (q_c - q_eq) = deadband(r)
     将观测到的外力矩转化成平滑期望位置偏移 q_c 喂给电机本地 kHz 硬件 PD 环。
"""
from dataclasses import dataclass
from pathlib import Path
import site
from typing import Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]


@dataclass
class GmoCalibration:
    """SDK 电流力矩到刚体 RNEA 空间的标定参数与摩擦模型。

    物理映射：
      τ_model_in_sdk = scale * τ_rnea + bias + coulomb * tanh(dq / eps) + viscous * dq
      外力矩残差 = τ_sdk_meas - τ_model_in_sdk（再折算回物理 Nm：除以 scale）
    """

    scale: np.ndarray            # (6,) SDK effort / RNEA 比例因子
    bias_nm: np.ndarray          # (6,) 静态零偏（线束/夹爪微小偏差）[Nm]
    coulomb_nm: np.ndarray       # (6,) 库仑/动摩擦 [Nm]
    viscous_nm_s: np.ndarray     # (6,) 粘性摩擦 [Nm·s/rad]
    collision_thresh_nm: np.ndarray  # (6,) 碰撞检测阈值 [Nm]
    friction_eps: float = 0.03


class GeneralizedMomentumObserver:
    """离散化 200 Hz 广义动量观测器（纯 NumPy，零外部依赖，可直接进 CI）。"""

    def __init__(
        self,
        k_o: Sequence[float] = (18.0, 18.0, 18.0, 20.0, 20.0, 20.0),
        calibration: Optional[GmoCalibration] = None,
    ):
        self.k_o = np.asarray(k_o, dtype=float)
        self.dof = len(self.k_o)
        if calibration is None:
            self.cal = GmoCalibration(
                scale=np.ones(self.dof),
                bias_nm=np.zeros(self.dof),
                coulomb_nm=np.zeros(self.dof),
                viscous_nm_s=np.zeros(self.dof),
                collision_thresh_nm=np.array([1.5, 2.5, 2.5, 0.8, 0.8, 0.8]),
            )
        else:
            self.cal = calibration
        self.reset()

    def reset(self) -> None:
        self._initialized = False
        self._p0 = np.zeros(self.dof, dtype=float)
        self._integral = np.zeros(self.dof, dtype=float)
        self.residual = np.zeros(self.dof, dtype=float)

    def friction_torque(self, dq: np.ndarray) -> np.ndarray:
        """计算连续平滑摩擦力矩（消除速度过零跳变）。"""
        return (
            self.cal.coulomb_nm * np.tanh(dq / self.cal.friction_eps)
            + self.cal.viscous_nm_s * dq
        )

    def calibrated_motor_torque(self, sdk_effort: np.ndarray) -> np.ndarray:
        """将实测 SDK effort 扣除零偏并按标定比例还原到物理刚体 Nm 空间。"""
        return (np.asarray(sdk_effort, dtype=float) - self.cal.bias_nm) / self.cal.scale

    def update(
        self,
        M: np.ndarray,
        C_T_dq: np.ndarray,
        g: np.ndarray,
        dq: np.ndarray,
        sdk_effort: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        """单拍更新 GMO，返回物理空间估算外力矩 r = τ̂_ext (Nm)。

        符号约定：
          r > 0 表示外力与关节正方向一致（即电机为了抵抗该外力需要输出相反方向力矩，
          按动力学 M q̈ + C q̇ + g + τ_fric = τ_motor + τ_ext 推得：
          τ_ext = M q̈ + C q̇ + g + τ_fric - τ_motor = ṗ - (τ_motor + C^T q̇ - g - τ_fric)）。
        """
        dq = np.asarray(dq, dtype=float)
        p = M @ dq
        if not self._initialized:
            self._p0 = p.copy()
            self._integral = np.zeros(self.dof, dtype=float)
            self.residual = np.zeros(self.dof, dtype=float)
            self._initialized = True
            return self.residual.copy()

        tau_motor = self.calibrated_motor_torque(sdk_effort)
        tau_fric = self.friction_torque(dq)
        # ṗ = tau_motor + C^T dq - g - tau_fric + tau_ext
        # 积分更新（隐式稳定形式，确保高 K_O 下在 200 Hz 绝不发散）：
        # r_k = K_O * (p_k - p_0 - I_{k-1} - dt * (beta_k + r_k))
        # => r_k = (K_O * (p_k - p_0 - I_{k-1} - dt * beta_k)) / (1 + K_O * dt)
        beta = tau_motor + C_T_dq - g - tau_fric
        num = self.k_o * (p - self._p0 - self._integral - dt * beta)
        self.residual = num / (1.0 + self.k_o * dt)
        self._integral += dt * (beta + self.residual)
        return self.residual.copy()

    def check_collision(
        self,
        residual: Optional[np.ndarray] = None,
        scale_factor: float = 1.0,
    ) -> Tuple[bool, int, float]:
        """检查是否超过任意关节碰撞阈值，返回 (triggered, joint_idx_1based, ratio)。"""
        r = self.residual if residual is None else np.asarray(residual, dtype=float)
        ratios = np.abs(r) / (self.cal.collision_thresh_nm * float(scale_factor))
        worst = int(np.argmax(ratios))
        return bool(ratios[worst] >= 1.0), worst + 1, float(ratios[worst])


def estimate_ee_force(
    J_pos: np.ndarray,
    tau_ext: np.ndarray,
    damping: float = 0.03,
) -> np.ndarray:
    """用阻尼雅可比转置伪逆将关节外力矩映射为末端 3D 外力 F_ext [N]：

        F_ext = (J_p J_p^T + λ² I)^(-1) J_p τ_ext
    """
    A = J_pos @ J_pos.T + (damping ** 2) * np.eye(3)
    return np.linalg.solve(A, J_pos @ tau_ext)


class JointAdmittanceController:
    """关节空间柔顺导纳控制器（虚拟质量-阻尼-弹簧系统）。

    方程：M_d * q̈_c + D_d * q̇_c + K_d * (q_c - q_eq) = deadband(τ_ext)
    特点：
      - 死区过滤观测噪声，无人触碰时严格停在平衡点 q_eq 不漂移；
      - 外力推动时按设定虚拟刚度 K_d 丝滑让位，松手后按临界阻尼 D_d 优雅无超调回弹；
      - 严格限制最大偏移 max_offset_rad 与 URDF 安全限位。
    """

    def __init__(
        self,
        q_eq: Sequence[float],
        M_d: Sequence[float] = (0.25, 0.35, 0.30, 0.08, 0.08, 0.06),
        D_d: Sequence[float] = (2.8, 3.8, 3.4, 1.0, 0.9, 0.8),
        K_d: Sequence[float] = (8.0, 12.0, 10.0, 3.0, 2.5, 2.5),
        deadband_nm: Sequence[float] = (0.45, 0.70, 0.70, 0.20, 0.20, 0.20),
        max_offset_rad: float = 0.35,
        lower_limits: Optional[Sequence[float]] = None,
        upper_limits: Optional[Sequence[float]] = None,
    ):
        self.q_eq = np.asarray(q_eq, dtype=float).copy()
        self.dof = len(self.q_eq)
        self.M_d = np.asarray(M_d, dtype=float)
        self.D_d = np.asarray(D_d, dtype=float)
        self.K_d = np.asarray(K_d, dtype=float)
        self.deadband_nm = np.asarray(deadband_nm, dtype=float)
        self.max_offset_rad = float(max_offset_rad)
        self.lower = np.full(self.dof, -np.inf) if lower_limits is None else np.asarray(lower_limits, dtype=float)
        self.upper = np.full(self.dof, np.inf) if upper_limits is None else np.asarray(upper_limits, dtype=float)

        self.q_c = self.q_eq.copy()
        self.dq_c = np.zeros(self.dof, dtype=float)

    def reset(self, q_eq: Optional[Sequence[float]] = None) -> None:
        if q_eq is not None:
            self.q_eq = np.asarray(q_eq, dtype=float).copy()
        self.q_c = self.q_eq.copy()
        self.dq_c = np.zeros(self.dof, dtype=float)

    def set_stiffness_profile(self, profile: str) -> None:
        """一键切换软/中/硬柔顺刚度（方便真机演示对比弹簧手感）。"""
        if profile == 'soft':
            self.K_d = np.array([4.0, 6.0, 5.0, 1.5, 1.5, 1.5])
            self.D_d = np.array([2.2, 3.0, 2.6, 0.8, 0.7, 0.7])
        elif profile == 'medium':
            self.K_d = np.array([8.0, 12.0, 10.0, 3.0, 2.5, 2.5])
            self.D_d = np.array([2.8, 3.8, 3.4, 1.0, 0.9, 0.8])
        elif profile == 'stiff':
            self.K_d = np.array([18.0, 26.0, 22.0, 6.5, 5.5, 5.5])
            self.D_d = np.array([4.2, 5.8, 5.2, 1.5, 1.4, 1.3])
        else:
            raise ValueError(f'Unknown stiffness profile: {profile}')

    def step(self, tau_ext: Sequence[float], dt: float) -> Tuple[np.ndarray, np.ndarray]:
        """单拍半隐式欧拉积分更新期望柔顺位置 q_c 与速度 dq_c。"""
        tau = np.asarray(tau_ext, dtype=float)
        # 连续软死区（超出死区后平滑线性增长，避免进入/退出死区跳变）
        tau_eff = np.sign(tau) * np.maximum(0.0, np.abs(tau) - self.deadband_nm)

        offset = self.q_c - self.q_eq
        ddq_c = (tau_eff - self.D_d * self.dq_c - self.K_d * offset) / self.M_d
        self.dq_c = np.clip(self.dq_c + ddq_c * dt, -1.2, 1.2)
        new_q = self.q_c + self.dq_c * dt

        # 钳位在最大偏移和 URDF 安全限位内
        lo = np.maximum(self.lower, self.q_eq - self.max_offset_rad)
        hi = np.minimum(self.upper, self.q_eq + self.max_offset_rad)
        clamped_q = np.clip(new_q, lo, hi)
        # 顶到边界时清零向外速度
        hit_boundary = (clamped_q != new_q)
        self.dq_c[hit_boundary] = 0.0
        self.q_c = clamped_q
        return self.q_c.copy(), self.dq_c.copy()


class PiperPinocchioForceModel:
    """进程内 200 Hz Pinocchio 动力学封装（每拍仅 ~9 μs，供实时 GMO 与拖动示教使用）。"""

    def __init__(self, joint_margin_rad: float = 0.03):
        venv_site = REPO / '.venv-pinocchio' / 'lib' / 'python3.12' / 'site-packages'
        if venv_site.is_dir():
            site.addsitedir(str(venv_site))
        import pinocchio as pin
        import sys
        sys.path.insert(0, str(REPO / 'tools' / 'mit_sdk'))
        sys.path.insert(0, str(REPO / 'analysis' / 'src'))
        from reference import GripperImpedance

        base = GripperImpedance([35, 50, 70, 22, 18, 22], [0.8, 0.8, 0.8, 0.5, 0.5, 0.5])
        self.pin = pin
        self.model = base.model.copy()
        self.data = self.model.createData()
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()
        self.safe_lower = self.lower + float(joint_margin_rad)
        self.safe_upper = self.upper - float(joint_margin_rad)
        self.ee_frame_id = self.model.getFrameId(
            'gripper_link' if self.model.existFrame('gripper_link') else 'link6'
        )
        self._zeros = np.zeros(6, dtype=float)

    def dynamics_terms(self, q: np.ndarray, dq: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """单次调用返回 (M(6x6), C^T dq(6,), g(6,), J_pos(3x6))。"""
        q = np.asarray(q, dtype=float)
        dq = np.asarray(dq, dtype=float)
        M_u = self.pin.crba(self.model, self.data, q).copy()
        M = np.triu(M_u) + np.triu(M_u, 1).T
        C = self.pin.computeCoriolisMatrix(self.model, self.data, q, dq).copy()
        C_T_dq = C.T @ dq
        g = self.pin.rnea(self.model, self.data, q, self._zeros, self._zeros).copy()
        self.pin.computeJointJacobians(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        J6 = self.pin.getFrameJacobian(
            self.model, self.data, self.ee_frame_id, self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        return M, C_T_dq, g, J6[:3, :].copy()

    def gravity(self, q: np.ndarray) -> np.ndarray:
        return self.pin.rnea(self.model, self.data, np.asarray(q, dtype=float), self._zeros, self._zeros).copy()
