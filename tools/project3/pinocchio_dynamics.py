#!/usr/bin/env python3
"""Pinocchio 4.1.0 动力学与运动学桥接模块（专供 Project 3 TOPP-RA 与 SCvx 避障）。

提供：
  1. 与 Project 2 完全一致的 PiPER 6-DOF 缩减模型（models/assemblies/piper_with_gripper.urdf）
  2. 可选末端附加负载（payload_mass_kg, payload_com_m）动态叠加到 link6 惯量
  3. 路径动力学投影系数 a(s), b(s), c(s)（含 Project 2 实测动摩擦）
  4. 多连杆关键点 FK 与 3D 位置雅可比（供 SCvx 障碍物/桌面避障线性化）
"""
from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools' / 'mit_sdk'))
sys.path.insert(0, str(REPO / 'analysis' / 'src'))


# Project 2 真机标定的默认动摩擦与静摩擦参数 (Nm)
DEFAULT_KINETIC_NM = np.array([0.25, 0.45, 0.40, 0.05, 0.03, 0.07], dtype=float)
DEFAULT_COULOMB_NM = np.array([0.35, 0.60, 0.50, 0.07, 0.05, 0.09], dtype=float)

# 用于避障检测的连杆包络球（frame_name, 包络半径 m）
DEFAULT_COLLISION_SPHERES: Tuple[Tuple[str, float], ...] = (
    ('link3', 0.055),
    ('link5', 0.045),
    ('link6', 0.045),
    ('gripper_link', 0.050),
)


@dataclass
class SphereObstacle:
    """三维球形障碍物（如桌面上的纸箱/水瓶包络球）。"""

    center: np.ndarray   # (3,) [m] in base_link frame
    radius: float        # [m]
    name: str = 'obstacle'


class PiperPinocchioModel:
    """PiPER 6-DOF Pinocchio 动力学/运动学封装，支持虚拟/真实末端负载。"""

    def __init__(
        self,
        payload_mass_kg: float = 0.0,
        payload_com_m: Sequence[float] = (0.0, 0.0, 0.08),
        joint_margin_rad: float = 0.03,
    ):
        import pinocchio as pin
        from reference import GripperImpedance

        base = GripperImpedance([35, 50, 70, 22, 18, 22], [0.8, 0.8, 0.8, 0.5, 0.5, 0.5])
        self.pin = pin
        self.model = base.model.copy()
        self.source = base.source
        self.payload_mass_kg = float(payload_mass_kg)
        self.payload_com_m = np.asarray(payload_com_m, dtype=float)

        if self.payload_mass_kg > 0.0:
            # 将末端负载以等效点质量/球体惯量叠加到 joint6 (link6)
            j6_id = self.model.getJointId('joint6')
            r_eq = 0.035  # 3.5 cm 等效半径估算转动惯量
            I_sphere = (2.0 / 5.0) * self.payload_mass_kg * (r_eq ** 2) * np.eye(3)
            payload_inertia = pin.Inertia(self.payload_mass_kg, self.payload_com_m, I_sphere)
            self.model.inertias[j6_id] = self.model.inertias[j6_id] + payload_inertia

        self.data = self.model.createData()
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()
        self.safe_lower = self.lower + float(joint_margin_rad)
        self.safe_upper = self.upper - float(joint_margin_rad)

        self._frame_ids: Dict[str, int] = {}
        for fname, _ in DEFAULT_COLLISION_SPHERES:
            if self.model.existFrame(fname):
                self._frame_ids[fname] = self.model.getFrameId(fname)
            elif fname == 'gripper_link' and self.model.existFrame('gripper_base'):
                self._frame_ids[fname] = self.model.getFrameId('gripper_base')

    def rnea(self, q: np.ndarray, dq: np.ndarray, ddq: np.ndarray) -> np.ndarray:
        """计算刚体逆动力学力矩 M(q)ddq + C(q,dq)dq + g(q)。"""
        return self.pin.rnea(
            self.model, self.data,
            np.asarray(q, dtype=float),
            np.asarray(dq, dtype=float),
            np.asarray(ddq, dtype=float),
        ).copy()

    def crba(self, q: np.ndarray) -> np.ndarray:
        """计算对称正定质量矩阵 M(q) (6x6)。"""
        M = self.pin.crba(self.model, self.data, np.asarray(q, dtype=float)).copy()
        # Pinocchio crba 只保证上三角填充，显式对称化
        return np.triu(M) + np.triu(M, 1).T

    def gravity(self, q: np.ndarray) -> np.ndarray:
        """计算重力矩 g(q)。"""
        zeros = np.zeros(6, dtype=float)
        return self.rnea(q, zeros, zeros)

    def path_dynamics_coefficients(
        self,
        q_path: np.ndarray,
        qp_path: np.ndarray,
        qpp_path: np.ndarray,
        kinetic_nm: Optional[np.ndarray] = None,
        friction_eps: float = 0.02,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """将 6 轴刚体动力学 + 摩擦投影到路径参数 s：

            τ(s) = a(s) u + b(s) x + c(s),  x = ṡ², u = s̈

        其中：
            a(s) = M(q) q'(s)
            b(s) = M(q) q''(s) + C(q, q') q' = RNEA(q, q', q'') - g(q)
            c(s) = g(q) + τ_friction(q')
        """
        N = q_path.shape[0]
        a_coeff = np.zeros((N, 6), dtype=float)
        b_coeff = np.zeros((N, 6), dtype=float)
        c_coeff = np.zeros((N, 6), dtype=float)

        fric = np.zeros(6, dtype=float) if kinetic_nm is None else np.asarray(kinetic_nm, dtype=float)
        for i in range(N):
            q = q_path[i]
            qp = qp_path[i]
            qpp = qpp_path[i]
            M = self.crba(q)
            g = self.gravity(q)
            tau_q_qp_qpp = self.rnea(q, qp, qpp)
            a_coeff[i] = M @ qp
            b_coeff[i] = tau_q_qp_qpp - g
            # 沿路径运动方向（ṡ >= 0）的平滑动摩擦符号由 q'(s) 决定
            c_coeff[i] = g + fric * np.tanh(qp / friction_eps)

        return a_coeff, b_coeff, c_coeff

    def collision_frames_fk_and_jacobians(
        self,
        q: np.ndarray,
        spheres: Sequence[Tuple[str, float]] = DEFAULT_COLLISION_SPHERES,
    ) -> List[Tuple[str, float, np.ndarray, np.ndarray]]:
        """返回每个包络球对应的 (name, radius, pos_world(3,), J_pos_world(3,6))。"""
        q = np.asarray(q, dtype=float)
        self.pin.computeJointJacobians(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        out = []
        for fname, radius in spheres:
            fid = self._frame_ids.get(fname)
            if fid is None:
                continue
            pos = self.data.oMf[fid].translation.copy()
            J6 = self.pin.getFrameJacobian(
                self.model, self.data, fid, self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
            )
            out.append((fname, float(radius), pos, J6[:3, :].copy()))
        return out

    def ee_position(self, q: np.ndarray) -> np.ndarray:
        """返回末端 link6 / gripper_link 在 base_link 系下的 3D 位置 [m]。"""
        q = np.asarray(q, dtype=float)
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        fid = self._frame_ids.get('gripper_link', self._frame_ids['link6'])
        return self.data.oMf[fid].translation.copy()
