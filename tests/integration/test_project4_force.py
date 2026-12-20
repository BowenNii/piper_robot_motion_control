"""Project 4 离线单元测试：广义动量观测器（GMO）、末端3D外力映射与柔顺导纳控制器。"""
from pathlib import Path
import sys
import unittest

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project4.momentum_observer import (
    GeneralizedMomentumObserver,
    GmoCalibration,
    JointAdmittanceController,
    estimate_ee_force,
)


class TestProject4ForceControl(unittest.TestCase):
    def test_gmo_converges_to_step_external_torque_and_flags_collision(self):
        cal = GmoCalibration(
            scale=np.ones(6),
            bias_nm=np.zeros(6),
            coulomb_nm=np.zeros(6),
            viscous_nm_s=np.zeros(6),
            collision_thresh_nm=np.array([1.2, 2.0, 2.0, 0.6, 0.6, 0.5]),
        )
        gmo = GeneralizedMomentumObserver(k_o=[20.0] * 6, calibration=cal)
        M = np.eye(6) * 0.5
        zero = np.zeros(6)
        g = np.array([0.0, 2.5, -4.5, 0.0, -0.6, 0.0])
        tau_ext_true = np.array([2.2, 0.0, -0.5, 0.0, 0.0, 0.0])
        tau_meas = g - tau_ext_true

        r = np.zeros(6)
        for _ in range(200):
            r = gmo.update(M, zero, g, zero, tau_meas, 0.005)

        np.testing.assert_allclose(r, tau_ext_true, atol=0.02)
        hit, hit_j, ratio = gmo.check_collision()
        self.assertTrue(hit)
        self.assertEqual(hit_j, 1)
        self.assertGreater(ratio, 1.5)

    def test_cartesian_force_mapping_inverse_duality(self):
        # 构造满秩 3x6 雅可比，验证 tau = J^T F 能被精确还原为 F
        rng = np.random.default_rng(42)
        J_pos = rng.normal(size=(3, 6))
        f_true = np.array([1.5, -2.0, -2.55])
        tau_ext = J_pos.T @ f_true
        f_est = estimate_ee_force(J_pos, tau_ext, damping=1e-4)
        np.testing.assert_allclose(f_est, f_true, atol=1e-3)

    def test_admittance_deadband_yield_and_spring_rebound(self):
        q_eq = np.array([0.0, 0.5, -0.5, 0.0, 0.2, 0.0])
        adm = JointAdmittanceController(q_eq)
        # 死区内微小噪声不应引起任何偏移
        for _ in range(100):
            q_c, _ = adm.step([0.2, 0.3, -0.3, 0.1, 0.1, 0.1], 0.005)
        np.testing.assert_allclose(q_c, q_eq, atol=1e-12)

        # 施加显著外力 1.0s -> 柔顺让位且不超过最大偏移 0.35 rad
        for _ in range(200):
            q_c, _ = adm.step([2.5, 0.0, 0.0, 0.0, 0.0, 0.0], 0.005)
        self.assertGreater(q_c[0] - q_eq[0], 0.15)
        self.assertLessEqual(q_c[0] - q_eq[0], 0.35 + 1e-9)

        # 外力撤去 2.0s -> 优雅回弹至平衡点
        for _ in range(400):
            q_c, _ = adm.step(np.zeros(6), 0.005)
        self.assertLess(abs(q_c[0] - q_eq[0]), 0.01)


if __name__ == '__main__':
    unittest.main()
