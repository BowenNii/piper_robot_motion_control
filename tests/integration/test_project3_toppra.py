"""Project 3 离线单元测试：验证 TOPP-RA 动力学/力矩硬约束、平滑降 Jerk 与不可行静态力矩拦截。"""
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.interpolate import CubicSpline

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project3.toppra_solver import solve_toppra


def _make_cubic_test_path(n_grid: int = 81):
    s_nodes = np.array([0.0, 0.5, 1.0])
    q_nodes = np.array([
        [0.0, 0.1, -0.1, 0.0, 0.0, 0.0],
        [0.4, 0.8, -0.9, 0.2, 0.4, 0.1],
        [-0.3, 0.2, -0.3, -0.2, 0.1, -0.2],
    ])
    spline = CubicSpline(s_nodes, q_nodes, axis=0, bc_type='not-a-knot')
    s = np.linspace(0.0, 1.0, n_grid)
    return s, spline(s), spline(s, 1), spline(s, 2)


class TestProject3Toppra(unittest.TestCase):
    def test_kinematic_toppra_respects_vel_and_acc_bounds(self):
        s, q, qp, qpp = _make_cubic_test_path()
        v_max = np.full(6, 0.8)
        a_max = np.full(6, 1.5)
        res = solve_toppra(s, q, qp, qpp, v_max=v_max, a_max=a_max, mode='time_optimal', dt=0.005)
        self.assertTrue(res.success, res.message)
        self.assertGreater(res.duration_s, 0.1)
        self.assertLessEqual(float(np.max(np.abs(res.dq))), 0.8 + 1e-2)
        self.assertLessEqual(float(np.max(np.abs(res.ddq))), 1.5 + 0.05)
        np.testing.assert_allclose(res.dq[0], 0.0, atol=1e-6)
        np.testing.assert_allclose(res.dq[-1], 0.0, atol=1e-6)

    def test_dynamics_torque_limit_strictly_enforced(self):
        s, q, qp, qpp = _make_cubic_test_path()
        # 构造合成惯量 + 科氏 + 重力 + 摩擦投影系数
        M_diag = np.array([0.5, 0.8, 0.6, 0.15, 0.1, 0.08])
        a_c = qp * M_diag[None, :]
        b_c = qpp * M_diag[None, :] + 0.15 * qp
        c_c = np.tile(np.array([0.1, 2.0, -3.2, 0.05, -0.5, 0.02]), (len(s), 1)) + 0.2 * np.tanh(qp / 0.05)

        tau_max = np.array([1.2, 3.2, 4.0, 0.5, 1.2, 0.4])
        tau_min = -tau_max

        res_opt = solve_toppra(
            s, q, qp, qpp,
            v_max=np.full(6, 1.5), a_max=np.full(6, 3.0),
            a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
            tau_min=tau_min, tau_max=tau_max,
            mode='time_optimal', dt=0.005,
        )
        self.assertTrue(res_opt.success, res_opt.message)
        self.assertIsNotNone(res_opt.tau_model)
        # 所有 6 轴预测力矩必须严格满足硬上限
        self.assertTrue(np.all(res_opt.tau_model <= tau_max[None, :] + 0.05))
        self.assertTrue(np.all(res_opt.tau_model >= tau_min[None, :] - 0.05))

        # 平滑模式必须同样满足全部力矩约束，且 RMS Jerk 低于纯 Bang-Bang
        res_sm = solve_toppra(
            s, q, qp, qpp,
            v_max=np.full(6, 1.5), a_max=np.full(6, 3.0),
            a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
            tau_min=tau_min, tau_max=tau_max,
            mode='smooth', dt=0.005,
        )
        self.assertTrue(res_sm.success, res_sm.message)
        self.assertTrue(np.all(res_sm.tau_model <= tau_max[None, :] + 0.05))
        self.assertTrue(np.all(res_sm.tau_model >= tau_min[None, :] - 0.05))

        jerk_opt = float(np.sqrt(np.mean((np.diff(res_opt.ddq, axis=0) / 0.005) ** 2)))
        jerk_sm = float(np.sqrt(np.mean((np.diff(res_sm.ddq, axis=0) / 0.005) ** 2)))
        self.assertLess(jerk_sm, jerk_opt)

    def test_infeasible_static_torque_rejected(self):
        s, q, qp, qpp = _make_cubic_test_path()
        a_c = qp * 0.5
        b_c = qpp * 0.5
        c_c = np.full_like(q, 5.0)  # 静态重力已超 2.0 Nm 上限
        res = solve_toppra(
            s, q, qp, qpp,
            v_max=np.full(6, 1.0), a_max=np.full(6, 2.0),
            a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
            tau_min=np.full(6, -2.0), tau_max=np.full(6, 2.0),
            mode='time_optimal', dt=0.005,
        )
        self.assertFalse(res.success)


if __name__ == '__main__':
    unittest.main()
