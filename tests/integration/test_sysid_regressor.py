"""黑盒动力学与摩擦辨识离线单元测试（纯 NumPy/SciPy，不依赖 Pinocchio/ROS，可直接在 CI 运行）。"""
from pathlib import Path
import sys
import unittest

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.sysid.exciting_trajectory import (
    Q0_SAFE,
    eval_fourier_trajectory,
    project_boundary_constraints,
)
from tools.sysid.identify_dynamics import solve_idim_wls, zero_phase_derivatives


class TestBlackBoxSysID(unittest.TestCase):
    def test_fourier_boundary_conditions_exact_zero_vel_and_acc(self):
        rng = np.random.default_rng(7)
        a = rng.normal(0.0, 0.2, size=(6, 4))
        b = rng.normal(0.0, 0.2, size=(6, 4))
        a, b = project_boundary_constraints(a, b)
        T = 12.0
        t = np.array([0.0, T])
        q, dq, ddq = eval_fourier_trajectory(t, Q0_SAFE, a, b, T)
        np.testing.assert_allclose(q[0], Q0_SAFE, atol=1e-12)
        np.testing.assert_allclose(q[1], Q0_SAFE, atol=1e-12)
        np.testing.assert_allclose(dq[0], 0.0, atol=1e-12)
        np.testing.assert_allclose(dq[1], 0.0, atol=1e-12)
        np.testing.assert_allclose(ddq[0], 0.0, atol=1e-12)
        np.testing.assert_allclose(ddq[1], 0.0, atol=1e-12)

    def test_zero_phase_derivatives_and_idim_wls_recovery(self):
        dt = 0.005
        t = np.arange(0.0, 12.0, dt)
        # 构造光滑多频测试信号 + 轻微编码器噪声
        rng = np.random.default_rng(123)
        q_true = np.column_stack([0.3 * np.sin((1.0 + 0.35 * j) * t) for j in range(6)])
        dq_true = np.column_stack([0.3 * (1.0 + 0.35 * j) * np.cos((1.0 + 0.35 * j) * t) for j in range(6)])
        ddq_true = np.column_stack([-0.3 * (1.0 + 0.35 * j) ** 2 * np.sin((1.0 + 0.35 * j) * t) for j in range(6)])

        q_noisy = q_true + rng.normal(0.0, 1e-4, size=q_true.shape)
        # 合成未知动力学 + 库仑/粘性摩擦（大关节 5 Nm 级，小关节 0.2 Nm 级，检验 WLS 跨量级精度）
        M_true = np.array([0.6, 1.2, 0.9, 0.08, 0.05, 0.04])
        fc_true = np.array([0.4, 0.7, 0.6, 0.07, 0.05, 0.06])
        fv_true = np.array([0.2, 0.3, 0.25, 0.03, 0.02, 0.02])
        tau_true = ddq_true * M_true[None, :] + np.tanh(dq_true / 0.03) * fc_true[None, :] + dq_true * fv_true[None, :]
        tau_noisy = tau_true + rng.normal(0.0, 0.005, size=tau_true.shape)

        qf, dqf, ddqf, ef = zero_phase_derivatives(q_noisy, tau_noisy, dt=dt, cutoff_hz=8.0, trim=60)
        # 验证零相位微分精度
        np.testing.assert_allclose(dqf, dq_true[60:-60], atol=0.02)

        # 构造 18 维合成回归矩阵 [diag(ddq), diag(tanh(dq/0.03)), diag(dq)] 并用 IDIM-WLS 辨识
        M_pts = len(qf)
        Y = np.zeros((6 * M_pts, 18), dtype=float)
        for k in range(M_pts):
            r0 = 6 * k
            Y[r0:r0 + 6, 0:6] = np.diag(ddqf[k])
            Y[r0:r0 + 6, 6:12] = np.diag(np.tanh(dqf[k] / 0.03))
            Y[r0:r0 + 6, 12:18] = np.diag(dqf[k])

        theta_hat = solve_idim_wls(Y, ef.reshape(-1), n_base=6, ridge=1e-5)
        np.testing.assert_allclose(theta_hat[0:6], M_true, atol=0.02)
        np.testing.assert_allclose(theta_hat[6:12], fc_true, atol=0.02)
        np.testing.assert_allclose(theta_hat[12:18], fv_true, atol=0.02)


if __name__ == '__main__':
    unittest.main()
