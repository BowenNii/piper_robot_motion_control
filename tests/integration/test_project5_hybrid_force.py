"""Project 5 笛卡尔空间混合力位控制离线单元与闭环随形仿真测试（纯 NumPy，不依赖 Pinocchio/ROS，可进 CI）。"""
from pathlib import Path
import sys
import unittest

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project5.hybrid_force_position import (
    DlsClikSolver,
    ZForceAdmittanceConfig,
    ZForceAdmittanceController,
    eval_xy_wipe_trajectory,
    rotation_error_world,
)


class TestProject5HybridForcePosition(unittest.TestCase):
    def test_xy_wipe_trajectories_smooth_endpoints(self):
        center = np.array([0.28, 0.02])
        for mode in ('circle', 'line'):
            p0, v0 = eval_xy_wipe_trajectory(0.0, center, mode=mode, radius_m=0.045, total_duration_s=12.0)
            p_end, v_end = eval_xy_wipe_trajectory(12.0, center, mode=mode, radius_m=0.045, total_duration_s=12.0)
            np.testing.assert_allclose(p0, center, atol=1e-12)
            np.testing.assert_allclose(p_end, center, atol=1e-12)
            np.testing.assert_allclose(v0, 0.0, atol=1e-12)
            np.testing.assert_allclose(v_end, 0.0, atol=1e-12)

            # 中段应达到预期幅值且速度有界
            ts = np.linspace(0.0, 12.0, 601)
            pts = np.array([eval_xy_wipe_trajectory(t, center, mode=mode, radius_m=0.045, total_duration_s=12.0)[0] for t in ts])
            vels = np.array([eval_xy_wipe_trajectory(t, center, mode=mode, radius_m=0.045, total_duration_s=12.0)[1] for t in ts])
            max_disp = float(np.max(np.linalg.norm(pts - center, axis=1)))
            self.assertAlmostEqual(max_disp, 0.045, delta=0.002)
            self.assertLess(float(np.max(np.linalg.norm(vels, axis=1))), 0.08)

    def test_z_force_admittance_tracks_constant_force_over_step_surface(self):
        """闭环仿真：Z 轴恒力 5.0 N 压桌面，t=4s 桌面突增 +1.5 cm 台阶（模拟书本/海绵），验证自动爬升随形。"""
        cfg = ZForceAdmittanceConfig(f_des_n=5.0, z_min_m=0.02, z_max_m=0.25)
        adm = ZForceAdmittanceController(z_init=0.11, cfg=cfg)
        dt = 0.005
        k_env = 1500.0  # N/m

        f_hist = []
        z_hist = []
        for k in range(2000):
            t = k * dt
            z_surface = 0.100 if t < 4.0 else 0.115
            f_meas = k_env * max(0.0, z_surface - adm.z_c)
            z_c, _, _ = adm.step(f_meas, dt)
            f_hist.append(f_meas)
            z_hist.append(z_c)

        # 台阶前稳态（t=3.5~4.0s）力误差 < 0.45 N
        self.assertLess(abs(float(np.mean(f_hist[700:800])) - 5.0), 0.45)
        # 台阶后稳态（t=9.0~10.0s）力误差 < 0.45 N，且高度已自动爬升约 +1.5 cm
        self.assertLess(abs(float(np.mean(f_hist[1800:2000])) - 5.0), 0.45)
        dz_climb = float(np.mean(z_hist[1800:2000]) - np.mean(z_hist[700:800]))
        self.assertAlmostEqual(dz_climb, 0.015, delta=0.0015)

    def test_dls_clik_converges_and_respects_joint_limits(self):
        clik = DlsClikSolver(
            kp_pos=8.0,
            kp_ori=5.0,
            damping=0.03,
            max_dq_rad_s=0.9,
            lower_limits=[-2.0] * 6,
            upper_limits=[2.0] * 6,
        )
        # 测试旋转误差零点与方向
        R0 = np.eye(3)
        th = 0.1
        Rz = np.array([[np.cos(th), -np.sin(th), 0.0],
                       [np.sin(th),  np.cos(th), 0.0],
                       [0.0,         0.0,        1.0]])
        e_o = rotation_error_world(R0, Rz)
        np.testing.assert_allclose(e_o, [0.0, 0.0, np.sin(th)], atol=1e-12)

        # 单步速度限幅与限位保护
        J6 = np.eye(6) * 0.4
        q_cur = np.array([1.999, 0.0, 0.0, 0.0, 0.0, 0.0])
        q_next, dq = clik.step(
            q_cur,
            p_cur=np.zeros(3),
            R_cur=R0,
            J6=J6,
            p_des=np.array([0.5, -0.02, 0.01]),
            R_des=Rz,
            v_des=np.zeros(3),
            w_des=None,
            dt=0.005,
        )
        self.assertLessEqual(float(q_next[0]), 2.0 + 1e-12)
        self.assertLessEqual(float(np.max(np.abs(dq))), 0.9 + 1e-12)


if __name__ == '__main__':
    unittest.main()
