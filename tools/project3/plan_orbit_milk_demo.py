#!/usr/bin/env python3
"""Project 3 进阶实景展示：360° 立体环绕桌面水瓶（零碰撞）+ 抵达左侧牛奶预抓取位。

桌面布置（无需垫高物，直接放桌面）：
  - 障碍物：555 mL 怡宝矿泉水直接立在机械臂底座正前方 x = 23 cm, y = 0 cm（瓶高 22.5 cm）
  - 牛奶目标：放在机械臂左前方 x ≈ 18 cm, y ≈ +18 cm（约左偏 45° 处）

轨迹编排（单条连续 C² 样条 + 摩擦感知平滑 TOPP-RA，全程 200 Hz 混合 MIT 不停车）：
  P0 右侧起跑 -> P1 水瓶正前方外侧 -> P2 水瓶左侧 -> P3 水瓶后上方 -> P4 回到右侧（完成 360° 环绕）
  -> P5 再次从前方漂亮绕向左侧 -> P6 抵达左侧牛奶预抓取位（到位后打开夹爪做预抓姿态）。
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import CubicSpline

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project3.pinocchio_dynamics import (
    DEFAULT_KINETIC_NM,
    PiperPinocchioModel,
    SphereObstacle,
)
from tools.project3.plan_project3_trajectory import (
    compute_exact_rnea_series,
    export_trajectory_csv,
    validate_trajectory_preflight,
)
from tools.project3.scvx_avoidance import evaluate_path_clearance
from tools.project3.toppra_solver import solve_toppra


def build_table_bottle_spheres(x: float, y: float, z_top: float = 0.225, radius: float = 0.036):
    """用 4 个竖直重叠球包络直接立在桌面上的 555 mL 水瓶。"""
    zs = np.linspace(0.05, z_top - 0.025, 4)
    return [SphereObstacle(center=np.array([x, y, float(z)]), radius=radius, name=f'bottle_{i}')
            for i, z in enumerate(zs)]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=REPO / 'experiments/project3/offline_orbit_milk_demo')
    parser.add_argument('--config', type=Path, default=REPO / 'config/project3_toppra_mit.json')
    parser.add_argument('--bottle-x', type=float, default=0.23)
    parser.add_argument('--bottle-y', type=float, default=0.0)
    parser.add_argument('--bottle-top-z', type=float, default=0.225)
    args = parser.parse_args()

    cfg = json.loads(args.config.read_text())
    robot = PiperPinocchioModel()
    obstacles = build_table_bottle_spheres(args.bottle_x, args.bottle_y, args.bottle_top_z, radius=0.036)

    # 360° 立体环绕水瓶（前-左-后-右闭环）+ 切出抵达左侧牛奶预抓取位
    anchors = [
        np.array([-0.75, 1.00, -0.90, 0.00, 0.35, 0.00]),  # P0: 水瓶右侧起跑
        np.array([ 0.00, 1.38, -0.92, 0.00, 0.32, 0.00]),  # P1: 水瓶正前方外侧 (x≈0.30, z≈0.28)
        np.array([ 0.72, 1.00, -0.90, 0.00, 0.35, 0.00]),  # P2: 水瓶左侧
        np.array([ 0.00, 0.55, -0.62, 0.00, 0.25, 0.00]),  # P3: 水瓶后上方 (x≈0.12, z≈0.36)
        np.array([-0.72, 1.00, -0.90, 0.00, 0.35, 0.00]),  # P4: 回到右侧（完成整圈 360° 环绕！）
        np.array([ 0.00, 1.38, -0.92, 0.00, 0.32, 0.00]),  # P5: 再次从前方漂亮绕出
        np.array([ 0.80, 1.15, -0.95, 0.00, 0.50, 0.00]),  # P6: 左侧牛奶预抓取位！
    ]

    s_anchors = np.linspace(0.0, 1.0, len(anchors))
    spline = CubicSpline(s_anchors, np.vstack(anchors), axis=0, bc_type='not-a-knot')
    s_grid = np.linspace(0.0, 1.0, 241)
    q_path = np.clip(spline(s_grid), robot.safe_lower[None, :], robot.safe_upper[None, :])
    qp_path = spline(s_grid, 1)
    qpp_path = spline(s_grid, 2)

    min_clr = evaluate_path_clearance(robot, q_path, obstacles, z_table=0.01, safety_margin_m=0.02)
    print(f'Dense 241-pt 360-orbit spline min clearance (beyond 2cm margin): {min_clr:+.4f} m')

    # 摩擦感知动力学 TOPP-RA
    a_c, b_c, c_c = robot.path_dynamics_coefficients(q_path, qp_path, qpp_path, kinetic_nm=DEFAULT_KINETIC_NM)
    ff_lim = np.asarray(cfg['ff_limit_nm'], dtype=float)
    tot_lim = np.asarray(cfg['estimated_total_limit_nm'], dtype=float)
    tau_max = np.minimum(ff_lim, tot_lim) * 0.90

    res = solve_toppra(
        s_grid, q_path, qp_path, qpp_path,
        v_max=np.full(6, 0.80), a_max=np.full(6, 1.3),
        a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
        tau_min=-tau_max, tau_max=tau_max,
        mode='smooth', smooth_sigma=5.5, smooth_speed_scale=0.92, dt=0.005,
    )
    if not res.success:
        raise RuntimeError(f'TOPP-RA failed: {res.message}')

    tau_rnea = compute_exact_rnea_series(robot, res.q, res.dq, res.ddq)
    pf = validate_trajectory_preflight(
        robot, res.q, res.dq, res.ddq, tau_rnea,
        dt=0.005, v_limit=np.asarray(cfg['max_speed_rad_s']),
        tau_limit=np.minimum(ff_lim, tot_lim),
        obstacles=obstacles, z_table=0.01, safety_margin_m=0.02,
    )

    args.output.mkdir(parents=True, exist_ok=True)
    export_trajectory_csv(args.output / 'trajectory_smooth.csv', res.t, res.q, res.dq, res.ddq, tau_rnea)
    ee_milk = robot.ee_position(anchors[-1])
    ee_traj = np.array([robot.ee_position(q) for q in q_path])
    np.save(args.output / 'ee_orbit_path.npy', ee_traj)

    summary = {
        'demo': '360_orbit_bottle_and_milk_pregrasp',
        'bottle_obstacle_table': {'x_m': args.bottle_x, 'y_m': args.bottle_y, 'top_z_m': args.bottle_top_z},
        'start_q_rad': anchors[0].tolist(),
        'milk_pregrasp_q_rad': anchors[-1].tolist(),
        'milk_pregrasp_ee_m': ee_milk.round(4).tolist(),
        'min_clearance_beyond_2cm_margin_m': round(min_clr, 5),
        'preflight': pf,
    }
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
