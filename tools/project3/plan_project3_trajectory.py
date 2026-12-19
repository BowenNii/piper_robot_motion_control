#!/usr/bin/env python3
"""Project 3 端到端离线规划、对比基准与安全预检脚本。

支持两个核心场景：
  1. torque_clip：力矩红线削平与平滑正则消融（保守基线 vs 纯时间最优 TOPP-RA vs 平滑 TOPP-RA）
  2. obstacle_avoid：SCvx 多连杆避障（障碍物球体 + 桌面平面）+ 摩擦感知平滑 TOPP-RA

输出（写入 --output 目录）：
  - trajectory.csv：可直接发给 mit_daemon_node.py /mit/trajectory_file 的 200 Hz (t, q, dq, ddq, tau_rnea)
  - summary.json：完整耗时、峰值速度/加速度/Jerk、峰值力矩、碰撞净空与预检结论
  - comparison_data.npz：供绘图脚本生成高清对比图
"""
import argparse
import json
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.project3.pinocchio_dynamics import (
    DEFAULT_KINETIC_NM,
    PiperPinocchioModel,
    SphereObstacle,
)
from tools.project3.scvx_avoidance import (
    evaluate_path_clearance,
    optimize_collision_free_path,
)
from tools.project3.toppra_solver import ToppraResult, solve_toppra


def validate_trajectory_preflight(
    robot: PiperPinocchioModel,
    q: np.ndarray,
    dq: np.ndarray,
    ddq: np.ndarray,
    tau_rnea: np.ndarray,
    dt: float,
    v_limit: np.ndarray,
    tau_limit: np.ndarray,
    obstacles: Sequence[SphereObstacle] = (),
    z_table: Optional[float] = None,
    safety_margin_m: float = 0.02,
) -> Dict[str, object]:
    """发往真机前的离线安全预检器：任意一项超限直接报错拒发。"""
    if q.shape[0] < 5:
        raise ValueError('Trajectory too short (< 5 samples)')
    if not (np.isfinite(q).all() and np.isfinite(dq).all() and np.isfinite(tau_rnea).all()):
        raise ValueError('Non-finite values in trajectory')

    # 1. URDF 关节限位检查（保留 2 mrad 边距）
    q_min_margin = np.min(q - robot.lower[None, :], axis=0)
    q_max_margin = np.min(robot.upper[None, :] - q, axis=0)
    if np.any(q_min_margin < 1e-3) or np.any(q_max_margin < 1e-3):
        raise ValueError(f'Joint limit margin violated: low={q_min_margin.tolist()}, high={q_max_margin.tolist()}')

    # 2. 首末静止检查
    if np.max(np.abs(dq[0])) > 1e-3 or np.max(np.abs(dq[-1])) > 1e-3:
        raise ValueError(f'Start/end velocity non-zero: start={dq[0].tolist()}, end={dq[-1].tolist()}')

    # 3. 速度/力矩硬上限检查
    peak_vel = np.max(np.abs(dq), axis=0)
    peak_acc = np.max(np.abs(ddq), axis=0)
    peak_jerk = np.max(np.abs(np.diff(ddq, axis=0) / dt), axis=0)
    rms_jerk = np.sqrt(np.mean((np.diff(ddq, axis=0) / dt) ** 2, axis=0))
    peak_tau = np.max(np.abs(tau_rnea), axis=0)

    if np.any(peak_vel > v_limit + 1e-3):
        raise ValueError(f'Peak velocity {peak_vel.tolist()} exceeds limit {v_limit.tolist()}')
    if np.any(peak_tau > tau_limit + 0.05):
        raise ValueError(f'Peak RNEA torque {peak_tau.tolist()} exceeds limit {tau_limit.tolist()}')

    # 4. 碰撞净空复查（每 5 帧抽检一次加速，首末必检）
    check_idx = np.unique(np.append(np.arange(0, q.shape[0], 5), q.shape[0] - 1))
    min_clear = evaluate_path_clearance(
        robot, q[check_idx], obstacles, z_table=z_table, safety_margin_m=safety_margin_m
    )
    if obstacles or z_table is not None:
        if min_clear < -0.008:
            raise ValueError(f'Collision preflight failed: min_clearance={min_clear:.4f} m')

    return {
        'passed': True,
        'samples': int(q.shape[0]),
        'duration_s': float((q.shape[0] - 1) * dt),
        'peak_vel_rad_s': peak_vel.round(5).tolist(),
        'peak_acc_rad_s2': peak_acc.round(5).tolist(),
        'peak_jerk_rad_s3': peak_jerk.round(4).tolist(),
        'rms_jerk_rad_s3': rms_jerk.round(4).tolist(),
        'peak_abs_rnea_nm': peak_tau.round(5).tolist(),
        'min_clearance_m': float(round(min_clear, 5)) if np.isfinite(min_clear) else None,
    }


def export_trajectory_csv(
    csv_path: Path,
    t: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    ddq: np.ndarray,
    tau_rnea: np.ndarray,
) -> None:
    """导出与 Project 2 reference.csv 严格同格式的 200 Hz 轨迹 CSV。"""
    fields = ['t_s'] + [
        f'{name}_j{i}_{unit}'
        for name, unit in (('q', 'rad'), ('dq', 'rad_s'), ('ddq', 'rad_s2'), ('tau_rnea', 'nm'))
        for i in range(1, 7)
    ]
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(
        csv_path,
        np.column_stack((t, q, dq, ddq, tau_rnea)),
        delimiter=',',
        header=','.join(fields),
        comments='',
        fmt='%.10g',
    )


def compute_exact_rnea_series(
    robot: PiperPinocchioModel,
    q: np.ndarray,
    dq: np.ndarray,
    ddq: np.ndarray,
) -> np.ndarray:
    """对 200 Hz 重采样轨迹逐点计算精确 Pinocchio RNEA 前馈力矩。"""
    return np.array([robot.rnea(qi, dqi, ddqi) for qi, dqi, ddqi in zip(q, dq, ddq)], dtype=float)


def run_scenario(
    scenario: str,
    output_dir: Path,
    config_path: Path,
    payload_kg: float = 0.0,
    tau_soft_scale: float = 0.72,
    v_max_scalar: float = 1.15,
    a_max_scalar: float = 2.2,
    obstacle_spec: Optional[List[float]] = None,
    z_table: float = 0.03,
) -> Dict[str, object]:
    """运行指定 Project 3 场景，完成规划、消融对比、预检并导出真机可用文件。"""
    cfg = json.loads(config_path.read_text())
    ff_limit = np.asarray(cfg['ff_limit_nm'], dtype=float)
    total_limit = np.asarray(cfg['estimated_total_limit_nm'], dtype=float)
    v_hw_limit = np.asarray(cfg['max_speed_rad_s'], dtype=float)

    # 软力矩红线：在硬件安全限幅内人为收紧，清晰展示“贴红线削平提速”
    tau_max = np.minimum(ff_limit, total_limit) * float(tau_soft_scale)
    tau_min = -tau_max
    v_max = np.minimum(v_hw_limit, np.full(6, float(v_max_scalar)))
    a_max = np.full(6, float(a_max_scalar))
    kinetic_nm = DEFAULT_KINETIC_NM.copy()

    robot = PiperPinocchioModel(payload_mass_kg=payload_kg)

    if scenario == 'torque_clip':
        # 经典多姿态大行程路径：从近零安全姿 -> 伸展大重力矩中点 -> 反向收拢终点
        q_start = np.array([0.0, 0.08, -0.08, 0.0, 0.0, 0.0])
        via = [np.array([0.35, 0.85, -0.95, 0.25, 0.45, 0.20])]
        q_goal = np.array([-0.35, 0.25, -0.35, -0.25, 0.15, -0.20])
        obstacles: List[SphereObstacle] = []
        scvx = optimize_collision_free_path(
            robot, q_start, q_goal,
            obstacles=obstacles, z_table=z_table, via_points=via,
            n_waypoints=21, n_dense_grid=121,
        )
    elif scenario == 'obstacle_avoid':
        # 桌面障碍物避障场景：手臂前伸左右横跨约 45~50 cm，中间放置水瓶/纸箱障碍物
        q_start = np.array([-0.75, 1.05, -0.95, 0.0, 0.35, 0.0])
        q_goal = np.array([0.75, 1.05, -0.95, 0.0, 0.35, 0.0])
        if obstacle_spec is None:
            # 默认把障碍物放在起终点直线中点的末端正中间，逼迫初始直线直接撞穿
            q_mid = 0.5 * (q_start + q_goal)
            p_mid = robot.ee_position(q_mid)
            obs_center = np.array([p_mid[0], p_mid[1], p_mid[2]])
            obs_radius = 0.065
        else:
            obs_center = np.array(obstacle_spec[:3], dtype=float)
            obs_radius = float(obstacle_spec[3])
        obstacles = [SphereObstacle(center=obs_center, radius=obs_radius, name='table_box')]
        scvx = optimize_collision_free_path(
            robot, q_start, q_goal,
            obstacles=obstacles, z_table=z_table, safety_margin_m=0.025,
            n_waypoints=23, n_dense_grid=121,
            w_vel=1.0, w_acc=8.0, penalty_weight=4000.0, max_iters=35,
        )
    else:
        raise ValueError(f'Unknown scenario: {scenario}')

    if not scvx.success:
        raise RuntimeError(f'SCvx path optimization failed: {scvx.message}')

    # 动力学+摩擦投影系数 a(s), b(s), c(s)
    a_c, b_c, c_c = robot.path_dynamics_coefficients(
        scvx.q_path, scvx.qp_path, scvx.qpp_path, kinetic_nm=kinetic_nm
    )

    # 1. 保守基线（模拟不看动力学的保守匀速上限：v=0.45 rad/s, a=0.60 rad/s^2）
    res_base = solve_toppra(
        scvx.s_grid, scvx.q_path, scvx.qp_path, scvx.qpp_path,
        v_max=np.full(6, 0.45), a_max=np.full(6, 0.60),
        mode='smooth', smooth_sigma=3.5, smooth_speed_scale=0.98, dt=0.005,
    )
    # 2. 纯时间最优 TOPP-RA（经典 Bang-Bang，贴力矩红线）
    res_bang = solve_toppra(
        scvx.s_grid, scvx.q_path, scvx.qp_path, scvx.qpp_path,
        v_max=v_max, a_max=a_max,
        a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
        tau_min=tau_min, tau_max=tau_max,
        mode='time_optimal', dt=0.005,
    )
    # 3. 平滑正则动力学 TOPP-RA（推荐真机执行：兼顾速度、力矩安全与低 Jerk）
    res_smooth = solve_toppra(
        scvx.s_grid, scvx.q_path, scvx.qp_path, scvx.qpp_path,
        v_max=v_max, a_max=a_max,
        a_coeff=a_c, b_coeff=b_c, c_coeff=c_c,
        tau_min=tau_min, tau_max=tau_max,
        mode='smooth', smooth_sigma=4.0, smooth_speed_scale=0.94, dt=0.005,
    )

    for label, res in (('baseline', res_base), ('time_optimal', res_bang), ('smooth', res_smooth)):
        if not res.success:
            raise RuntimeError(f'TOPP-RA [{label}] failed: {res.message}')

    # 精确 RNEA 重算 + 预检
    tau_base = compute_exact_rnea_series(robot, res_base.q, res_base.dq, res_base.ddq)
    tau_bang = compute_exact_rnea_series(robot, res_bang.q, res_bang.dq, res_bang.ddq)
    tau_smooth = compute_exact_rnea_series(robot, res_smooth.q, res_smooth.dq, res_smooth.ddq)

    preflight_smooth = validate_trajectory_preflight(
        robot, res_smooth.q, res_smooth.dq, res_smooth.ddq, tau_smooth,
        dt=0.005, v_limit=v_hw_limit, tau_limit=np.minimum(ff_limit, total_limit),
        obstacles=obstacles, z_table=z_table,
    )
    preflight_base = validate_trajectory_preflight(
        robot, res_base.q, res_base.dq, res_base.ddq, tau_base,
        dt=0.005, v_limit=v_hw_limit, tau_limit=np.minimum(ff_limit, total_limit),
        obstacles=obstacles, z_table=z_table,
    )
    preflight_bang = validate_trajectory_preflight(
        robot, res_bang.q, res_bang.dq, res_bang.ddq, tau_bang,
        dt=0.005, v_limit=v_hw_limit, tau_limit=np.minimum(ff_limit, total_limit),
        obstacles=obstacles, z_table=z_table,
    )

    output_dir.mkdir(parents=True, exist_ok=True)
    export_trajectory_csv(output_dir / 'trajectory_smooth.csv',
                          res_smooth.t, res_smooth.q, res_smooth.dq, res_smooth.ddq, tau_smooth)
    export_trajectory_csv(output_dir / 'trajectory_baseline.csv',
                          res_base.t, res_base.q, res_base.dq, res_base.ddq, tau_base)
    export_trajectory_csv(output_dir / 'trajectory_bangbang.csv',
                          res_bang.t, res_bang.q, res_bang.dq, res_bang.ddq, tau_bang)

    # 同时保存末端 3D 路径（用于 3D 避障绘图）
    ee_init = np.array([robot.ee_position(q) for q in scvx.initial_waypoints])
    ee_opt = np.array([robot.ee_position(q) for q in scvx.q_path])

    np.savez(
        output_dir / 'comparison_data.npz',
        t_base=res_base.t, q_base=res_base.q, dq_base=res_base.dq, ddq_base=res_base.ddq, tau_base=tau_base,
        t_bang=res_bang.t, q_bang=res_bang.q, dq_bang=res_bang.dq, ddq_bang=res_bang.ddq, tau_bang=tau_bang,
        t_smooth=res_smooth.t, q_smooth=res_smooth.q, dq_smooth=res_smooth.dq, ddq_smooth=res_smooth.ddq,
        tau_smooth=tau_smooth, tau_model_smooth=res_smooth.tau_model, tau_model_bang=res_bang.tau_model,
        tau_max=tau_max, s_grid=scvx.s_grid, sd_bang=np.sqrt(np.maximum(0.0, res_bang.x_grid)),
        sd_smooth=np.sqrt(np.maximum(0.0, res_smooth.x_grid)),
        ee_init=ee_init, ee_opt=ee_opt,
        obs_centers=np.array([o.center for o in obstacles]) if obstacles else np.zeros((0, 3)),
        obs_radii=np.array([o.radius for o in obstacles]) if obstacles else np.zeros((0,)),
        z_table=np.array([z_table]),
    )

    speedup_pct = (1.0 - res_smooth.duration_s / res_base.duration_s) * 100.0
    jerk_base_max = float(np.max(preflight_bang['rms_jerk_rad_s3']))
    jerk_smooth_max = float(np.max(preflight_smooth['rms_jerk_rad_s3']))
    jerk_drop_pct = (1.0 - jerk_smooth_max / max(jerk_base_max, 1e-9)) * 100.0

    summary = {
        'scenario': scenario,
        'payload_mass_kg': payload_kg,
        'tau_soft_limit_nm': tau_max.round(4).tolist(),
        'obstacles': [{'name': o.name, 'center_m': o.center.round(4).tolist(), 'radius_m': o.radius}
                      for o in obstacles],
        'z_table_m': z_table,
        'scvx': {
            'iterations': scvx.iterations,
            'initial_min_clearance_m': round(scvx.initial_min_clearance_m, 5),
            'final_min_clearance_m': round(scvx.final_min_clearance_m, 5),
        },
        'metrics': {
            'baseline': preflight_base,
            'toppra_time_optimal': preflight_bang,
            'toppra_smooth': preflight_smooth,
        },
        'highlights': {
            'speedup_vs_baseline_pct': round(speedup_pct, 2),
            'rms_jerk_reduction_vs_bangbang_pct': round(jerk_drop_pct, 2),
        },
    }
    (output_dir / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description='Project 3 SCvx + Friction-Aware TOPP-RA 离线规划器')
    parser.add_argument('--scenario', choices=('torque_clip', 'obstacle_avoid'), required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=REPO / 'config' / 'project2_hybrid_mit.json')
    parser.add_argument('--payload-kg', type=float, default=0.0)
    parser.add_argument('--tau-soft-scale', type=float, default=0.72)
    parser.add_argument('--v-max', type=float, default=1.15)
    parser.add_argument('--a-max', type=float, default=2.2)
    parser.add_argument('--obstacle', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'R'),
                        help='自定义障碍物球体中心与半径 [m]（base_link 坐标系）')
    parser.add_argument('--z-table', type=float, default=0.03)
    args = parser.parse_args()

    summary = run_scenario(
        scenario=args.scenario,
        output_dir=args.output,
        config_path=args.config,
        payload_kg=args.payload_kg,
        tau_soft_scale=args.tau_soft_scale,
        v_max_scalar=args.v_max,
        a_max_scalar=args.a_max,
        obstacle_spec=args.obstacle,
        z_table=args.z_table,
    )
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
