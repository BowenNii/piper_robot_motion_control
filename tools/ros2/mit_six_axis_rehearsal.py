"""离线回放六轴 MIT 参考。读取轨迹和配置，不创建 ROS 节点或连接 CAN。"""

import argparse
import csv
import json
import math
from pathlib import Path

from mit_hold_core import FeedbackGuard, validate_config, vector
from mit_ros_io import joint_limits


def wire_position(position):
    """按 v189 的 16 位位置编码反解，用于检查预期下发位置。"""
    return -12.5 + int((position+12.5)*65535/25)*25/65535


def prepare_position(position, limits):
    """J2 零位使用最近的合法正侧编码，物理参考和 ROS 零位保持原定义。"""
    command = vector(position, 'six-axis trajectory position')
    for index, (angle, (lower, upper)) in enumerate(zip(command, limits)):
        if not lower <= angle <= upper:
            raise ValueError(f'J{index+1} reference outside URDF')
        if index == 1 and lower == 0. and wire_position(angle) < lower:
            # 0.0002 rad 位于编码 32768 的区间内，避开浮点截断边界。
            command[index] = .0002
        if not lower <= wire_position(command[index]) <= upper:
            raise ValueError(f'J{index+1} encoded reference outside URDF')
    return command


def rehearse(trajectory, base_config):
    """复用反馈守卫，以理想反馈检查整条参考、混合 PD 下发和停稳判据。"""
    config = validate_config(base_config.copy())
    period = config['period_s']
    limits = joint_limits()
    with trajectory.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('Empty trajectory')

    def channels(row, name, unit):
        return vector([float(row[f'{name}_j{j}_{unit}']) for j in range(1, 7)], name)

    start = channels(rows[0], 'q', 'rad')
    goal = channels(rows[-1], 'q', 'rad')
    if start != [0.]*6 or goal != [.3, .3, -.3, .3, .5, .3]:
        raise ValueError('Expected the reviewed zero-to-pose six-axis reference')
    config.update(q_hold_rad=start, ff_nm=channels(rows[0], 'tau_rnea', 'nm'))
    guard = FeedbackGuard(config, motion=True, j5_motor_speed_limit_rad_s=.30)
    kp, kd = config['kp'], config['kd']
    peak = [0.]*6
    first_command = None
    settled_since = None
    hold_steps = math.ceil(.3/period)+1
    for index, row in enumerate(rows+[rows[-1]]*hold_steps):
        now = index*period
        terminal = index >= len(rows)-1
        if index < len(rows) and not math.isclose(float(row['t_s']), now, rel_tol=0., abs_tol=1e-9):
            raise ValueError(f'Unexpected trajectory timestamp at sample {index}')
        q = channels(row, 'q', 'rad')
        dq = channels(row, 'dq', 'rad_s')
        ff = channels(row, 'tau_rnea', 'nm')
        position = prepare_position(q, limits)
        reference_velocity = dq.copy()
        reference_velocity[4] = 0.
        status = dict(ctrl_mode=1, arm_status=0, err_status=0, teach_status=0,
                      motion_status=0, mode_feedback=1 if index == 0 else 6,
                      joint_angle_limit=[False]*6, communication_status_joint=[False]*6)
        sample = dict(q=q, effort=ff, motor_velocity_rad_s=dq, joint_receive_s=now,
                      joint_age_s=0., status_age_s=0., header_age_s=0., status=status)
        checked = guard.check(sample, now, initial=index == 0, elapsed=now,
                              reference=(position, reference_velocity), feedforward=ff)
        torque = checked['estimated_total_nm'].copy()
        torque[4] = ff[4]  # J5 由驱动器计算 PD，其余五轴在主机计算。
        if any(abs(tau) > min(limit, encoding_limit) for tau, limit, encoding_limit in
               zip(torque, config['ff_limit_nm'], (16., 16., 16., 13.012032, 13.012032, 13.012032))):
            raise ValueError(f'Feedforward command exceeds limit at sample {index}')
        peak = [max(old, abs(tau)) for old, tau in zip(peak, torque)]
        command = dict(position_rad=position, velocity_rad_s=[0.]*6,
                       kp=[0., 0., 0., 0., kp[4], 0.],
                       kd=[0., 0., 0., 0., kd[4], 0.], torque_nm=torque)
        if first_command is None:
            first_command = command
        settled = (terminal and guard.mit_seen
                   and max(abs(actual-target) for actual, target in zip(q, goal)) <= .003
                   and max(map(abs, dq)) <= .01
                   and max(map(abs, checked['estimated_velocity_rad_s'])) <= .01)
        settled_since = (now if settled_since is None else settled_since) if settled else None
        if settled_since is not None and now-settled_since >= .3:
            break
    if settled_since is None or now-settled_since < .3:
        raise RuntimeError('Offline terminal dwell was not satisfied')
    return dict(offline_only=True, commands_sent_to_hardware=0, replay_command_groups=index+1,
                nominal_start_rad=start, target_rad=goal, ideal_terminal_dwell_s=now-settled_since,
                first_command=first_command, first_encoded_j2_rad=wire_position(first_command['position_rad'][1]),
                last_command=command, peak_feedforward_abs_nm=peak)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('base_config', type=Path)
    args = parser.parse_args()
    result = rehearse(args.trajectory, json.loads(args.base_config.read_text()))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
