"""生成六轴时间同步 Ruckig 参考轨迹和 Pinocchio RNEA 前馈，纯离线。"""

import argparse
import io
import json
from pathlib import Path
import subprocess
import sysconfig
import tempfile

import numpy as np

from reference import GripperImpedance


PERIOD_S = .005


def _expand6(values, name):
    if len(values) == 1:
        return [float(values[0])] * 6
    if len(values) == 6:
        return [float(x) for x in values]
    raise ValueError(f'{name} expects 1 or 6 values, got {len(values)}')


def six_axis_reference(prefix, start, goal, max_vel, max_acc, max_jerk):
    source = Path(__file__).with_name('ruckig_six_axis_reference.cpp')
    lib_root = prefix / 'lib'
    multiarch = sysconfig.get_config_var('MULTIARCH')
    lib_dirs = (lib_root, lib_root / multiarch) if multiarch else (lib_root,)
    library = next((p / 'libruckig.so' for p in lib_dirs if (p / 'libruckig.so').is_file()), None)
    if library is None:
        raise FileNotFoundError(f'Ruckig shared library under {lib_root}')
    with tempfile.TemporaryDirectory(prefix='piper_ruckig6_') as tmp:
        exe = Path(tmp) / 'ruckig_six_axis_reference'
        subprocess.run(['c++', '-std=c++17', '-O2', '-I', str(prefix / 'include'), str(source),
                        str(library), f'-Wl,-rpath,{library.parent}', '-o', str(exe)], check=True)
        args = [str(x) for x in (*start, *goal, *max_vel, *max_acc, *max_jerk)]
        result = subprocess.run([str(exe), *args], check=True, capture_output=True, text=True)
        return np.loadtxt(io.StringIO(result.stdout), delimiter=',')


def prepare(config, output, prefix, goal, max_vel, max_acc, max_jerk):
    model = GripperImpedance(config['kp'], config['kd'])
    start = model.check_q(config['q_hold_rad'])
    goal = model.check_q(goal)
    delta = goal - start
    if not np.any(np.abs(delta) > 1e-9):
        raise ValueError('At least one joint must have nonzero displacement')
    for name, arr in (('max_vel', max_vel), ('max_acc', max_acc), ('max_jerk', max_jerk)):
        if not np.isfinite(arr).all() or any(x <= 0. for x in arr):
            raise ValueError(f'{name} must be finite and positive')

    samples = six_axis_reference(prefix, start, goal, max_vel, max_acc, max_jerk)
    time = samples[:, 0]
    positions = samples[:, 1:7]
    speeds = samples[:, 7:13]
    accelerations = samples[:, 13:19]

    np.testing.assert_allclose(time, np.arange(len(time)) * PERIOD_S, rtol=0, atol=1e-10)
    np.testing.assert_allclose(positions[0], start, rtol=0, atol=1e-9)
    np.testing.assert_allclose(positions[-1], goal, rtol=0, atol=1e-9)
    np.testing.assert_allclose(speeds[[0, -1]], 0., rtol=0, atol=1e-9)
    np.testing.assert_allclose(accelerations[[0, -1]], 0., rtol=0, atol=1e-9)

    for j in range(6):
        if abs(delta[j]) > 1e-9 and np.any(np.sign(delta[j]) * np.diff(positions[:, j]) < -1e-10):
            raise ValueError(f'J{j+1} reference reversed direction')

    peak_vel = np.max(np.abs(speeds), axis=0)
    peak_acc = np.max(np.abs(accelerations), axis=0)
    peak_jerk = np.max(np.abs(np.diff(accelerations, axis=0) / PERIOD_S), axis=0)
    if np.any(peak_vel > np.asarray(max_vel) + 1e-9):
        raise ValueError('Sampled velocity exceeds requested limit')
    if np.any(peak_acc > np.asarray(max_acc) + 1e-9):
        raise ValueError('Sampled acceleration exceeds requested limit')
    if np.any(peak_jerk > np.asarray(max_jerk) + 1e-6):
        raise ValueError('Sampled jerk exceeds requested limit')

    feedforward = np.array([model.pin.rnea(model.model, model.data, model.check_q(q), dq, ddq).copy()
                            for q, dq, ddq in zip(positions, speeds, accelerations)])
    torque_peaks = np.max(np.abs(feedforward), axis=0)
    limits_nm = np.minimum(config['ff_limit_nm'], config['estimated_total_limit_nm'])
    if np.any(torque_peaks > limits_nm):
        raise ValueError(f'Nominal feedforward {torque_peaks.tolist()} exceeds bounds {limits_nm.tolist()}')

    report = {
        'offline_only': True,
        'hardware_commands': 0,
        'kind': 'six_axis_ruckig_sync_v1',
        'period_s': PERIOD_S,
        'start_rad': start.tolist(),
        'goal_rad': goal.tolist(),
        'delta_rad': delta.tolist(),
        'duration_s': float(time[-1]),
        'samples': len(time),
        'pinocchio_version': model.pin.__version__,
        'urdf': str(model.source),
        'limits': {
            'max_velocity_rad_s': list(max_vel),
            'max_acceleration_rad_s2': list(max_acc),
            'max_jerk_rad_s3': list(max_jerk),
        },
        'sampled_peaks': {
            'velocity_rad_s': peak_vel.tolist(),
            'acceleration_rad_s2': peak_acc.tolist(),
            'jerk_rad_s3': peak_jerk.tolist(),
        },
        'peak_abs_rnea_nm': torque_peaks.tolist(),
        'start_gravity_nm': feedforward[0].tolist(),
        'end_gravity_nm': feedforward[-1].tolist(),
    }
    output.mkdir(parents=True, exist_ok=True)
    fields = ['t_s'] + [f'{name}_j{i}_{unit}' for name, unit in (
        ('q', 'rad'), ('dq', 'rad_s'), ('ddq', 'rad_s2'), ('tau_rnea', 'nm')) for i in range(1, 7)]
    np.savetxt(output / 'reference.csv',
               np.column_stack((time, positions, speeds, accelerations, feedforward)),
               delimiter=',', header=','.join(fields), comments='', fmt='%.17g')
    (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--ros-prefix', type=Path, default=Path('/opt/ros/jazzy'))
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--goal-rad', nargs=6, type=float)
    group.add_argument('--delta-rad', nargs=6, type=float)
    parser.add_argument('--max-speed-rad-s', nargs='+', type=float, default=[.05])
    parser.add_argument('--max-accel-rad-s2', nargs='+', type=float, default=[.25])
    parser.add_argument('--max-jerk-rad-s3', nargs='+', type=float, default=[1.5])
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    goal = args.goal_rad if args.goal_rad is not None else [
        a + b for a, b in zip(config['q_hold_rad'], args.delta_rad)]
    report = prepare(
        config, args.output, args.ros_prefix, goal,
        _expand6(args.max_speed_rad_s, 'max_speed'),
        _expand6(args.max_accel_rad_s2, 'max_accel'),
        _expand6(args.max_jerk_rad_s3, 'max_jerk'),
    )
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
