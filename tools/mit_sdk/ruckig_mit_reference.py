"""生成 J4 小幅 MIT 对照参考和 Pinocchio 前馈，纯离线。"""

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
AXIS = 3


def scalar_reference(prefix, start, goal, limits):
    source = Path(__file__).with_name('ruckig_scalar_reference.cpp')
    lib_root = prefix/'lib'
    multiarch = sysconfig.get_config_var('MULTIARCH')
    lib_dirs = (lib_root, lib_root/multiarch) if multiarch else (lib_root,)
    library = next((p/'libruckig.so' for p in lib_dirs if (p/'libruckig.so').is_file()), None)
    if library is None:
        raise FileNotFoundError(f'Ruckig shared library under {lib_root}')
    with tempfile.TemporaryDirectory(prefix='piper_ruckig_') as tmp:
        exe = Path(tmp)/'ruckig_reference'
        subprocess.run(['c++', '-std=c++17', '-O2', '-I', str(prefix/'include'), str(source),
                        str(library), f'-Wl,-rpath,{library.parent}', '-o', str(exe)], check=True)
        result = subprocess.run([str(exe), *(str(x) for x in (start, goal, *limits))],
                                check=True, capture_output=True, text=True)
        return np.loadtxt(io.StringIO(result.stdout), delimiter=',')


def prepare(config, output, prefix, delta, limits):
    if not np.isfinite([delta, *limits]).all() or delta == 0. or any(x <= 0. for x in limits):
        raise ValueError('Use a finite nonzero move and positive trajectory limits')
    model = GripperImpedance(config['kp'], config['kd'])
    start = model.check_q(config['q_hold_rad'])
    goal = start.copy()
    goal[AXIS] += delta
    model.check_q(goal)
    samples = scalar_reference(prefix, start[AXIS], goal[AXIS], limits)
    time, angle, velocity, acceleration = samples.T
    np.testing.assert_allclose(time, np.arange(len(time))*PERIOD_S, rtol=0, atol=1e-10)
    np.testing.assert_allclose(samples[[0, -1], 1:], [[start[AXIS], 0., 0.], [goal[AXIS], 0., 0.]],
                               rtol=0, atol=1e-9)
    if np.any(np.sign(delta)*np.diff(angle) < -1e-10):
        raise ValueError('J4 reference moved against the requested direction')
    peaks = np.array([max(abs(velocity)), max(abs(acceleration)), max(abs(np.diff(acceleration)/PERIOD_S))])
    if np.any(peaks > np.asarray(limits)+1e-9):
        raise ValueError('Sampled trajectory exceeds requested kinematic limits')

    positions = np.tile(start, (len(time), 1))
    speeds, accelerations = np.zeros_like(positions), np.zeros_like(positions)
    positions[:, AXIS], speeds[:, AXIS], accelerations[:, AXIS] = angle, velocity, acceleration
    feedforward = np.array([model.pin.rnea(model.model, model.data, model.check_q(q), dq, ddq).copy()
                             for q, dq, ddq in zip(positions, speeds, accelerations)])
    torque_peaks = np.max(np.abs(feedforward), axis=0)
    limits_nm = np.minimum(config['ff_limit_nm'], config['estimated_total_limit_nm'])
    if np.any(torque_peaks > limits_nm):
        raise ValueError('Nominal feedforward exceeds existing trial command bounds')

    report = {
        'offline_only': True, 'hardware_commands': 0, 'joint': 'J4', 'period_s': PERIOD_S,
        'start_rad': start.tolist(), 'goal_rad': goal.tolist(), 'duration_s': float(time[-1]),
        'samples': len(time), 'kp': model.K.tolist(), 'kd': model.B.tolist(),
        'pinocchio_version': model.pin.__version__, 'urdf': str(model.source),
        'j4_limits_velocity_acceleration_jerk': list(limits),
        'j4_sampled_peaks_velocity_acceleration_jerk': peaks.tolist(),
        'peak_abs_rnea_nm': torque_peaks.tolist(),
        'j4_start_end_gravity_nm': feedforward[[0, -1], AXIS].tolist(),
    }
    output.mkdir(parents=True, exist_ok=False)
    fields = ['t_s']+[f'{name}_j{i}_{unit}' for name, unit in (
        ('q', 'rad'), ('dq', 'rad_s'), ('ddq', 'rad_s2'), ('tau_rnea', 'nm')) for i in range(1, 7)]
    np.savetxt(output/'reference.csv', np.column_stack((time, positions, speeds, accelerations, feedforward)),
               delimiter=',', header=','.join(fields), comments='', fmt='%.17g')
    (output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--ros-prefix', type=Path, default=Path('/opt/ros/jazzy'))
    parser.add_argument('--delta-rad', type=float, default=.02)
    parser.add_argument('--max-speed-rad-s', type=float, default=.06)
    parser.add_argument('--max-accel-rad-s2', type=float, default=.30)
    parser.add_argument('--max-jerk-rad-s3', type=float, default=2.)
    args = parser.parse_args()
    limits = (args.max_speed_rad_s, args.max_accel_rad_s2, args.max_jerk_rad_s3)
    report = prepare(json.loads(args.config.read_text()), args.output, args.ros_prefix, args.delta_rad, limits)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
