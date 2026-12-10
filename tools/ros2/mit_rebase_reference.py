"""把六轴近零参考接到实测静止姿态，离线重算前馈。"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from mit_hold_core import validate_config, vector
from mit_preflight_audit import load_piper_with_gripper, rnea
from mit_ros_io import joint_limits
from mit_six_axis_rehearsal import prepare_position
from mit_six_axis_trial import load_reference


def channels(name, unit):
    return [f'{name}_j{j}_{unit}' for j in range(1, 7)]


def prepare(reference, config, measured, output, blend_s=16., *, direct=False):
    config = validate_config(config, require_review=True)
    measured = np.asarray(vector(measured, 'measured start'))
    limits = joint_limits()
    nominal = load_reference(reference, config['period_s'], limits, trial='six-axis-near-zero')
    offset = measured - nominal[0][0]
    if np.max(np.abs(offset)) > .005:
        raise ValueError('Measured pose is outside the near-zero reference neighborhood')

    q_keys, v_keys, a_keys, torque_keys = (channels(*pair) for pair in (
        ('q', 'rad'), ('dq', 'rad_s'), ('ddq', 'rad_s2'), ('tau_rnea', 'nm')))
    duration = (len(nominal)-1)*config['period_s']
    if direct:
        blend_s = duration
    if not 0. < blend_s <= duration:
        raise ValueError('Blend duration must lie within the reference duration')
    model = load_piper_with_gripper(0.)
    travel = np.asarray(nominal[-1][0]) - measured
    direction = np.sign(travel)
    with reference.open(newline='') as stream:
        reader = csv.DictReader(stream)
        names = reader.fieldnames
        rows = list(reader)

    for i, row in enumerate(rows):
        t = float(row['t_s'])
        if t >= blend_s:
            break
        u = t / blend_s
        h = u**3 * (10. - 15.*u + 6.*u*u)
        dh = 30.*u*u*(1.-u)**2 / blend_s
        ddh = 60.*u*(1.-u)*(1.-2.*u) / blend_s**2
        if direct:
            q, v, a = measured + h*travel, dh*travel, ddh*travel
        else:
            q = measured if i == 0 else np.array([float(row[k]) for k in q_keys]) + (1.-h)*offset
            v = np.array([float(row[k]) for k in v_keys]) - dh*offset
            a = np.array([float(row[k]) for k in a_keys]) - ddh*offset
        if np.any(direction*v < -1e-12):
            raise ValueError(f'Rebased reference reverses direction at {t:g} s')
        tau = rnea(q, v, a, model)
        row.update(zip(q_keys + v_keys + a_keys + torque_keys, [*q, *v, *a, *tau]))

    for row in rows:
        prepare_position([float(row[k]) for k in q_keys], limits)
        if any(abs(float(row[k])) > limit for k, limit in zip(v_keys, config['max_speed_rad_s'])):
            raise ValueError('Reference speed exceeds configured limits')
        torque_caps = map(min, zip(config['ff_limit_nm'], config['estimated_total_limit_nm']))
        if any(abs(float(row[k])) > limit for k, limit in zip(torque_keys, torque_caps)):
            raise ValueError('Reference feedforward exceeds configured limits')

    config.update(q_hold_rad=measured.tolist(), ff_nm=[float(rows[0][k]) for k in torque_keys],
                  start_tolerance_rad=.002)
    output.mkdir(parents=True, exist_ok=False)
    with (output/'reference.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=names)
        writer.writeheader()
        writer.writerows(rows)
    (output/'config.json').write_text(json.dumps(config, indent=2)+'\n')
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--start-rad', nargs=6, type=float, required=True)
    parser.add_argument('--blend-s', type=float, default=16.)
    parser.add_argument('--direct', action='store_true', help='从实测起点重新生成整条五次参考')
    args = parser.parse_args()
    config = prepare(args.reference, json.loads(args.config.read_text()), args.start_rad, args.output,
                     blend_s=args.blend_s, direct=args.direct)
    print(json.dumps({'start_rad': config['q_hold_rad'], 'initial_gravity_nm': config['ff_nm']}, indent=2))


if __name__ == '__main__':
    main()
