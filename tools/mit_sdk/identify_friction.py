"""Offline six-axis friction identification from MoveJ capture and MIT traces.

Computes residual torque (SDK effort - Pinocchio RNEA) during motion to estimate
Coulomb (c_nm) and viscous (b_nm_s_rad) friction per joint under the SDK effort
convention, and outputs a JSON report for MIT feedforward design.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from reference import GripperImpedance


def identify_from_movej(capture_path, speed_threshold=0.015):
    model = GripperImpedance([10.]*6, [0.5]*6)
    cap = json.loads(Path(capture_path).read_text())
    samples = cap['samples']
    uniq = []
    last_t = None
    for s in samples:
        ts = s['joint_receive_s']
        if last_t is None or ts > last_t + 1e-6:
            uniq.append(s)
            last_t = ts
    t = np.array([s['joint_receive_s'] for s in uniq], dtype=float)
    t -= t[0]
    q = np.array([s['q'] for s in uniq], dtype=float)
    eff = np.array([s['effort'] for s in uniq], dtype=float)

    dq = np.gradient(q, t, axis=0)
    kernel = np.ones(5) / 5.0
    dq_s = np.apply_along_axis(lambda x: np.convolve(x, kernel, mode='same'), 0, dq)
    ddq_s = np.gradient(dq_s, t, axis=0)
    tau_rnea = np.array([model.pin.rnea(model.model, model.data, model.check_q(qi), dqi, ddqi).copy()
                         for qi, dqi, ddqi in zip(q, dq_s, ddq_s)])
    resid = eff - tau_rnea

    joints = []
    recommended_coulomb = []
    recommended_viscous = []
    for j in range(6):
        sign = 1.0 if (q[-1, j] - q[0, j]) >= 0.0 else -1.0
        moving = (sign * dq_s[:, j]) > speed_threshold
        first_idx = int(np.argmax(moving)) if np.any(moving) else len(t)
        bk_peak = float(np.max(sign * resid[:max(1, first_idx + 10), j]))
        r_m = sign * resid[moving, j]
        v_abs = np.abs(dq_s[moving, j])
        med = float(np.median(r_m))
        p25, p75 = [float(x) for x in np.percentile(r_m, [25, 75])]
        A = np.column_stack([np.ones_like(v_abs), v_abs])
        coef, _, _, _ = np.linalg.lstsq(A, r_m, rcond=None)
        fit_c = float(coef[0])
        fit_b = float(max(0.0, coef[1]))
        # Conservative initial feedforward: 75% of fitted Coulomb (clipped to [0, median])
        rec_c = round(max(0.0, min(fit_c, med) * 0.75), 3)
        rec_b = round(min(fit_b, 1.0), 3)
        recommended_coulomb.append(rec_c)
        recommended_viscous.append(rec_b)
        joints.append({
            'joint': f'J{j+1}',
            'direction': int(sign),
            'moving_samples': int(np.sum(moving)),
            'peak_speed_rad_s': float(np.max(np.abs(dq_s[:, j]))),
            'residual_median_nm': med,
            'residual_iqr_nm': [p25, p75],
            'breakaway_peak_nm': bk_peak,
            'fit_coulomb_nm': fit_c,
            'fit_viscous_nm_s_rad': float(coef[1]),
            'recommended_coulomb_nm': rec_c,
            'recommended_viscous_nm_s_rad': rec_b,
        })

    return {
        'source': str(capture_path),
        'unique_samples': len(uniq),
        'duration_s': float(t[-1]),
        'speed_threshold_rad_s': speed_threshold,
        'note': 'Residual = SDK effort - Pinocchio RNEA. Use as same-convention feedforward starting point.',
        'joints': joints,
        'recommended_coulomb_nm': recommended_coulomb,
        'recommended_viscous_nm_s_rad': recommended_viscous,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    report = identify_from_movej(args.capture)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({
        'recommended_coulomb_nm': report['recommended_coulomb_nm'],
        'recommended_viscous_nm_s_rad': report['recommended_viscous_nm_s_rad'],
    }, indent=2))


if __name__ == '__main__':
    main()
