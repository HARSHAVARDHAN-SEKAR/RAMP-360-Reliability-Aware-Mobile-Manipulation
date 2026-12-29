#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Offline summary of the commanded centre-control response; no ROS or Gazebo."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median

from transfer_diagnostics import jaw_displacement

FINGERS = ('gripper_left_finger_joint', 'gripper_right_finger_joint')


def summarize_center(rows, report):
    if 'loaded_reference_m' not in report:
        return {'available': False, 'reason': 'No loaded grasp reference'}
    reference = [float(report['loaded_reference_m'][n]) for n in FINGERS]
    control = report['loaded_center_control']
    kp = float(control['kp_n_m'])
    kd = float(control['kd_ns_m'])
    cap = float(control['differential_cap_n'])
    nominal = float(control['nominal_closing_n'])
    if not all(map(math.isfinite, (kp, kd, cap, nominal))) or cap <= 0:
        raise ValueError('Invalid controller metadata')
    result = {'available': True, 'reference_m': reference,
              'profile': control.get('profile', 'baseline'),
              'enabled': control['enabled'], 'stages': {}}

    for phase in ('lift_plan', 'lift', 'lift_hold', 'transport', 'lower', 'seat'):
        group = [r for r in rows if r['phase'] == phase]
        if not group:
            continue
        times, centers, gaps, rates, corrections, maxima, residuals = [], [], [], [], [], [], []
        for r in group:
            t, left, right, vl, vr, correction = (
                float(r[k]) for k in ('sim_s', 'left_m', 'right_m',
                                      'left_velocity', 'right_velocity', 'center_correction_n'))
            if not all(map(math.isfinite, (t, left, right, vl, vr, correction))):
                raise ValueError('Nonfinite loaded trace sample')
            d = jaw_displacement(reference, [left, right])
            center = d['center_change_m']
            rate = (vr-vl)/2
            times.append(t)
            centers.append(center)
            gaps.append(d['gap_change_m'])
            rates.append(rate)
            corrections.append(correction)
            maxima.append(d['max_abs_m'])
            if control['enabled'] and phase in control['phases']:
                expected = max(-cap, min(cap, kp*center+kd*rate))
                ul, ur = float(r['left_command_n']), float(r['right_command_n'])
                if not all(map(math.isfinite, (ul, ur))):
                    raise ValueError('Nonfinite effort command')
                residuals.append(max(abs(correction-expected),
                                     abs(ul+nominal-expected),
                                     abs(ur+nominal+expected)))

        intervals = [b-a for a, b in zip(times, times[1:])]
        if any(dt <= 0 for dt in intervals):
            raise ValueError('Nonmonotonic trace time')
        signs = [1 if x > 0 else -1 for x in centers if x != 0]
        result['stages'][phase] = {
            'samples': len(group), 'duration_s': times[-1]-times[0],
            'sample_interval_min_s': min(intervals) if intervals else None,
            'sample_interval_median_s': median(intervals) if intervals else None,
            'sample_interval_max_s': max(intervals) if intervals else None,
            'center_min_m': min(centers), 'center_max_m': max(centers),
            'center_max_abs_m': max(map(abs, centers)),
            'center_sign_changes': sum(a != b for a, b in zip(signs, signs[1:])),
            'gap_min_m': min(gaps), 'gap_max_m': max(gaps),
            'max_abs_finger_displacement_m': max(maxima),
            'max_abs_center_velocity_m_s': max(map(abs, rates)),
            'max_abs_correction_n': max(map(abs, corrections)),
            'correction_cap_samples': sum(abs(x) >= cap-1e-12 for x in corrections),
            'max_command_equation_residual_n': max(residuals) if residuals else None,
            'all_bilateral': all(str(r['bilateral']).lower() == 'true' for r in group),
        }
    # The guard evaluates before trace logging. Keep the fault as a separate sample.
    result['fault_snapshot'] = report.get('loaded_fault_snapshot')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    report = json.loads((args.run/'approach_report.json').read_text())
    with (args.run/'approach_trace.csv').open() as f:
        summary = summarize_center(list(csv.DictReader(f)), report)
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
