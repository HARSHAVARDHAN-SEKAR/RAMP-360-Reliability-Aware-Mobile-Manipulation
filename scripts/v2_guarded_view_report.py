#!/usr/bin/env python3
"""Compare three complete matched trial sets, without silently ignoring failed missions."""
import argparse
import json
from collections import Counter
from pathlib import Path
import re
from statistics import mean, median
from v2_view_ablation_report import load_rows, summarize


def evaluate(root, seeds, scenarios):
    expected = {(s, k) for s in scenarios for k in seeds}
    if not expected:
        raise ValueError('empty trial set')
    rows = {}
    result = {}
    for mode in ('fixed', 'active', 'guarded'):
        folder = root / mode
        rows[mode] = load_rows(folder / 'mission.csv', expected)
        stats = summarize(rows[mode], folder / 'logs')
        events = Counter()
        for sc, seed in sorted(expected):
            path = folder / 'logs' / f'{sc}_robust_recover_stale_prior_{seed}.log'
            log = path.read_text()
            selections = re.findall(r'V2_VIEW selection=(\w+)', log)
            outcomes = re.findall(r'V2_VIEW_RESULT selection=(\w+) outcome=(\w+) wall_s=([\d.]+)', log)
            guard = [int(x) for x in re.findall(r'V2_VIEW_GUARD used=(\d+)', log)]
            if mode == 'guarded':
                if len(guard) != len(selections) or (guard and max(guard) != selections.count('active')):
                    raise ValueError(f'guard instrumentation mismatch: {path}')
                if selections.count('active') > 2:
                    raise ValueError(f'active selection budget exceeded: {path}')
            elif guard:
                raise ValueError(f'guard unexpectedly enabled: {path}')
            if mode == 'fixed' and selections:
                raise ValueError(f'fixed mode selected active views: {path}')
            if len(outcomes) < len(selections):
                raise ValueError(f'missing view result logs: {path}')
            for choice, outcome, _ in outcomes:
                events[f'{choice}/{outcome}'] += 1
        stats['view_result_events'] = dict(events)
        result[mode] = stats
    for a,b in [('fixed','active'),('fixed','guarded'),('active','guarded')]:
        durations = [float(rows[b][k]['recovery_s'])-float(rows[a][k]['recovery_s']) for k in expected]
        both = [k for k in expected if rows[a][k]['outcome']==rows[b][k]['outcome']=='success']
        mission = [float(rows[b][k]['mission_s'])-float(rows[a][k]['mission_s']) for k in both]
        result[f'{b}_minus_{a}'] = {
            'paired_outcomes': dict(Counter(f"{rows[a][k]['outcome']} -> {rows[b][k]['outcome']}" for k in expected)),
            'mean_recovery_delta_s_all': mean(durations),
            'median_recovery_delta_s_all': median(durations),
            'mean_mission_delta_s_both_success': mean(mission) if mission else None,
            'n_both_success': len(both),
        }
    result['limitation'] = 'Matched scenario and planner seeds, not deterministic identical Gazebo execution. Guard limits active choices only; fixed fallback and motion execution may still be slow. Pilot; no causal isolation of guard components.'
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--seeds', nargs='+', required=True)
    p.add_argument('--scenarios', nargs='+', required=True)
    a=p.parse_args()
    r=evaluate(a.root,a.seeds,a.scenarios)
    output=json.dumps(r,indent=2,allow_nan=False)+'\n'
    (a.root/'report.json').write_text(output)
    print(output,end='')

if __name__ == '__main__':
    main()
