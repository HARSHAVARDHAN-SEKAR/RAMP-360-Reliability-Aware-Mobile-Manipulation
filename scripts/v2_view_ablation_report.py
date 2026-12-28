#!/usr/bin/env python3
"""Validate complete matched trial sets and report task outcomes and view usage."""
import argparse
import csv
import json
from pathlib import Path
import re
from collections import Counter
from statistics import mean


def load_rows(path, expected):
    with path.open(newline='') as f: rows=list(csv.DictReader(f))
    out={}
    for r in rows:
        k=(r['scenario'],r['seed'])
        if k in out or k not in expected or (r['method'],r['recovery'],r['fault'])!=('robust','recover','stale_prior'):
            raise ValueError(f'unexpected or duplicate trial: {path} {k}')
        out[k]=r
    if set(out)!=expected:
        raise ValueError(f'incomplete trial set: {path}, missing {expected-set(out)}')
    return out


def summarize(rows, logs):
    counts=Counter(r['outcome'] for r in rows.values())
    uses=Counter(); active_trials=0
    for (scenario,seed),r in rows.items():
        p=logs/f'{scenario}_robust_recover_stale_prior_{seed}.log'
        text=p.read_text()
        if 'MISSION RESULT:' not in text: raise ValueError(f'no terminal result: {p}')
        choices=re.findall(r'V2_VIEW selection=(\w+)',text)
        uses.update(choices)
        active_trials+=int('active' in choices)
    good=[r for r in rows.values() if r['outcome']=='success']
    return {'n':len(rows),'outcomes':dict(counts),'completion':len(good)/len(rows),
            'mean_relooks':mean(float(r['n_relooks']) for r in rows.values()),
            'mean_replans':mean(float(r['n_replans']) for r in rows.values()),
            'mean_recovery_s_all':mean(float(r['recovery_s']) for r in rows.values()),
            'mean_mission_s_success':mean(float(r['mission_s']) for r in good) if good else None,
            'view_selection_events':dict(uses),'trials_with_active_selection':active_trials}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True);p.add_argument('--seeds',nargs='+',required=True)
    a=p.parse_args(); expected={(s,k) for s in ('demo_open','demo_clutter') for k in a.seeds}
    f=load_rows(a.root/'fixed/mission.csv',expected);v=load_rows(a.root/'active/mission.csv',expected)
    report={'fixed':summarize(f,a.root/'fixed/logs'),'active':summarize(v,a.root/'active/logs'),
            'paired_outcomes':dict(Counter(f"{f[k]['outcome']} -> {v[k]['outcome']}" for k in expected)),
            'limitation':'Same scenarios and planner seeds, not deterministic identical Gazebo execution. Active mode includes fallback. Small pilot; not proof of superiority.'}
    if report['fixed']['trials_with_active_selection']:
        raise ValueError('fixed arm unexpectedly used active selection')
    (a.root/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__': main()
