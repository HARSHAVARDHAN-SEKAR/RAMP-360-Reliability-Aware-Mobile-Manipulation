#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Summarize every numbered trial, without pooling different protocols."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

COHORTS=[(10,14,'V1 contact touchdown'),(15,19,'V2 confirmed touchdown'),
         (20,24,'V3 deep engagement'),(25,29,'V4 force seating 3 N'),
         (30,34,'V5 preload 4 N'),(35,39,'V6 stand-off 0.25 mm'),
         (40,44,'V7 stand-off 0.10 mm')]

def load(path):
    if not path.exists(): return None
    d=json.loads(path.read_text())
    if not isinstance(d,dict): raise ValueError(f'Invalid report: {path}')
    return d

def finite(v): return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)

def row(root,n,label):
    path=root/f'pick_transfer_{n:02d}'
    rr=load(path/'repeatability_result.json') or {}
    ar=load(path/'approach_report.json') or {}
    if not rr and not ar:
        # A recorded prepare failure or interrupted invocation may have no run directory.
        for summary in root.glob('repeatability_*/summary.json'):
            found=next((x for x in (load(summary) or {}).get('trials',[]) if x.get('run_number')==n),None)
            if found is not None: rr=found; break
    outcome=rr.get('classification','unclassified' if ar else 'missing')
    if rr.get('run_number',n)!=n: raise ValueError(f'Mismatched run number {n}')
    if outcome=='passed' and (not rr.get('cleanup_ok') or ar.get('outcome')!='stationary_physical_transfer_pass'
            or ar.get('attachment_used') is not False or ar.get('simulation_only') is not True
            or ar.get('lift_evaluation',{}).get('passed') is not True
            or ar.get('placement_evaluation',{}).get('passed') is not True):
        outcome='unclassified'
    stop=(ar.get('stand_off_seating') or {}).get('first_support_observation') or (ar.get('stages',{}).get('lower') or {}).get('force_stop_observation') or {}
    lift=ar.get('lift_evaluation') or {}; place=ar.get('placement_evaluation') or {}
    loadinfo=ar.get('support_load_seating') or {}
    return {'run':n,'protocol':label,'classification':outcome,'failed_stage':ar.get('failed_stage') or rr.get('failed_stage'),
            'reason':ar.get('reason') or rr.get('reason'),'lift_passed':lift.get('passed'),
            'min_lift_mm':lift['min_object_rise_m']*1000 if finite(lift.get('min_object_rise_m')) else None,
            'placement_error_mm':place['max_horizontal_error_m']*1000 if finite(place.get('max_horizontal_error_m')) else None,
            'first_support_n':stop.get('reported_z_n'),'peak_stationary_support_n':loadinfo.get('max_stationary_reported_z_n'),
            'cleanup_ok':rr.get('cleanup_ok')}

def collect(root):
    rows=[]; cohorts=[]
    for lo,hi,label in COHORTS:
        group=[row(root,n,label) for n in range(lo,hi+1)]; rows.extend(group)
        observed=[r for r in group if r['classification']!='missing']; passed=[r for r in group if r['classification']=='passed']
        forces=[r['first_support_n'] for r in group if finite(r['first_support_n'])]
        errors=[r['placement_error_mm'] for r in passed if finite(r['placement_error_mm'])]
        cohorts.append({'protocol':label,'run_range':f'{lo}–{hi}','planned':len(group),'observed':len(observed),
                        'passed':len(passed),'missing':len(group)-len(observed),
                        'lift_passed':sum(r['lift_passed'] is True for r in group),
                        'first_support_samples':len(forces),'mean_first_support_n':statistics.mean(forces) if forces else None,
                        'mean_successful_placement_error_mm':statistics.mean(errors) if errors else None})
    integrated=[]
    for n in (1,2,3):
        m=load(root/f'integrated_mission_{n:02d}'/'integrated_mission_report.json')
        if m is None:
            summary=load(root/'integrated_summary_01_03.json') or {}
            m=next((x for x in summary.get('trials',[]) if x.get('mission_number')==n),{})
        integrated.append({'run':n,'classification':m.get('classification','missing'),
                           'passed':m.get('passed') is True and m.get('cleanup_ok') is True,
                           'reason':m.get('reason'),'failure_stage':m.get('failed_stage'),
                           'cleanup_ok':m.get('cleanup_ok')})
    return rows,cohorts,integrated

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path('results/v2_research/physical_robot'))
    p.add_argument('--out',type=Path,default=Path('results/v2_research/final_release'))
    a=p.parse_args(); rows,cohorts,integrated=collect(a.root)
    a.out.mkdir(parents=True,exist_ok=True)
    data={'cohorts':cohorts,'integrated_nominal_missions':integrated,
          'limitations':'Different fixed protocols, small nominal samples. Missing evidence is not a pass or counted as a failure. No general reliability inference.'}
    (a.out/'metrics.json').write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    with (a.out/'stationary_trials.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n'); w.writeheader(); w.writerows(rows)
    def fmt(x): return f'{x:.3f}' if finite(x) else '—'
    lines=['# RAMP-360 V2 final campaign — generated evidence','',
           'Counts retain all planned IDs; missing denotes unavailable/not attempted evidence, not an observed trial.',
           '', '| Protocol | Runs | Passes / observed | Missing | Lift passes | Mean first support (N; n) | Mean successful placement error (mm) |',
           '|---|---|---:|---:|---:|---:|---:|']
    for c in cohorts:
        lines.append(f"| {c['protocol']} | {c['run_range']} | {c['passed']}/{c['observed']} | {c['missing']} | {c['lift_passed']} | {fmt(c['mean_first_support_n'])} ({c['first_support_samples']}) | {fmt(c['mean_successful_placement_error_mm'])} |")
    lines+=['','## Integrated nominal mission','', '| Mission | Classification | Reason |','|---|---|---|']
    for m in integrated: lines.append(f"| {m['run']} | {m['classification']} | {str(m['reason'] or '—').replace('|','/').replace(chr(10),' ')} |")
    lines+=['','See stationary_trials.csv for every trial. Force observations are reported Gazebo reactions, not calibrated physical forces. Separate from V1 emulated grasp and kinematic studies.']
    (a.out/'README.md').write_text('\n'.join(lines)+'\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not installed: JSON, CSV and Markdown generated; plots skipped.')
        return
    fig,ax=plt.subplots(figsize=(11,4.6))
    labels=[c['run_range'] for c in cohorts]; n=range(len(cohorts))
    passed=[c['passed'] for c in cohorts]; other=[c['observed']-c['passed'] for c in cohorts]; missing=[c['missing'] for c in cohorts]
    ax.bar(n,passed,label='Pass',color='#277c70')
    ax.bar(n,other,bottom=passed,label='Observed, non-pass',color='#d18c56')
    ax.bar(n,missing,bottom=[p+o for p,o in zip(passed,other)],label='Missing / not attempted',color='#bfc5cd',hatch='//')
    ax.set_xticks(list(n),labels); ax.set_ylim(0,5.2); ax.set_ylabel('Number of trials'); ax.set_xlabel('Fixed-protocol cohort (run IDs)')
    ax.set_title('Stationary simulation trial outcomes — separate protocols'); ax.legend(ncol=3,loc='upper center',bbox_to_anchor=(.5,-.20),frameon=False)
    ax.spines[['top','right']].set_visible(False); ax.grid(axis='y',alpha=.2); fig.tight_layout(); fig.savefig(a.out/'stationary_cohorts.png',dpi=180); plt.close(fig)
    fig,ax=plt.subplots(figsize=(10,4.5))
    for c in cohorts:
        group=[r for r in rows if r['protocol']==c['protocol'] and finite(r['first_support_n'])]
        if group: ax.scatter([r['run'] for r in group],[r['first_support_n'] for r in group],label=c['protocol'])
    ax.axhline(4.9,ls='--',color='#ad4141',label='Stationary overload gate (4.9 N)')
    ax.set_xlabel('Run ID'); ax.set_ylabel('First reported upward support reaction (N)')
    ax.set_title('First support observation — lowering vs stationary seating')
    ax.legend(fontsize=8,frameon=False); ax.grid(alpha=.2); fig.tight_layout(); fig.savefig(a.out/'first_support.png',dpi=180); plt.close(fig)
    print('Saved report:',a.out)
if __name__=='__main__': main()
