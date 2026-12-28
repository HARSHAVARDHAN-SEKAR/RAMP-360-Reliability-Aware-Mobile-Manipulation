#!/usr/bin/env python3
"""Audit V1 and run offline V2 diagnostics. Never changes V1 CSV files."""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'research' / 'v2'))
from risk_models import AdaptiveResidual, calibration_metrics, LogisticCalibration


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def arrival_residual(r, prefix):
    goal = np.array([float(r['goal_x']), float(r['goal_y'])])
    start = np.array([float(r['from_x']), float(r['from_y'])])
    direction = goal-start
    norm = np.linalg.norm(direction)
    if norm < 1e-6:
        direction = np.array([np.cos(float(r['goal_yaw'])), np.sin(float(r['goal_yaw']))])
    else:
        direction /= norm
    e = np.array([float(r[prefix+'_x']), float(r[prefix+'_y'])])-goal
    return np.array([direction@e, np.array([-direction[1],direction[0]])@e])


def replay(arrivals, alpha=.1):
    # Separate observations by chronological order; use past data only to predict the next row.
    # All trials are from V1 and do not simulate online changes to the chosen goal.
    oracle = AdaptiveResidual(np.array([-.084,0.]), np.eye(2)*.034**2, alpha)
    proxy = AdaptiveResidual(np.array([-.084,0.]), np.eye(2)*.034**2, alpha)
    output = []
    for r in sorted(arrivals, key=lambda r: int(r['wall_time'])):
        truth, belief = arrival_residual(r,'reached'), arrival_residual(r,'believed')
        output.append({'wall_time':r['wall_time'], 'scenario':r['scenario'], 'method':r['method'], 'task':r['task'], 'seed':r['seed'], 'truth_approach_m':float(truth[0]), 'amcl_proxy_approach_m':float(belief[0]), 'fixed_prediction_m':-.084, 'oracle_prediction_m':float(oracle.mean[0]), 'proxy_prediction_m':float(proxy.mean[0])})
        oracle.update(truth)
        proxy.update(belief)
    if not output:
        raise ValueError('no arrivals')
    truth = np.array([r['truth_approach_m'] for r in output])
    metrics = {k:float(np.sqrt(np.mean((truth-np.array([r[k] for r in output]))**2))) for k in ['fixed_prediction_m','oracle_prediction_m','proxy_prediction_m']}
    return output, {'n':len(output),'truth_mean_m':float(truth.mean()),'short_count':int((truth<0).sum()),'prediction_rmse_m':metrics,'oracle_final_mean_m':oracle.mean.tolist(),'proxy_final_mean_m':proxy.mean.tolist(),'warning':'Oracle uses simulation ground truth and is not deployable. AMCL residual is not an independent reference. This is chronological offline replay, not closed-loop planner improvement.'}


def audit_calibration(methods):
    # Prediction is for pick feasibility, not full mission success. Refused/unobserved
    # outcomes are censored; do not convert refusal into a failed executed grasp.
    selected = [r for r in methods if r['method']=='robust' and r['fault']=='none' and r['recovery']=='none' and r['pick_arrived']=='1' and 0<=float(r['pick_est_success'])<=1]
    train = [r for r in selected if int(r['seed'])<=5]
    test = [r for r in selected if int(r['seed'])>5]
    def xy(rs): return ([float(r['pick_est_success']) for r in rs],[int(r['picked']) for r in rs])
    result = {'eligible':len(selected), 'excluded_robust_rows':sum(r['method']=='robust' for r in methods)-len(selected),'endpoint':'picked given recorded arrival; not overall task completion','split':'seeds 1-5 development; seeds 6+ held-out, same worlds','train_raw':calibration_metrics(*xy(train)) if train else None,'test_raw':calibration_metrics(*xy(test)) if test else None}
    if not train or not test or len(set(xy(train)[1]))<2 or len(set(xy(test)[1]))<2:
        result['fit_status']='not_fit: both development and held-out sets must contain both labels; collect more varied attempts'
    else:
        cal = LogisticCalibration().fit(*xy(train))
        result['fit_status']='fit_offline_only'
        result['weights']=cal.weights.tolist()
        result['test_calibrated']=calibration_metrics(cal.predict(xy(test)[0]),xy(test)[1])
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',type=Path,default=Path('results/pc_validation/benchmark'))
    ap.add_argument('--out',type=Path,default=Path('results/v2_research/replay'))
    args=ap.parse_args()
    if args.input.resolve()==args.out.resolve():
        raise ValueError('output must be separate from V1 input')
    methods=rows(args.input/'gazebo_trials.csv')
    faults=rows(args.input/'faults.csv')
    arrivals=rows(args.input/'arrivals.csv')
    if not (methods and faults and arrivals): raise ValueError('empty V1 dataset')
    def counts(rs): return {'n':len(rs),'success':sum(r['outcome']=='success' for r in rs),'refused':sum(r['outcome']=='refused' for r in rs)}
    data, residual_report = replay(arrivals)
    report={'baseline':{m:counts([r for r in methods if r['method']==m]) for m in sorted(set(r['method'] for r in methods))},'recovery':counts([r for r in faults if r['recovery']=='recover']),'arrival_replay':residual_report,'pick_calibration':audit_calibration(methods)}
    args.out.mkdir(parents=True,exist_ok=True)
    with (args.out/'arrival_replay.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
    (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
if __name__=='__main__': main()
