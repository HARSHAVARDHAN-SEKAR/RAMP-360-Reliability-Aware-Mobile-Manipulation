#!/usr/bin/env python3
"""Calibrate the fixed-model kinematic prediction, not Gazebo mission success."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'research/v2'))
from risk_models import LogisticCalibration, calibration_metrics


def load(directory):
    info = yaml.safe_load((directory/'run_info.yaml').read_text())
    with (directory/'episodes.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    if int(info['rows']) != len(rows):
        raise ValueError(f'{directory}: incomplete benchmark')
    keys = [(r['scenario'],r['episode'],r['mode'],r['level'],r['method']) for r in rows]
    if len(set(keys)) != len(keys):
        raise ValueError(f'{directory}: duplicate episode keys')
    # Detect identical scenario files in the two sets, even if copied under other names.
    hashes = {hashlib.sha256(p.read_bytes()).hexdigest()
              for p in (directory/'scenarios').glob('*.yaml')}
    if len(hashes) != int(info['n_scenarios']):
        raise ValueError(f'{directory}: missing or duplicate scenario files')
    return info, rows, hashes


def pairs(rows, mode, method='C_fixed_model'):
    # A refused task has no observed outcome. Its shadow simulation is NOT an attempt.
    eligible = [r for r in rows if r['method']==method and r['mode']==mode
                and r['attempted']=='1' and 0 <= float(r['est_success']) <= 1]
    return np.array([float(r['est_success']) for r in eligible]), np.array([int(r['success']) for r in eligible])


def evaluate(dev, test, mode):
    p,y = pairs(dev,mode)
    q,z = pairs(test,mode)
    result = {'development_n':len(p),'heldout_n':len(q),
              'development_positive':int(y.sum()),'heldout_positive':int(z.sum())}
    if len(p): result['development_raw']=calibration_metrics(p,y)
    if len(q): result['heldout_raw']=calibration_metrics(q,z)
    if min(len(p),len(q))<20 or len(set(y))!=2 or len(set(z))!=2:
        result['fit_status']='not_fit: require >=20 attempts and both labels in each set'
        return result
    model=LogisticCalibration().fit(p,y)
    result['fit_status']='fit_development_only'
    result['weights']=model.weights.tolist()
    result['heldout_calibrated']=calibration_metrics(model.predict(q),z)
    result['heldout_by_level']={}
    for level in sorted({r['level'] for r in test}):
        a,b=pairs([r for r in test if r['level']==level],mode)
        if len(a):
            result['heldout_by_level'][level]={'raw':calibration_metrics(a,b),
              'calibrated':calibration_metrics(model.predict(a),b)}
    return result


def comparison(rows):
    out=[]
    for mode,level,method in sorted({(r['mode'],r['level'],r['method']) for r in rows}):
        a=[r for r in rows if (r['mode'],r['level'],r['method'])==(mode,level,method)]
        attempted=sum(r['attempted']=='1' for r in a)
        rejected=sum(r['rejected']=='1' for r in a)
        success=sum(r['attempted']=='1' and r['success']=='1' for r in a)
        out.append(dict(mode=mode,level=level,method=method,n=len(a),attempted=attempted,
                        rejected=rejected,success=success,completion=success/len(a),
                        attempted_failure=attempted-success))
    return out


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dev',type=Path,required=True);p.add_argument('--test',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    di,d,dh=load(a.dev); ti,t,th=load(a.test)
    if di['seed']==ti['seed'] or dh & th:
        raise ValueError('development and evaluation scenarios must be disjoint')
    report={'endpoint':'kinematic execution success among attempted fixed-model goals',
            'limitations':'Not Gazebo or real grasps; conditional on attempted goals; shadow runs excluded; calibration not deployed.',
            'development_seed':di['seed'],'heldout_seed':ti['seed'],
            'modes':{m:evaluate(d,t,m) for m in ['closed_loop','open_loop']},
            'heldout_planner_comparison':comparison(t)}
    a.out.mkdir(parents=True,exist_ok=True)
    (a.out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({m:{k:v for k,v in x.items() if k not in ('heldout_by_level','development_raw','heldout_raw','heldout_calibrated')} for m,x in report['modes'].items()},indent=2))
    print('Wrote',a.out/'report.json')

if __name__=='__main__': main()
