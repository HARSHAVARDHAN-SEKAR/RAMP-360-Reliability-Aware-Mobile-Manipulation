#!/usr/bin/env python3
"""Compare pooled and condition-aware calibration on a fresh kinematic split.
Regime labels are test-harness inputs, not inferred robot measurements.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'research/v2'))
from risk_models import LogisticCalibration, calibration_metrics
from v2_calibration_study import load, pairs


def evaluate(dev, test, mode='closed_loop'):
    levels = sorted({r['level'] for r in dev})
    p, y = pairs(dev, mode)
    if len(p) < 20 or len(set(y)) != 2:
        raise ValueError('insufficient pooled development outcomes')
    pooled = LogisticCalibration().fit(p, y)
    result = {'mode': mode, 'models': {}, 'by_level': {}}
    arrays = {k: [] for k in ('raw', 'pooled', 'conditioned', 'pooled_prevalence', 'condition_prevalence', 'labels')}
    for level in sorted({r['level'] for r in test}):
        if level not in levels:
            raise ValueError(f'unseen regime: {level}')
        a, b = pairs([r for r in dev if r['level']==level], mode)
        q, z = pairs([r for r in test if r['level']==level], mode)
        if not len(q):
            continue
        if len(a) < 20 or len(set(b)) != 2:
            raise ValueError(f'{level}: insufficient development outcomes for conditioned fit')
        model = LogisticCalibration().fit(a,b)
        pred = {'raw': q, 'pooled': pooled.predict(q), 'conditioned': model.predict(q),
                'pooled_prevalence': np.full(q.shape, y.mean()),
                'condition_prevalence': np.full(q.shape, b.mean())}
        result['models'][level] = {'weights': model.weights.tolist(), 'development_n':len(a), 'development_positive':int(b.sum())}
        result['by_level'][level] = {k: calibration_metrics(v,z) for k,v in pred.items()}
        for k,v in pred.items(): arrays[k].append(v)
        arrays['labels'].append(z)
    if not arrays['labels']:
        raise ValueError('no eligible evaluation attempts')
    z = np.concatenate(arrays.pop('labels'))
    result['overall'] = {k: calibration_metrics(np.concatenate(v),z) for k,v in arrays.items()}
    result['pooled_weights'] = pooled.weights.tolist()
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('dev','exploratory','test','out'):
        p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args()
    di,d,dh=load(a.dev); ei,_,eh=load(a.exploratory); ti,t,th=load(a.test)
    if len({di['seed'],ei['seed'],ti['seed']})!=3 or dh&eh or dh&th or eh&th:
        raise ValueError('all three scenario sets must be disjoint')
    r=evaluate(d,t)
    r.update(development_seed=di['seed'],exploratory_seed=ei['seed'],test_seed=ti['seed'],
        endpoint='closed-loop kinematic execution success conditional on attempted C_fixed_model goals',
        limitation='Conditioned calibration uses known simulated noise regime; not a deployable estimator. Refusals and shadow trials excluded. No runtime policy change.')
    a.out.mkdir(parents=True,exist_ok=True)
    (a.out/'report.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    for name,m in r['overall'].items():
        print(f"{name:23s} n={m['n']} Brier={m['brier']:.5f} ECE={m['ece']:.5f} logloss={m['log_loss']:.5f}")
    print('Wrote',a.out/'report.json')

if __name__=='__main__': main()
