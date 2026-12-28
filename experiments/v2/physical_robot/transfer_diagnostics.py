#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Offline analysis of loaded gripper motion; never commands ROS or Gazebo."""
import argparse
import csv
import json
import math
from pathlib import Path

LOADED=('lift_plan','lift','lift_hold','transport','lower')


def validate_transport_scale(value):
    value=float(value)
    if not math.isfinite(value) or not 4.<=value<=12.:
        raise ValueError('Transport time scale must be finite and between 4 and 12')
    return value


def jaw_displacement(reference, current):
    if len(reference)!=2 or len(current)!=2 or not all(map(math.isfinite,(*reference,*current))):
        raise ValueError('Invalid jaw position pair')
    dl,dr=(q-r for r,q in zip(reference,current))
    # Positive joint coordinate opens each opposing finger.
    return {'left_m':dl,'right_m':dr,'gap_change_m':dl+dr,
            'center_change_m':(dr-dl)/2,'max_abs_m':max(abs(dl),abs(dr))}


def analyze(rows):
    valid=[]
    for r in rows:
        try: q=[float(r['left_m']),float(r['right_m'])]; t=float(r['sim_s'])
        except (KeyError,ValueError,TypeError): continue
        if all(map(math.isfinite,[t,*q])): valid.append((r,t,q))
    hold=[a for a in valid if a[0]['phase']=='contact_hold']
    if not hold: raise ValueError('No valid contact_hold rows')
    _,tref,ref=hold[-1]
    result={'reference':'Last recorded contact_hold sample; approximation of original guard reference',
            'reference_sim_s':tref,'reference_left_m':ref[0],'reference_right_m':ref[1],
            'warning':'The original guard checked feedback before writing rows; the violating sample may be absent.', 'stages':{}}
    for phase in LOADED:
        group=[(r,t,q,jaw_displacement(ref,q)) for r,t,q in valid if r['phase']==phase]
        if not group: continue
        r,t,q,d=max(group,key=lambda a:a[3]['max_abs_m'])
        last=group[-1]; first=group[0]
        result['stages'][phase]={'samples':len(group),'start_sim_s':first[1],'last_sim_s':last[1],
            'start_displacement_m':first[3], 'max_displacement_sim_s':t,'max_displacement_m':d,
            'last_displacement_m':last[3], 'last_bilateral':last[0].get('bilateral'),
            'last_object_z_m':_finite(last[0].get('object_z_m'))}
    return result


def _finite(x):
    try: x=float(x)
    except (TypeError,ValueError): return None
    return x if math.isfinite(x) else None


def main():
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True); a=p.parse_args()
    with (a.run/'approach_trace.csv').open() as f: r=analyze(csv.DictReader(f))
    print(json.dumps(r,indent=2,allow_nan=False))
    out=a.run/'loaded_jaw_diagnostics.json'
    with out.open('x') as f: json.dump(r,f,indent=2,allow_nan=False); f.write('\n')

if __name__=='__main__': main()
