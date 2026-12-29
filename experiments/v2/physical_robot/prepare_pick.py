#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Prepare stationary pickup commissioning (nominal scenario, no execution)."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import yaml
from grasp_engagement import deep_geometry, PROFILE


def relative_position(p, base):
    x, y = p[0] - base['x'], p[1] - base['y']
    c, s = math.cos(base['yaw']), math.sin(base['yaw'])
    return [c*x+s*y, -s*x+c*y, p[2]]


def pickup_geometry(scenario, base, depth=.03, approach=.12):
    obj=scenario['object']
    xyz=relative_position(obj['position'],base)
    grasp=[xyz[0],xyz[1],xyz[2]+obj['size'][2]/2-depth]
    pre=grasp.copy(); pre[2]+=approach
    boxes=[]
    for box in scenario['boxes']:
        lo,hi=box['min'],box['max']
        center=[(a+b)/2 for a,b in zip(lo,hi)]
        boxes.append(dict(name=box['name'],position=relative_position(center,base),size=[b-a for a,b in zip(lo,hi)],yaw=-base['yaw']))
    boxes.append(dict(name='target_box',position=xyz,size=obj['size'],yaw=obj['yaw']-base['yaw']))
    return dict(pregrasp=pre,grasp=grasp,tool_yaw=obj['yaw']-base['yaw'],boxes=boxes)


def main():
    from ament_index_python.packages import get_package_share_directory as share
    p=argparse.ArgumentParser(); p.add_argument('--out',type=Path,required=True)
    p.add_argument('--x',type=float,required=True); p.add_argument('--y',type=float,required=True); p.add_argument('--yaw-deg',type=float,required=True)
    p.add_argument('--support-touchdown',action='store_true')
    p.add_argument('--deep-grasp',action='store_true',help='Opt-in 70 mm nominal engagement, same pregrasp')
    a=p.parse_args(); base=dict(x=a.x,y=a.y,yaw=math.radians(a.yaw_deg))
    if not all(map(math.isfinite,base.values())): p.error('Nonfinite base pose')
    out=a.out.resolve()
    sc=yaml.safe_load((Path(share('ramp_gazebo'))/'scenarios/demo_open.yaml').read_text())
    core=yaml.safe_load((Path(share('ramp_core'))/'config/ramp_core.yaml').read_text())
    g=core['planner']['grasp']
    geometry=pickup_geometry(sc,base,g['grasp_depth'],g['pregrasp_height'])
    if a.deep_grasp: geometry=deep_geometry(geometry)
    cmd=[sys.executable,str(Path(__file__).with_name('prepare.py')),'--out',str(out),'--scenario','demo_open']
    if a.support_touchdown: cmd.append('--support-touchdown')
    subprocess.run(cmd,check=True)
    manifest=json.loads((out/'manifest.json').read_text()); manifest['original_start']=manifest['start']; manifest['start']=base; manifest['mode']='stationary_pick_plan_only'; manifest['pose_source']='nominal planner goal supplied by operator'; manifest['geometry']=geometry
    if a.deep_grasp: manifest['grasp_profile']=PROFILE
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    print(json.dumps(geometry,indent=2))

if __name__=='__main__': main()
