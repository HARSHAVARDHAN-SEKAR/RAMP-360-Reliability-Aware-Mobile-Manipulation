#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Isolated simulation-only nominal drive, observe, grasp and same-counter place."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
import yaml
from repeat_stationary_transfer import LAB, start_process, stop_group, wait_process, write_json
from integrated_mission_support import mission_pass

def commands(run,sc,gui):
    py=sys.executable; start=sc['start']
    return {
        'prepare':[py,str(LAB/'prepare_pick.py'),'--out',str(run),
                   '--x',str(start['x']),'--y',str(start['y']),'--yaw-deg',str(math.degrees(start['yaw'])),
                   '--support-touchdown','--deep-grasp'],
        'gazebo':['ros2','launch',str(LAB/'physical_robot.launch.py'),f'run_dir:={run}',f'gui:={str(gui).lower()}'],
        'nav':['ros2','launch',str(LAB/'integrated_navigation.launch.py')],
        'navigate':[py,str(LAB/'navigate_to_pick.py'),'--run',str(run),'--execute-simulation'],
        'moveit':['ros2','launch',str(LAB/'pick_planning.launch.py'),f'run_dir:={run}'],
        'approach':[py,str(LAB/'approach_contact.py'),'--run',str(run),'--execute-simulation',
                    '--lift-simulation','--transfer-simulation','--transport-time-scale','8',
                    '--lower-time-scale','16','--center-control','--center-profile','low-bandwidth',
                    '--support-touchdown','--confirmed-touchdown','--stable-startup',
                    '--support-wrench-diagnostics','--force-seating'],
    }

def run_trial(root,n,sc,gui):
    run=root/f'integrated_mission_{n:02d}'; env=dict(os.environ,ROS_DOMAIN_ID=str(150+n),
        GZ_PARTITION=f'ramp_v2_integrated_{n:02d}',PYTHONUNBUFFERED='1')
    report={'passed':False,'mission_number':n,'simulation_only':True,'classification':'infrastructure_error',
            'protocol':'v4_3N_force_seating_fresh_vision','scope':'drive unloaded; stationary same-counter transfer',
            'ros_domain_id':env['ROS_DOMAIN_ID'],'gz_partition':env['GZ_PARTITION']}
    procs=[]; interrupted=False; begin=time.monotonic(); cmd=commands(run,sc,gui)
    def launch(c,log):
        p=start_process(c,log,env); procs.append(p); return p
    def load(name):
        p=run/name
        return json.loads(p.read_text()) if p.is_file() else {}
    try:
        p=launch(cmd['prepare'],root/f'integrated_prepare_{n:02d}.log')
        if wait_process(p,180)!=0: raise RuntimeError('Preparation failed')
        write_json(run/'integrated_config.json',{'commands':cmd,'scope':report['scope'],'profile':report['protocol']})
        gz=launch(cmd['gazebo'],run/'launch.log')
        probe=[sys.executable,str(LAB/'repeat_stationary_transfer.py'),'--probe','--startup-timeout','180']
        p=launch(probe+['--probe-stage','gazebo'],run/'gazebo_readiness.log')
        if wait_process(p,190,(('Gazebo',gz),))!=0: raise RuntimeError('Gazebo readiness failed')
        nav=launch(cmd['nav'],run/'navigation_launch.log')
        watch=(('Gazebo',gz),('Navigation',nav))
        p=launch(cmd['navigate'],run/'navigation_execution.log')
        if wait_process(p,730,watch)!=0:
            report.update(classification='trial_failed',failed_stage='navigation')
            raise RuntimeError('Navigation/handoff failed; inspect navigation_report.json')
        if not load('navigation_report.json').get('passed'): raise RuntimeError('Missing successful handoff')
        # Keep the enforcing safety monitor/health running. No more nav goals.
        moveit=launch(cmd['moveit'],run/'moveit.log'); watch+=(('MoveIt',moveit),)
        p=launch(probe,run/'readiness.log')
        if wait_process(p,190,watch)!=0: raise RuntimeError('MoveIt readiness failed')
        p=launch(cmd['approach'],run/'execution.log')
        rc=wait_process(p,1500,watch)
        report['approach_returncode']=rc
        nav_data=load('navigation_report.json'); approach=load('approach_report.json')
        report['passed']=rc==0 and mission_pass(nav_data,approach)
        report['classification']='passed' if report['passed'] else 'trial_failed'
        if not report['passed']: report.update(failed_stage=approach.get('failed_stage','evaluation'),
            reason=approach.get('reason','Required mission evidence or evaluation missing'))
    except KeyboardInterrupt:
        interrupted=True; report.update(classification='interrupted',reason='Operator interrupted')
    except (RuntimeError,TimeoutError,OSError,ValueError) as e:
        report['reason']=str(e)
    finally:
        cleaned=True
        for p in reversed(procs):
            if not stop_group(p): cleaned=False
        report.update(cleanup_ok=cleaned,wall_duration_s=time.monotonic()-begin)
        if not cleaned: report.update(passed=False,classification='infrastructure_error',reason='Process cleanup not verified')
        if run.is_dir():
            for name,key in (('navigation_report.json','navigation'),('approach_report.json','approach')):
                try: report[key]=load(name)
                except (ValueError,OSError): report[key]={}
            write_json(run/'integrated_mission_report.json',report)
        print(f'Integrated mission {n}: {report["classification"]}: {report.get("reason","")}',flush=True)
    return report,interrupted

def main():
    from ament_index_python.packages import get_package_share_directory as share
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--execute-simulation',action='store_true')
    p.add_argument('--root',type=Path,default=Path('results/v2_research/physical_robot'))
    p.add_argument('--gui',action='store_true'); a=p.parse_args()
    if not a.execute_simulation: p.error('Explicit simulation execution opt-in required')
    root=a.root.resolve(); root.mkdir(parents=True,exist_ok=True)
    summary=root/'integrated_summary_01_03.json'; planned=[1,2,3]
    if summary.exists() or any((root/f'integrated_mission_{n:02d}').exists() or
            (root/f'integrated_prepare_{n:02d}.log').exists() for n in planned): p.error('Preserve existing trials; use a fresh evidence root')
    sc=yaml.safe_load((Path(share('ramp_gazebo'))/'scenarios/demo_open.yaml').read_text())
    records=[]
    def save():
        result={'planned_trials':3,'attempted_trials':len(records),'passed_trials':sum(r['passed'] for r in records),
                'all_cleanup_ok':all(r['cleanup_ok'] for r in records),'trials':records,
                'note':'Fresh independent nominal scenario starts; no retries; not loaded mobile transport or hardware validation.'}
        write_json(summary,result); return result
    save()
    for n in planned:
        r,interrupted=run_trial(root,n,sc,a.gui); records.append(r); save()
        if interrupted or not r['cleanup_ok']: break
    outcome=save()
    return 0 if outcome['passed_trials']==3 and outcome['all_cleanup_ok'] else 2
if __name__=='__main__': raise SystemExit(main())
