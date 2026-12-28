#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Simulation only. Open, replan, execute arm approach, contact hold, release.
Optional vertical lift/lower with a MoveIt-only proxy. No Gazebo attachment or navigation. Stop simulator after this test.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
from probe import ramp_target
from jaw_gravity import FingerGravity, GravityPI
from plan_pick import ARM, FINGERS
from lift_support import prepare_lift, score_lift

OPEN=.018
OPEN_TOL=.0005
MAX_EFFORT=3.
SIDES=('left','right')


def expected_pair(a,b,side,collision):
    def parts(s): return s.replace('::','/').split('/')
    def finger(s):
        p=parts(s)
        return 'ramp' in p and f'gripper_{side}_finger_link' in p and collision in p
    def obj(s): return 'target_box' in parts(s)
    return (finger(a) and obj(b)) or (finger(b) and obj(a))


def trajectory_data(data,scale=2.):
    """Strictly timed arm-only trajectory, slowed without changing waypoints."""
    jt=data['joint_trajectory']; names=jt['joint_names']; points=jt['points']
    if len(names)!=6 or set(names)!=set(ARM) or len(points)<2: raise ValueError('Not a six-joint arm trajectory')
    out=[]; prev=-1
    for p in points:
        t=p['time_from_start']; ns=int(t['sec'])*10**9+int(t['nanosec'])
        if ns<0 or ns<=prev: raise ValueError('Non-monotonic trajectory timestamps')
        prev=ns; q=list(p['positions']); v=list(p.get('velocities',[])); a=list(p.get('accelerations',[]))
        if len(q)!=6 or len(v) not in (0,6) or len(a) not in (0,6) or not all(map(math.isfinite,q+v+a)): raise ValueError('Invalid trajectory data')
        if p.get('effort'): raise ValueError('Unexpected arm effort trajectory')
        out.append((round(ns*scale),q,[x/scale for x in v],[x/scale**2 for x in a]))
    if prev<=0: raise ValueError('Zero trajectory duration')
    return names,out


def lower_preflight(path):
    names,points=trajectory_data(json.loads(path.read_text()),scale=4.)
    if any(v!=0. for v in points[0][2]+points[-1][2]):
        raise ValueError('Lower trajectory requires zero endpoint velocities')
    return {'points':len(points),'duration_s':points[-1][0]/1e9,
            'start_velocity_rad_s':points[0][2],'end_velocity_rad_s':points[-1][2],
            'passed':True}


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTolerance
    from trajectory_msgs.msg import JointTrajectoryPoint
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from nav_msgs.msg import Odometry
    from ros_gz_interfaces.msg import Contacts
    from moveit_msgs.srv import GetStateValidity
    from moveit_msgs.msg import RobotState
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True); p.add_argument('--execute-simulation',action='store_true'); p.add_argument('--lift-simulation',action='store_true'); a=p.parse_args()
    if not a.execute_simulation: p.error('Explicit --execute-simulation required; simulation only')
    run=a.run.resolve(); manifest=json.loads((run/'manifest.json').read_text())
    if manifest['mode']!='stationary_pick_plan_only': p.error('Use prepare_pick.py')
    if (run/'approach_report.json').exists() or (run/'measured_plan').exists() or (run/'approach_trace.csv').exists(): p.error('Use fresh run')
    gravity=FingerGravity(run/'robot.urdf',FINGERS)
    plan_dir=run/'measured_plan'; plan_dir.mkdir(); shutil.copyfile(run/'manifest.json',plan_dir/'manifest.json')
    rclpy.init(); node=Node('ramp_stationary_approach_contact')
    latest={}; contacts={s:(-math.inf,False) for s in SIDES}; pairs={s:set() for s in SIDES}; counts={s:0 for s in SIDES}; unexpected={s:False for s in SIDES}
    rows=[]; report={'outcome':'invalid_run','stages':{},'lift_attempted':False,'attachment_used':False,'simulation_only':True,'open_control':'PI_plus_nominal_gravity_feedforward','arm_time_scale':4.0}; phase='startup'; clock_prev=None; clock_wall=time.monotonic(); last_state=None; last_send=-math.inf; regs=[]; initial=[]; phase_start=0.; mode='open'; handle=None; pending=None; child=None; baseline_z=math.nan; loaded_fingers=None
    def sec(t): return t.sec+t.nanosec*1e-9
    def capture(k): return lambda m: latest.update({k:(m,time.monotonic())})
    def on_contact(side,m):
        counts[side]+=1; pp=[(c.collision1.name,c.collision2.name) for c in m.contacts]; pairs[side].update(pp)
        hit=[expected_pair(x,y,side,manifest['collision_names'][side]) for x,y in pp]
        if any(not x for x in hit): unexpected[side]=True
        contacts[side]=(sec(latest['clock'][0].clock) if 'clock' in latest else -math.inf,any(hit))
    subs=[node.create_subscription(Clock,'/clock',capture('clock'),qos_profile_sensor_data),node.create_subscription(JointState,'/joint_states',capture('joints'),qos_profile_sensor_data),node.create_subscription(Odometry,'/ramp/ground_truth/odom',capture('base'),qos_profile_sensor_data)]
    if a.lift_simulation: subs.append(node.create_subscription(Odometry,'/ramp/ground_truth/object',capture('object'),qos_profile_sensor_data))
    for side in SIDES: subs.append(node.create_subscription(Contacts,f'/ramp/gripper/{side}_contact',lambda m,s=side:on_contact(s,m),qos_profile_sensor_data))
    pub=node.create_publisher(Float64MultiArray,'/gripper_effort_controller/commands',10)
    action=ActionClient(node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory')
    validity=node.create_client(GetStateValidity,'/check_state_validity')
    def send(values): pub.publish(Float64MultiArray(data=list(values)))
    def state():
        js=latest['joints'][0]; return {n:(q,v) for n,q,v in zip(js.name,js.position,js.velocity)}
    def now(): return sec(latest['clock'][0].clock)
    def bilateral(): return all(hit and 0<=now()-t<=.15 for t,hit in contacts.values())
    def feedback():
        nonlocal clock_prev,clock_wall
        if not all(k in latest and time.monotonic()-latest[k][1]<=1 for k in ('clock','joints','base')): raise RuntimeError('Stale clock, joint or base feedback')
        t=now(); js=latest['joints'][0]; od=latest['base'][0]
        if clock_prev is None or t>clock_prev: clock_wall=time.monotonic()
        if (clock_prev is not None and t<clock_prev) or time.monotonic()-clock_wall>1.: raise RuntimeError('Clock reset/stalled')
        clock_prev=t
        if not -.05<=t-sec(js.header.stamp)<=.10 or abs(t-sec(od.header.stamp))>.2: raise RuntimeError('Stale simulated feedback stamps')
        st=state()
        if not all(n in st and all(map(math.isfinite,st[n])) for n in ARM+FINGERS): raise RuntimeError('Missing/nonfinite joint data')
        if any(not -.0065<=st[n][0]<=.0205 for n in FINGERS): raise RuntimeError('Finger exceeds physical travel bounds')
        bp=od.pose.pose; q=bp.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); b=manifest['start']; d=math.hypot(bp.position.x-b['x'],bp.position.y-b['y']); dy=abs(math.atan2(math.sin(yaw-b['yaw']),math.cos(yaw-b['yaw'])))
        tilt=math.acos(max(-1.,min(1.,1.-2.*(q.x*q.x+q.y*q.y))))
        if not math.isfinite(d+dy+tilt) or tilt>.02: raise RuntimeError('Base not level for nominal gravity compensation')
        if not math.isfinite(d+dy) or d>.025 or dy>.035: raise RuntimeError('Stationary base moved from nominal pose')
        if pub.get_subscription_count()==0: raise RuntimeError('Effort controller disconnected')
        return t,st,sec(js.header.stamp)
    def begin(name,kind):
        nonlocal phase,mode,phase_start,regs,initial,last_state,last_send
        phase=name; mode=kind; phase_start=now(); regs=[GravityPI(12.,25.,0.,2.) for _ in FINGERS]; initial=[state()[n][0] for n in FINGERS]; last_state=None; last_send=-math.inf
        report['stages'][name]={'started_sim_s':phase_start}
    def tick():
        nonlocal last_state,last_send
        if not rclpy.ok(): raise RuntimeError('Interrupted')
        rclpy.spin_once(node,timeout_sec=.005); t,st,stamp=feedback()
        if any(unexpected.values()): raise RuntimeError('Unexpected finger collision pair')
        if mode=='open' and phase not in ('open','release'):
            if any(abs(st[n][0]-OPEN)>OPEN_TOL for n in FINGERS):
                report['jaw_drift_snapshot']={'sim_s':t,'positions_m':{n:st[n][0] for n in FINGERS},'velocities_m_s':{n:st[n][1] for n in FINGERS},'gravity_feedforward_n':gravity.efforts(st),'arm_positions_rad':{n:st[n][0] for n in ARM},'last_command':rows[-1] if rows else None}
                raise RuntimeError('Open jaw drift during planning/execution')
            if any(hit and 0<=t-ts<=.15 for ts,hit in contacts.values()): raise RuntimeError('Premature object contact')
        if phase in ('lift_plan','lift','lift_hold','lower'):
            if not bilateral(): raise RuntimeError('Bilateral contact lost during loaded motion')
            if loaded_fingers is None or any(abs(st[n][0]-loaded_fingers[n])>.001 for n in FINGERS): raise RuntimeError('Loaded jaw displacement exceeds 1 mm')
        if t-last_send<.02 or stamp==last_state: return False
        dt=0. if last_state is None else stamp-last_state
        if not 0<=dt<=.10: raise RuntimeError('Invalid feedback interval')
        last_state=stamp; last_send=t
        bias=gravity.efforts(st)
        if mode=='open': efforts=[reg.step(ramp_target(q,OPEN,t-phase_start,.02),*st[n],dt,b) for reg,q,n,b in zip(regs,initial,FINGERS,bias)]
        else: efforts=[-min(MAX_EFFORT,.75*max(0.,t-phase_start))]*2
        send(efforts)
        rows.append(dict(phase=phase,sim_s=t,left_m=st[FINGERS[0]][0],right_m=st[FINGERS[1]][0],left_velocity=st[FINGERS[0]][1],right_velocity=st[FINGERS[1]][1],left_command_n=efforts[0],right_command_n=efforts[1],left_gravity_n=bias[0],right_gravity_n=bias[1],bilateral=bilateral(),**{n:st[n][0] for n in ARM}))
        if a.lift_simulation:
            obj=latest.get('object'); fresh=bool(obj and time.monotonic()-obj[1]<.5 and abs(t-sec(obj[0].header.stamp))<.2)
            z=float(obj[0].pose.pose.position.z) if fresh else math.nan
            rows[-1].update(object_gt_fresh=fresh and math.isfinite(z),object_z_m=z)
        return True
    def wait_condition(pred,wall):
        deadline=time.monotonic()+wall
        while time.monotonic()<deadline:
            tick()
            if pred(): return
        raise RuntimeError('Timed out in '+phase)
    def settle_open(name):
        begin(name,'open'); stable=None
        def settled():
            nonlocal stable
            st=state(); ok=all(abs(st[n][0]-OPEN)<=OPEN_TOL and abs(st[n][1])<=.025 for n in FINGERS)
            stable=(now() if stable is None else stable) if ok else None
            return stable is not None and now()-stable>=1.
        wait_condition(settled,100); report['stages'][name]['passed']=True
    def live_state():
        st=RobotState(); st.joint_state=latest['joints'][0]; st.is_diff=phase in ('lift_plan','lift','lift_hold','lower'); return st
    def call(typ,topic,req):
        cli=node.create_client(typ,topic)
        try:
            wait_condition(cli.service_is_ready,15); f=cli.call_async(req); wait_condition(f.done,45)
            if f.result() is None: raise RuntimeError('No response from '+topic)
            return f.result()
        finally: node.destroy_client(cli)
    def validate_live():
        req=GetStateValidity.Request(); req.robot_state=live_state(); req.group_name=''
        f=validity.call_async(req); wait_condition(f.done,15)
        if f.result() is None or not f.result().valid: raise RuntimeError('Measured state invalid in planning scene')
    def execute(name,path):
        nonlocal handle,pending,phase
        # Keep PI internal state across planning and arm movement.
        phase=name; report['stages'][name]={'started_sim_s':now()}
        names,points=trajectory_data(json.loads(path.read_text()),scale=4.)
        validate_live(); st=state(); error=max(abs(st[n][0]-q) for n,q in zip(names,points[0][1])); report['stages'][name]['start_error_rad']=error
        if error>.008 or any(abs(st[n][1])>.03 for n in ARM): raise RuntimeError('Live arm does not match settled planned start')
        goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=names
        for ns,q,v,acc in points:
            pt=JointTrajectoryPoint(); pt.positions=q; pt.velocities=v; pt.accelerations=acc; pt.time_from_start.sec=ns//10**9; pt.time_from_start.nanosec=ns%10**9; goal.trajectory.points.append(pt)
        goal.path_tolerance=[JointTolerance(name=n,position=.08) for n in names]; goal.goal_tolerance=[JointTolerance(name=n,position=.006,velocity=.03) for n in names]; goal.goal_time_tolerance.sec=5
        if name=='lift': report['lift_attempted']=True
        pending=action.send_goal_async(goal); wait_condition(pending.done,15); handle=pending.result(); pending=None
        if handle is None or not handle.accepted: raise RuntimeError('Arm trajectory rejected')
        f=handle.get_result_async(); wait_condition(f.done,max(90.,points[-1][0]/1e9*15+30)); result=f.result(); handle=None
        report['stages'][name].update(action_status=result.status,error_code=result.result.error_code,error_string=result.result.error_string)
        if result.status!=GoalStatus.STATUS_SUCCEEDED or result.result.error_code!=0: raise RuntimeError('Arm execution unsuccessful')
        tick(); st=state(); err=max(abs(st[n][0]-q) for n,q in zip(names,points[-1][1])); report['stages'][name]['endpoint_error_rad']=err
        if err>.008: raise RuntimeError('Measured arm endpoint mismatch')
        validate_live(); report['stages'][name]['passed']=True
    try:
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            try:
                feedback()
                if action.server_is_ready() and validity.service_is_ready(): break
            except RuntimeError: pass
        else: raise RuntimeError('Missing fresh feedback or arm/MoveIt interfaces')
        settle_open('open'); phase='measured_plan'; report['stages'][phase]={}
        with (plan_dir/'planner.log').open('x') as log:
            child=subprocess.Popen([sys.executable,str(Path(__file__).with_name('plan_measured_pick.py')),'--run',str(plan_dir)],stdout=log,stderr=subprocess.STDOUT)
            wait_condition(lambda:child.poll() is not None,180)
        if child.returncode!=0: raise RuntimeError('Measured-state planning failed; inspect measured_plan/planner.log')
        plan=json.loads((plan_dir/'pick_plan_report.json').read_text()); k=plan['selected_yaw_index']; report['stages'][phase]['passed']=True
        execute('pregrasp',plan_dir/f'pregrasp_plan_{k}.json'); execute('descent',plan_dir/f'descent_plan_{k}.json')
        if a.lift_simulation:
            # Baseline is evaluation telemetry only; never used to command motion.
            zs=[r['object_z_m'] for r in rows if r.get('object_gt_fresh') and r['phase']=='open']
            baseline_z=float(sorted(zs)[len(zs)//2]) if zs else math.nan
        begin('contact_close','close'); stable=None
        def contact_ready():
            nonlocal stable
            if now()-phase_start>8.: raise RuntimeError('Contact gate not satisfied within 8 simulation seconds')
            stable=(now() if stable is None else stable) if bilateral() else None
            return stable is not None and now()-stable>=.5 and now()-phase_start>=4.
        # Ramp to 3 N and require sustained contact at the end of closure.
        wait_condition(contact_ready,90); report['stages']['contact_close']['passed']=True
        phase='contact_hold'; report['stages'][phase]={}; hold_start=now(); hold_n=0; deadline=time.monotonic()+45
        while now()-hold_start<1.5:
            if time.monotonic()>deadline: raise RuntimeError('Hold timeout')
            if tick():
                hold_n+=1
                if not bilateral(): raise RuntimeError('Contact lost during hold')
        if hold_n<20: raise RuntimeError('Insufficient contact hold samples')
        report['stages'][phase].update(passed=True,samples=hold_n)
        if a.lift_simulation:
            loaded_fingers={n:state()[n][0] for n in FINGERS}; phase='lift_plan'; report['stages'][phase]=prepare_lift(node,call,live_state,manifest,run); report['stages'][phase]['passed']=True
            report['lower_preflight']=lower_preflight(run/'lower_plan.json')
            execute('lift',run/'lift_plan.json')
            phase='lift_hold'; hold_start=now(); wait_condition(lambda:now()-hold_start>=2.5,60); report['stages'][phase]={'passed':True}
            execute('lower',run/'lower_plan.json')
        settle_open('release')
        if a.lift_simulation:
            report['lift_evaluation']=score_lift(rows,baseline_z); report['outcome']='stationary_physical_lift_pass' if report['lift_evaluation']['passed'] else 'lift_evaluation_failed'
        else: report['outcome']='stationary_contact_hold_pass'
    except (Exception,KeyboardInterrupt) as e:
        report['reason']=str(e) or 'interrupted'; report['failed_stage']=phase
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill(); child.wait()
        if rclpy.ok():
            try:
                if pending is not None:
                    rclpy.spin_until_future_complete(node,pending,timeout_sec=2.)
                    if pending.done(): handle=pending.result()
                if handle is not None and handle.accepted:
                    f=handle.cancel_goal_async(); rclpy.spin_until_future_complete(node,f,timeout_sec=2.); report['arm_cancel_requested']=True
                for _ in range(10): send([0.,0.]); time.sleep(.025)
            except Exception as e: report['cleanup_error']=str(e)
        if rows:
            with (run/'approach_trace.csv').open('x') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        if a.lift_simulation: report['planning_proxy_requested']=True
        if a.lift_simulation and 'lift_evaluation' not in report:
            report['lift_evaluation']=score_lift(rows,baseline_z) if report['lift_attempted'] else {'passed':False,'reason':'lift not attempted'}
        report.update(contact_message_counts=counts,observed_contact_pairs={s:sorted(v) for s,v in pairs.items()},command_cap_n=MAX_EFFORT,limitations='Stationary nominal simulation only. Base GT used as setup/drift check. Contact identity and freshness gate; no measured force, payload transport, or independent watchdog. Lift mode uses a nominal MoveIt collision proxy (not a Gazebo attachment), sampled vertical clearance and offline GT scoring. Stop simulator immediately after trial.')
        (run/'approach_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n'); print(json.dumps(report,indent=2)); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['outcome'] in ('stationary_contact_hold_pass','stationary_physical_lift_pass') else 2

if __name__=='__main__': raise SystemExit(main())
