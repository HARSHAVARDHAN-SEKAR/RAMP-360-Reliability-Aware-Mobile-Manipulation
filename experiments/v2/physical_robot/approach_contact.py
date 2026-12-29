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
from support_wrench import reported_target_force, nominal_weight, summarize_wrenches
from support_load_seating import (LoadSeating, config as seating_config, fresh_load,
                                  supporting_stop, seat_efforts, RELEASE_MIN_FRACTION, LOAD_OVERLOAD_FRACTION)
from grasp_engagement import PROFILE as DEEP_PROFILE
from grasp_preload import HIGH_CLOSING_N, CLOSE_RATE_N_S, close_ramp_duration, profile as preload_profile
from finger_contact_wrench import finger_wrench, trace_fields
from jaw_gravity import FingerGravity, GravityPI
from plan_pick import ARM, FINGERS
from plan_measured_pick import yaw_candidates
from lift_support import prepare_lift, score_lift, verify_stand_off_endpoint
from stand_off_seating import config as stand_off_config, stand_off_at_rest
from transport_support import score_placement, transfer_goal
from transfer_diagnostics import jaw_displacement, validate_transport_scale
from feedback_sync import (FeedbackStampSkew, check_feedback_stamps, recover_open_feedback,
                           OPEN_RETRY_WALL_S, OPEN_RETRY_SIM_S, OPEN_RETRY_CALLBACKS,
                           INITIAL_RETRY_WALL_S, INITIAL_RETRY_SIM_S, INITIAL_RETRY_CALLBACKS,
                           StartupFeedbackGate)
from support_touchdown import (SUPPORT_CONFIG, SUPPORT_TOPIC, SupportContact,
                              TouchdownSettle, TouchdownConfirmation, validate_lower_scale, arm_at_rest)
from loaded_center import (center_active, center_efforts, center_profile, CENTER_PROFILES,
                           CENTER_CAP_N, MAX_CENTER_EFFORT_N)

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


def lower_preflight(path,scale=4.):
    names,points=trajectory_data(json.loads(path.read_text()),scale=scale)
    if any(v!=0. for v in points[0][2]+points[-1][2]):
        raise ValueError('Lower trajectory requires zero endpoint velocities')
    return {'points':len(points),'duration_s':points[-1][0]/1e9,
            'start_velocity_rad_s':points[0][2],'end_velocity_rad_s':points[-1][2],
            'passed':True}


def measured_plan_command(plan_dir, yaw_index=None, reference_pregrasp_run=None):
    yaw_candidates(yaw_index)
    args=[sys.executable,str(Path(__file__).with_name('plan_measured_pick.py')),'--run',str(plan_dir)]
    if yaw_index is not None:
        args.extend(['--pick-yaw-index',str(yaw_index)])
    if reference_pregrasp_run is not None:
        if yaw_index is None:
            raise ValueError('Reference pregrasp requires a fixed yaw index')
        args.extend(['--reference-pregrasp-run',str(Path(reference_pregrasp_run).resolve())])
    return args


def verify_selected_yaw(requested, selected):
    if type(selected) is not int or selected not in yaw_candidates(requested):
        raise RuntimeError('Measured plan selected an unexpected orientation')
    return selected


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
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
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True); p.add_argument('--execute-simulation',action='store_true'); p.add_argument('--lift-simulation',action='store_true'); p.add_argument('--transfer-simulation',action='store_true'); p.add_argument('--transport-time-scale',type=float,default=4.,help='Time stretch of horizontal transport only (4 to 12)'); p.add_argument('--center-control',action='store_true',help='Experimental differential effort during transport/lowering only'); p.add_argument('--center-profile',choices=tuple(CENTER_PROFILES),default='baseline',help='Opt-in centre-control gain profile'); p.add_argument('--reference-pregrasp-run',type=Path,help='Replan to a previously executed pregrasp joint endpoint for the fixed yaw'); p.add_argument('--pick-yaw-index',type=int,choices=range(4),default=None,help='Try only this measured pick orientation; refuse if unavailable'); p.add_argument('--lower-time-scale',type=float,default=4.,help='Lowering time stretch (4 to 24)'); p.add_argument('--support-touchdown',action='store_true',help='Stop lowering on direct target/counter contact')
    p.add_argument('--confirmed-touchdown',action='store_true',help='Require sustained new support hits before cancellation on existing path')
    p.add_argument('--stable-startup',action='store_true',help='Passively synchronize feedback before first effort command')
    p.add_argument('--support-wrench-diagnostics',action='store_true',help='Record support message body wrenches without using them for control')
    p.add_argument('--force-seating',action='store_true',help='Simulation-only alternative to confirmed-contact cancellation; establish stationary support load before release')
    p.add_argument('--high-preload',action='store_true',help='Opt-in simulation-only 4 N nominal preload and finger wrench diagnostics')
    p.add_argument('--stand-off-seating',action='store_true',help='Simulation-only: finish nominal stand-off path without contact, then seat while stationary')
    p.add_argument('--stand-off-profile',choices=('original','tight'),default='original',help='V7 final simulation experiment uses the tighter nominal clearance')
    a=p.parse_args()
    if a.stand_off_profile!='original' and not a.stand_off_seating:
        p.error('Stand-off profile requires stand-off seating')
    if a.stand_off_seating and not (a.high_preload and a.force_seating):
        p.error('Stand-off seating requires higher preload and force seating')
    rest_check=stand_off_at_rest if a.stand_off_seating else arm_at_rest
    if a.high_preload and not a.force_seating: p.error('Higher preload requires the force seating protocol')
    nominal_closing=HIGH_CLOSING_N if a.high_preload else MAX_EFFORT
    close_duration=close_ramp_duration(nominal_closing)
    command_cap=nominal_closing+CENTER_CAP_N if a.center_control else nominal_closing
    if a.force_seating and not (a.support_wrench_diagnostics and a.confirmed_touchdown and a.stable_startup and a.transfer_simulation):
        p.error('Force seating requires the deep engagement protocol flags')
    if a.support_wrench_diagnostics and not (a.support_touchdown and a.transfer_simulation): p.error('Wrench diagnostics require support-touchdown transfer')
    if a.confirmed_touchdown and not a.support_touchdown: p.error('Confirmed touchdown requires --support-touchdown')
    if a.reference_pregrasp_run is not None and a.pick_yaw_index is None: p.error('Reference pregrasp requires --pick-yaw-index')
    if a.center_control and not a.transfer_simulation: p.error('Centre control requires --transfer-simulation')
    if a.center_profile!='baseline' and not a.center_control: p.error('Gain profile requires --center-control')
    gains=center_profile(a.center_profile)
    try:
        transport_scale=validate_transport_scale(a.transport_time_scale)
        lower_scale=validate_lower_scale(a.lower_time_scale,a.support_touchdown)
    except ValueError as e: p.error(str(e))
    if lower_scale!=4. and not a.lift_simulation: p.error('Lower time scale requires --lift-simulation')
    if a.support_touchdown and not (a.transfer_simulation and a.center_control): p.error('Support touchdown requires transfer and centre control')
    if not a.transfer_simulation and transport_scale!=4.: p.error('Transport time scale requires --transfer-simulation')
    if a.transfer_simulation and not a.lift_simulation: p.error('Transfer requires --lift-simulation')
    if not a.execute_simulation: p.error('Explicit --execute-simulation required; simulation only')
    run=a.run.resolve(); manifest=json.loads((run/'manifest.json').read_text())
    if manifest['mode']!='stationary_pick_plan_only': p.error('Use prepare_pick.py')
    integrated='integrated_mission' in manifest
    if integrated and (not a.force_seating or a.high_preload or a.stand_off_seating or a.reference_pregrasp_run is not None):
        p.error('Integrated nominal mission requires fixed V4 protocol and fresh plans')
    if a.force_seating and manifest.get('grasp_profile')!=DEEP_PROFILE: p.error('Force seating requires the deep-engagement manifest')
    if a.support_touchdown and manifest.get('support_contact')!=SUPPORT_CONFIG: p.error('Prepare a fresh run with --support-touchdown')
    if a.center_control and not (math.isfinite(float(manifest.get('effort_limit_n',0))) and float(manifest['effort_limit_n'])>=command_cap): p.error('Manifest effort limit too low for centre control')
    if (run/'approach_report.json').exists() or (run/'measured_plan').exists() or (run/'approach_trace.csv').exists(): p.error('Use fresh run')
    gravity=FingerGravity(run/'robot.urdf',FINGERS)
    plan_dir=run/'measured_plan'; plan_dir.mkdir(); shutil.copyfile(run/'manifest.json',plan_dir/'manifest.json')
    rclpy.init(); node=Node('ramp_stationary_approach_contact')
    latest={}; contacts={s:(-math.inf,False) for s in SIDES}; pairs={s:set() for s in SIDES}; counts={s:0 for s in SIDES}; unexpected={s:False for s in SIDES}
    rows=[]; report={'outcome':'invalid_run','stages':{},'lift_attempted':False,'attachment_used':False,'simulation_only':True,'open_control':'PI_plus_nominal_gravity_feedforward','arm_time_scale':4.0,'transport_time_scale':transport_scale,'loaded_center_control':{'enabled':a.center_control,'phases':['transport','lower'],'profile':a.center_profile,'kp_n_m':gains.kp_n_m,'kd_ns_m':gains.kd_ns_m,'differential_cap_n':CENTER_CAP_N,'nominal_closing_n':nominal_closing}}; phase='startup'; clock_prev=None; clock_wall=time.monotonic(); last_state=None; last_send=-math.inf; regs=[]; initial=[]; phase_start=0.; mode='open'; handle=None; pending=None; child=None; baseline_z=math.nan; loaded_fingers=None
    report['feedback_sync']={'state_queue_depth':1,'contact_queue_depth':5,
        'open_retry_wall_s':OPEN_RETRY_WALL_S,'open_retry_sim_s':OPEN_RETRY_SIM_S,
        'open_retry_callback_limit':OPEN_RETRY_CALLBACKS,'open_recovered_skews':0,
        'open_recovery_callbacks':0,'stamp_skews_seen':0}
    if a.confirmed_touchdown: report['touchdown_policy']='confirmed_contact'
    if a.force_seating:
        report['touchdown_policy']='force_seating'
        report['support_load_seating']={'configuration':seating_config(nominal_closing),'rest_calibration_passed':False,'verified':False}
    if a.stand_off_seating:
        report['touchdown_policy']='stand_off_seating'
        report['stand_off_seating']={'configuration':stand_off_config(a.stand_off_profile)}
    if a.high_preload:
        report['grasp_preload']=preload_profile()
        report['finger_wrench_diagnostics_requested']=True
    startup_gate=StartupFeedbackGate() if a.stable_startup else None
    if startup_gate is not None:
        report['startup_sync']=startup_gate.report()
        report['feedback_sync'].update(initial_retry_wall_s=INITIAL_RETRY_WALL_S,
            initial_retry_sim_s=INITIAL_RETRY_SIM_S,
            initial_retry_callback_limit=INITIAL_RETRY_CALLBACKS,
            initial_uncommanded_recoveries=0)
    report['lower_time_scale']=lower_scale
    report['support_touchdown_requested']=a.support_touchdown
    support=SupportContact()
    weight=nominal_weight(run/'world.sdf') if a.support_wrench_diagnostics else None
    seat=None; seat_reference=None
    last_positive_stamp=None; last_positive_wall=None
    force_cache_seq=None; force_cache=None
    if 'grasp_profile' in manifest: report['grasp_profile']=manifest['grasp_profile']
    if a.support_wrench_diagnostics: report['support_wrench_diagnostics_requested']=True
    report['requested_yaw_index']=a.pick_yaw_index
    report['reference_pregrasp_run']=str(a.reference_pregrasp_run.resolve()) if a.reference_pregrasp_run else None
    def sec(t): return t.sec+t.nanosec*1e-9
    def capture(k): return lambda m: latest.update({k:(m,time.monotonic())})
    def on_contact(side,m):
        counts[side]+=1; pp=[(c.collision1.name,c.collision2.name) for c in m.contacts]; pairs[side].update(pp)
        hit=[expected_pair(x,y,side,manifest['collision_names'][side]) for x,y in pp]
        if any(not x for x in hit): unexpected[side]=True
        contacts[side]=(sec(latest['clock'][0].clock) if 'clock' in latest else -math.inf,any(hit))
        if a.high_preload: latest[side+'_wrench']=(m,time.monotonic())
    def on_support(m):
        pairs=[(c.collision1.name,c.collision2.name) for c in m.contacts]
        support.observe(pairs,now() if 'clock' in latest else -math.inf,time.monotonic())
        if a.support_wrench_diagnostics: latest['support_wrench_msg']=m
    def supported(): return support.fresh_hit(now(),time.monotonic())
    def force_sample():
        # Require both the source header and exact-pair receipt to be fresh.
        # Distinguish invalid/missing telemetry from an actual zero load.
        nonlocal force_cache_seq,force_cache,last_positive_stamp,last_positive_wall
        wall=time.monotonic()
        if not supported() or not 0<=wall-support.wall<=.2: return None,None
        if force_cache_seq!=support.messages:
            force_cache_seq=support.messages
            msg=latest.get('support_wrench_msg')
            datum=reported_target_force(msg)
            force_cache=(sec(msg.header.stamp),datum) if datum is not None else None
        if force_cache is None: return None,None
        stamp,datum=force_cache
        z=datum[0][2]
        if not fresh_load(now(),stamp,z): return None,None
        if z>=RELEASE_MIN_FRACTION*weight['weight_n']:
            last_positive_stamp=stamp; last_positive_wall=support.wall
        return stamp,z
    def recent_load():
        stamp,z=force_sample()
        if z is not None and z<RELEASE_MIN_FRACTION*weight['weight_n']: return False
        return (supported() and last_positive_stamp is not None and
                0<=now()-last_positive_stamp<=.04+1e-12 and
                0<=time.monotonic()-last_positive_wall<=.2)
    # State topics are replaceable snapshots, not events. Avoid processing
    # a queue of older snapshots when the executor has several ready topics.
    # Preserve the event/contact subscription QoS and guard tolerances.
    latest_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    subs=[node.create_subscription(Clock,'/clock',capture('clock'),latest_qos),node.create_subscription(JointState,'/joint_states',capture('joints'),latest_qos),node.create_subscription(Odometry,'/ramp/ground_truth/odom',capture('base'),latest_qos)]
    if integrated:
        from ramp_interfaces.msg import SafetyState, LocalizationHealth
        from rclpy.qos import DurabilityPolicy
        from integrated_mission_support import require_health
        from integrated_look import plan_look, observe
        subs.extend([node.create_subscription(SafetyState,'/ramp/safety/state',capture('safety'),10),
                     node.create_subscription(LocalizationHealth,'/localization_health',capture('health'),
                         QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))])
        report['integrated_mission']=True
    if a.lift_simulation: subs.append(node.create_subscription(Odometry,'/ramp/ground_truth/object',capture('object'),latest_qos))
    if a.support_touchdown: subs.append(node.create_subscription(Contacts,SUPPORT_TOPIC,on_support,qos_profile_sensor_data))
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
        try: check_feedback_stamps(t,sec(js.header.stamp),sec(od.header.stamp))
        except FeedbackStampSkew as exc:
            report['feedback_sync']['stamp_skews_seen']+=1
            report['feedback_sync']['last_skew']={**exc.snapshot,'phase':phase,
                'receipt_wall_ages_s':{k:time.monotonic()-latest[k][1] for k in ('clock','joints','base')}}
            raise
        st=state()
        if not all(n in st and all(map(math.isfinite,st[n])) for n in ARM+FINGERS): raise RuntimeError('Missing/nonfinite joint data')
        if any(not -.0065<=st[n][0]<=.0205 for n in FINGERS): raise RuntimeError('Finger exceeds physical travel bounds')
        bp=od.pose.pose; q=bp.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); b=manifest.get('stationary_reference_gt',manifest['start']) if integrated else manifest['start']; d=math.hypot(bp.position.x-b['x'],bp.position.y-b['y']); dy=abs(math.atan2(math.sin(yaw-b['yaw']),math.cos(yaw-b['yaw'])))
        tilt=math.acos(max(-1.,min(1.,1.-2.*(q.x*q.x+q.y*q.y))))
        if not math.isfinite(d+dy+tilt) or tilt>.02: raise RuntimeError('Base not level for nominal gravity compensation')
        if not math.isfinite(d+dy) or d>.025 or dy>.035: raise RuntimeError('Stationary base moved from nominal pose')
        if integrated: require_health(latest,t,time.monotonic())
        if pub.get_subscription_count()==0: raise RuntimeError('Effort controller disconnected')
        return t,st,sec(js.header.stamp)
    def begin(name,kind):
        nonlocal phase,mode,phase_start,regs,initial,last_state,last_send
        phase=name; mode=kind; phase_start=now(); regs=[GravityPI(12.,25.,0.,2.) for _ in FINGERS]; initial=[state()[n][0] for n in FINGERS]; last_state=None; last_send=-math.inf
        report['stages'][name]={'started_sim_s':phase_start}
    def tick():
        nonlocal last_state,last_send,phase_start,initial
        if not rclpy.ok(): raise RuntimeError('Interrupted')
        rclpy.spin_once(node,timeout_sec=.005)
        try:
            t,st,stamp=feedback()
        except FeedbackStampSkew as first:
            # Only the initial stationary opening phase may synchronize again.
            # Do not retry stale feedback during arm movement or loaded grasp.
            if phase!='open':
                report['feedback_stamp_fault']=dict(report['feedback_sync']['last_skew'])
                raise
            initial_uncommanded=bool(a.stable_startup and last_state is None)
            try:
                (t,st,stamp),callbacks=recover_open_feedback(
                    first,feedback,lambda:rclpy.spin_once(node,timeout_sec=.001),
                    now,time.monotonic,initial_uncommanded=initial_uncommanded)
            except FeedbackStampSkew:
                report['feedback_stamp_fault']=dict(report['feedback_sync']['last_skew'])
                raise
            report['feedback_sync']['open_recovered_skews']+=1
            report['feedback_sync']['open_recovery_callbacks']+=callbacks
            if initial_uncommanded:
                # The opening ramp has not been commanded yet. Restart it at
                # the synchronized sample rather than jumping the ramp target.
                phase_start=t
                initial=[st[n][0] for n in FINGERS]
                report['feedback_sync']['initial_uncommanded_recoveries']+=1
                report['stages']['open']['synchronized_start_sim_s']=t
        if any(unexpected.values()): raise RuntimeError('Unexpected finger collision pair')
        if a.support_touchdown:
            if support.unexpected: raise RuntimeError('Unexpected counter collision pair')
            if phase in ('lift_hold','transport') and supported(): raise RuntimeError('Premature support contact during elevated transport')
            if phase in ('release','placement_hold'):
                if not supported(): raise RuntimeError('Fresh target/counter support contact lost before placement completed')
                if a.force_seating and not recent_load(): raise RuntimeError('Fresh positive support load lost before placement completed')
                stop=report['stages'].get('lower',{}).get('touchdown_arm_rad')
                if not stop or not rest_check([st[n][0] for n in ARM],[st[n][1] for n in ARM],
                                               [stop[n] for n in ARM]):
                    raise RuntimeError('Arm drift after verified touchdown')
        if mode=='open' and phase not in ('open','release'):
            if any(abs(st[n][0]-OPEN)>OPEN_TOL for n in FINGERS):
                report['jaw_drift_snapshot']={'sim_s':t,'positions_m':{n:st[n][0] for n in FINGERS},'velocities_m_s':{n:st[n][1] for n in FINGERS},'gravity_feedforward_n':gravity.efforts(st),'arm_positions_rad':{n:st[n][0] for n in ARM},'last_command':rows[-1] if rows else None}
                raise RuntimeError('Open jaw drift during planning/execution')
            if any(hit and 0<=t-ts<=.15 for ts,hit in contacts.values()): raise RuntimeError('Premature object contact')
        if phase=='seat' and not rest_check([st[n][0] for n in ARM],[st[n][1] for n in ARM],seat_reference):
            raise RuntimeError('Arm drift during stationary load seating')
        if phase in ('lift_plan','lift','lift_hold','transport','lower','seat'):
            d=None if loaded_fingers is None else jaw_displacement([loaded_fingers[n] for n in FINGERS],[st[n][0] for n in FINGERS])
            if not bilateral() or d is None or d['max_abs_m']>.001:
                # Record the exact sample before the guard raises, not the last CSV row.
                report['loaded_fault_snapshot']={'phase':phase,'sim_s':t,'joint_stamp_s':stamp,
                    'positions_m':{n:st[n][0] for n in FINGERS},'velocities_m_s':{n:st[n][1] for n in FINGERS},
                    'reference_m':loaded_fingers,'displacement':d,'bilateral':bilateral(),
                    'contacts':{s:{'target_hit':hit,'age_sim_s':t-ts if math.isfinite(ts) else None} for s,(ts,hit) in contacts.items()},
                    'gravity_feedforward_n':gravity.efforts(st),'last_command_n':{s:rows[-1][s+'_command_n'] for s in SIDES} if rows else None,
                    'previous_command_sim_s':rows[-1]['sim_s'] if rows else None,
                    'previous_center_correction_n':rows[-1]['center_correction_n'] if rows else None,
                    'arm_positions_rad':{n:st[n][0] for n in ARM}}
                if a.support_touchdown: report['loaded_fault_snapshot']['support_contact_fresh']=supported()
                if not bilateral(): raise RuntimeError('Bilateral contact lost during loaded motion')
                raise RuntimeError('Loaded jaw displacement exceeds 1 mm')
        if phase=='seat' and a.stand_off_seating:
            source,z=force_sample()
            if source is not None:
                if source<seat.start-1e-12:
                    report['stages']['lower']['stand_off_early_contact']=True
                    raise RuntimeError('Delayed pre-seating support observation')
                observation={'sim_s':t,'source_stamp_s':source,'reported_z_n':z}
                if supporting_stop(t,source,z,weight['weight_n']):
                    report['stand_off_seating'].setdefault('first_support_observation',observation)
                seat.max_z=z if seat.max_z is None else max(seat.max_z,z)
                if z>LOAD_OVERLOAD_FRACTION*weight['weight_n']:
                    seat.last_z=z
                    report['stand_off_seating']['overload_observation']=observation
                    raise RuntimeError('Excessive stationary support reaction during stand-off seating')
        if t-last_send<.02 or stamp==last_state: return False
        dt=0. if last_state is None else stamp-last_state
        if not 0<=dt<=.10: raise RuntimeError('Invalid feedback interval')
        command_interval=t-last_send if math.isfinite(last_send) else None
        last_state=stamp; last_send=t
        bias=gravity.efforts(st)
        correction=0.
        if mode=='open': efforts=[reg.step(ramp_target(q,OPEN,t-phase_start,.02),*st[n],dt,b) for reg,q,n,b in zip(regs,initial,FINGERS,bias)]
        elif phase=='seat':
            load_stamp,z=force_sample()
            mean=seat.update(t,load_stamp,z)
            _,raw=center_efforts([loaded_fingers[n] for n in FINGERS],
                [st[n][0] for n in FINGERS],[st[n][1] for n in FINGERS],profile=a.center_profile,nominal_closing_n=nominal_closing)
            efforts,correction=seat_efforts(mean,raw,nominal_closing)
        elif center_active(a.center_control,phase):
            # The loaded contact/displacement guard above remains unchanged.
            efforts,correction=center_efforts([loaded_fingers[n] for n in FINGERS],
                                              [st[n][0] for n in FINGERS],
                                              [st[n][1] for n in FINGERS],profile=a.center_profile,nominal_closing_n=nominal_closing)
        else: efforts=[-min(nominal_closing,CLOSE_RATE_N_S*max(0.,t-phase_start))]*2
        send(efforts)
        base_stamp=sec(latest['base'][0].header.stamp)
        rows.append(dict(phase=phase,sim_s=t,joint_stamp_s=stamp,base_stamp_s=base_stamp,joint_age_sim_s=t-stamp,base_age_sim_s=t-base_stamp,command_interval_sim_s=command_interval,joint_interval_s=dt,left_m=st[FINGERS[0]][0],right_m=st[FINGERS[1]][0],left_velocity=st[FINGERS[0]][1],right_velocity=st[FINGERS[1]][1],left_command_n=efforts[0],right_command_n=efforts[1],left_gravity_n=bias[0],right_gravity_n=bias[1],center_correction_n=correction,bilateral=bilateral(),**{n:st[n][0] for n in ARM}))
        if a.high_preload:
            # Pure logging: fresh source/receipt and exact target/finger pair.
            for side in SIDES:
                sample=latest.get(side+'_wrench')
                datum=None; source_stamp=None
                if sample is not None and 0<=time.monotonic()-sample[1]<=.2:
                    msg=sample[0]; source_stamp=sec(msg.header.stamp)
                    if fresh_load(t,source_stamp,0.):
                        datum=finger_wrench(msg,lambda x,y:expected_pair(x,y,side,manifest['collision_names'][side]))
                rows[-1].update(trace_fields(side,source_stamp,datum))
        if a.lift_simulation:
            obj=latest.get('object'); fresh=bool(obj and time.monotonic()-obj[1]<.5 and abs(t-sec(obj[0].header.stamp))<.2)
            z=float(obj[0].pose.pose.position.z) if fresh else math.nan
            rows[-1].update(object_gt_fresh=fresh and math.isfinite(z),object_z_m=z)
            if a.transfer_simulation:
                pos=obj[0].pose.pose.position if fresh else None
                q=obj[0].pose.pose.orientation if fresh else None
                tilt=math.acos(max(-1.,min(1.,1.-2.*(q.x*q.x+q.y*q.y)))) if q and all(map(math.isfinite,(q.x,q.y,q.z,q.w))) and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<.01 else math.nan
                rows[-1].update(object_x_m=pos.x if pos else math.nan,object_y_m=pos.y if pos else math.nan,object_tilt_rad=tilt,any_target_contact=any(hit and 0<=t-ts<=.15 for ts,hit in contacts.values()))
        if a.support_touchdown:
            rows[-1].update(support_contact_fresh=supported(),support_hit_messages=support.hit_messages,
                            support_contact_age_sim_s=t-support.stamp if math.isfinite(support.stamp) else None)
        if a.support_wrench_diagnostics:
            if a.force_seating:
                load_stamp,z=force_sample()
                datum=force_cache[1] if load_stamp is not None else None
                rows[-1].update(support_wrench_source_stamp_s=load_stamp,
                    seating_mean_closing_n=seat.mean if phase=='seat' and seat is not None else None)
            else:
                datum=reported_target_force(latest.get('support_wrench_msg')) if supported() else None
            force,points=datum if datum is not None else ([math.nan]*3,0)
            rows[-1].update(support_wrench_valid=datum is not None,support_force_x_n=force[0],
                            support_force_y_n=force[1],support_force_z_n=force[2],support_wrench_points=points)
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
        st=RobotState(); st.joint_state=latest['joints'][0]; st.is_diff=phase in ('lift_plan','lift','lift_hold','transport','lower','seat'); return st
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
        nonlocal handle,pending,phase,seat,seat_reference
        # Keep PI internal state across planning and arm movement.
        phase=name; report['stages'][name]={'started_sim_s':now()}
        touchdown=name=='lower' and a.support_touchdown
        stand_mode=touchdown and a.stand_off_seating
        lower_support_hits=support.hit_messages
        scale=transport_scale if name=='transport' else lower_scale if name=='lower' else 4.
        names,points=trajectory_data(json.loads(path.read_text()),scale=scale)
        validate_live(); st=state(); error=max(abs(st[n][0]-q) for n,q in zip(names,points[0][1])); report['stages'][name]['start_error_rad']=error
        if error>.008 or any(abs(st[n][1])>.03 for n in ARM): raise RuntimeError('Live arm does not match settled planned start')
        goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=names
        for ns,q,v,acc in points:
            pt=JointTrajectoryPoint(); pt.positions=q; pt.velocities=v; pt.accelerations=acc; pt.time_from_start.sec=ns//10**9; pt.time_from_start.nanosec=ns%10**9; goal.trajectory.points.append(pt)
        goal.path_tolerance=[JointTolerance(name=n,position=.08) for n in names]; goal.goal_tolerance=[JointTolerance(name=n,position=.006,velocity=.03) for n in names]; goal.goal_time_tolerance.sec=5
        if touchdown and (supported() or (stand_mode and support.hit_messages>lower_support_hits)):
            if stand_mode: report['stages'][name]['stand_off_early_contact']=True
            raise RuntimeError('Support contact already present before lowering goal')
        if name=='lift': report['lift_attempted']=True
        pending=action.send_goal_async(goal); wait_condition(pending.done,15); handle=pending.result(); pending=None
        if handle is None or not handle.accepted: raise RuntimeError('Arm trajectory rejected')
        f=handle.get_result_async()
        force_mode=touchdown and a.force_seating
        confirmer=TouchdownConfirmation() if touchdown and a.confirmed_touchdown and not force_mode else None
        stage=report['stages'][name]
        def positive_stop_observed():
            stamp,z=force_sample()
            if supporting_stop(now(),stamp,z,weight['weight_n']):
                stage['force_stop_observation']={'sim_s':now(),'source_stamp_s':stamp,'reported_z_n':z}
                return True
            return False
        invalid_force_start=None
        def lower_or_action_finished():
            nonlocal invalid_force_start
            if stand_mode:
                if supported() or support.hit_messages>lower_support_hits:
                    stage['stand_off_early_contact']=True
                    return True
                return f.done()
            if f.done():
                return True
            if not touchdown:
                return False
            if force_mode:
                if positive_stop_observed():
                    return True
                # A contact with unavailable force data must not permit
                # continued pressing. Stop after a bounded observation gap;
                # a fallback stop is not positive-load verification.
                stamp,z=force_sample()
                if supported() and stamp is None:
                    if invalid_force_start is None: invalid_force_start=now()
                    if now()-invalid_force_start>=.04:
                        stage['force_stop_fallback']='contact with unavailable fresh wrench'
                        return True
                else:
                    invalid_force_start=None
                return False
            if confirmer is None:
                return supported()
            confirmed=confirmer.update(now(),supported(),support.stamp,support.hit_messages)
            stage['touchdown_confirmation']=confirmer.report()
            return confirmed
        wait_condition(lower_or_action_finished,max(90.,points[-1][0]/1e9*15+30))
        commanded_stop=touchdown and not f.done()
        stage=report['stages'][name]
        if commanded_stop:
            # The normal loaded finger guard is still active on every tick.
            # Do not release until the arm action has reached a terminal
            # canceled state and the support/settling gate has passed.
            stage.update(touchdown_contact_sim_s=now(),touchdown_cancel_requested=True)
            cancel=handle.cancel_goal_async()
            wait_condition(cancel.done,3.)
            response=cancel.result()
            if response is None or response.return_code!=0 or not any(
                    list(info.goal_id.uuid)==list(handle.goal_id.uuid) for info in response.goals_canceling):
                raise RuntimeError('Support touchdown arm cancel rejected')
            stage['touchdown_cancel_accepted']=True
            wait_condition(f.done,5.)
        result=f.result(); handle=None
        if result is None: raise RuntimeError('Missing arm action result')
        stage.update(action_status=result.status,error_code=result.result.error_code,error_string=result.result.error_string)
        if commanded_stop:
            if result.status!=GoalStatus.STATUS_CANCELED: raise RuntimeError('Touchdown did not reach canceled action state')
            stage['completion_mode']='contact_terminated'
        else:
            if result.status!=GoalStatus.STATUS_SUCCEEDED or result.result.error_code!=0: raise RuntimeError('Arm execution unsuccessful')
            tick(); st=state(); err=max(abs(st[n][0]-q) for n,q in zip(names,points[-1][1])); stage['endpoint_error_rad']=err
            if err>.008: raise RuntimeError('Measured arm endpoint mismatch')
            stage['completion_mode']='trajectory_endpoint'
        if stand_mode:
            # No contact-terminated action can qualify for this protocol.
            def require_precontact():
                if supported() or support.hit_messages>lower_support_hits or stage.get('stand_off_early_contact'):
                    stage['stand_off_early_contact']=True
                    raise RuntimeError('Early support contact before stationary stand-off seating')
            if commanded_stop: require_precontact()
            require_precontact()
            def stationary_endpoint():
                require_precontact()
                st=state()
                return rest_check([st[n][0] for n in ARM],[st[n][1] for n in ARM])
            wait_condition(stationary_endpoint,3.)
            endpoint=verify_stand_off_endpoint(call,live_state,manifest,
                                               report['stages']['lift_plan']['stand_off_plan'],profile=a.stand_off_profile)
            report['stand_off_seating']['endpoint_verification']=endpoint
            require_precontact()
            seat_reference=[endpoint['arm_reference_rad'][n] for n in ARM]
            st=state()
            if not rest_check([st[n][0] for n in ARM],[st[n][1] for n in ARM],seat_reference):
                raise RuntimeError('Stand-off arm drift during endpoint verification')
            report['stand_off_seating']['early_contact_absent']=True
            phase='seat'
            seat=LoadSeating(now(),weight['weight_n'],nominal_closing)
            report['stages']['seat']={'started_sim_s':now(),'stationary_arm_rad':dict(zip(ARM,seat_reference)),
                                      'precontact_start':True}
            wait_condition(lambda:seat.verified,45.)
            if 'first_support_observation' not in report['stand_off_seating']:
                raise RuntimeError('Stand-off support observation missing')
            stage.update(touchdown_verified=True,touchdown_settled_sim_s=now(),
                         touchdown_arm_rad=dict(zip(ARM,seat_reference)))
            report['stages']['seat'].update(passed=True,verified_sim_s=seat.verified_sim_s)
        elif force_mode:
            # At either a canceled or completed original lowering goal, do
            # not send any further arm goal. Require a real positive load
            # observation, then establish a stationary joint reference.
            if 'force_stop_observation' not in stage:
                wait_condition(positive_stop_observed,3.)
            wait_condition(lambda:arm_at_rest([state()[n][0] for n in ARM],
                                               [state()[n][1] for n in ARM]),3.)
            seat_reference=[state()[n][0] for n in ARM]
            phase='seat'
            seat=LoadSeating(now(),weight['weight_n'],nominal_closing)
            report['stages']['seat']={'started_sim_s':now(),'stationary_arm_rad':dict(zip(ARM,seat_reference))}
            wait_condition(lambda:seat.verified,45.)
            stage.update(touchdown_verified=True,touchdown_settled_sim_s=now(),
                         touchdown_arm_rad=dict(zip(ARM,seat_reference)))
            report['stages']['seat'].update(passed=True,verified_sim_s=seat.verified_sim_s)
        elif touchdown:
            # A confirmed-contact run may reach the validated trajectory
            # endpoint without sustained hits. Wait stationary for the same
            # settle gate; never extend the path or open on absent support.
            if not supported() and (confirmer is None or commanded_stop):
                raise RuntimeError('No fresh target/counter contact at lowering stop')
            settle=TouchdownSettle()
            def touchdown_settled():
                st=state()
                return settle.update(now(),supported(),support.hit_messages,
                                     [st[n][0] for n in ARM],[st[n][1] for n in ARM])
            try:
                wait_condition(touchdown_settled,5.)
            except RuntimeError as exc:
                if str(exc)=='Timed out in lower':
                    st=state()
                    stage['touchdown_settle_fault']={'sim_s':now(),'support_fresh':supported(),
                        'support_age_sim_s':now()-support.stamp if math.isfinite(support.stamp) else None,
                        'support_hits':support.hit_messages,
                        'arm_at_rest':arm_at_rest([st[n][0] for n in ARM],[st[n][1] for n in ARM])}
                    raise RuntimeError('Timed out waiting for stationary fresh support after lowering') from exc
                raise
            stage.update(touchdown_verified=True,touchdown_settled_sim_s=now(),
                         touchdown_arm_rad={n:state()[n][0] for n in ARM})
        validate_live()
        if touchdown:
            st=state()
            if not supported() or not rest_check([st[n][0] for n in ARM],[st[n][1] for n in ARM],
                                                 [stage['touchdown_arm_rad'][n] for n in ARM]):
                raise RuntimeError('Support contact or stationary arm lost during final state validation')
            if force_mode and not recent_load(): raise RuntimeError('Support load lost during final state validation')
        stage['passed']=True
    try:
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            try:
                t,st,stamp=feedback()
                ready=action.server_is_ready() and validity.service_is_ready()
                if startup_gate is None:
                    if ready: break
                elif ready:
                    stable=startup_gate.update(t,stamp,sec(latest['base'][0].header.stamp),time.monotonic())
                    if stable:
                        report['startup_sync']={**startup_gate.report(),'passed':True,'ready_sim_s':t}
                        break
                else:
                    startup_gate.reset()
            except RuntimeError:
                if startup_gate is not None: startup_gate.reset()
            if startup_gate is not None:
                report['startup_sync']=startup_gate.report()
        else: raise RuntimeError('Missing fresh feedback or arm/MoveIt interfaces')
        settle_open('open')
        if a.support_touchdown:
            wait_condition(supported,5.)
            report['support_initial_contact_verified']=True
        if a.force_seating:
            calibration=summarize_wrenches(rows,weight)
            report['support_load_seating']['rest_calibration']={k:v for k,v in calibration.items() if k not in ('phases','diagnostic_only')}
            stamps={r['support_wrench_source_stamp_s'] for r in rows if r['phase']=='open'
                    and r.get('support_wrench_valid') and not r.get('any_target_contact',True)}
            report['support_load_seating']['rest_distinct_source_samples']=len(stamps)
            calibration_passed=calibration['rest_consistent_with_nominal_weight'] and len(stamps)>=20
            report['support_load_seating']['rest_calibration_passed']=calibration_passed
            if not calibration_passed:
                raise RuntimeError('Reported rest support force inconsistent with nominal payload weight')
        if integrated:
            phase='look_plan'
            path=plan_look(call,live_state,manifest,run)
            execute('look',path)
            phase='observe'
            geom,obs=observe(call,now,manifest,run)
            shutil.copyfile(run/'manifest.json',run/'prior_perception_manifest.json')
            manifest['geometry']=geom
            manifest['pose_source']='base-relative wrist RGB-D xy/yaw; known support height; furniture estimated map transform'
            manifest_path=run/'manifest.json'
            manifest_path.write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
            shutil.copyfile(manifest_path,plan_dir/'manifest.json')
            report['stages']['observe']=obs
        phase='measured_plan'; report['stages'][phase]={}
        with (plan_dir/'planner.log').open('x') as log:
            child=subprocess.Popen(measured_plan_command(plan_dir,a.pick_yaw_index,a.reference_pregrasp_run),stdout=log,stderr=subprocess.STDOUT)
            wait_condition(lambda:child.poll() is not None,180)
        if child.returncode!=0: raise RuntimeError('Measured-state planning failed; inspect measured_plan/planner.log')
        plan=json.loads((plan_dir/'pick_plan_report.json').read_text()); k=verify_selected_yaw(a.pick_yaw_index,plan['selected_yaw_index']); report['stages'][phase].update(passed=True,selected_yaw_index=k); report['selected_yaw_index']=k; report['selected_pregrasp_strategy']=plan.get('selected_pregrasp_strategy','pose')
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
            return stable is not None and now()-stable>=.5 and now()-phase_start>=close_duration
        # Ramp to the selected nominal closing command before lifting.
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
            loaded_fingers={n:state()[n][0] for n in FINGERS}; report['loaded_reference_m']=loaded_fingers; phase='lift_plan'; report['stages'][phase]=prepare_lift(node,call,live_state,manifest,run,transfer=a.transfer_simulation,stand_off=a.stand_off_seating,stand_off_profile=a.stand_off_profile); report['stages'][phase]['passed']=True
            report['lower_preflight']=lower_preflight(run/'lower_plan.json',scale=lower_scale)
            if a.transfer_simulation: report['transport_preflight']=lower_preflight(run/'transport_plan.json',scale=transport_scale)
            execute('lift',run/'lift_plan.json')
            phase='lift_hold'; hold_start=now(); wait_condition(lambda:now()-hold_start>=2.5,60); report['stages'][phase]={'passed':True}
            if a.transfer_simulation: execute('transport',run/'transport_plan.json')
            execute('lower',run/'lower_plan.json')
        if a.support_touchdown and not (report['stages']['lower'].get('touchdown_verified') and supported()):
            raise RuntimeError('Release refused without verified stationary support contact')
        if a.force_seating and not (seat is not None and seat.verified and recent_load()):
            raise RuntimeError('Release refused without verified stationary support load')
        settle_open('release')
        if a.transfer_simulation:
            phase='placement_hold'; hold_start=now(); wait_condition(lambda:now()-hold_start>=2.5,60)
            report['placement_evaluation']=score_placement(rows,manifest['integrated_mission']['evaluation_target_map_m'] if integrated else transfer_goal(manifest)[1])
            if a.support_touchdown:
                hold=[r for r in rows if r['phase']=='placement_hold']
                fraction=sum(bool(r.get('support_contact_fresh')) for r in hold)/len(hold) if hold else 0.
                report['placement_evaluation']['support_contact_fraction']=fraction
                report['placement_evaluation']['passed'] &= fraction==1.
            report['stages'][phase]={'passed':report['placement_evaluation']['passed']}
            report['lift_evaluation']=score_lift(rows,baseline_z)
            report['outcome']='stationary_physical_transfer_pass' if report['lift_evaluation']['passed'] and report['placement_evaluation']['passed'] else 'transfer_evaluation_failed'
        elif a.lift_simulation:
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
                report['cleanup_zero_effort_requested']=True
                for _ in range(10): send([0.,0.]); time.sleep(.025)
            except Exception as e: report['cleanup_error']=str(e)
        if rows:
            with (run/'approach_trace.csv').open('x') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        if a.lift_simulation: report['planning_proxy_requested']=True
        if a.transfer_simulation:
            report['transfer_requested']=True
            if 'placement_evaluation' not in report: report['placement_evaluation']={'passed':False,'reason':'placement hold not completed'}
        if a.lift_simulation and 'lift_evaluation' not in report:
            report['lift_evaluation']=score_lift(rows,baseline_z) if report['lift_attempted'] else {'passed':False,'reason':'lift not attempted'}
        if a.support_touchdown: report['support_contact']=support.report()
        if a.support_wrench_diagnostics:
            report['support_wrench_diagnostic']=summarize_wrenches(rows,weight)
            report['support_wrench_diagnostic']['diagnostic_only']=not a.force_seating
            if a.force_seating:
                report['support_wrench_diagnostic']['limitations']='Gazebo reported body wrenches with source-header and receipt freshness; not a calibrated physical force sensor.'
        if a.force_seating and seat is not None:
            report['support_load_seating'].update(seat.report())
        if 'grasp_profile' in manifest:
            # Offline GT scoring only; no payload pose enters any motion commands.
            tilt_stats={}
            for name in ('lift','lift_hold','transport','lower','seat','release','placement_hold'):
                values=[math.degrees(r['object_tilt_rad']) for r in rows if r['phase']==name and
                        r.get('object_gt_fresh') and math.isfinite(r.get('object_tilt_rad',math.nan))]
                if values: tilt_stats[name]={'samples':len(values),'max_deg':max(values),'end_deg':values[-1]}
            report['payload_tilt_evaluation']=tilt_stats
        report['loaded_center_control']['applied_samples_by_phase']={name:sum(1 for row in rows if row['phase']==name and center_active(a.center_control,name)) for name in ('lift','lift_hold','transport','lower')}
        if a.high_preload:
            report['finger_wrench_diagnostic']={'diagnostic_only':True,
                'valid_samples_by_phase':{name:{side:sum(bool(r.get(side+'_wrench_valid')) for r in rows if r['phase']==name)
                    for side in SIDES} for name in ('contact_close','contact_hold','lift','lift_hold','transport','lower','seat','release','placement_hold')},
                'limitations':'Gazebo reported target-body wrench vectors and point positions; not calibrated finger forces, slip estimates or full contact patches; no use in control.'}
        report.update(contact_message_counts=counts,observed_contact_pairs={s:sorted(v) for s,v in pairs.items()},command_cap_n=command_cap,limitations='Stationary nominal simulation only. Base GT used as setup/drift check. Contact identity and freshness gate; no measured force, mobile-base payload transport, or independent watchdog. Planning proxy remains until simulator shutdown; no further arm motion after release. Lift mode uses a nominal MoveIt collision proxy (not a Gazebo attachment), sampled vertical clearance and offline GT scoring. Stop simulator immediately after trial. Contact-terminated lowering (if enabled) uses Gazebo collision identity/freshness, not measured load or object ground truth.')
        if integrated:
            report['limitations']+=' Integrated nominal drive-before-grasp only. Navigation uses estimated map pose and scene prior, grasp XY/yaw uses fresh wrist RGB-D, height uses known support. Ground truth is for stationary drift checks and offline scoring. No loaded-base transport or fault recovery validation.'
        if a.force_seating:
            report['limitations']=report['limitations'].replace('Contact identity and freshness gate; no measured force,','Contact identity, freshness and simulated wrench gates; no calibrated hardware force,').replace('uses Gazebo collision identity/freshness, not measured load or object ground truth.','uses Gazebo collision identity/freshness and reported support force, not object ground truth.')
            report['limitations']+=' Experimental compliant seating permits payload settling within closed fingers, not guaranteed slip-free. The nominal supported-weight check is not hardware force calibration.'
        elif a.support_wrench_diagnostics: report['limitations']+=' Reported Gazebo support contact wrenches are diagnostic only and never enter control.'
        if a.high_preload: report['limitations']+=' The 4 N nominal command is experimental and finger wrench telemetry is diagnostic only.'
        if a.stand_off_seating: report['limitations']+=' Stand-off clearance is calculated from sampled nominal proxy geometry and measured arm joints, not actual payload ground truth. First support must occur during stationary closed-finger seating; early support aborts. Payload may slip or overload; no hardware use.'
        (run/'approach_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n'); print(json.dumps(report,indent=2)); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['outcome'] in ('stationary_contact_hold_pass','stationary_physical_lift_pass','stationary_physical_transfer_pass') else 2

if __name__=='__main__': raise SystemExit(main())
