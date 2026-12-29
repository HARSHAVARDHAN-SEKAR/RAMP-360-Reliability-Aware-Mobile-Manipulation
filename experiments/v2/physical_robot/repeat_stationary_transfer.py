#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Sequential, isolated nominal Gazebo repeatability trials after experiment 09.

Run inside the sourced RAMP-360 ROS workspace. Each numbered cohort fixes its controller protocol.
GUI remains enabled as in experiment 09. Every run directory must be fresh;
the batch does not retry failed trials. Ctrl-C stops the current trial and batch.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

LAB=Path(__file__).resolve().parent
EXPECTED_CONTROLLERS={'joint_state_broadcaster','diff_drive_controller',
                      'arm_controller','gripper_effort_controller'}
PASS='stationary_physical_transfer_pass'
CONFIG={'x':3.662,'y':4.788,'yaw_deg':120,'pick_yaw_index':1,
        'transport_time_scale':8,'lower_time_scale':16,
        'center_profile':'low-bandwidth','center_control':True,
        'support_touchdown':True,'gui':True,'simulation_only':True,
        'reference_pregrasp':'pick_transfer_07'}


def trial_environment(number,base=None):
    env=dict(os.environ if base is None else base)
    env.update(ROS_DOMAIN_ID=str(93+number),GZ_PARTITION=f'ramp_physical_transfer_{number:02d}',
               PYTHONUNBUFFERED='1')
    return env


def corrected_protocol(number):
    return 15<=number<=44


def deep_protocol(number):
    return 20<=number<=44


def force_protocol(number):
    return 25<=number<=44


def preload_protocol(number):
    return 30<=number<=44


def stand_off_protocol(number):
    return 35<=number<=44


def tight_protocol(number):
    return 40<=number<=44


def configuration(number):
    if corrected_protocol(number):
        from support_touchdown import CONFIRM_DURATION_S,CONFIRM_MAX_GAP_S,CONFIRM_MIN_MESSAGES
        from feedback_sync import STARTUP_STABLE_SIM_S,STARTUP_STABLE_WALL_S
        cfg={**CONFIG,'protocol':'confirmed_touchdown_v2',
                'confirmed_touchdown':True,'stable_startup':True,
                'confirmation_duration_sim_s':CONFIRM_DURATION_S,
                'confirmation_max_gap_sim_s':CONFIRM_MAX_GAP_S,
                'confirmation_min_observations':CONFIRM_MIN_MESSAGES,
                'startup_stable_sim_s':STARTUP_STABLE_SIM_S,
                'startup_stable_wall_s':STARTUP_STABLE_WALL_S}
        if deep_protocol(number):
            from grasp_engagement import PROFILE
            cfg.update(protocol='deep_engagement_v3',grasp_profile=PROFILE,
                       support_wrench_diagnostics=True)
        if force_protocol(number):
            from support_load_seating import config
            cfg.update(protocol='force_seating_v4',force_seating=True,
                       effective_touchdown_policy='force_seating',support_load_policy=config())
        if preload_protocol(number):
            from grasp_preload import HIGH_CLOSING_N,profile
            from support_load_seating import config
            cfg.update(protocol='higher_preload_v5',grasp_preload=profile(),
                       support_load_policy=config(HIGH_CLOSING_N),finger_wrench_diagnostics=True)
        if stand_off_protocol(number):
            from stand_off_seating import config
            cfg.update(protocol='stand_off_seating_v6',effective_touchdown_policy='stand_off_seating',
                       stand_off_seating=config())
        if tight_protocol(number):
            from stand_off_seating import config
            cfg.update(protocol='tight_stand_off_v7',stand_off_seating=config('tight'))
        return cfg
    return CONFIG


def experiment_commands(run,reference,corrected=False,deep=False,force=False,preload=False,stand_off=False,tight=False):
    py=sys.executable
    commands={
        'prepare':[py,str(LAB/'prepare_pick.py'),'--out',str(run),
                   '--x',str(CONFIG['x']),'--y',str(CONFIG['y']),
                   '--yaw-deg',str(CONFIG['yaw_deg']),'--support-touchdown'],
        'gazebo':['ros2','launch',str(LAB/'physical_robot.launch.py'),
                  f'run_dir:={run}','gui:=true'],
        'moveit':['ros2','launch',str(LAB/'pick_planning.launch.py'),f'run_dir:={run}'],
        'approach':[py,str(LAB/'approach_contact.py'),'--run',str(run),
                    '--execute-simulation','--lift-simulation','--transfer-simulation',
                    '--transport-time-scale','8','--lower-time-scale','16',
                    '--center-control','--center-profile','low-bandwidth',
                    '--pick-yaw-index','1','--reference-pregrasp-run',str(reference),
                    '--support-touchdown']}
    if corrected:
        commands['approach'].extend(['--confirmed-touchdown','--stable-startup'])
    if deep:
        if not corrected: raise ValueError('Deep cohort inherits confirmed touchdown and stable startup')
        commands['prepare'].append('--deep-grasp')
        commands['approach'].append('--support-wrench-diagnostics')
    if force:
        if not (corrected and deep): raise ValueError('Force seating inherits the deep engagement cohort')
        commands['approach'].append('--force-seating')
    if preload:
        if not (corrected and deep and force): raise ValueError('Higher preload inherits force seating')
        commands['approach'].append('--high-preload')
    if stand_off:
        if not (corrected and deep and force and preload): raise ValueError('Stand-off inherits higher preload')
        commands['approach'].append('--stand-off-seating')
    if tight:
        if not (corrected and deep and force and preload and stand_off): raise ValueError('Tight seating requires stand-off protocol')
        commands['approach'].extend(['--stand-off-profile','tight'])
    return commands


def write_json(path,value):
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    temp.replace(path)


def process_group_exists(pgid):
    try:
        os.killpg(pgid,0)
        return True
    except ProcessLookupError:
        return False


def stop_group(proc,grace_s=15.):
    """Stop only a subprocess launched by this runner in its own session."""
    if proc is None: return True
    for sig,wait in ((signal.SIGINT,grace_s),(signal.SIGTERM,4.),(signal.SIGKILL,2.)):
        proc.poll()  # reap the leader before checking the process group
        if not process_group_exists(proc.pid): return True
        try: os.killpg(proc.pid,sig)
        except ProcessLookupError: return True
        end=time.monotonic()+wait
        while time.monotonic()<end:
            proc.poll()
            if not process_group_exists(proc.pid): return True
            time.sleep(.10)
    proc.poll()
    return not process_group_exists(proc.pid)


def start_process(command,path,env):
    with path.open('x') as log:
        return subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
                                env=env,start_new_session=True)


def wait_process(proc,seconds,watch=()):
    deadline=time.monotonic()+seconds
    while True:
        rc=proc.poll()
        if rc is not None: return rc
        for label,dependency in watch:
            if dependency.poll() is not None:
                raise RuntimeError(f'{label} launch exited while trial was running')
        if time.monotonic()>=deadline:
            raise TimeoutError(f'Wall timeout after {seconds:g} s')
        time.sleep(.20)


def probe_ros(timeout,stage):
    """Passive, run-specific readiness check in its own ROS_DOMAIN_ID."""
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
    from controller_manager_msgs.srv import ListControllers
    from control_msgs.action import FollowJointTrajectory
    from moveit_msgs.srv import (GetStateValidity,GetMotionPlan,GetCartesianPath,
                                 GetPositionFK,GetPlanningScene,ApplyPlanningScene)
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from ros_gz_interfaces.msg import Contacts
    from support_touchdown import is_support_pair,SUPPORT_TOPIC
    rclpy.init()
    node=rclpy.create_node('ramp_stationary_repeatability_readiness')
    latest={}
    def capture(key):
        return lambda msg:latest.update({key:(msg,time.monotonic())})
    def receive_support(msg):
        if any(is_support_pair(c.collision1.name,c.collision2.name) for c in msg.contacts):
            latest['support']=(msg,time.monotonic())
    state_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    subs=[node.create_subscription(Clock,'/clock',capture('clock'),state_qos),
          node.create_subscription(JointState,'/joint_states',capture('joints'),state_qos),
          node.create_subscription(Odometry,'/ramp/ground_truth/odom',capture('base'),state_qos),
          node.create_subscription(Odometry,'/ramp/ground_truth/object',capture('object'),state_qos),
          node.create_subscription(Contacts,SUPPORT_TOPIC,receive_support,qos_profile_sensor_data)]
    ctrl=node.create_client(ListControllers,'/controller_manager/list_controllers')
    action=ActionClient(node,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory')
    services=[node.create_client(typ,name) for typ,name in (
        (GetStateValidity,'/check_state_validity'),(GetMotionPlan,'/plan_kinematic_path'),
        (GetCartesianPath,'/compute_cartesian_path'),(GetPositionFK,'/compute_fk'),
        (GetPlanningScene,'/get_planning_scene'),(ApplyPlanningScene,'/apply_planning_scene'))] if stage=='full' else []
    future=None; active=set(); stable=None
    start=time.monotonic()
    try:
        while rclpy.ok() and time.monotonic()-start<timeout:
            rclpy.spin_once(node,timeout_sec=.05)
            if future is not None and future.done():
                result=future.result()
                active={c.name for c in result.controller if c.state=='active'} if result else set()
                future=None
            if future is None and ctrl.service_is_ready() and not EXPECTED_CONTROLLERS.issubset(active):
                future=ctrl.call_async(ListControllers.Request())
            now=time.monotonic()
            fresh=all(k in latest and now-latest[k][1]<=1. for k in ('clock','joints','base','object','support'))
            ready=(EXPECTED_CONTROLLERS.issubset(active) and action.server_is_ready()
                   and all(c.service_is_ready() for c in services) and fresh)
            if ready:
                stamp=latest['clock'][0].clock
                t=stamp.sec+stamp.nanosec*1e-9
                stable=(now,t) if stable is None else stable
                if now-stable[0]>=1. and t-stable[1]>=.25:
                    print(f'{stage} readiness: controllers, action server, required services, advancing clock and telemetry ready',flush=True)
                    return 0
            else:
                stable=None
        print('Readiness timeout; active controllers:',sorted(active),'received:',sorted(latest),flush=True)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def classify_report(report,rc,corrected=False,deep=False,force=False,preload=False,stand_off=False,tight=False):
    if not isinstance(report,dict):
        return 'infrastructure_error','Missing or unreadable approach report'
    if report.get('outcome')!=PASS:
        if rc==0: return 'infrastructure_error','Non-pass report with success return code'
        return 'trial_failed',report.get('reason') or report.get('outcome','Unknown outcome')
    # A pass must correspond to this exact nominal protocol, not a stale or
    # different experiment. Original controller/evaluator thresholds unchanged.
    center=report.get('loaded_center_control',{})
    stages=report.get('stages',{})
    if not isinstance(center,dict) or not isinstance(stages,dict):
        return 'infrastructure_error','Malformed pass report'
    required_stages=('open','measured_plan','pregrasp','descent','contact_close','contact_hold',
                     'lift_plan','lift','lift_hold','transport','lower','release','placement_hold')
    if not all(isinstance(stages.get(k),dict) and stages[k].get('passed') is True for k in required_stages):
        return 'infrastructure_error','Pass report missing successful stages'
    if not all(isinstance(report.get(k),dict) for k in ('lift_evaluation','placement_evaluation')):
        return 'infrastructure_error','Malformed evaluation'
    if not isinstance(report.get('reference_pregrasp_run'),str):
        return 'infrastructure_error','Missing reference pregrasp provenance'
    from grasp_preload import HIGH_CLOSING_N,BASELINE_CLOSING_N,profile
    nominal=HIGH_CLOSING_N if preload else BASELINE_CLOSING_N
    valid=(rc==0 and report.get('simulation_only') is True and report.get('attachment_used') is False
           and report.get('requested_yaw_index')==1 and report.get('selected_yaw_index')==1
           and report.get('selected_pregrasp_strategy')=='reference_joint'
           and report.get('support_initial_contact_verified') is True
           and report.get('transport_time_scale')==8 and report.get('lower_time_scale')==16
           and report.get('support_touchdown_requested') is True and center.get('enabled') is True
           and center.get('profile')=='low-bandwidth' and center.get('kp_n_m')==40.
           and center.get('kd_ns_m')==3. and center.get('differential_cap_n')==.5
           and center.get('nominal_closing_n')==nominal
           and Path(report.get('reference_pregrasp_run') or '').name=='pick_transfer_07'
           and report.get('stages',{}).get('lower',{}).get('touchdown_verified') is True
           and report.get('stages',{}).get('placement_hold',{}).get('passed') is True
           and report.get('lift_evaluation',{}).get('passed') is True
           and report.get('placement_evaluation',{}).get('passed') is True)
    if not stand_off and 'stand_off_seating' in report: valid=False
    if tight and not stand_off: valid=False
    if stand_off and not (corrected and deep and force and preload): valid=False
    if force:
        from support_load_seating import config, STOP_WEIGHT_FRACTION, LOAD_STABLE_SIM_S, LOAD_OVERLOAD_FRACTION
        startup=report.get('startup_sync') or {}
        lower=stages['lower']
        load=report.get('support_load_seating') or {}
        seat=stages.get('seat') or {}
        sd=report.get('stand_off_seating') or {}
        stop=(sd.get('first_support_observation') if stand_off else lower.get('force_stop_observation')) or {}
        wrench=report.get('support_wrench_diagnostic') or {}
        try:
            weight=float(load['weight_n'])
            verified_span=float(load['stable_load_span_sim_s'])
            stop_z=float(stop['reported_z_n'])
            stop_age=float(stop['sim_s'])-float(stop['source_stamp_s'])
            valid=valid and all(map(math.isfinite,(weight,verified_span,stop_z,stop_age))) and weight>0 and (
                stop_z>=STOP_WEIGHT_FRACTION*weight and 0<=stop_age<=.04+1e-12 and
                verified_span>=LOAD_STABLE_SIM_S-1e-12)
        except (KeyError,ValueError,TypeError):
            valid=False
        mode=lower.get('completion_mode')
        terminal=(mode=='trajectory_endpoint' and lower.get('action_status')==4 and lower.get('error_code')==0
                  or mode=='contact_terminated' and lower.get('action_status')==5 and lower.get('touchdown_cancel_accepted') is True)
        policy='stand_off_seating' if stand_off else 'force_seating'
        valid=valid and corrected and deep and report.get('touchdown_policy')==policy and (
            startup.get('passed') is True and seat.get('passed') is True and
            load.get('rest_calibration_passed') is True and load.get('verified') is True and
            load.get('configuration')==config(nominal) and load.get('stable_load_observations',0)>=3 and
            wrench.get('rest_consistent_with_nominal_weight') is True and wrench.get('diagnostic_only') is False and
            terminal)
        if stand_off:
            from stand_off_seating import config as stand_off_config, check_clearance
            from plan_pick import ARM
            ep=sd.get('endpoint_verification') or {}
            plan=stages['lift_plan'].get('stand_off_plan') or {}
            try:
                mode_profile='tight' if tight else 'original'
                min_clearance=check_clearance(float(plan['planned_min_clearance_m']),profile=mode_profile)
                end_clearance=check_clearance(float(plan['planned_end_clearance_m']),terminal=True,profile=mode_profile)
                check_clearance(float(ep['nominal_proxy_clearance_m']),terminal=True,profile=mode_profile)
                first,stamp,start,verified,peak=map(float,(stop['sim_s'],stop['source_stamp_s'],
                    seat['started_sim_s'],load['verified_sim_s'],load['max_stationary_reported_z_n']))
                reference=ep['arm_reference_rad']
                valid=valid and all(map(math.isfinite,(first,stamp,start,verified,peak))) and (
                    min_clearance<=end_clearance+1e-12 and preload and mode=='trajectory_endpoint' and lower.get('action_status')==4 and
                    lower.get('error_code')==0 and sd.get('configuration')==stand_off_config(mode_profile) and
                    ep.get('passed') is True and ep.get('planning_proxy_only') is True and
                    set(reference)==set(ARM) and all(math.isfinite(float(v)) for v in reference.values()) and
                    reference==lower.get('touchdown_arm_rad')==seat.get('stationary_arm_rad') and
                    sd.get('early_contact_absent') is True and seat.get('precontact_start') is True and
                    not lower.get('stand_off_early_contact') and not lower.get('touchdown_cancel_requested') and
                    'force_stop_observation' not in lower and 'overload_observation' not in sd and
                    start-1e-12<=stamp<=first<=verified and STOP_WEIGHT_FRACTION*weight<=peak<=LOAD_OVERLOAD_FRACTION*weight)
            except (KeyError,ValueError,TypeError,RuntimeError,UnboundLocalError):
                valid=False
    elif corrected:
        startup=report.get('startup_sync') or {}
        lower=stages['lower']
        confirmation=lower.get('touchdown_confirmation') or {}
        mode=lower.get('completion_mode')
        # A true action endpoint can pass only the unchanged stationary
        # support/placement gates. For an early cancellation require proof
        # that it followed sustained new contacts.
        confirmed_cancel=(mode=='contact_terminated' and
            confirmation.get('confirmed_sim_s') is not None and
            confirmation.get('max_observed_contact_span_s',0)>=.10-1e-12)
        valid=valid and report.get('touchdown_policy')=='confirmed_contact' and startup.get('passed') is True and (
            confirmed_cancel or mode=='trajectory_endpoint')
    else:
        valid=valid and report.get('touchdown_policy') not in ('confirmed_contact','force_seating','stand_off_seating')
    if deep:
        from grasp_engagement import PROFILE
        valid=valid and corrected and report.get('grasp_profile')==PROFILE and (
            report.get('support_wrench_diagnostics_requested') is True and
            isinstance(report.get('support_wrench_diagnostic'),dict) and
            isinstance(report.get('payload_tilt_evaluation'),dict))
    else:
        valid=valid and 'grasp_profile' not in report
    if preload:
        valid=valid and corrected and deep and force and report.get('grasp_preload')==profile() and (
            report.get('command_cap_n')==nominal+.5 and
            report.get('finger_wrench_diagnostics_requested') is True and
            isinstance(report.get('finger_wrench_diagnostic'),dict) and
            report['finger_wrench_diagnostic'].get('diagnostic_only') is True)
    else:
        valid=valid and 'grasp_preload' not in report
    return ('passed',None) if valid else ('infrastructure_error','Pass report does not match fixed protocol')


def read_report(run):
    try:
        report=json.loads((run/'approach_report.json').read_text())
        return report if isinstance(report,dict) else None
    except (OSError,ValueError): return None


def extract_metrics(report,run):
    if not report: return {}
    lift=report.get('lift_evaluation',{})
    place=report.get('placement_evaluation',{})
    lower=report.get('stages',{}).get('lower',{})
    result={'reported_outcome':report.get('outcome'),'failed_stage':report.get('failed_stage'),
            'lower_completion_mode':lower.get('completion_mode'),'lift_min_rise_m':lift.get('min_object_rise_m'),
            'touchdown_policy':report.get('touchdown_policy','first_contact'),
            'touchdown_confirmation':lower.get('touchdown_confirmation'),
            'startup_sync':report.get('startup_sync'),
            'force_stop_observation':lower.get('force_stop_observation'),
            'support_load_seating':report.get('support_load_seating'),
            'stand_off_seating':report.get('stand_off_seating'),
            'grasp_profile':report.get('grasp_profile'),
            'grasp_preload':report.get('grasp_preload'),
            'finger_wrench_diagnostic':report.get('finger_wrench_diagnostic'),
            'payload_tilt_evaluation':report.get('payload_tilt_evaluation'),
            'support_wrench_diagnostic':report.get('support_wrench_diagnostic'),
            'placement_xy_error_m':place.get('max_horizontal_error_m'),
            'placement_height_error_m':place.get('max_height_error_m'),
            'placement_support_fraction':place.get('support_contact_fraction'),
            'placement_samples':place.get('samples'),'stamp_skews_seen':report.get('feedback_sync',{}).get('stamp_skews_seen')}
    try:
        from center_response import summarize_center
        with (run/'approach_trace.csv').open() as f:
            center=summarize_center(list(csv.DictReader(f)),report)
        write_json(run/'center_response.json',center)
        stages=center.get('stages',{})
        peaks=[s['max_abs_finger_displacement_m'] for s in stages.values()]
        fault=center.get('fault_snapshot') or {}
        fault_disp=(fault.get('displacement') or {}).get('max_abs_m')
        result['max_sampled_loaded_finger_displacement_m']=max(peaks) if peaks else None
        result['fault_snapshot_finger_displacement_m']=float(fault_disp) if fault_disp is not None else None
        if fault_disp is not None: peaks.append(float(fault_disp))
        result['max_loaded_finger_displacement_m']=max(peaks) if peaks else None
        result['loaded_bilateral_recorded']=all(s['all_bilateral'] for s in stages.values()) if stages else None
    except (OSError,ValueError,KeyError,TypeError) as exc:
        result['center_analysis_error']=str(exc)
    return result


def summarize(batch,planned,records):
    counts={k:sum(r['classification']==k for r in records)
            for k in ('passed','trial_failed','infrastructure_error','interrupted')}
    result={'planned_trials':len(planned),'planned_run_numbers':planned,'attempted_trials':len(records),
            'not_attempted':sorted(set(planned)-{r['run_number'] for r in records}),
            'counts':counts,'pass_fraction_of_planned':counts['passed']/len(planned),
            'pass_fraction_of_attempted':counts['passed']/len(records) if records else None,
            'all_planned_passed':counts['passed']==len(planned),'all_cleanup_ok':all(r['cleanup_ok'] for r in records),
            'configuration':configuration(planned[0]),
            'trials':records,'note':'Observed nominal simulation outcomes, not a general reliability estimate. No failed trial retried.'}
    write_json(batch/'summary.json',result)
    keys=('run_number','classification','reason','reported_outcome','failed_stage','lower_completion_mode',
          'lift_min_rise_m','placement_xy_error_m','placement_height_error_m','placement_support_fraction',
          'placement_samples','stamp_skews_seen','max_loaded_finger_displacement_m',
          'max_sampled_loaded_finger_displacement_m','fault_snapshot_finger_displacement_m',
          'loaded_bilateral_recorded',
          'wall_duration_s','cleanup_ok')
    with (batch/'summary.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,keys,extrasaction='ignore')
        writer.writeheader(); writer.writerows(records)
    return result


def run_trial(number,root,reference,batch,args):
    run=root/f'pick_transfer_{number:02d}'
    env=trial_environment(number)
    corrected=corrected_protocol(number)
    deep=deep_protocol(number)
    force=force_protocol(number)
    preload=preload_protocol(number)
    stand_off=stand_off_protocol(number)
    tight=tight_protocol(number)
    commands=experiment_commands(run,reference,corrected,deep,force,preload,stand_off,tight)
    rec={'run_number':number,'run':str(run),'ros_domain_id':env['ROS_DOMAIN_ID'],
         'gz_partition':env['GZ_PARTITION'],'classification':'infrastructure_error','reason':None}
    processes=[]
    prep=gz=moveit=probe=approach=None
    start=time.monotonic(); interrupted=False
    def launch(cmd,log):
        proc=start_process(cmd,log,env)
        processes.append(proc)
        return proc
    print(f'[{number:02d}] fresh simulation: domain {env["ROS_DOMAIN_ID"]}',flush=True)
    try:
        prep=launch(commands['prepare'],batch/f'prepare_{number:02d}.log')
        if wait_process(prep,180.)!=0: raise RuntimeError('World/robot preparation failed')
        write_json(run/'repeatability_config.json',{'configuration':configuration(number),'commands':commands,
                   'ros_domain_id':env['ROS_DOMAIN_ID'],'gz_partition':env['GZ_PARTITION']})
        gz=launch(commands['gazebo'],run/'launch.log')
        probe=launch([sys.executable,str(Path(__file__).resolve()),'--probe','--probe-stage','gazebo',
                      '--startup-timeout',str(args.startup_timeout)],run/'gazebo_readiness.log')
        if wait_process(probe,args.startup_timeout+10.,(('Gazebo',gz),))!=0:
            raise RuntimeError('Gazebo readiness failed; inspect gazebo_readiness.log')
        moveit=launch(commands['moveit'],run/'moveit.log')
        watch=(('Gazebo',gz),('MoveIt',moveit))
        probe=launch([sys.executable,str(Path(__file__).resolve()),'--probe',
                      '--startup-timeout',str(args.startup_timeout)],run/'readiness.log')
        if wait_process(probe,args.startup_timeout+10.,watch)!=0:
            raise RuntimeError('ROS readiness failed; inspect readiness.log')
        print(f'[{number:02d}] ready, executing {"tight-stand-off" if tight else "stand-off-seating" if stand_off else "higher-preload" if preload else "force-seating" if force else "confirmed-touchdown" if corrected else "original"} contact-based trial',flush=True)
        approach=launch(commands['approach'],run/'execution.log')
        rc=wait_process(approach,args.trial_timeout,watch)
        rec['approach_returncode']=rc
        rec['classification'],rec['reason']=classify_report(read_report(run),rc,corrected,deep,force,preload,stand_off,tight)
    except KeyboardInterrupt:
        interrupted=True
        rec.update(classification='interrupted',reason='Operator interrupted batch')
    except (RuntimeError,TimeoutError,OSError) as exc:
        rec.update(classification='infrastructure_error',reason=str(exc))
    finally:
        # Reverse launch order: stop active approach first, then MoveIt, then
        # Gazebo. A completed approach already requested zero effort.
        cleaned=True
        for proc in reversed(processes):
            if not stop_group(proc): cleaned=False
        rec['cleanup_ok']=cleaned
        rec['wall_duration_s']=time.monotonic()-start
        if not cleaned:
            rec['cleanup_warning']='A launched process group did not disappear; next trial refused'
        rec.update(extract_metrics(read_report(run),run))
        if run.is_dir(): write_json(run/'repeatability_result.json',rec)
    print(f'[{number:02d}] {rec["classification"]}: {rec.get("reason") or rec.get("reported_outcome")}',flush=True)
    return rec,interrupted


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-simulation',action='store_true')
    parser.add_argument('--root',type=Path,default=Path('results/v2_research/physical_robot'))
    parser.add_argument('--first',type=int,default=10)
    parser.add_argument('--last',type=int,default=14)
    parser.add_argument('--startup-timeout',type=float,default=180.)
    parser.add_argument('--trial-timeout',type=float,default=900.)
    parser.add_argument('--probe',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--probe-stage',choices=('gazebo','full'),default='full',help=argparse.SUPPRESS)
    a=parser.parse_args()
    if a.probe: return probe_ros(a.startup_timeout,a.probe_stage)
    if not a.execute_simulation: parser.error('Simulation execution requires --execute-simulation')
    if not (10<=a.first<=a.last<=14 or 15<=a.first<=a.last<=19 or 20<=a.first<=a.last<=24 or 25<=a.first<=a.last<=29 or 30<=a.first<=a.last<=34 or 35<=a.first<=a.last<=39 or 40<=a.first<=a.last<=44):
        parser.error('Select one cohort: original 10–14, corrected 15–19, deep engagement 20–24, force seating 25–29 higher preload 30–34 or stand-off seating 35–39, or tight stand-off 40–44. Do not mix protocols.')
    if not (30<=a.startup_timeout<=600 and 120<=a.trial_timeout<=1800):
        parser.error('Invalid wall timeout')
    root=a.root.resolve()
    reference=root/CONFIG['reference_pregrasp']
    if not all((reference/p).is_file() for p in ('approach_report.json','manifest.json','robot.urdf',
                                             'measured_plan/pick_plan_report.json','measured_plan/pregrasp_plan_1.json')):
        parser.error('Run 07 reference evidence missing')
    if not (root/'pick_transfer_09'/'approach_report.json').is_file(): parser.error('Successful run 09 missing')
    baseline=read_report(root/'pick_transfer_09')
    if classify_report(baseline,0)[0]!='passed': parser.error('Run 09 baseline is not a pass under the fixed protocol')
    planned=list(range(a.first,a.last+1))
    batch=root/f'repeatability_{a.first:02d}_{a.last:02d}'
    if batch.exists() or any((root/f'pick_transfer_{n:02d}').exists() for n in planned):
        parser.error('Existing batch/run directory; preserve previous evidence. Choose only unused trial numbers.')
    batch.mkdir()
    records=[]
    summarize(batch,planned,records)
    for n in planned:
        rec,interrupted=run_trial(n,root,reference,batch,a)
        records.append(rec)
        summarize(batch,planned,records)
        if interrupted or not rec['cleanup_ok']: break
    result=summarize(batch,planned,records)
    print(json.dumps(result,indent=2,allow_nan=False),flush=True)
    print('Saved summary:',batch/'summary.json',flush=True)
    return 0 if result['all_planned_passed'] and result['all_cleanup_ok'] else 2

if __name__=='__main__': raise SystemExit(main())
