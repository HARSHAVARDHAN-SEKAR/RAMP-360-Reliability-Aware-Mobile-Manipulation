#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Open/close/reopen actual RAMP jaws with bounded effort, no object grasp.

This is commissioning, not a payload-lift test. Never run on physical hardware.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

JOINTS=('gripper_left_finger_joint','gripper_right_finger_joint')
STAGES=(('open',.018),('close',-.004),('reopen',.018))


def command(target,q,v,kp=350.,kd=4.):
    if not all(math.isfinite(x) for x in (target,q,v)):
        raise ValueError('Nonfinite joint state')
    return max(-8.,min(8.,kp*(target-q)-kd*v))


class BoundedPI:
    """Low-bandwidth PI(D) with an integral effort cap and conditional integration."""
    def __init__(self,kp,ki,kd,cap):
        if not all(math.isfinite(x) for x in (kp,ki,kd,cap)) or not (0<kp<=350 and 0<=ki<=200 and 0<=kd<=4 and 0<cap<=8):
            raise ValueError('Invalid controller gains or effort limit')
        self.kp,self.ki,self.kd,self.cap=kp,ki,kd,cap
        self.integral_n=0.

    def step(self,target,q,v,dt):
        if not all(math.isfinite(x) for x in (target,q,v,dt)) or not 0<=dt<=.10:
            raise ValueError('Invalid joint feedback or integration interval')
        error=target-q
        bound=min(1.5,self.cap)
        candidate=max(-bound,min(bound,self.integral_n+self.ki*error*dt))
        raw=self.kp*error+candidate-self.kd*v
        if not ((raw>self.cap and error>0) or (raw<-self.cap and error<0)):
            self.integral_n=candidate
        return max(-self.cap,min(self.cap,self.kp*error+self.integral_n-self.kd*v))


def ramp_target(start,target,elapsed,rate):
    if rate==0:
        return target
    distance=rate*max(0.,elapsed)
    return start+max(-distance,min(distance,target-start))


def evaluate(rows):
    stats={}
    for name,target in STAGES:
        tail=[r for r in rows if r['phase']==name and r['elapsed_s']>=3.0]
        errors=[abs(r[side+'_m']-target) for r in tail for side in ('left','right')]
        speeds=[abs(r[side+'_velocity']) for r in tail for side in ('left','right')]
        bad_position=sum(not math.isfinite(x) or x>.0025 for x in errors)
        bad_velocity=sum(not math.isfinite(x) or x>.025 for x in speeds)
        ok=len(tail)>=10 and bad_position==0 and bad_velocity==0
        stats[name]={'passed':ok,'samples':len(tail),
                     'max_error_m':max((x for x in errors if math.isfinite(x)),default=None),
                     'max_abs_velocity_m_s':max((x for x in speeds if math.isfinite(x)),default=None),
                     'position_violations':bad_position,'velocity_violations':bad_velocity,
                     'nonfinite_values':sum(not math.isfinite(x) for x in errors+speeds)}
    return {'outcome':'jaw_motion_pass' if all(s['passed'] for s in stats.values()) else 'jaw_motion_failed','stages':stats,'note':'No payload lift tested; effort commands are not measured contact force.'}


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Float64MultiArray
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True)
    p.add_argument('--kp',type=float,default=350.)
    p.add_argument('--kd',type=float,default=4.)
    p.add_argument('--ki',type=float,default=0.)
    p.add_argument('--effort-cap',type=float,default=8.)
    p.add_argument('--ramp-rate',type=float,default=0.)
    a=p.parse_args()
    try:
        regulators=[BoundedPI(a.kp,a.ki,a.kd,a.effort_cap) for _ in JOINTS]
    except ValueError as exc:
        p.error(str(exc))
    if not 0<=a.ramp_rate<=.1: p.error('Require 0 <= ramp rate <= 0.1 m/s')
    if not (a.run/'manifest.json').is_file(): p.error('prepare run first')
    if (a.run/'jaw_trace.csv').exists() or (a.run/'jaw_report.json').exists(): p.error('use a fresh run directory')
    rclpy.init(); node=Node('ramp_physical_jaw_probe')
    clock=None; stamp=None; state={}; received=-math.inf; rows=[]
    def seconds(t): return t.sec+t.nanosec*1e-9
    def on_clock(m):
        nonlocal clock
        clock=seconds(m.clock)
    def on_state(m):
        nonlocal state,stamp,received
        state={n:(q,v) for n,q,v in zip(m.name,m.position,m.velocity)}; stamp=seconds(m.header.stamp); received=time.monotonic()
    subs=[node.create_subscription(Clock,'/clock',on_clock,qos_profile_sensor_data),node.create_subscription(JointState,'/joint_states',on_state,qos_profile_sensor_data)]
    pub=node.create_publisher(Float64MultiArray,'/gripper_effort_controller/commands',10)
    def ready():
        return clock is not None and stamp is not None and -.1<=clock-stamp<=.3 and time.monotonic()-received<=1.0 and all(n in state for n in JOINTS) and pub.get_subscription_count()>0
    def send(values): pub.publish(Float64MultiArray(data=list(values)))
    report=None
    try:
        deadline=time.monotonic()+30
        while rclpy.ok() and not ready() and time.monotonic()<deadline: rclpy.spin_once(node,timeout_sec=.05)
        if not ready(): raise RuntimeError('No fresh joint/clock data or effort-controller subscriber')
        for phase,target in STAGES:
            start=clock; last=-math.inf; deadline=time.monotonic()+90
            initial=[state[n][0] for n in JOINTS]; last_stamp=None
            while rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.01)
                if time.monotonic()>deadline or clock<start: raise RuntimeError('Clock stalled or reset')
                if clock-start>=4.: break
                if clock-last<.02: continue
                if not ready(): raise RuntimeError('Joint/clock/command telemetry unavailable')
                # Integrate only new joint-state samples, not repeated callbacks.
                if last_stamp is not None and stamp==last_stamp: continue
                if not -.05<=clock-stamp<=.10: raise RuntimeError('Joint state too old for effort feedback')
                dt=0. if last_stamp is None else stamp-last_stamp
                last=clock; last_stamp=stamp
                (l,lv),(r,rv)=[state[n] for n in JOINTS]
                refs=[ramp_target(q,target,clock-start,a.ramp_rate) for q in initial]
                efforts=[c.step(ref,q,v,dt) for c,ref,(q,v) in zip(regulators,refs,((l,lv),(r,rv)))]
                send(efforts)
                rows.append(dict(phase=phase,elapsed_s=clock-start,sim_s=clock,target_m=target,left_m=l,right_m=r,left_velocity=lv,right_velocity=rv,left_command_n=efforts[0],right_command_n=efforts[1],left_ref_m=refs[0],right_ref_m=refs[1],left_integral_n=regulators[0].integral_n,right_integral_n=regulators[1].integral_n,state_age_s=clock-stamp,feedback_dt_s=dt))
            if not rclpy.ok(): raise RuntimeError('Interrupted')
        report=evaluate(rows)
    except (Exception,KeyboardInterrupt) as e:
        report={'outcome':'invalid_run','reason':str(e) or 'interrupted'}
    finally:
        if rclpy.ok():
            try:
                for _ in range(10): send([0.,0.]); time.sleep(.025)
            except Exception: pass
        if rows:
            with (a.run/'jaw_trace.csv').open('x') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        report['controller']={'kp_n_m':a.kp,'ki_n_per_m_s':a.ki,'kd_ns_m':a.kd,'effort_cap_n':a.effort_cap,'ramp_rate_m_s':a.ramp_rate,'nominal_command_interval_s':.02}
        (a.run/'jaw_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n'); print(json.dumps(report,indent=2))
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['outcome']=='jaw_motion_pass' else 2

if __name__=='__main__': raise SystemExit(main())
