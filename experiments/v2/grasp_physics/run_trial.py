#!/usr/bin/env python3
"""Contact-gated lift trial. Object ground truth is logged for evaluation only."""
import argparse
import csv
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Float64
from evaluate import evaluate

class Lab(Node):
    def __init__(self):
        super().__init__('grasp_lab_trial')
        self.t=None; self.joints={}; self.jt=-math.inf; self.gt=-math.inf; self.z=math.nan
        self.contact={s:(-math.inf,False) for s in ('left','right')}; self.pairs={s:set() for s in ('left','right')}; self.contact_msgs={s:0 for s in ('left','right')}
        self.create_subscription(Clock,'/grasp_lab/clock',self.clock_cb,qos_profile_sensor_data)
        self.create_subscription(JointState,'/grasp_lab/joints',self.joints_cb,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/grasp_lab/object_gt',self.gt_cb,qos_profile_sensor_data)
        for s in self.contact: self.create_subscription(Contacts,f'/grasp_lab/{s}_contact',lambda m,s=s:self.contact_cb(s,m),qos_profile_sensor_data)
        self.pub={s:self.create_publisher(Float64,f'/grasp_lab/{s}_cmd',10) for s in ('left','right','lift')}
    @staticmethod
    def stamp(s): return s.sec+s.nanosec*1e-9
    def clock_cb(self,m): self.t=self.stamp(m.clock)
    def joints_cb(self,m):
        self.joints={n.split('::')[-1]:p for n,p in zip(m.name,m.position)}; self.jt=self.stamp(m.header.stamp)
    def gt_cb(self,m): self.z=m.pose.pose.position.z; self.gt=self.stamp(m.header.stamp)
    def contact_cb(self,s,m):
        self.contact_msgs[s]+=1
        pairs=[(c.collision1.name,c.collision2.name) for c in m.contacts]
        self.pairs[s].update(pairs)
        def target(name): return 'target_box' in name.split('::') or 'target_box' in name.split('/')
        self.contact[s]=(self.t if self.t is not None else -math.inf,any(target(a) or target(b) for a,b in pairs))
    def fresh(self,stamp): return self.t is not None and -.05<=self.t-stamp<=.20
    def bilateral(self): return all(hit and self.fresh(t) for t,hit in self.contact.values())
    def command(self,jaw,lift):
        for s,p in self.pub.items(): p.publish(Float64(data=float(lift if s=='lift' else jaw)))
    def ready(self): return self.t is not None and {'left','right','lift'}<=self.joints.keys() and self.fresh(self.jt) and all(p.get_subscription_count()>0 for p in self.pub.values())


def main():
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True); a=p.parse_args()
    if not (a.run/'config.json').is_file(): p.error('generate world first')
    if (a.run/'trace.csv').exists(): p.error('trial directory already used; generate a new world')
    rclpy.init(); node=Lab(); rows=[]; gate=False; result=None; failure=None
    def spin_until_ready():
        deadline=time.monotonic()+30
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if node.ready(): return
        raise RuntimeError('No fresh joint/clock data or command bridge. Check gz and ROS topics.')
    def phase(name,duration,cmd):
        start=node.t; last=-math.inf; stable=None; max_wall=time.monotonic()+max(30,duration*15)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.025)
            if time.monotonic()>max_wall: raise RuntimeError('clock stalled in '+name)
            e=node.t-start
            if e<-.001: raise RuntimeError('clock reset')
            if e>=duration: return stable is not None and node.t-stable>=.3
            if node.t-last<.049: continue
            last=node.t
            if not node.fresh(node.jt): raise RuntimeError('joint telemetry stale')
            bilateral=node.bilateral()
            stable=(node.t if stable is None else stable) if bilateral else None
            jaw,lift=cmd(e); node.command(jaw,lift)
            rows.append(dict(phase=name,elapsed_s=e,sim_s=node.t,jaw_cmd_m=jaw,lift_cmd_m=lift,left_m=node.joints.get('left',math.nan),right_m=node.joints.get('right',math.nan),lift_m=node.joints.get('lift',math.nan),bilateral=bilateral,joint_fresh=node.fresh(node.jt),gt_fresh=node.fresh(node.gt),object_z_m=node.z))
        raise RuntimeError('interrupted')
    try:
        spin_until_ready()
        phase('settle',2.,lambda e:(0.,0.))
        gate=phase('close',3.,lambda e:(min(.026,e*.026/1.5),0.))
        if gate:
            phase('lift',3.,lambda e:(.026,.15*min(1,e/2.5)))
            phase('hold',2.5,lambda e:(.026,.15))
            phase('lower',3.,lambda e:(.026,.15*max(0,1-e/2.5)))
        phase('release',2.,lambda e:(0.,0.))
        result=evaluate(rows,gate)
        if not gate and not all(node.contact_msgs.values()): result={'outcome':'contact_gate_unverified','reason':'one or both contact topics supplied no messages; inspect sensors before interpreting'}
        if not gate and any(any(not a or not b for a,b in pairs) for pairs in node.pairs.values()): result={'outcome':'contact_identity_unverified','reason':'contact names missing; inspect raw messages'}
    except (Exception,KeyboardInterrupt) as exc:
        failure=str(exc) or 'interrupted'; result={'outcome':'invalid_run','reason':failure}
    finally:
        if rows:
            with (a.run/'trace.csv').open('x') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        result.update(gate_passed=gate,contact_message_counts=node.contact_msgs,observed_contact_pairs={s:sorted(v) for s,v in node.pairs.items()},limitations='Isolated Gazebo fixture; ground truth used only for offline lift scoring. PID force cap is not measured force. No full RAMP robot integration.')
        (a.run/'report.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n'); print(json.dumps(result,indent=2))
        node.destroy_node(); rclpy.shutdown()
    return 2 if failure or result["outcome"].startswith("invalid") or result["outcome"].endswith("unverified") else 0
if __name__=='__main__': raise SystemExit(main())
