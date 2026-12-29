#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Navigate from scenario start, then establish a stationary handoff. Simulation only."""
import argparse
import json
import math
from pathlib import Path
import time
import yaml
from integrated_mission_support import pose_error, yaw_of, stamp, require_health
from repeat_stationary_transfer import write_json
from prepare_pick import pickup_geometry
from grasp_engagement import deep_geometry, PROFILE
from transport_support import TRANSFER_M

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from nav2_msgs.action import NavigateToPose
    from ramp_interfaces.srv import SelectBasePose
    from ramp_interfaces.msg import SafetyState, LocalizationHealth
    from ament_index_python.packages import get_package_share_directory as share
    from tf2_ros import Buffer, TransformListener
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--run',type=Path,required=True)
    p.add_argument('--execute-simulation',action='store_true'); a=p.parse_args()
    if not a.execute_simulation: p.error('Explicit simulation opt-in required')
    run=a.run.resolve(); path=run/'navigation_report.json'
    if path.exists(): p.error('Use fresh run')
    m=json.loads((run/'manifest.json').read_text())
    sc=yaml.safe_load((Path(share('ramp_gazebo'))/'scenarios/demo_open.yaml').read_text())
    core=yaml.safe_load((Path(share('ramp_core'))/'config/ramp_core.yaml').read_text())
    if max(pose_error(m['start'],sc['start']))>1e-8: p.error('Must spawn at scenario start')
    rclpy.init(); node=Node('ramp_integrated_handoff',parameter_overrides=[Parameter('use_sim_time',value=True)])
    latest={}
    def capture(k): return lambda msg:latest.update({k:(msg,time.monotonic())})
    state_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    subs=[node.create_subscription(Clock,'/clock',capture('clock'),state_qos),
          node.create_subscription(Odometry,'/odometry/filtered',capture('odom'),state_qos),
          node.create_subscription(Odometry,'/ramp/ground_truth/odom',capture('base'),state_qos),
          node.create_subscription(SafetyState,'/ramp/safety/state',capture('safety'),10),
          node.create_subscription(LocalizationHealth,'/localization_health',capture('health'),
              QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    buf=Buffer(); listener=TransformListener(buf,node)
    planner=node.create_client(SelectBasePose,'/ramp/select_base_pose')
    nav=ActionClient(node,NavigateToPose,'/navigate_to_pose')
    report={'passed':False,'simulation_only':True,'prior_source':'scenario YAML object prior',
            'planning_pose_source':'map to base_footprint TF; GT stationary drift anchor only'}
    handle=None; pending=None
    def now():
        if 'clock' not in latest or time.monotonic()-latest['clock'][1]>1.: raise RuntimeError('Clock unavailable')
        return stamp(latest['clock'][0].clock)
    def map_pose():
        t=buf.lookup_transform('map','base_footprint',Time())
        if not -.8<=now()-stamp(t.header.stamp)<=1.: raise RuntimeError('Stale map/base TF')
        v=t.transform.translation
        return {'x':v.x,'y':v.y,'yaw':yaw_of(t.transform.rotation)}
    def fresh_odom(k):
        msg,receipt=latest[k]
        if time.monotonic()-receipt>1. or abs(now()-stamp(msg.header.stamp))>.2: raise RuntimeError('Stale '+k)
        return msg
    def guard(): require_health(latest,now(),time.monotonic(),stowed=True)
    def spin_until(pred,seconds,guarded=False):
        deadline=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if guarded: guard()
            if pred(): return
        raise RuntimeError('Timeout waiting for navigation readiness/result')
    try:
        def ready():
            try:
                guard(); map_pose(); fresh_odom('odom'); fresh_odom('base')
                return planner.service_is_ready() and nav.server_is_ready()
            except Exception: return False
        spin_until(ready,180)
        start=map_pose()
        initial_gt=fresh_odom('base').pose.pose  # retained only for offline navigation score
        start_gt={'x':initial_gt.position.x,'y':initial_gt.position.y,'yaw':yaw_of(initial_gt.orientation)}
        req=SelectBasePose.Request(); req.object_pose.header.frame_id='map'
        req.object_pose.header.stamp=node.get_clock().now().to_msg()
        obj=sc['object']; pose=req.object_pose.pose
        pose.position.x,pose.position.y,pose.position.z=map(float,obj['position'])
        pose.orientation.z=math.sin(obj['yaw']/2); pose.orientation.w=math.cos(obj['yaw']/2)
        req.object_size=list(map(float,obj['size']))
        req.start_x,req.start_y,req.start_yaw=start['x'],start['y'],start['yaw']
        req.method='robust'; req.task='pick'
        future=planner.call_async(req); spin_until(future.done,45,True)
        res=future.result()
        if res is None or not res.success or res.rejected or res.base_goal.header.frame_id!='map':
            raise RuntimeError('Robust planner refused base goal')
        if not math.isfinite(res.estimated_success): raise RuntimeError('Nonfinite planner estimate')
        goal_pose=res.base_goal.pose
        goal={'x':goal_pose.position.x,'y':goal_pose.position.y,'yaw':yaw_of(goal_pose.orientation)}
        if pose_error(start,goal)[0]<=.2: raise RuntimeError('Navigation goal too close to initial pose')
        report.update(start_estimate=start,goal_estimate=goal,planner_predicted_success=res.estimated_success,
                      planner_n_feasible=res.n_feasible)
        msg=NavigateToPose.Goal(); msg.pose=res.base_goal; msg.pose.header.stamp=node.get_clock().now().to_msg()
        pending=nav.send_goal_async(msg); spin_until(pending.done,20,True)
        handle=pending.result(); pending=None
        if handle is None or not handle.accepted: raise RuntimeError('Navigation goal rejected')
        f=handle.get_result_async(); spin_until(f.done,420,True)
        result=f.result(); report['navigation_action_status']=result.status
        if result.status!=4 or getattr(result.result,'error_code',0)!=0: raise RuntimeError('Nav2 mission failed')
        handle=None
        stable=None
        def settled():
            nonlocal stable
            od=fresh_odom('odom'); t=od.twist.twist
            speed=math.hypot(t.linear.x,t.linear.y); omega=abs(t.angular.z)
            if not (speed<=.015 and omega<=.025): stable=None; return False
            if stable is None: stable=now()
            return now()-stable>=.75
        spin_until(settled,45,True)
        end=map_pose(); gt=fresh_odom('base').pose.pose
        anchor={'x':gt.position.x,'y':gt.position.y,'yaw':yaw_of(gt.orientation)}
        dist,angle=pose_error(end,goal); moved=pose_error(end,start)[0]
        if dist>.15 or angle>.18 or moved<=.2: raise RuntimeError('Estimated arrival/handoff gate failed')
        g=core['planner']['grasp']
        geometry=deep_geometry(pickup_geometry(sc,end,g['grasp_depth'],g['pregrasp_height']))
        target=list(map(float,obj['position'])); target[0]+=TRANSFER_M
        write_json(run/'spawn_manifest.json',m)
        m.update(start=end,geometry=geometry,grasp_profile=PROFILE,pose_source='estimated map TF after Nav2',
                 stationary_reference_gt=anchor,
                 integrated_mission={'evaluation_target_map_m':target,'navigation_goal':goal})
        write_json(run/'manifest.json',m)
        report.update(passed=True,measured_motion_m=moved,arrival_error_estimate_m=dist,
                      arrival_error_estimate_rad=angle,arrival_estimate=end,
                      stationary_reference_gt=anchor,safety_and_localization_handoff=True,
                      evaluation_only={'gt_motion_m':pose_error(anchor,start_gt)[0],
                          'gt_goal_error_m':pose_error(anchor,goal)[0],
                          'gt_goal_error_rad':pose_error(anchor,goal)[1]})
    except (Exception,KeyboardInterrupt) as e:
        report['reason']=str(e) or 'interrupted'
    finally:
        if rclpy.ok():
            try:
                if pending is not None:
                    rclpy.spin_until_future_complete(node,pending,timeout_sec=2.)
                    if pending.done(): handle=pending.result()
                if handle is not None and handle.accepted:
                    f=handle.cancel_goal_async(); rclpy.spin_until_future_complete(node,f,timeout_sec=3.)
                    report['nav_cancel_requested']=True
            except Exception as e: report['cleanup_error']=str(e)
        write_json(path,report)
        print(json.dumps(report,indent=2),flush=True)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['passed'] else 2

if __name__=='__main__': raise SystemExit(main())
