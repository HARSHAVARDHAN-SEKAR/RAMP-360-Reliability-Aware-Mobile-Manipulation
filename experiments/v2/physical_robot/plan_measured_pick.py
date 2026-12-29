#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Plan-only variant using measured open jaws held by a separate commissioning process."""
import argparse
import copy
import hashlib
from grasp_engagement import reference_geometry_matches
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

FINGERS=['gripper_left_finger_joint','gripper_right_finger_joint']
ARM=['ur_'+n+'_joint' for n in ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3')]
FRAME='base_footprint'
REFERENCE_JOINT_TOL_RAD=.0001
REFERENCE_PLANNING_TIME_S=20.


def top_down_quaternion(yaw):
    return [math.cos(yaw/2),math.sin(yaw/2),0.,0.]


def endpoint_state(names, positions, trajectory_names, endpoint):
    if len(names)!=len(positions) or len(trajectory_names)!=len(endpoint) or not set(trajectory_names)<=set(names):
        raise ValueError('Incompatible trajectory state')
    update=dict(zip(trajectory_names,endpoint))
    return [update.get(n,p) for n,p in zip(names,positions)]


def start_error(names, positions, trajectory):
    expected=dict(zip(names,positions))
    jt=trajectory.joint_trajectory
    return max(abs(expected[n]-q) for n,q in zip(jt.joint_names,jt.points[0].positions))


def trajectory_ok(traj):
    jt=traj.joint_trajectory
    return (len(jt.joint_names)==len(ARM) and set(jt.joint_names)==set(ARM)
            and len(jt.points)>=2 and all(len(p.positions)==len(ARM) and all(map(math.isfinite,p.positions)) for p in jt.points))


def yaw_candidates(index=None):
    """Default search or a single explicitly requested orientation; no fallback."""
    if index is None:
        return tuple(range(4))
    if type(index) is not int or index not in range(4):
        raise ValueError('Pick yaw index must be 0, 1, 2 or 3')
    return (index,)


def pregrasp_attempts(index=None, use_reference=False):
    candidates=yaw_candidates(index)
    if not use_reference:
        return tuple((k,'pose',8.) for k in candidates)
    if index is None:
        raise ValueError('Reference pregrasp requires an explicit yaw index')
    # Two bounded joint-goal requests and one same-yaw pose-goal fallback.
    return ((index,'reference_joint',REFERENCE_PLANNING_TIME_S),
            (index,'reference_joint',REFERENCE_PLANNING_TIME_S),
            (index,'pose',REFERENCE_PLANNING_TIME_S))


def geometry_hash(urdf):
    # The Gazebo plugin contains a run-specific controllers.yaml path.
    # Compare the link/joint model used for kinematics and collision checks.
    root=ET.parse(urdf).getroot()
    model=ET.Element('robot',{'name':root.get('name','')})
    for child in root:
        if child.tag in ('link','joint'):
            model.append(copy.deepcopy(child))
    canonical=ET.canonicalize(ET.tostring(model,encoding='unicode'),strip_text=True)
    return hashlib.sha256(canonical.encode()).hexdigest()


def read_reference_pregrasp(reference_run, current_run, index):
    """Import only six endpoint joint values, never a saved executable path."""
    pregrasp_attempts(index,True)
    reference_run=Path(reference_run).resolve()
    current_run=Path(current_run).resolve()
    if reference_run==current_run:
        raise ValueError('Reference run must be a different completed run')
    reference_manifest=json.loads((reference_run/'manifest.json').read_text())
    current_manifest=json.loads((current_run/'manifest.json').read_text())
    keys=('scenario','mode','start','collision_names','effort_limit_n',
          'joint_lower_m','joint_upper_m')
    if any(key not in reference_manifest or key not in current_manifest or
           reference_manifest[key]!=current_manifest[key] for key in keys) or not reference_geometry_matches(reference_manifest,current_manifest):
        raise ValueError('Reference scenario, geometry or base pose does not match')
    if reference_manifest['mode']!='stationary_pick_plan_only':
        raise ValueError('Wrong reference run mode')
    ref_hash=geometry_hash(reference_run/'robot.urdf')
    if ref_hash!=geometry_hash(current_run/'robot.urdf'):
        raise ValueError('Reference robot kinematics or collision geometry differs')
    plan_dir=reference_run/'measured_plan'
    plan=json.loads((plan_dir/'pick_plan_report.json').read_text())
    execution=json.loads((reference_run/'approach_report.json').read_text())
    if (plan.get('outcome')!='nominal_pick_path_planned' or
        type(plan.get('selected_yaw_index')) is not int or plan['selected_yaw_index']!=index or
        type(execution.get('selected_yaw_index')) is not int or execution['selected_yaw_index']!=index or
        execution.get('simulation_only') is not True or
        not all(execution.get('stages',{}).get(k,{}).get('passed') is True
                for k in ('pregrasp','descent'))):
        raise ValueError('Reference pregrasp and descent were not successfully executed at this yaw')
    path=plan_dir/f'pregrasp_plan_{index}.json'
    data=path.read_bytes()
    jt=json.loads(data)['joint_trajectory']
    names=jt['joint_names']; points=jt['points']
    if (len(names)!=len(ARM) or set(names)!=set(ARM) or len(points)<2 or
        len(points[-1]['positions'])!=len(ARM) or
        not all(map(math.isfinite,points[-1]['positions']))):
        raise ValueError('Invalid reference arm endpoint')
    q=dict(zip(names,points[-1]['positions']))
    root=ET.parse(current_run/'robot.urdf').getroot()
    for name,value in q.items():
        limit=root.find(f"joint[@name='{name}']/limit")
        if limit is None or not float(limit.get('lower'))<=value<=float(limit.get('upper')):
            raise ValueError('Reference endpoint outside joint limits: '+name)
    return {'run':str(reference_run),'yaw_index':index,'robot_geometry_sha256':ref_hash,
            'source_plan_sha256':hashlib.sha256(data).hexdigest(),
            'joint_goal_rad':{name:q[name] for name in ARM}}


def pose_constraints_valid(response):
    # Require explicit evaluation of both the position and orientation constraint.
    results=response.constraint_result
    return bool(response.valid and len(results)==2 and all(r.result for r in results))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    from moveit_msgs.msg import CollisionObject, Constraints, PositionConstraint, OrientationConstraint, JointConstraint, RobotState
    from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetCartesianPath, GetStateValidity
    p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True); p.add_argument('--pick-yaw-index',type=int,choices=range(4),default=None); p.add_argument('--reference-pregrasp-run',type=Path,help='Use a previously executed endpoint as a fresh joint-space planning goal'); a=p.parse_args(); run=a.run.resolve()
    if a.reference_pregrasp_run is not None and a.pick_yaw_index is None: p.error('Reference pregrasp requires --pick-yaw-index')
    manifest=json.loads((run/'manifest.json').read_text())
    if manifest['mode']!='stationary_pick_plan_only': p.error('Wrong manifest mode')
    if (run/'pick_plan_report.json').exists(): p.error('Use a fresh run directory')
    geom=manifest['geometry']; base=manifest.get('stationary_reference_gt',manifest['start']) if 'integrated_mission' in manifest else manifest['start']; report={'outcome':'invalid_run','execution_attempted':False,'nominal_scene':'integrated_mission' not in manifest,'measured_open_fingers_required':True,'attempts':[],'requested_yaw_index':a.pick_yaw_index,
        'reference_pregrasp_requested':a.reference_pregrasp_run is not None}
    rclpy.init(); node=Node('ramp_measured_pick_plan')
    latest={}
    def capture(key):
        return lambda msg: latest.update({key:(msg,time.monotonic())})
    subs=[node.create_subscription(JointState,'/joint_states',capture('joints'),qos_profile_sensor_data),node.create_subscription(Odometry,'/ramp/ground_truth/odom',capture('base'),qos_profile_sensor_data),node.create_subscription(Clock,'/clock',capture('clock'),qos_profile_sensor_data)]
    def call(typ,topic,req,timeout=45.):
        cli=node.create_client(typ,topic)
        try:
            if not cli.wait_for_service(timeout_sec=20.): raise RuntimeError('Missing service '+topic)
            future=cli.call_async(req); rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
            if not future.done() or future.result() is None: raise RuntimeError('No response from '+topic)
            return future.result()
        finally: node.destroy_client(cli)
    def stamp(t): return t.sec+t.nanosec*1e-9
    def pose(xyz,yaw,down=False):
        out=Pose(); out.position.x,out.position.y,out.position.z=map(float,xyz)
        q=top_down_quaternion(yaw) if down else [0.,0.,math.sin(yaw/2),math.cos(yaw/2)]
        out.orientation.x,out.orientation.y,out.orientation.z,out.orientation.w=q
        return out
    def primitive(size):
        out=SolidPrimitive(); out.type=SolidPrimitive.BOX; out.dimensions=list(map(float,size)); return out
    def write_msg(path,msg):
        # ROS conversion may preserve array.array for primitive sequences.
        def default(x):
            if hasattr(x,'tolist'): return x.tolist()
            raise TypeError(type(x).__name__)
        path.write_text(json.dumps(message_to_ordereddict(msg),indent=2,default=default,allow_nan=False)+'\n')
    try:
        ref=None
        if a.reference_pregrasp_run is not None:
            ref=read_reference_pregrasp(a.reference_pregrasp_run,run.parent,a.pick_yaw_index)
            report['reference_pregrasp']=ref
        deadline=time.monotonic()+30
        while time.monotonic()<deadline and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            if all(k in latest and time.monotonic()-latest[k][1]<1 for k in ('joints','base','clock')):
                js=latest['joints'][0]; od=latest['base'][0]; now=stamp(latest['clock'][0].clock)
                if set(ARM+FINGERS)<=set(js.name) and abs(now-stamp(js.header.stamp))<.2 and abs(now-stamp(od.header.stamp))<.2: break
        else: raise RuntimeError('No fresh joint/base/clock feedback')
        bp=od.pose.pose; q=bp.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        d=math.hypot(bp.position.x-base['x'],bp.position.y-base['y']); dy=abs(math.atan2(math.sin(yaw-base['yaw']),math.cos(yaw-base['yaw'])))
        report['base_pose_verification_only']={'position_error_m':d,'yaw_error_rad':dy}
        if not math.isfinite(d) or not math.isfinite(dy): raise RuntimeError('Nonfinite base verification')
        if d>.025 or dy>.035: raise RuntimeError('Actual simulated base differs from nominal pose; do not use this planning scene')
        if len(js.name)!=len(js.position) or not all(map(math.isfinite,js.position)):
            raise RuntimeError('Invalid joint position telemetry')
        state=RobotState(); state.joint_state=copy.deepcopy(js); state.joint_state.velocity=[]; state.joint_state.effort=[]
        report['actual_finger_positions_m']={n:js.position[js.name.index(n)] for n in FINGERS}
        if any(abs(js.position[js.name.index(n)]-.018)>.0005 for n in FINGERS):
            raise RuntimeError('Measured fingers are not within 0.5 mm of open target')
        if len(js.velocity)!=len(js.name) or any(not math.isfinite(js.velocity[js.name.index(n)]) or abs(js.velocity[js.name.index(n)])>.025 for n in FINGERS):
            raise RuntimeError('Measured fingers are not settled')
        state.joint_state.position=list(js.position)
        state.is_diff=False
        # All geometry is from scenario YAML, not live object ground truth.
        apply=ApplyPlanningScene.Request(); apply.scene.is_diff=True; apply.scene.robot_state.is_diff=True
        for b in geom['boxes']:
            obj=CollisionObject(); obj.header.frame_id=FRAME; obj.id=b['name']; obj.operation=CollisionObject.ADD
            if hasattr(obj,'pose'): obj.pose.orientation.w=1.
            obj.primitives=[primitive(b['size'])]; obj.primitive_poses=[pose(b['position'],b['yaw'])]
            apply.scene.world.collision_objects.append(obj)
        if not call(ApplyPlanningScene,'/apply_planning_scene',apply).success: raise RuntimeError('Planning scene rejected')
        valid=GetStateValidity.Request(); valid.robot_state=state; valid.group_name=''
        if not call(GetStateValidity,'/check_state_validity',valid).valid: raise RuntimeError('Measured open-gripper start state in collision or invalid')
        report['scene_objects']=[b['name'] for b in geom['boxes']]
        reference_valid=None
        for k,strategy,planning_time in pregrasp_attempts(a.pick_yaw_index,ref is not None):
            yaw=geom['tool_yaw']+k*math.pi/2; pre=pose(geom['pregrasp'],yaw,True); grasp=pose(geom['grasp'],yaw,True)
            req=GetMotionPlan.Request(); m=req.motion_plan_request; m.group_name='arm'; m.start_state=state; m.num_planning_attempts=3; m.allowed_planning_time=planning_time; m.max_velocity_scaling_factor=.15; m.max_acceleration_scaling_factor=.15
            c=Constraints(); pc=PositionConstraint(); pc.header.frame_id=FRAME; pc.link_name='tcp_link'; pc.weight=1.
            sphere=SolidPrimitive(); sphere.type=SolidPrimitive.SPHERE; sphere.dimensions=[.004]
            pc.constraint_region.primitives=[sphere]; pc.constraint_region.primitive_poses=[pre]
            oc=OrientationConstraint(); oc.header.frame_id=FRAME; oc.link_name='tcp_link'; oc.orientation=pre.orientation; oc.absolute_x_axis_tolerance=.025; oc.absolute_y_axis_tolerance=.025; oc.absolute_z_axis_tolerance=.025; oc.weight=1.
            c.position_constraints=[pc]; c.orientation_constraints=[oc]; m.goal_constraints=[c]
            entry={'yaw_index':k,'strategy':strategy,'attempt':len(report['attempts'])+1,
                   'allowed_planning_time_s':planning_time}
            report['attempts'].append(entry)
            if strategy=='reference_joint':
                q=ref['joint_goal_rad']
                if reference_valid is None:
                    seed=copy.deepcopy(state)
                    seed.joint_state.position=endpoint_state(list(state.joint_state.name),
                        list(state.joint_state.position),list(q),list(q.values()))
                    check=GetStateValidity.Request(); check.robot_state=seed
                    check.group_name=''; check.constraints=c
                    reference_valid=pose_constraints_valid(call(GetStateValidity,'/check_state_validity',check))
                    report['reference_endpoint_collision_and_pose_valid']=reference_valid
                if not reference_valid:
                    entry['skipped']='Reference endpoint failed current pose or collision constraints'
                    continue
                goal=Constraints()
                for name in ARM:
                    jc=JointConstraint(); jc.joint_name=name; jc.position=q[name]
                    jc.tolerance_above=REFERENCE_JOINT_TOL_RAD; jc.tolerance_below=REFERENCE_JOINT_TOL_RAD
                    jc.weight=1.; goal.joint_constraints.append(jc)
                m.goal_constraints=[goal]
            started=time.monotonic()
            res=call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
            entry.update(pregrasp_error_code=res.error_code.val,
                         pregrasp_points=len(res.trajectory.joint_trajectory.points),
                         service_elapsed_wall_s=time.monotonic()-started)
            if res.error_code.val!=1 or not trajectory_ok(res.trajectory): continue
            entry['pregrasp_start_error_rad']=start_error(state.joint_state.name,state.joint_state.position,res.trajectory)
            if entry['pregrasp_start_error_rad']>.05: continue
            jt=res.trajectory.joint_trajectory; end=copy.deepcopy(state)
            end.joint_state.position=endpoint_state(list(state.joint_state.name),list(state.joint_state.position),list(jt.joint_names),list(jt.points[-1].positions))
            valid.robot_state=end
            if not call(GetStateValidity,'/check_state_validity',valid).valid: entry['pregrasp_endpoint_valid']=False; continue
            entry['pregrasp_endpoint_valid']=True
            if ref is not None:
                # A joint-goal planner need not satisfy the original TCP pose.
                # Explicitly recheck the original pose constraints at the new endpoint.
                check=GetStateValidity.Request(); check.robot_state=end
                check.group_name=''; check.constraints=c
                entry['pregrasp_pose_constraints_valid']=pose_constraints_valid(call(GetStateValidity,'/check_state_validity',check))
                if not entry['pregrasp_pose_constraints_valid']: continue
            if strategy=='reference_joint':
                actual=dict(zip(jt.joint_names,jt.points[-1].positions))
                entry['reference_endpoint_error_rad']=max(abs(actual[n]-q[n]) for n in ARM)
                if entry['reference_endpoint_error_rad']>REFERENCE_JOINT_TOL_RAD+1e-8: continue
            # Keep each candidate separate; only publish canonical paths as a pair.
            if ref is not None:
                write_msg(run/f"pregrasp_candidate_{entry['attempt']}_{k}.json",res.trajectory)
            else:
                write_msg(run/f'pregrasp_plan_{k}.json',res.trajectory)
            cart=GetCartesianPath.Request(); cart.header.frame_id=FRAME; cart.start_state=end; cart.group_name='arm'; cart.link_name='tcp_link'; cart.waypoints=[grasp]; cart.max_step=.005; cart.avoid_collisions=True; cart.jump_threshold=2.
            if hasattr(cart,'revolute_jump_threshold'): cart.revolute_jump_threshold=.20
            if hasattr(cart,'max_velocity_scaling_factor'): cart.max_velocity_scaling_factor=.10; cart.max_acceleration_scaling_factor=.10
            desc=call(GetCartesianPath,'/compute_cartesian_path',cart)
            entry.update(descent_fraction=float(desc.fraction) if math.isfinite(desc.fraction) else None,descent_error_code=desc.error_code.val,descent_points=len(desc.solution.joint_trajectory.points))
            if desc.error_code.val!=1 or not math.isfinite(desc.fraction) or desc.fraction<.999 or not trajectory_ok(desc.solution): continue
            entry['descent_start_error_rad']=start_error(end.joint_state.name,end.joint_state.position,desc.solution)
            if entry['descent_start_error_rad']>.03: continue
            path=desc.solution.joint_trajectory
            # Absolute joint jumps are checked explicitly as well as requested from MoveIt.
            max_jump=max(abs(b-a) for p,q in zip(path.points,path.points[1:]) for a,b in zip(p.positions,q.positions))
            entry['max_descent_joint_step_rad']=max_jump
            if max_jump>.20: continue
            valid.robot_state=copy.deepcopy(end); valid.robot_state.joint_state.position=endpoint_state(list(end.joint_state.name),list(end.joint_state.position),list(path.joint_names),list(path.points[-1].positions))
            if not call(GetStateValidity,'/check_state_validity',valid).valid: entry['descent_endpoint_valid']=False; continue
            entry['descent_endpoint_valid']=True
            if ref is not None:
                write_msg(run/f'pregrasp_plan_{k}.json',res.trajectory)
            write_msg(run/f'descent_plan_{k}.json',desc.solution)
            report.update(outcome='nominal_pick_path_planned',selected_yaw_index=k,
                          selected_pregrasp_strategy=strategy); break
        else: report['outcome']='nominal_pick_path_unavailable'
    except (Exception,KeyboardInterrupt) as exc:
        report['reason']=str(exc) or 'interrupted'
    finally:
        (run/'pick_plan_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n'); print(json.dumps(report,indent=2))
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['outcome']=='nominal_pick_path_planned' else 2

if __name__=='__main__': raise SystemExit(main())
