# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Nominal payload collision proxy and offline physical-lift evaluation.
No Gazebo attachment commands. Only MoveIt planning scene is modified.
"""
import copy
import json
import math
import numpy as np
from plan_pick import ARM, FRAME, endpoint_state, trajectory_ok, start_error
from stand_off_seating import config as stand_off_config, check_clearance, stand_off_at_rest

LIFT_M=.12


def mul(a,b):
    ax,ay,az,aw=a; bx,by,bz,bw=b
    return np.array([aw*bx+ax*bw+ay*bz-az*by,aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw,aw*bw-ax*bx-ay*by-az*bz])


def unit(q):
    q=np.asarray(q,dtype=float); n=np.linalg.norm(q)
    if not np.isfinite(n) or n<1e-9: raise ValueError('Invalid quaternion')
    return q/n


def inv(q): return unit(q)*np.array([-1.,-1.,-1.,1.])


def rotate(q,v): return mul(mul(unit(q),[*v,0.]),inv(q))[:3]


def pose_array(p):
    return np.array([p.position.x,p.position.y,p.position.z]),unit([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])


def relative_payload(tcp_p,tcp_q,obj_p,obj_q):
    return rotate(inv(tcp_q),np.asarray(obj_p)-tcp_p),mul(inv(tcp_q),unit(obj_q))


def proxy_bounds(tcp_p,tcp_q,rel_p,rel_q,size):
    center=np.asarray(tcp_p)+rotate(tcp_q,rel_p); q=mul(tcp_q,rel_q)
    half_z=sum(abs(rotate(q,np.eye(3)[i])[2])*size[i]/2 for i in range(3))
    return center, float(center[2]-half_z)


def reverse_trajectory(data):
    """Reverse a near-rest lift for lowering, with explicit rest endpoints.

    Only small endpoint residuals are normalised. Larger endpoint velocities
    require replanning rather than silently changing the motion profile.
    Interior velocities change sign; acceleration is unchanged under reversal.
    """
    result=copy.deepcopy(data); jt=result['joint_trajectory']; points=jt['points']
    n=len(jt['joint_names'])
    if n!=6 or len(points)<2: raise ValueError('Invalid lift trajectory')
    def ns(p):
        t=p['time_from_start']; return t['sec']*10**9+t['nanosec']
    times=[ns(p) for p in points]
    if times[0]<0 or any(b<=a for a,b in zip(times,times[1:])): raise ValueError('Invalid lift timestamps')
    for key in ('velocities','accelerations'):
        sizes={len(p.get(key,[])) for p in points}
        if sizes not in ({0},{n}) or any(not math.isfinite(v) for p in points for v in p.get(key,[])):
            raise ValueError('Invalid lift '+key)
    for p in (points[0],points[-1]):
        if any(abs(v)>.005 for v in p.get('velocities',[])):
            raise ValueError('Lift endpoint is not near rest; replan before lowering')
    end=times[-1]; start=times[0]; points.reverse()
    for p in points:
        t=end-ns(p)+start; p['time_from_start']={'sec':t//10**9,'nanosec':t%10**9}
        p['velocities']=[-v for v in p.get('velocities',[])]
    for p in (points[0],points[-1]):
        if p['velocities']: p['velocities']=[0.]*n
    return result


def score_lift(rows,baseline):
    hold=[r for r in rows if r['phase']=='lift_hold']
    if len(hold)<30:
        return {'passed':False,'reason':'insufficient lift hold samples','hold_samples':len(hold)}
    if not math.isfinite(baseline) or any(not r['object_gt_fresh'] or not math.isfinite(r['object_z_m']) for r in hold):
        return {'passed':False,'reason':'insufficient fresh object telemetry'}
    rise=[r['object_z_m']-baseline for r in hold]
    frac=sum(bool(r['bilateral']) for r in hold)/len(hold)
    return {'passed':min(rise)>=.09 and max(rise)<=.15 and max(rise)-min(rise)<=.01 and frac==1.,'hold_samples':len(hold),'baseline_object_z_m':baseline,'min_object_rise_m':min(rise),'max_object_rise_m':max(rise),'hold_vertical_range_m':max(rise)-min(rise),'hold_bilateral_fraction':frac}


def allow_pair(acm,a,b):
    from moveit_msgs.msg import AllowedCollisionEntry
    out=copy.deepcopy(acm)
    if len(out.entry_names)!=len(out.entry_values) or any(len(e.enabled)!=len(out.entry_names) for e in out.entry_values): raise ValueError('Invalid ACM shape')
    for name in (a,b):
        if name not in out.entry_names:
            # Conservatively deny unrelated pairs for new explicit names.
            entries=[False for n in out.entry_names]
            for i,e in enumerate(out.entry_values): e.enabled=list(e.enabled)+[entries[i]]
            out.entry_names=list(out.entry_names)+[name]; out.entry_values=list(out.entry_values)+[AllowedCollisionEntry(enabled=entries+[True])]
    i,j=out.entry_names.index(a),out.entry_names.index(b); out.entry_values[i].enabled[j]=True; out.entry_values[j].enabled[i]=True
    return out


def proxy_update(req, aco, acm):
    """MoveIt attaches an existing ID and removes its world entry itself.
    Never send a second world REMOVE in this diff.
    """
    req.scene.is_diff=True
    req.scene.robot_state.is_diff=True
    req.scene.robot_state.attached_collision_objects=[aco]
    req.scene.allowed_collision_matrix=acm
    return req


def proxy_status(scene, expected_world):
    world=sorted(o.id for o in scene.world.collision_objects)
    attached=[o for o in scene.robot_state.attached_collision_objects if o.object.id=='target_box']
    acm=scene.allowed_collision_matrix
    names=list(acm.entry_names)
    allowed=False
    if 'target_box' in names and 'counter' in names and len(acm.entry_values)==len(names) and all(len(e.enabled)==len(names) for e in acm.entry_values):
        i,j=names.index('target_box'),names.index('counter')
        allowed=bool(acm.entry_values[i].enabled[j] and acm.entry_values[j].enabled[i])
    link_ok=len(attached)==1 and attached[0].link_name=='tcp_link'
    touch_ok=link_ok and set(attached[0].touch_links)=={'gripper_left_finger_link','gripper_right_finger_link'}
    missing=sorted(set(expected_world)-{'target_box'}-set(world))
    return {'world_objects':world,'target_proxy_count':len(attached),'target_proxy_link_ok':link_ok,'touch_links_ok':touch_ok,'support_pair_allowed':allowed,'missing_world_objects':missing,'passed':bool(link_ok and touch_ok and allowed and not missing and 'target_box' not in world)}


def prepare_lift(node,call,live_state,manifest,run,transfer=False,stand_off=False,stand_off_profile='original'):
    """Plan and check a vertical path using a nominal attached planning proxy.
    Caller maintains grip, monitors contact, and aborts on loss during every call.
    Temporary support allowance is only for target_box/counter, with a separate
    sampled geometric no-penetration check. No real-time collision guarantee.
    """
    if stand_off and not transfer: raise ValueError("Stand-off requires transfer")
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningSceneComponents
    from moveit_msgs.srv import GetPositionFK, GetPlanningScene, ApplyPlanningScene, GetCartesianPath, GetStateValidity
    from rosidl_runtime_py.convert import message_to_ordereddict
    geom=manifest['geometry']; box=next(b for b in geom['boxes'] if b['name']=='target_box'); counter=next(b for b in geom['boxes'] if b['name']=='counter')
    support_z=counter['position'][2]+counter['size'][2]/2
    def fk(st):
        req=GetPositionFK.Request(); req.header.frame_id=FRAME; req.fk_link_names=['tcp_link']; req.robot_state=st
        res=call(GetPositionFK,'/compute_fk',req)
        if res.error_code.val!=1 or len(res.pose_stamped)!=1: raise RuntimeError('TCP FK failed')
        return res.pose_stamped[0].pose
    st=live_state(); tcp=fk(st); p0,q0=pose_array(tcp)
    if np.linalg.norm(p0-np.array(geom['grasp']))>.008: raise RuntimeError('Actual grasp TCP differs from nominal by >8 mm')
    obj_q=[0.,0.,math.sin(box['yaw']/2),math.cos(box['yaw']/2)]
    rel_p,rel_q=relative_payload(p0,q0,box['position'],obj_q)
    aco=AttachedCollisionObject(); aco.link_name='tcp_link'; aco.touch_links=['gripper_left_finger_link','gripper_right_finger_link']; aco.object.id='target_box'; aco.object.header.frame_id='tcp_link'; aco.object.operation=CollisionObject.ADD
    if hasattr(aco.object,'pose'): aco.object.pose.orientation.w=1.
    shape=SolidPrimitive(); shape.type=SolidPrimitive.BOX; shape.dimensions=list(map(float,box['size'])); pose=Pose(); pose.position.x,pose.position.y,pose.position.z=map(float,rel_p); pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,rel_q)
    aco.object.primitives=[shape]; aco.object.primitive_poses=[pose]
    get=GetPlanningScene.Request(); get.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX|PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS|PlanningSceneComponents.WORLD_OBJECT_NAMES
    before=call(GetPlanningScene,'/get_planning_scene',get).scene
    expected_world=[b['name'] for b in geom['boxes']]
    before_ids=sorted(o.id for o in before.world.collision_objects)
    before_attached=[o.object.id for o in before.robot_state.attached_collision_objects]
    diag={'world_before':before_ids,'attached_before':before_attached,'mode':'attach_ADD_only_no_world_REMOVE'}
    diag_path=run/'lift_proxy_report.json'
    def save_diag(): diag_path.write_text(json.dumps(diag,indent=2)+'\n')
    save_diag()
    if not set(expected_world).issubset(before_ids) or 'target_box' in before_attached:
        raise RuntimeError('Unexpected pre-lift planning scene; inspect lift_proxy_report.json')
    acm=allow_pair(before.allowed_collision_matrix,'target_box','counter')
    apply=proxy_update(ApplyPlanningScene.Request(),aco,acm)
    diag['apply_success']=bool(call(ApplyPlanningScene,'/apply_planning_scene',apply).success)
    save_diag()
    scene=call(GetPlanningScene,'/get_planning_scene',get).scene
    diag['after']=proxy_status(scene,expected_world)
    save_diag()
    if not diag['apply_success']: raise RuntimeError('Planning proxy rejected; inspect lift_proxy_report.json')
    if not diag['after']['passed']: raise RuntimeError('Planning proxy scene verification failed; inspect lift_proxy_report.json')
    st=live_state(); st.is_diff=True
    cart=GetCartesianPath.Request(); cart.header.frame_id=FRAME; cart.start_state=st; cart.group_name='arm'; cart.link_name='tcp_link'; goal=copy.deepcopy(tcp); goal.position.z+=LIFT_M; cart.waypoints=[goal]; cart.max_step=.005; cart.avoid_collisions=True; cart.jump_threshold=2.
    if hasattr(cart,'revolute_jump_threshold'): cart.revolute_jump_threshold=.20
    if hasattr(cart,'max_velocity_scaling_factor'): cart.max_velocity_scaling_factor=.10; cart.max_acceleration_scaling_factor=.10
    res=call(GetCartesianPath,'/compute_cartesian_path',cart)
    if res.error_code.val!=1 or not math.isfinite(res.fraction) or res.fraction<.999 or not trajectory_ok(res.solution): raise RuntimeError('Incomplete loaded Cartesian plan')
    path=res.solution.joint_trajectory
    if start_error(st.joint_state.name,st.joint_state.position,res.solution)>.008: raise RuntimeError('Lift start mismatch')
    jump=max(abs(b-a) for p,q in zip(path.points,path.points[1:]) for a,b in zip(p.positions,q.positions))
    if jump>.20: raise RuntimeError('Excessive lift joint step')
    minimum=math.inf; prev=-math.inf; end=None
    for point in path.points:
        test=copy.deepcopy(st); test.joint_state.position=endpoint_state(list(st.joint_state.name),list(st.joint_state.position),list(path.joint_names),list(point.positions))
        v=GetStateValidity.Request(); v.robot_state=test
        if not call(GetStateValidity,'/check_state_validity',v).valid: raise RuntimeError('Loaded waypoint in collision')
        p,q=pose_array(fk(test)); center,bottom=proxy_bounds(p,q,rel_p,rel_q,box['size']); minimum=min(minimum,bottom-support_z)
        if bottom<support_z-.002 or bottom<prev-.001 or np.linalg.norm(center[:2]-np.array(box['position'][:2]))>.008 or abs(np.dot(q,q0))<math.cos(.025/2): raise RuntimeError('Loaded path violates vertical/support constraint')
        prev=bottom; end=(center,bottom,test)
    if end is None or end[1]-support_z<.10: raise RuntimeError('Insufficient planned payload clearance')
    def default(x):
        if hasattr(x,'tolist'): return x.tolist()
        raise TypeError(type(x).__name__)
    data=json.loads(json.dumps(message_to_ordereddict(res.solution),default=default,allow_nan=False))
    for filename,d in [('lift_plan.json',data),('lower_plan.json',reverse_trajectory(data))]: (run/filename).write_text(json.dumps(d,indent=2)+'\n')
    stand_off_plan=None
    if transfer:
        from transport_support import transfer_goal, check_transfer_point
        delta, target_map = transfer_goal(manifest)
        # Plan both loaded segments before lifting. The payload proxy stays in
        # MoveIt, and the caller maintains physical grip during these calls.
        future=copy.deepcopy(end[2]); future.joint_state.velocity=[0.]*len(future.joint_state.name)
        future.is_diff=True
        high=p0+np.array([0.,0.,LIFT_M]); shifted=high+delta
        segments={}
        lower_goal=p0+delta+np.array([0.,0.,stand_off_config(stand_off_profile)['nominal_stand_off_m'] if stand_off else 0.])
        for name,begin_xyz,end_xyz in [('transport',high,shifted),('lower',shifted,lower_goal)]:
            target=copy.deepcopy(tcp)
            target.position.x,target.position.y,target.position.z=map(float,end_xyz)
            cart.start_state=future; cart.waypoints=[target]
            rr=call(GetCartesianPath,'/compute_cartesian_path',cart)
            if rr.error_code.val!=1 or not math.isfinite(rr.fraction) or rr.fraction<.999 or not trajectory_ok(rr.solution):
                raise RuntimeError('Incomplete loaded '+name+' plan')
            if start_error(future.joint_state.name,future.joint_state.position,rr.solution)>.008:
                raise RuntimeError(name+' start mismatch')
            path2=rr.solution.joint_trajectory
            step=max(abs(b-a) for p,q in zip(path2.points,path2.points[1:]) for a,b in zip(p.positions,q.positions))
            if step>.20: raise RuntimeError('Excessive '+name+' joint step')
            previous=-math.inf; min_clearance=math.inf
            for i,point in enumerate(path2.points):
                test=copy.deepcopy(future)
                test.joint_state.position=endpoint_state(list(future.joint_state.name),list(future.joint_state.position),list(path2.joint_names),list(point.positions))
                v=GetStateValidity.Request(); v.robot_state=test
                if not call(GetStateValidity,'/check_state_validity',v).valid: raise RuntimeError(name+' waypoint in collision')
                pp,qq=pose_array(fk(test)); center,bottom=proxy_bounds(pp,qq,rel_p,rel_q,box['size'])
                if abs(np.dot(qq,q0))<math.cos(.025/2): raise RuntimeError(name+' orientation deviation')
                previous=check_transfer_point(pp,center,bottom,begin_xyz,end_xyz,box,counter,support_z,name,previous,i==len(path2.points)-1)
                min_clearance=min(min_clearance,bottom-support_z)
                if stand_off and name=='lower':
                    check_clearance(bottom-support_z,terminal=i==len(path2.points)-1,profile=stand_off_profile)
            future=copy.deepcopy(test)
            raw=json.loads(json.dumps(message_to_ordereddict(rr.solution),default=default,allow_nan=False))
            # Double reversal retains order and timing, normalising only small
            # endpoint velocity residuals using the existing tested guard.
            rest=reverse_trajectory(reverse_trajectory(raw))
            (run/(name+'_plan.json')).write_text(json.dumps(rest,indent=2)+'\n')
            segments[name]={'fraction':float(rr.fraction),'points':len(path2.points),'max_joint_step_rad':step,'min_nominal_support_clearance_m':min_clearance}
            if stand_off and name=='lower':
                stand_off_plan={'planned_min_clearance_m':float(min_clearance),
                    'planned_end_clearance_m':float(bottom-support_z),
                    'relative_payload_p':rel_p.tolist(),'relative_payload_q':rel_q.tolist(),
                    'reference_tcp_q':q0.tolist(),'box_size':list(box['size']),
                    'support_z':float(support_z),
                    'target_center_xy':(np.asarray(box['position'])+delta)[:2].tolist()}
                segments[name]['stand_off_plan']=stand_off_plan
        (run/'transfer_plan_report.json').write_text(json.dumps({'target_map_m':target_map,'delta_base_m':delta.tolist(),'segments':segments,'planning_proxy_only':True},indent=2)+'\n')
    result={'fraction':float(res.fraction),'points':len(path.points),'max_joint_step_rad':jump,'min_nominal_support_clearance_m':minimum,'end_nominal_support_clearance_m':end[1]-support_z,'planning_proxy_only':True,'allowed_support_pair':['target_box','counter']}

    if stand_off: result['stand_off_plan']=stand_off_plan
    return result


def verify_stand_off_endpoint(call,live_state,manifest,plan,profile='original'):
    """FK of measured arm joints, with the nominal (not measured) payload transform."""
    from moveit_msgs.srv import GetPositionFK
    from transport_support import support_contains
    st=live_state()
    js=st.joint_state
    positions=dict(zip(js.name,js.position)); velocities=dict(zip(js.name,js.velocity))
    reference=[positions[n] for n in ARM]
    if not stand_off_at_rest(reference,[velocities[n] for n in ARM]):
        raise RuntimeError('Stand-off endpoint arm not at rest')
    req=GetPositionFK.Request(); req.header.frame_id=FRAME; req.fk_link_names=['tcp_link']; req.robot_state=st
    res=call(GetPositionFK,'/compute_fk',req)
    if res.error_code.val!=1 or len(res.pose_stamped)!=1: raise RuntimeError('Stand-off endpoint FK failed')
    p,q=pose_array(res.pose_stamped[0].pose)
    center,bottom=proxy_bounds(p,q,plan['relative_payload_p'],plan['relative_payload_q'],plan['box_size'])
    box=next(b for b in manifest['geometry']['boxes'] if b['name']=='target_box')
    counter=next(b for b in manifest['geometry']['boxes'] if b['name']=='counter')
    if (not np.all(np.isfinite(center)) or not support_contains(center,box,counter) or
            np.linalg.norm(center[:2]-np.array(plan['target_center_xy']))>.008 or
            abs(np.dot(q,plan['reference_tcp_q']))<math.cos(.025/2)):
        raise RuntimeError('Stand-off measured endpoint geometry mismatch')
    clearance=check_clearance(bottom-plan['support_z'],terminal=True,profile=profile)
    return {'passed':True,'planning_proxy_only':True,'nominal_proxy_clearance_m':float(clearance),
            'arm_reference_rad':dict(zip(ARM,map(float,reference)))}
