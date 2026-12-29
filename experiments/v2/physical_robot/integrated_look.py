# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Fresh collision-checked wrist-camera look + bounded base-relative detection."""
import copy
import json
import math
from integrated_mission_support import look_candidates, observed_geometry, yaw_of, stamp
from plan_measured_pick import FRAME, top_down_quaternion, trajectory_ok, start_error, endpoint_state, pose_constraints_valid
from transport_support import transfer_goal
from repeat_stationary_transfer import write_json

def plan_look(call,live_state,manifest,run):
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    from moveit_msgs.msg import CollisionObject, Constraints, PositionConstraint, OrientationConstraint
    from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetStateValidity
    from rosidl_runtime_py.convert import message_to_ordereddict
    def pose(xyz,yaw,down=False):
        p=Pose(); p.position.x,p.position.y,p.position.z=map(float,xyz)
        q=top_down_quaternion(yaw) if down else (0.,0.,math.sin(yaw/2),math.cos(yaw/2))
        p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=q
        return p
    scene=ApplyPlanningScene.Request(); scene.scene.is_diff=True; scene.scene.robot_state.is_diff=True
    for b in manifest['geometry']['boxes']:
        obj=CollisionObject(); obj.header.frame_id=FRAME; obj.id=b['name']; obj.operation=CollisionObject.ADD
        if hasattr(obj,'pose'): obj.pose.orientation.w=1.
        primitive=SolidPrimitive(); primitive.type=SolidPrimitive.BOX; primitive.dimensions=list(map(float,b['size']))
        obj.primitives=[primitive]; obj.primitive_poses=[pose(b['position'],b['yaw'])]
        scene.scene.world.collision_objects.append(obj)
    if not call(ApplyPlanningScene,'/apply_planning_scene',scene).success: raise RuntimeError('Look planning scene rejected')
    state=copy.deepcopy(live_state()); state.joint_state.velocity=[]; state.joint_state.effort=[]; state.is_diff=False
    check=GetStateValidity.Request(); check.robot_state=state
    if not call(GetStateValidity,'/check_state_validity',check).valid: raise RuntimeError('Invalid look start state')
    attempts=[]
    for xyz,yaw in look_candidates(manifest['geometry']):
        entry={'tcp_m':xyz,'yaw_rad':yaw}; attempts.append(entry)
        target=pose(xyz,yaw,True)
        req=GetMotionPlan.Request(); m=req.motion_plan_request
        m.group_name='arm'; m.start_state=state; m.num_planning_attempts=3; m.allowed_planning_time=8.
        m.max_velocity_scaling_factor=.15; m.max_acceleration_scaling_factor=.15
        c=Constraints(); pc=PositionConstraint(); pc.header.frame_id=FRAME; pc.link_name='tcp_link'; pc.weight=1.
        sphere=SolidPrimitive(); sphere.type=SolidPrimitive.SPHERE; sphere.dimensions=[.004]
        pc.constraint_region.primitives=[sphere]; pc.constraint_region.primitive_poses=[target]
        oc=OrientationConstraint(); oc.header.frame_id=FRAME; oc.link_name='tcp_link'; oc.orientation=target.orientation
        oc.absolute_x_axis_tolerance=oc.absolute_y_axis_tolerance=oc.absolute_z_axis_tolerance=.025; oc.weight=1.
        c.position_constraints=[pc]; c.orientation_constraints=[oc]; m.goal_constraints=[c]
        response=call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
        entry['error_code']=response.error_code.val
        write_json(run/'look_planning_report.json',{'attempts':attempts,'passed':False})
        if response.error_code.val!=1 or not trajectory_ok(response.trajectory): continue
        traj=response.trajectory; jt=traj.joint_trajectory
        if start_error(state.joint_state.name,state.joint_state.position,traj)>.008: continue
        check=GetStateValidity.Request(); check.robot_state=copy.deepcopy(state)
        check.robot_state.joint_state.position=endpoint_state(list(state.joint_state.name),
            list(state.joint_state.position),list(jt.joint_names),list(jt.points[-1].positions))
        check.constraints=c
        if not pose_constraints_valid(call(GetStateValidity,'/check_state_validity',check)): continue
        path=run/'look_plan.json'
        path.write_text(json.dumps(message_to_ordereddict(traj),indent=2,allow_nan=False,
            default=lambda x:x.tolist())+'\n')
        write_json(run/'look_planning_report.json',{'attempts':attempts,'passed':True})
        return path
    raise RuntimeError('No valid bounded wrist-camera look plan')

def observe(call,now,manifest,run):
    from ramp_interfaces.srv import DetectObject
    before=now(); req=DetectObject.Request()
    ns=round(before*1e9); req.not_before.sec=ns//10**9; req.not_before.nanosec=ns%10**9
    req.n_frames=3; req.timeout_s=20.
    res=call(DetectObject,'/ramp/detect_object',req)
    p=res.pose; xyz=[p.pose.pose.position.x,p.pose.pose.position.y,p.pose.pose.position.z]
    ts=stamp(p.header.stamp)
    report={'passed':False,'source':'wrist_rgbd_base_relative','frame':p.header.frame_id,
            'n_points':res.n_points,'partial':res.partial,'not_before_sim_s':before,'detection_stamp_sim_s':ts,
            'detector_message':res.message}
    write_json(run/'observation_report.json',report)
    if (not res.success or res.partial or res.n_points<25 or p.header.frame_id!=FRAME
          or ts<before-1e-8 or not -.05<=now()-ts<=1.
          or len(p.pose.covariance)!=36 or not all(map(math.isfinite,p.pose.covariance))):
        raise RuntimeError('Fresh full wrist-camera observation rejected')
    yaw=yaw_of(p.pose.pose.orientation)
    geom=observed_geometry(manifest['geometry'],xyz,yaw)
    candidate={**manifest,'geometry':geom}
    transfer_goal(candidate)  # Known counter footprint check, no GT.
    nominal=next(b['position'] for b in geom['boxes'] if b['name']=='target_box')
    report.update(passed=True,measured_position_m=xyz,measured_yaw_rad=yaw,
                  covariance=list(p.pose.covariance),planned_position_m=nominal,
                  height_source='known level counter + nominal box half-height')
    write_json(run/'observation_report.json',report)
    return geom,report
