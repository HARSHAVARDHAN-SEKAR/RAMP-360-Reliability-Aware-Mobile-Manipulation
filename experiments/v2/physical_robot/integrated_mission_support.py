# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Nominal navigation-to-contact mission: geometric handoff and explicit gates."""
import copy
import math

MAX_PRIOR_XY_M=.15
MAX_PRIOR_Z_M=.02

def yaw_of(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    if not all(map(math.isfinite,(x,y,z,w))) or abs(x*x+y*y+z*z+w*w-1.)>.02:
        raise ValueError('Invalid orientation quaternion')
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def pose_error(a,b):
    if not all(math.isfinite(p[k]) for p in (a,b) for k in ('x','y','yaw')):
        raise ValueError('Nonfinite base pose')
    return math.hypot(a['x']-b['x'],a['y']-b['y']),abs(math.atan2(math.sin(a['yaw']-b['yaw']),math.cos(a['yaw']-b['yaw'])))

def stamp(t):
    return t.sec+t.nanosec*1e-9

def require_health(latest,now,wall,stowed=False):
    for k in ('safety','health'):
        if k not in latest:
            raise RuntimeError('Missing '+k+' feedback')
        msg,receipt=latest[k]
        age=now-stamp(msg.header.stamp)
        if not (0<=wall-receipt<=1.5 and -.05<=age<=1.0):
            raise RuntimeError('Stale '+k+' feedback')
    safety=latest['safety'][0]; health=latest['health'][0]
    if not safety.enforcing or safety.state!=0 or safety.base_blocked or (stowed and not safety.arm_stowed):
        raise RuntimeError('Safety monitor refused motion/handoff')
    if health.level!=0 or not all(math.isfinite(v) and v>=0 for v in (health.sigma_xy,health.sigma_yaw)):
        raise RuntimeError('Localization health not OK')

def look_candidates(geom):
    target=next(b for b in geom['boxes'] if b['name']=='target_box')
    x,y,z=target['position']; top=z+target['size'][2]/2
    # URDF: camera +55 mm in tool x, +35 mm in tool z, TCP +160 mm in tool z.
    for height in (.30,.24):
        for i in range(4):
            yaw=geom['tool_yaw']+i*math.pi/2
            yield [x-.055*math.cos(yaw),y-.055*math.sin(yaw),top+height-.125],yaw

def observed_geometry(geom,xyz,yaw):
    """Use actual base-relative XY & yaw; retain known level support height.
    No object ground truth is permitted. Prior disagreement refuses the mission.
    """
    if len(xyz)!=3 or not all(map(math.isfinite,[*xyz,yaw])):
        raise ValueError('Invalid observed object pose')
    result=copy.deepcopy(geom)
    box=next(b for b in result['boxes'] if b['name']=='target_box')
    px,py,pz=box['position']
    if math.hypot(xyz[0]-px,xyz[1]-py)>MAX_PRIOR_XY_M or abs(xyz[2]-pz)>MAX_PRIOR_Z_M:
        raise ValueError('Perceived object outside bounded nominal support prior')
    box['position'][:2]=xyz[:2]
    box['yaw']=yaw
    result['tool_yaw']=yaw
    for name in ('pregrasp','grasp'):
        result[name][:2]=xyz[:2]
    from transport_support import support_contains
    counter=next(b for b in result['boxes'] if b['name']=='counter')
    if not support_contains(box['position'],box,counter):
        raise ValueError('Observed target outside support footprint')
    return result

def mission_pass(nav,approach):
    """Require evidence, not just outcome strings. Fail closed."""
    stages=approach.get('stages',{})
    required=('open','look','observe','measured_plan','pregrasp','descent','contact_close',
              'contact_hold','lift_plan','lift','lift_hold','transport','lower','seat','release','placement_hold')
    return bool(nav.get('passed') is True and nav.get('navigation_action_status')==4
        and nav.get('measured_motion_m',0)>.2 and nav.get('safety_and_localization_handoff') is True
        and nav.get('evaluation_only',{}).get('gt_motion_m',0)>.2
        and approach.get('simulation_only') is True and approach.get('attachment_used') is False
        and approach.get('integrated_mission') is True
        and approach.get('outcome')=='stationary_physical_transfer_pass'
        and all(stages.get(k,{}).get('passed') is True for k in required)
        and stages['observe'].get('source')=='wrist_rgbd_base_relative'
        and approach.get('touchdown_policy')=='force_seating'
        and approach.get('loaded_center_control',{}).get('profile')=='low-bandwidth'
        and approach.get('loaded_center_control',{}).get('nominal_closing_n')==3.
        and approach.get('transport_time_scale')==8 and approach.get('lower_time_scale')==16
        and approach.get('startup_sync',{}).get('passed') is True
        and approach.get('support_load_seating',{}).get('rest_calibration_passed') is True
        and approach.get('support_load_seating',{}).get('verified') is True
        and stages['lower'].get('touchdown_verified') is True
        and approach.get('placement_evaluation',{}).get('support_contact_fraction')==1.
        and approach.get('lift_evaluation',{}).get('passed') is True
        and approach.get('placement_evaluation',{}).get('passed') is True)
