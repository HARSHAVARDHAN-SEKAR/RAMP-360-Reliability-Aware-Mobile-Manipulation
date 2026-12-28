# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Stationary 100 mm transfer on the known counter; evaluation uses GT only."""
import math
import numpy as np

TRANSFER_M=.10


def support_contains(center,box,counter):
    # Conservative circumscribed horizontal radius plus 5 mm margin.
    d=np.asarray(center[:2])-np.asarray(counter['position'][:2]); a=counter['yaw']
    local=np.array([math.cos(a)*d[0]+math.sin(a)*d[1],-math.sin(a)*d[0]+math.cos(a)*d[1]])
    radius=.5*math.hypot(*box['size'][:2])+.005
    return bool(np.all(np.abs(local)+radius<=np.asarray(counter['size'][:2])/2))


def transfer_goal(manifest):
    boxes=manifest['geometry']['boxes']; box=next(b for b in boxes if b['name']=='target_box'); counter=next(b for b in boxes if b['name']=='counter')
    a=counter['yaw']; delta=TRANSFER_M*np.array([math.cos(a),math.sin(a),0.])
    target=np.asarray(box['position'])+delta
    if not support_contains(box['position'],box,counter) or not support_contains(target,box,counter): raise ValueError('Transfer target outside support footprint')
    base=manifest['start']; a=base['yaw']; x,y,z=target
    return delta,[float(base['x']+math.cos(a)*x-math.sin(a)*y),float(base['y']+math.sin(a)*x+math.cos(a)*y),float(z)]


def check_transfer_point(p,center,bottom,start,end,box,counter,support_z,name,previous,terminal):
    p=np.asarray(p); start=np.asarray(start); end=np.asarray(end); d=end-start; length=np.linalg.norm(d)
    if not np.all(np.isfinite(np.r_[p,center,bottom,start,end])) or length<1e-6: raise RuntimeError('Invalid transfer geometry')
    u=d/length; along=float(np.dot(p-start,u)); cross=np.linalg.norm(p-start-along*u)
    if along<-.008 or along>length+.008 or along<previous-.001 or cross>.008: raise RuntimeError(name+' path deviation')
    if not support_contains(center,box,counter): raise RuntimeError(name+' payload outside support footprint')
    clearance=bottom-support_z
    if clearance<(.10 if name=='transport' else -.002): raise RuntimeError(name+' support clearance violation')
    if terminal and (np.linalg.norm(p-end)>.008 or (name=='lower' and abs(clearance)>.008)): raise RuntimeError(name+' endpoint mismatch')
    return along


def score_placement(rows,target):
    hold=[r for r in rows if r['phase']=='placement_hold']
    if len(hold)<30: return {'passed':False,'reason':'insufficient placement hold samples','samples':len(hold)}
    keys=('object_x_m','object_y_m','object_z_m','object_tilt_rad')
    if any(not r.get('object_gt_fresh') or not all(math.isfinite(r.get(k,math.nan)) for k in keys) or 'any_target_contact' not in r for r in hold): return {'passed':False,'reason':'invalid placement telemetry'}
    xyz=np.array([[r[k] for k in keys[:3]] for r in hold]); target=np.asarray(target,dtype=float)
    xy=float(np.max(np.linalg.norm(xyz[:,:2]-target[:2],axis=1))); z=float(np.max(np.abs(xyz[:,2]-target[2]))); spread=float(np.linalg.norm(np.ptp(xyz,axis=0))); tilt=max(r['object_tilt_rad'] for r in hold); free=all(not r['any_target_contact'] for r in hold)
    return {'passed':bool(xy<=.02 and z<=.01 and spread<=.005 and tilt<=.15 and free),'samples':len(hold),'target_map_m':target.tolist(),'mean_position_map_m':np.mean(xyz,axis=0).tolist(),'max_horizontal_error_m':xy,'max_height_error_m':z,'position_range_bound_m':spread,'max_tilt_rad':tilt,'no_finger_contact_during_hold':free}
