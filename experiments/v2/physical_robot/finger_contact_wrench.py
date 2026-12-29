# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Offline diagnostics of reported finger/target contact wrench and patch.

No reported wrench or contact point geometry is used to command the robot.
Assumes only the Gazebo message's vectors and positions, not a calibrated
sensor, local finger frame, or a full continuous contact patch.
"""
import math
from itertools import combinations


def vec(v):
    a=tuple(float(getattr(v,k)) for k in ('x','y','z'))
    if not all(map(math.isfinite,a)): raise ValueError('Nonfinite vector')
    return a


def target_name(name):
    return 'target_box' in name.replace('::','/').split('/')


def finger_wrench(msg,expected):
    """Select the target body, sum reported forces, separate per-point
    normal/tangential magnitudes if normals are supplied; None if invalid."""
    if msg is None: return None
    forces=[]; positions=[]; normal_terms=[]; tangential_terms=[]
    normals_ok=True
    try:
        for c in msg.contacts:
            a,b=c.collision1.name,c.collision2.name
            if not expected(a,b) or target_name(a)==target_name(b): return None
            if not c.wrenches or len(c.wrenches)!=len(c.positions): return None
            target_first=target_name(a)
            if len(c.normals)!=len(c.positions): normals_ok=False
            for i,(w,p) in enumerate(zip(c.wrenches,c.positions)):
                f=vec((w.body_1_wrench if target_first else w.body_2_wrench).force)
                forces.append(f); positions.append(vec(p))
                if normals_ok:
                    n=vec(c.normals[i]); norm=math.hypot(*n)
                    if norm<=1e-12:
                        normals_ok=False
                    else:
                        unit=tuple(v/norm for v in n)
                        projection=sum(x*y for x,y in zip(f,unit))
                        normal_terms.append(abs(projection))
                        tangential_terms.append(math.hypot(*(x-projection*y for x,y in zip(f,unit))))
    except (AttributeError,TypeError,ValueError,OverflowError):
        return None
    if not forces: return None
    n=len(forces)
    total=tuple(sum(v[i] for v in forces) for i in range(3))
    centroid=tuple(sum(v[i] for v in positions)/n for i in range(3))
    spread=max((math.dist(a,b) for a,b in combinations(positions,2)),default=0.)
    normal=sum(normal_terms) if normals_ok and len(normal_terms)==n else None
    tangential=sum(tangential_terms) if normal is not None else None
    if not all(map(math.isfinite,(*total,*centroid,spread))): return None
    if normal is not None and not all(map(math.isfinite,(normal,tangential))): return None
    return {'points':n,'force_xyz_n':total,'normal_sum_n':normal,
            'tangential_sum_n':tangential,'centroid_xyz_m':centroid,'point_span_m':spread}


def trace_fields(side,stamp,datum):
    result={f'{side}_wrench_valid':datum is not None,
            f'{side}_wrench_stamp_s':stamp if datum is not None else None,
            f'{side}_wrench_points':datum['points'] if datum else 0,
            f'{side}_normal_sum_n':datum['normal_sum_n'] if datum else None,
            f'{side}_tangential_sum_n':datum['tangential_sum_n'] if datum else None,
            f'{side}_point_span_m':datum['point_span_m'] if datum else None}
    for i,axis in enumerate('xyz'):
        result[f'{side}_target_force_{axis}_n']=datum['force_xyz_n'][i] if datum else None
        result[f'{side}_contact_centroid_{axis}_m']=datum['centroid_xyz_m'][i] if datum else None
    return result
