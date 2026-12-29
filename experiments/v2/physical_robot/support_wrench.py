# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Interpretation of the Gazebo support contact message.

The force-seating protocol uses simulated reported loads only after the resting-box check. The resting-box
sample provides a consistency check for the reported force convention.
"""
import math
from statistics import median
import xml.etree.ElementTree as ET
from support_touchdown import is_support_pair,_matches,PAYLOAD_COLLISION


def reported_target_force(msg):
    """Sum reported target-body force vectors over the exact support pair.

    Returns None for absent, unexpected or malformed data. We do not infer
    zero load from a missing message, nor force from a joint effort command.
    """
    if msg is None: return None
    totals=[0.,0.,0.]
    points=0
    try:
        for c in msg.contacts:
            a,b=c.collision1.name,c.collision2.name
            if not is_support_pair(a,b): return None
            if not c.wrenches or len(c.wrenches)!=len(c.positions): return None
            target_first=_matches(a,PAYLOAD_COLLISION)
            for w in c.wrenches:
                f=(w.body_1_wrench if target_first else w.body_2_wrench).force
                values=(float(f.x),float(f.y),float(f.z))
                if not all(map(math.isfinite,values)): return None
                totals=[a+b for a,b in zip(totals,values)]
                points+=1
    except (AttributeError,TypeError,ValueError,OverflowError):
        return None
    if not points or not all(map(math.isfinite,totals)): return None
    return totals,points


def nominal_weight(world):
    """SDF payload mass and nominal gravity; default magnitude 9.8 m/s²."""
    root=ET.parse(world).getroot()
    w=root.find('world')
    mass=float(w.findtext("model[@name='target_box']/link/inertial/mass"))
    gravity=tuple(map(float,w.findtext('gravity','0 0 -9.8').split()))
    if len(gravity)!=3 or not math.isfinite(mass) or mass<=0 or not all(map(math.isfinite,gravity)):
        raise ValueError('Invalid diagnostic weight')
    if abs(gravity[0])+abs(gravity[1])>1e-8 or gravity[2]>=0:
        raise ValueError('Diagnostic assumes nominal vertical gravity')
    return {'mass_kg':mass,'gravity_m_s2':-gravity[2],'weight_n':-gravity[2]*mass,
            'gravity_from_sdf':w.find('gravity') is not None}


def summarize_wrenches(rows,weight):
    def stage_values(phase):
        subset=[r for r in rows if r['phase']==phase]
        vals=[r for r in subset if r.get('support_wrench_valid') and
              all(math.isfinite(r.get(k,math.nan)) for k in ('support_force_x_n','support_force_y_n','support_force_z_n'))]
        return subset,vals
    phase_stats={}
    for phase in ('open','contact_close','contact_hold','lift','lift_hold','transport','lower','seat','release','placement_hold'):
        subset,vals=stage_values(phase)
        if not subset: continue
        z=[r['support_force_z_n'] for r in vals]
        phase_stats[phase]={'samples':len(subset),'valid_wrench_samples':len(vals),
                            'median_reported_z_n':median(z) if z else None,
                            'min_reported_z_n':min(z) if z else None,
                            'max_reported_z_n':max(z) if z else None}
    _,rest=stage_values('open')
    rest=[r for r in rest if not r.get('any_target_contact',True)]
    mz=median([r['support_force_z_n'] for r in rest]) if rest else None
    mh=median([math.hypot(r['support_force_x_n'],r['support_force_y_n']) for r in rest]) if rest else None
    expected=weight['weight_n']
    consistent=(len(rest)>=20 and abs(mz-expected)<=.15*expected and mh<=.10*expected)
    return {'diagnostic_only':True,'nominal_weight':weight,'rest_samples':len(rest),
            'rest_median_reported_z_n':mz,'rest_median_horizontal_n':mh,
            'rest_consistent_with_nominal_weight':bool(consistent),'phases':phase_stats,
            'limitations':'Gazebo reported body wrenches, receipt-time freshness; not a calibrated physical force sensor.'}
