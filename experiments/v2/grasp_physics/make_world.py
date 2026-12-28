#!/usr/bin/env python3
"""Generate an isolated contact-only gripper lift experiment (no attachment)."""
import argparse
import json
from pathlib import Path
import math
import xml.etree.ElementTree as ET


def add(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def box(link, size, mass=None, mu=1.0, color='0.5 0.5 0.5 1'):
    if mass is not None:
        x,y,z = size
        inertia=add(link,'inertial'); add(inertia,'mass',mass)
        moments=add(inertia,'inertia')
        for k,v in [('ixx',mass*(y*y+z*z)/12),('iyy',mass*(x*x+z*z)/12),('izz',mass*(x*x+y*y)/12),('ixy',0),('ixz',0),('iyz',0)]:
            add(moments,k,v)
    for tag in ('collision','visual'):
        shape=add(link,tag,name='pad' if tag=='collision' else 'visual')
        add(add(add(shape,'geometry'),'box'),'size',' '.join(map(str,size)))
        if tag=='collision':
            ode=add(add(add(shape,'surface'),'friction'),'ode')
            add(ode,'mu',mu); add(ode,'mu2',mu)
        else:
            mat=add(shape,'material'); add(mat,'ambient',color); add(mat,'diffuse',color)


def plugin(parent, file, cls, **params):
    p=add(parent,'plugin',filename='gz-sim-'+file+'-system',name='gz::sim::systems::'+cls)
    for k,v in params.items(): add(p,k,v)
    return p


def joint(model,name,kind,parent,child,axis=None,upper=None,effort=None):
    j=add(model,'joint',name=name,type=kind); add(j,'parent',parent); add(j,'child',child)
    if axis:
        a=add(j,'axis'); add(a,'xyz',axis); lim=add(a,'limit')
        for k,v in [('lower',0),('upper',upper),('effort',effort),('velocity',0.15)]: add(lim,k,v)
        add(add(a,'dynamics'),'damping',2.0)
    return j


def generate(mass=.2,mu=1.0,offset_y=0.,force=25.):
    if not all(map(math.isfinite,(mass,mu,offset_y,force))) or not (.05<=mass<=1.5 and 0<=mu<=2 and abs(offset_y)<=.025 and 2<=force<=40):
        raise ValueError('Parameters outside fixture range')
    root=ET.Element('sdf',version='1.9'); w=add(root,'world',name='grasp_lab')
    add(w,'gravity','0 0 -9.81'); ph=add(w,'physics',name='1ms',type='ignored')
    add(ph,'max_step_size',.001); add(ph,'real_time_factor',1)
    for f,c in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('contact','Contact')]: plugin(w,f,c)
    light=add(w,'light',name='sun',type='directional'); add(light,'pose','0 0 3 0 0 0'); add(light,'direction','-0.4 0.2 -1'); add(light,'diffuse','0.9 0.9 0.9 1')
    table=add(w,'model',name='table'); add(table,'static','true'); l=add(table,'link',name='top'); add(l,'pose','0 0 0.05 0 0 0'); box(l,(.65,.65,.1),color='0.45 0.42 0.38 1')
    obj=add(w,'model',name='target_box'); add(obj,'pose',f'0 {offset_y} 0.151 0 0 0'); l=add(obj,'link',name='payload'); box(l,(.06,.06,.10),mass,mu,'0.85 0.15 0.12 1')
    plugin(obj,'odometry-publisher','OdometryPublisher',odom_topic='/grasp_lab/object_gt',odom_frame='world',dimensions=3,odom_publish_frequency=50)
    rig=add(w,'model',name='gripper_rig'); add(rig,'self_collide','false')
    l=add(rig,'link',name='anchor'); add(l,'pose','-0.20 0 0.35 0 0 0'); box(l,(.04,.04,.5),1.,color='0.25 0.25 0.3 1')
    joint(rig,'anchor_joint','fixed','world','anchor')
    l=add(rig,'link',name='palm'); add(l,'pose','0 0 0.26 0 0 0'); box(l,(.07,.14,.07),.6,color='0.2 0.25 0.3 1')
    joint(rig,'lift','prismatic','anchor','palm','0 0 1',.25,200)
    plugin(rig,'joint-position-controller','JointPositionController',joint_name='lift',topic='/grasp_lab/lift_cmd',p_gain=2500,i_gain=0,d_gain=80,cmd_min=-200,cmd_max=200,initial_position=0)
    for side,sign in [('left',1),('right',-1)]:
        l=add(rig,'link',name=side+'_finger'); add(l,'pose',f'0 {sign*.0575} 0.18 0 0 0'); box(l,(.025,.015,.09),.08,mu,'0.35 0.55 0.8 1')
        s=add(l,'sensor',name=side+'_contact',type='contact'); add(s,'always_on','true'); add(s,'update_rate',100); contact=add(s,'contact'); add(contact,'collision','pad'); add(contact,'topic',f'/grasp_lab/{side}_contact')
        joint(rig,side,'prismatic','palm',side+'_finger',f'0 {-sign} 0',.026,force)
        plugin(rig,'joint-position-controller','JointPositionController',joint_name=side,topic=f'/grasp_lab/{side}_cmd',p_gain=2500,i_gain=0,d_gain=12,cmd_min=-force,cmd_max=force,initial_position=0)
    plugin(rig,'joint-state-publisher','JointStatePublisher',topic='/grasp_lab/joints')
    ET.indent(root); return root


def main():
    p=argparse.ArgumentParser(); p.add_argument('--out',type=Path,required=True); p.add_argument('--mass',type=float,default=.2); p.add_argument('--mu',type=float,default=1.0); p.add_argument('--offset-y',type=float,default=0.); p.add_argument('--force',type=float,default=25.)
    a=p.parse_args(); root=generate(a.mass,a.mu,a.offset_y,a.force)
    a.out.mkdir(parents=True,exist_ok=False)
    ET.ElementTree(root).write(a.out/'world.sdf',encoding='utf-8',xml_declaration=True)
    (a.out/'config.json').write_text(json.dumps({'mass_kg':a.mass,'friction_configured':a.mu,'offset_y_m':a.offset_y,'pid_force_cap_n':a.force,'fixture':'gripper_rig','physics_step_s':.001},indent=2)+'\n')
    print(a.out/'world.sdf')
if __name__=='__main__': main()
