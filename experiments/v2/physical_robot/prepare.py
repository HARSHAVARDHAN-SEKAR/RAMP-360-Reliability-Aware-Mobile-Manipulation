#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Prepare an isolated full-RAMP effort-gripper commissioning world.

No existing workspace files are modified. Contact sensors are inserted into the
converted SDF, using the collision names actually produced by libsdformat.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import yaml
from support_touchdown import configure_sensor, SUPPORT_CONFIG

SIDES = ('left', 'right')
JOINTS = [f'gripper_{s}_finger_joint' for s in SIDES]
CONTROLLER = 'gripper_effort_controller'
LOWER, UPPER, LIMIT = -.006, .020, 25.0


def require(parent, path):
    node = parent.find(path)
    if node is None:
        raise ValueError(f'Missing required element: {path}')
    return node


def effort_urdf(root):
    root = copy.deepcopy(root)
    for name in JOINTS:
        j = require(root, f"joint[@name='{name}']")
        lim = require(j, 'limit')
        lim.set('lower', str(LOWER)); lim.set('upper', str(UPPER)); lim.set('effort', str(LIMIT))
        hw = require(root, f"ros2_control/joint[@name='{name}']")
        for c in hw.findall('command_interface'):
            hw.remove(c)
        c = ET.SubElement(hw, 'command_interface', name='effort')
        ET.SubElement(c, 'param', name='min').text = str(-LIMIT)
        ET.SubElement(c, 'param', name='max').text = str(LIMIT)
    removed = 0
    for g in root.findall('gazebo'):
        for p in list(g.findall('plugin')):
            if 'detachable' in (p.get('filename','')+' '+p.get('name','')).lower():
                g.remove(p); removed += 1
    if removed != 1:
        raise ValueError(f'Expected exactly one original detachable-joint plugin, found {removed}')
    return root


def effort_controllers(config):
    config = copy.deepcopy(config)
    cm = config['controller_manager']['ros__parameters']
    del cm['gripper_controller']; del config['gripper_controller']
    cm[CONTROLLER] = {'type':'effort_controllers/JointGroupEffortController'}
    config[CONTROLLER] = {'ros__parameters':{'use_sim_time':True,'joints':JOINTS}}
    return config


def contact_sdf(root):
    root = copy.deepcopy(root)
    model = require(root, 'model')
    if any('detachable' in (p.get('filename','')+' '+p.get('name','')).lower() for p in root.iter('plugin')):
        raise ValueError('Attachment plugin survived conversion')
    collision_names = {}
    for side in SIDES:
        link = require(model, f"link[@name='gripper_{side}_finger_link']")
        coll = link.findall('collision')
        if len(coll) != 1 or not coll[0].get('name'):
            raise ValueError(f'Expected one named finger collision: {side}')
        name = coll[0].get('name'); collision_names[side] = name
        sensor = ET.SubElement(link, 'sensor', name=f'{side}_contact', type='contact')
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '100'
        contact = ET.SubElement(sensor, 'contact')
        ET.SubElement(contact, 'collision').text = name
        ET.SubElement(contact, 'topic').text = f'/ramp/gripper/{side}_contact'
    for name in JOINTS:
        joint = require(model, f"joint[@name='{name}']")
        if float(require(joint,'axis/limit/lower').text) > LOWER + 1e-6:
            raise ValueError(f'Converted joint {name} lost its closing range')
    return root, collision_names


def contact_world(root):
    root = copy.deepcopy(root)
    w = require(root, 'world')
    if w.get('name') != 'ramp':
        raise ValueError('Expected RAMP world')
    box = require(w,"model[@name='target_box']")
    if box.findtext('static','false').lower() in ('true','1'):
        raise ValueError('Target payload must remain dynamic')
    require(w,'physics/max_step_size').text = '0.001'
    if not any(p.get('name')=='gz::sim::systems::Contact' for p in w.findall('plugin')):
        ET.SubElement(w, 'plugin', filename='gz-sim-contact-system', name='gz::sim::systems::Contact')
    return root


def contact_bridge(config):
    config = [copy.deepcopy(x) for x in config if x.get('ros_topic_name')!='/ramp/gripper/detach']
    for s in SIDES:
        topic=f'/ramp/gripper/{s}_contact'
        config.append({'ros_topic_name':topic,'gz_topic_name':topic,'ros_type_name':'ros_gz_interfaces/msg/Contacts','gz_type_name':'gz.msgs.Contacts','direction':'GZ_TO_ROS'})
    return config


def write_xml(root, path):
    ET.indent(root); ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def main():
    from ament_index_python.packages import get_package_share_directory as share
    p = argparse.ArgumentParser(); p.add_argument('--out',type=Path,required=True)
    p.add_argument('--scenario',choices=['demo_open','demo_clutter','demo_overhead'],default='demo_open')
    p.add_argument('--support-touchdown',action='store_true',help='Instrument demo_open counter contact')
    a=p.parse_args()
    if a.support_touchdown and a.scenario!='demo_open': p.error('Touchdown is commissioned only for demo_open')
    out=a.out.resolve(); out.mkdir(parents=True,exist_ok=False)
    gz=Path(share('ramp_gazebo')); desc=Path(share('ramp_description')); control=Path(share('ramp_control'))
    resources=os.pathsep.join([str(Path(share('ur_description')).parent),str(desc.parent),str(gz/'models'),os.environ.get('GZ_SIM_RESOURCE_PATH','')])
    env=dict(os.environ,GZ_SIM_RESOURCE_PATH=resources)
    config=effort_controllers(yaml.safe_load((control/'config/controllers.yaml').read_text()))
    (out/'controllers.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    bridge=contact_bridge(yaml.safe_load((gz/'config/bridge.yaml').read_text()))
    world=contact_world(ET.parse(gz/'worlds'/f'{a.scenario}.sdf').getroot())
    if a.support_touchdown: configure_sensor(world,bridge)
    (out/'bridge.yaml').write_text(yaml.safe_dump(bridge,sort_keys=False))
    raw=subprocess.run(['xacro',str(desc/'urdf/ramp.urdf.xacro'),'sim:=true',f'controllers_file:={out / "controllers.yaml"}'],check=True,capture_output=True,text=True,env=env,timeout=60)
    write_xml(effort_urdf(ET.fromstring(raw.stdout)),out/'robot.urdf')
    converted=subprocess.run(['gz','sdf','-p',str(out/'robot.urdf')],check=True,capture_output=True,text=True,env=env,timeout=60)
    (out/'conversion.log').write_text(raw.stderr+converted.stderr)
    sdf,names=contact_sdf(ET.fromstring(converted.stdout)); write_xml(sdf,out/'robot.sdf')
    write_xml(world,out/'world.sdf')
    start=yaml.safe_load((gz/'scenarios'/f'{a.scenario}.yaml').read_text())['start']
    for path in (out/'robot.sdf',out/'world.sdf'):
        subprocess.run(['gz','sdf','-k',str(path)],check=True,env=env,timeout=60)
    manifest={'scenario':a.scenario,'start':start,'collision_names':names,'effort_limit_n':LIMIT,'joint_lower_m':LOWER,'joint_upper_m':UPPER,'mode':'full_robot_gripper_commissioning_no_mission'}
    if a.support_touchdown: manifest['support_contact']=SUPPORT_CONFIG.copy()
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(f'Prepared {out}\nFinger collision names: {names}')

if __name__=='__main__': main()
