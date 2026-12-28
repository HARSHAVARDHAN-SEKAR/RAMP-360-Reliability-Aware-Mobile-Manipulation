# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import importlib.util
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

LAB=Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'
def load(name):
    s=importlib.util.spec_from_file_location(name,LAB/(name+'.py')); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
p=load('prepare'); probe=load('probe')


def robot():
    r=ET.Element('robot'); hw=ET.SubElement(r,'ros2_control')
    for name in p.JOINTS:
        j=ET.SubElement(r,'joint',name=name); ET.SubElement(j,'limit',lower='0',upper='.02',effort='60')
        h=ET.SubElement(hw,'joint',name=name); ET.SubElement(h,'command_interface',name='position'); ET.SubElement(h,'state_interface',name='position')
    g=ET.SubElement(r,'gazebo'); ET.SubElement(g,'plugin',name='gz::sim::systems::DetachableJoint')
    return r


def sdf():
    r=ET.Element('sdf'); m=ET.SubElement(r,'model',name='ramp')
    for s in p.SIDES:
        l=ET.SubElement(m,'link',name=f'gripper_{s}_finger_link'); ET.SubElement(l,'collision',name=f'{s}_converted_collision')
        j=ET.SubElement(m,'joint',name=f'gripper_{s}_finger_joint'); ET.SubElement(ET.SubElement(ET.SubElement(j,'axis'),'limit'),'lower').text='-.006'
    return r

class PhysicalRobotTests(unittest.TestCase):
    def test_effort_urdf(self):
        original=robot(); result=p.effort_urdf(original)
        self.assertIsNotNone(original.find('gazebo/plugin'))
        self.assertIsNone(result.find('gazebo/plugin'))
        for name in p.JOINTS:
            self.assertEqual(result.find(f"joint[@name='{name}']/limit").get('lower'),' -0.006'.strip())
            self.assertEqual(result.find(f"ros2_control/joint[@name='{name}']/command_interface").get('name'),'effort')
    def test_contact_names(self):
        result,names=p.contact_sdf(sdf())
        for s in p.SIDES:
            sensor=result.find(f"model/link[@name='gripper_{s}_finger_link']/sensor")
            self.assertEqual(sensor.findtext('contact/collision'),names[s])
            self.assertEqual(sensor.findtext('contact/topic'),f'/ramp/gripper/{s}_contact')
    def test_reject_attachment(self):
        r=sdf(); ET.SubElement(r.find('model'),'plugin',name='DetachableJoint')
        with self.assertRaises(ValueError): p.contact_sdf(r)
    def test_reject_wrong_collision(self):
        r=sdf(); ET.SubElement(r.find('model/link'),'collision',name='extra')
        with self.assertRaises(ValueError): p.contact_sdf(r)
    def test_world(self):
        w=ET.fromstring('<sdf><world name="ramp"><physics><max_step_size>.002</max_step_size></physics><model name="target_box"/></world></sdf>')
        result=p.contact_world(w); self.assertEqual(result.findtext('world/physics/max_step_size'),'0.001'); self.assertEqual(result.find('world/plugin').get('name'),'gz::sim::systems::Contact')
    def test_effort_config(self):
        c={'controller_manager':{'ros__parameters':{'gripper_controller':{},'arm_controller':{}}},'gripper_controller':{}}
        result=p.effort_controllers(c); self.assertNotIn('gripper_controller',result); self.assertIn('arm_controller',result['controller_manager']['ros__parameters']); self.assertEqual(result[p.CONTROLLER]['ros__parameters']['joints'],p.JOINTS)
    def test_bridge(self):
        b=p.contact_bridge([{'ros_topic_name':'/ramp/gripper/detach'},{'ros_topic_name':'/clock'}]); self.assertEqual(len(b),3); self.assertEqual(b[1]['gz_type_name'],'gz.msgs.Contacts')
    def test_force_bounds_and_direction(self):
        self.assertLess(probe.command(-.004,.02,0),0); self.assertGreater(probe.command(.018,-.004,0),0); self.assertEqual(probe.command(.018,-.004,-100),8.)
        with self.assertRaises(ValueError): probe.command(0,float('nan'),0)
    def test_probe_evaluation(self):
        rows=[dict(phase=n,elapsed_s=3+i*.02,left_m=q,right_m=q,left_velocity=0.,right_velocity=0.) for n,q in probe.STAGES for i in range(20)]
        self.assertEqual(probe.evaluate(rows)['outcome'],'jaw_motion_pass'); self.assertEqual(probe.evaluate(rows[:20])['outcome'],'jaw_motion_failed')

    def test_velocity_violation_with_valid_position(self):
        rows=[dict(phase=n,elapsed_s=3+i*.02,left_m=q,right_m=q,left_velocity=.030,right_velocity=0.) for n,q in probe.STAGES for i in range(20)]
        result=probe.evaluate(rows)
        self.assertEqual(result['outcome'],'jaw_motion_failed')
        self.assertEqual(result['stages']['open']['position_violations'],0)
        self.assertEqual(result['stages']['open']['velocity_violations'],20)
        self.assertAlmostEqual(result['stages']['open']['max_abs_velocity_m_s'],.030)
    def test_nonfinite_velocity(self):
        rows=[dict(phase=n,elapsed_s=3+i*.02,left_m=q,right_m=q,left_velocity=float('nan'),right_velocity=0.) for n,q in probe.STAGES for i in range(20)]
        result=probe.evaluate(rows)
        self.assertEqual(result['outcome'],'jaw_motion_failed')
        self.assertEqual(result['stages']['close']['nonfinite_values'],20)
    def test_configurable_gains(self):
        self.assertAlmostEqual(probe.command(.018,.017,.02,350.,1.),.33)
        self.assertEqual(probe.command(.018,-.004,-100,350.,1.),8.)

    def test_bounded_pi_legacy_pd(self):
        c=probe.BoundedPI(350.,0.,1.,8.)
        self.assertAlmostEqual(c.step(.018,.017,.02,.02),probe.command(.018,.017,.02,350.,1.))
    def test_bounded_pi_integrates_fresh_feedback(self):
        c=probe.BoundedPI(12.,25.,0.,2.)
        self.assertAlmostEqual(c.step(.01,0.,0.,.02),.125)
        self.assertAlmostEqual(c.step(.01,0.,0.,0.),.125)
        self.assertAlmostEqual(c.step(.01,0.,0.,.02),.130)
    def test_bounded_pi_limits_and_invalid_feedback(self):
        c=probe.BoundedPI(12.,25.,0.,2.)
        for _ in range(500): self.assertLessEqual(abs(c.step(.02,0.,0.,.02)),2.)
        self.assertLessEqual(abs(c.integral_n),1.5)
        c=probe.BoundedPI(350.,200.,0.,2.)
        self.assertEqual(c.step(.02,-.006,0.,.02),2.)
        self.assertEqual(c.integral_n,0.)
        with self.assertRaises(ValueError): c.step(0.,0.,0.,.2)
        with self.assertRaises(ValueError): c.step(0.,0.,float('nan'),.02)
    def test_ramped_reference(self):
        self.assertAlmostEqual(probe.ramp_target(.018,-.004,.5,.02),.008)
        self.assertAlmostEqual(probe.ramp_target(.018,-.004,2.,.02),-.004)
        self.assertAlmostEqual(probe.ramp_target(-.004,.018,.5,.02),.006)
        self.assertAlmostEqual(probe.ramp_target(0.,.018,0.,0.),.018)

if __name__=='__main__': unittest.main()
