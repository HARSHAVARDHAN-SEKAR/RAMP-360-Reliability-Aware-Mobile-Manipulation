# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from support_touchdown import (SUPPORT_TOPIC, SUPPORT_COLLISION, PAYLOAD_COLLISION,
    SupportContact, TouchdownSettle, configure_sensor, is_support_pair, validate_lower_scale, arm_at_rest)
from approach_contact import trajectory_data, ARM

PAIR=(SUPPORT_COLLISION,PAYLOAD_COLLISION)
WORLD="""<sdf><world name="ramp">
<model name="scene"><static>true</static><link name="counter">
<collision name="c"><geometry><box><size>4 .6 .72</size></box></geometry></collision>
</link></model><model name="target_box"><link name="link">
<collision name="c"><geometry><box><size>.06 .06 .1</size></box></geometry></collision>
</link></model></world></sdf>"""


class SupportTouchdownTests(unittest.TestCase):
    def test_exact_pair(self):
        for a,b in (PAIR,PAIR[::-1],('ramp::'+PAIR[0],'world/ramp/'+PAIR[1].replace('::','/'))):
            self.assertTrue(is_support_pair(a,b))
        for a,b in ((PAIR[0],'target_box::other::c'),('scene::workbench::c',PAIR[1]),
                    ('fake::'+PAIR[0],PAIR[1]),(PAIR[0],'ramp::gripper_left_finger_link::c')):
            self.assertFalse(is_support_pair(a,b))

    def test_sensor_preserves_collision(self):
        world=ET.fromstring(WORLD); link=world.find(".//link[@name='counter']")
        before=ET.tostring(link.find('collision')); b=[]
        configure_sensor(world,b)
        self.assertEqual(ET.tostring(link.find('collision')),before)
        sensor=link.find("sensor[@name='placement_contact']")
        self.assertEqual(sensor.attrib['type'],'contact')
        self.assertEqual(sensor.findtext('contact/collision'),'c')
        self.assertEqual(sensor.findtext('contact/topic'),SUPPORT_TOPIC)
        self.assertEqual(sensor.findtext('update_rate'),'100')
        self.assertEqual(b,[{'ros_topic_name':SUPPORT_TOPIC,'gz_topic_name':SUPPORT_TOPIC,
            'ros_type_name':'ros_gz_interfaces/msg/Contacts','gz_type_name':'gz.msgs.Contacts','direction':'GZ_TO_ROS'}])
        with self.assertRaises(ValueError): configure_sensor(world,b)

    def test_invalid_sensor_geometry(self):
        for bad in (WORLD.replace('name="counter"','name="other"'),WORLD.replace('name="c"','name="x"')):
            with self.assertRaises(ValueError): configure_sensor(ET.fromstring(bad),[])

    def test_contact_freshness(self):
        c=SupportContact()
        self.assertFalse(c.fresh_hit(1.,10.))
        c.observe([PAIR],1.,10.)
        self.assertTrue(c.fresh_hit(1.05,10.05))
        self.assertFalse(c.fresh_hit(1.101,10.05))
        self.assertFalse(c.fresh_hit(1.05,10.501))
        self.assertFalse(c.fresh_hit(.99,10.05))
        c.observe([],1.06,10.06)
        self.assertFalse(c.fresh_hit(1.06,10.06))
        self.assertEqual(c.report()['hit_messages'],1)

    def test_unexpected_pair_latched(self):
        c=SupportContact()
        c.observe([PAIR,(PAIR[0],'ramp::arm::c')],1.,10.)
        self.assertFalse(c.fresh_hit(1.,10.))
        c.observe([PAIR],1.01,10.01)
        self.assertFalse(c.fresh_hit(1.01,10.01))
        self.assertTrue(c.report()['unexpected_pair'])

    def test_settle_requires_new_contact_and_stop(self):
        g=TouchdownSettle(); z=[0.]*6
        self.assertFalse(g.update(1.,True,10,z,z))
        self.assertFalse(g.update(1.2,True,10,z,z))
        self.assertTrue(g.update(1.21,True,12,z,z))
        self.assertFalse(g.update(1.22,True,13,z,[.02]*6))
        self.assertFalse(g.update(1.4,True,14,z,z))
        self.assertFalse(g.update(1.45,False,14,z,z))
        self.assertFalse(g.update(1.6,True,15,z,z))
        self.assertFalse(g.update(1.72,True,20,[.003]*6,z))
        self.assertTrue(g.update(1.84,True,22,[.003]*6,z))

    def test_stationary_release_guard(self):
        z=[0.]*6
        self.assertTrue(arm_at_rest([.001]*6,z,z))
        self.assertFalse(arm_at_rest([.003]*6,z,z))
        self.assertFalse(arm_at_rest(z,[.011]*6,z))
        self.assertFalse(arm_at_rest(z,z,[math.nan]*6))
        self.assertFalse(arm_at_rest(z,[],z))

    def test_time_scale(self):
        self.assertEqual(validate_lower_scale(4.),4.)
        self.assertEqual(validate_lower_scale(16.,True),16.)
        for bad in (math.inf,math.nan,3.99,24.01):
            with self.assertRaises(ValueError): validate_lower_scale(bad)
        with self.assertRaises(ValueError): validate_lower_scale(8.,True)
        pts=[dict(positions=[q]*6,velocities=[v]*6,accelerations=[a]*6,time_from_start={'sec':t,'nanosec':0})
             for q,v,a,t in ((0.,0.,0.,0),(.1,.2,.3,1),(.2,0.,0.,2))]
        data={'joint_trajectory':{'joint_names':ARM,'points':pts}}
        _,fast=trajectory_data(data,scale=4.)
        _,slow=trajectory_data(data,scale=16.)
        self.assertEqual(slow[-1][0],4*fast[-1][0])
        self.assertEqual(slow[1][1],fast[1][1])
        self.assertAlmostEqual(slow[1][2][0],fast[1][2][0]/4)
        self.assertAlmostEqual(slow[1][3][0],fast[1][3][0]/16)


if __name__=='__main__': unittest.main()
