# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import copy
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from approach_contact import expected_pair, trajectory_data, ARM

class ApproachContactTests(unittest.TestCase):
    def fixture(self):
        return {'joint_trajectory':{'joint_names':list(ARM),'points':[{'positions':[0.]*6,'velocities':[.2]*6,'accelerations':[.4]*6,'time_from_start':{'sec':i,'nanosec':0}} for i in (0,1)]}}
    def test_exact_contact_and_reverse(self):
        f='ramp::gripper_left_finger_link::gripper_left_finger_link_collision'; o='target_box::link::collision'
        self.assertTrue(expected_pair(f,o,'left','gripper_left_finger_link_collision'))
        self.assertTrue(expected_pair(o,f,'left','gripper_left_finger_link_collision'))
        self.assertFalse(expected_pair(f,o,'right','gripper_right_finger_link_collision'))
        self.assertFalse(expected_pair(f,'target_box_fake::link::collision','left','gripper_left_finger_link_collision'))
        self.assertFalse(expected_pair(f,'counter::link::collision','left','gripper_left_finger_link_collision'))
    def test_time_scaling(self):
        names,points=trajectory_data(self.fixture()); self.assertEqual(names,ARM); self.assertEqual(points[-1][0],2_000_000_000)
        self.assertEqual(points[-1][2],[.1]*6); self.assertEqual(points[-1][3],[.1]*6)
    def test_reject_duplicate_time(self):
        d=self.fixture(); d['joint_trajectory']['points'][1]['time_from_start']['sec']=0
        with self.assertRaises(ValueError): trajectory_data(d)
    def test_reject_non_arm(self):
        d=self.fixture(); d['joint_trajectory']['joint_names'][0]='gripper_left_finger_joint'
        with self.assertRaises(ValueError): trajectory_data(d)
    def test_reject_nonfinite(self):
        d=self.fixture(); d['joint_trajectory']['points'][0]['positions'][0]=math.nan
        with self.assertRaises(ValueError): trajectory_data(d)
    def test_reject_effort(self):
        d=self.fixture(); d['joint_trajectory']['points'][0]['effort']=[1.]*6
        with self.assertRaises(ValueError): trajectory_data(d)
if __name__=='__main__': unittest.main()
