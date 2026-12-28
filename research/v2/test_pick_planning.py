# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from prepare_pick import pickup_geometry, relative_position
from plan_pick import top_down_quaternion, endpoint_state, trajectory_ok, start_error, ARM

class PickPlanningTests(unittest.TestCase):
    def test_map_to_base(self):
        p=relative_position([3,5,.7],dict(x=3,y=4,yaw=math.pi/2))
        self.assertAlmostEqual(p[0],1); self.assertAlmostEqual(p[1],0); self.assertEqual(p[2],.7)
    def test_pick_depth_and_clearance(self):
        sc={'object':{'position':[3.,5.,.7706],'yaw':math.pi/2,'size':[.06,.06,.10]},'boxes':[{'name':'counter','min':[2,5.4,0],'max':[6,6,.72]}]}
        g=pickup_geometry(sc,dict(x=3,y=4,yaw=math.pi/2))
        self.assertAlmostEqual(g['grasp'][2],.7906); self.assertAlmostEqual(g['pregrasp'][2],.9106)
        self.assertAlmostEqual(g['tool_yaw'],0); self.assertAlmostEqual(g['boxes'][0]['yaw'],-math.pi/2)
        self.assertEqual(g['boxes'][1]['name'],'target_box'); self.assertEqual(g['boxes'][1]['size'],[.06,.06,.10])
    def test_topdown(self):
        for yaw in (0.,.4,1.9,-2.5):
            x,y,z,w=top_down_quaternion(yaw)
            self.assertAlmostEqual(x*x+y*y+z*z+w*w,1.)
            self.assertAlmostEqual(1-2*(x*x+y*y),-1.)
            self.assertAlmostEqual(1-2*y*y,math.cos(yaw)); self.assertAlmostEqual(2*x*y,math.sin(yaw))
    def test_endpoint_updates_names_only(self):
        self.assertEqual(endpoint_state(['a','b','finger'],[1,2,.018],['b','a'],[3,4]),[4,3,.018])
        with self.assertRaises(ValueError): endpoint_state(['a'],[1],['x'],[2])
    def test_start_continuity(self):
        traj=SimpleNamespace(joint_trajectory=SimpleNamespace(joint_names=list(reversed(ARM)),points=[SimpleNamespace(positions=[.1,.2,.3,.4,.5,.6])]))
        self.assertAlmostEqual(start_error(ARM,[.6,.5,.4,.3,.2,.1],traj),0.)
        self.assertAlmostEqual(start_error(ARM,[.7,.5,.4,.3,.2,.1],traj),.1)
    def test_arm_only_trajectory(self):
        def path(names,positions):
            return SimpleNamespace(joint_trajectory=SimpleNamespace(joint_names=names,points=[SimpleNamespace(positions=p) for p in positions]))
        self.assertTrue(trajectory_ok(path(ARM,[[0]*6,[.1]*6])))
        self.assertFalse(trajectory_ok(path(ARM+['gripper_left_finger_joint'],[[0]*7,[.1]*7])))
        self.assertFalse(trajectory_ok(path(ARM,[[0]*6,[float('nan')]*6])))
        self.assertFalse(trajectory_ok(path(ARM,[[0]*6])))

if __name__=='__main__': unittest.main()
