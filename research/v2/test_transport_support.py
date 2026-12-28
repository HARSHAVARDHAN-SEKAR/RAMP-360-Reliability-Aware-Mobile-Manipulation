# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from transport_support import support_contains,transfer_goal,check_transfer_point,score_placement
from lift_support import reverse_trajectory

class TransportTests(unittest.TestCase):
    def setUp(self):
        a=-math.radians(120)
        self.box=dict(name='target_box',position=[.714208759,-.411964046,.770559112],size=[.06,.06,.10],yaw=.173226)
        self.counter=dict(name='counter',position=[.620815168,-.748716586,.360279556],size=[4,.6,.720559112],yaw=a)
        self.manifest=dict(start=dict(x=3.662,y=4.788,yaw=-a),geometry=dict(boxes=[self.box,self.counter]))
    def test_goal_map(self):
        d,t=transfer_goal(self.manifest);np.testing.assert_allclose(d,[-.05,-math.sqrt(3)*.05,0]);np.testing.assert_allclose(t,[3.7617,5.6125,.770559112],atol=5e-5)
    def test_footprint(self):
        self.assertTrue(support_contains(self.box['position'],self.box,self.counter));self.assertFalse(support_contains([5,5,.77],self.box,self.counter))
    def test_goal_refusal(self):
        self.box['position']=[5,5,.77]
        with self.assertRaises(ValueError): transfer_goal(self.manifest)
    def test_horizontal_and_lower(self):
        d,_=transfer_goal(self.manifest); p=np.array(self.box['position'])+[0,0,.02];high=p+[0,0,.12];top=self.counter['size'][2];shift=high+d;end=p+d
        self.assertAlmostEqual(check_transfer_point(shift,shift-[0,0,.02],top+.12,high,shift,self.box,self.counter,top,'transport',0,True),.1)
        self.assertAlmostEqual(check_transfer_point(end,end-[0,0,.02],top,shift,end,self.box,self.counter,top,'lower',0,True),.12)
        with self.assertRaises(RuntimeError): check_transfer_point(shift,shift-[0,0,.02],top+.08,high,shift,self.box,self.counter,top,'transport',0,True)
        with self.assertRaises(RuntimeError): check_transfer_point(end,end-[0,0,.02],top-.01,shift,end,self.box,self.counter,top,'lower',0,True)
        with self.assertRaises(RuntimeError): check_transfer_point(shift+[0,0,.02],shift,top+.12,high,shift,self.box,self.counter,top,'transport',0,True)
    def rows(self):
        _,target=transfer_goal(self.manifest)
        return [dict(phase='placement_hold',object_gt_fresh=True,object_x_m=target[0],object_y_m=target[1],object_z_m=target[2],object_tilt_rad=.01,any_target_contact=False) for _ in range(120)],target
    def test_placement_pass(self):
        rows,target=self.rows();self.assertTrue(score_placement(rows,target)['passed'])
    def test_placement_reject(self):
        for k,v in [('object_gt_fresh',False),('object_x_m',3.70),('object_z_m',.70),('object_tilt_rad',.5),('any_target_contact',True),('object_y_m',math.nan)]:
            rows,target=self.rows();rows[-1][k]=v;self.assertFalse(score_placement(rows,target)['passed'],k)
        rows,target=self.rows();rows[-1]['object_x_m']+=.006;self.assertFalse(score_placement(rows,target)['passed']);self.assertFalse(score_placement(rows[:3],target)['passed'])
    def test_forward_rest_normalisation(self):
        data={'joint_trajectory':{'joint_names':['j'+str(i) for i in range(6)],'points':[dict(positions=[i]*6,velocities=[v]*6,accelerations=[.3]*6,time_from_start=dict(sec=i,nanosec=0)) for i,v in [(0,.0001),(1,.2),(3,0.)]]}}
        out=reverse_trajectory(reverse_trajectory(data));p=out['joint_trajectory']['points'];self.assertEqual([x['positions'] for x in p],[x['positions'] for x in data['joint_trajectory']['points']]);self.assertEqual(p[0]['velocities'],[0.]*6);self.assertEqual(p[1]['velocities'],[.2]*6);self.assertEqual(p[-1]['velocities'],[0.]*6)
if __name__=='__main__': unittest.main()
