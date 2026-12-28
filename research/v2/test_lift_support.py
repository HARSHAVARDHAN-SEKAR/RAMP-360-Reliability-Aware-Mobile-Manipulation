# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
import json
import tempfile
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from lift_support import relative_payload, proxy_bounds, reverse_trajectory, score_lift, rotate, proxy_update, proxy_status
from approach_contact import trajectory_data, lower_preflight, ARM

class LiftSupportTests(unittest.TestCase):
    def test_proxy_transform(self):
        p=np.array([.7,-.4,.79]); q=[1.,0.,0.,0.]; obj=np.array([.7,-.4,.77]); oq=[0.,0.,0.,1.]
        rp,rq=relative_payload(p,q,obj,oq)
        center,bottom=proxy_bounds(p,q,rp,rq,[.06,.06,.10]); np.testing.assert_allclose(center,obj); self.assertAlmostEqual(bottom,.72)
        center,bottom=proxy_bounds(p+[0,0,.12],q,rp,rq,[.06,.06,.10]); self.assertAlmostEqual(bottom,.84)
    def test_rotated_bounds(self):
        q=[math.sin(math.pi/4),0,0,math.cos(math.pi/4)]
        center,bottom=proxy_bounds([0,0,1],q,[0,0,0],[0,0,0,1],[.06,.06,.1]); self.assertAlmostEqual(bottom,.97)
    def trajectory(self):
        return {'joint_trajectory':{'joint_names':ARM,'points':[{'positions':[float(i)]*6,'velocities':[v]*6,'accelerations':[.3]*6,'time_from_start':{'sec':i,'nanosec':0}} for i,v in [(0,.000140158700372),(1,.2),(3,0.)]]}}
    def test_reverse(self):
        data=self.trajectory(); rev=reverse_trajectory(data); names,pts=trajectory_data(rev,1.)
        self.assertEqual([x[0] for x in pts],[0,2_000_000_000,3_000_000_000]); self.assertEqual(pts[0][1],[3.]*6); self.assertEqual(pts[0][2],[0.]*6); self.assertEqual(pts[1][2],[-.2]*6); self.assertEqual(pts[-1][2],[0.]*6); self.assertEqual(pts[0][3],[.3]*6); self.assertEqual(data['joint_trajectory']['points'][0]['velocities'],[.000140158700372]*6)
    def test_reverse_reject_nonrest(self):
        data=self.trajectory();data['joint_trajectory']['points'][0]['velocities'][0]=.02
        with self.assertRaises(ValueError): reverse_trajectory(data)
    def test_reverse_reject_nan(self):
        data=self.trajectory();data['joint_trajectory']['points'][1]['velocities'][0]=math.nan
        with self.assertRaises(ValueError): reverse_trajectory(data)
    def test_reverse_reject_mixed_velocity_fields(self):
        data=self.trajectory();data['joint_trajectory']['points'][1]['velocities']=[]
        with self.assertRaises(ValueError): reverse_trajectory(data)
    def test_reverse_reject_duplicate_time(self):
        data=self.trajectory();data['joint_trajectory']['points'][1]['time_from_start']['sec']=0
        with self.assertRaises(ValueError): reverse_trajectory(data)
    def test_lower_preflight_exact_zero_after_scaling(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'lower_plan.json';p.write_text(json.dumps(reverse_trajectory(self.trajectory())))
            r=lower_preflight(p);self.assertEqual(r['end_velocity_rad_s'],[0.]*6);self.assertEqual(r['start_velocity_rad_s'],[0.]*6);self.assertEqual(r['duration_s'],12.)
    def test_lower_preflight_reject_nonzero(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'lower_plan.json';data=reverse_trajectory(self.trajectory());data['joint_trajectory']['points'][-1]['velocities'][0]=-.000140158700372;p.write_text(json.dumps(data))
            with self.assertRaises(ValueError): lower_preflight(p)
    def rows(self,z=.89,contact=True,fresh=True): return [{'phase':'lift_hold','object_z_m':z,'bilateral':contact,'object_gt_fresh':fresh} for _ in range(50)]
    def test_stable_lift(self): self.assertTrue(score_lift(self.rows(),.77)['passed'])
    def test_no_lift(self): self.assertFalse(score_lift(self.rows(.77),.77)['passed'])
    def test_contact_loss(self): self.assertFalse(score_lift(self.rows(contact=False),.77)['passed'])
    def test_stale(self): self.assertFalse(score_lift(self.rows(fresh=False),.77)['passed'])
    def test_slip(self):
        r=self.rows();r[-1]['object_z_m']=.87;self.assertFalse(score_lift(r,.77)['passed'])
    def test_missing_baseline(self): self.assertFalse(score_lift(self.rows(),math.nan)['passed'])
    def test_too_few_samples(self): self.assertFalse(score_lift(self.rows()[:3],.77)['passed'])
    def scene(self):
        return NS(world=NS(collision_objects=[NS(id='counter'),NS(id='wall')]),robot_state=NS(attached_collision_objects=[NS(object=NS(id='target_box'),link_name='tcp_link',touch_links=['gripper_left_finger_link','gripper_right_finger_link'])]),allowed_collision_matrix=NS(entry_names=['target_box','counter'],entry_values=[NS(enabled=[True,True]),NS(enabled=[True,True])]))
    def test_proxy_diff_no_duplicate_remove(self):
        req=NS(scene=NS(world=NS(collision_objects=[]),robot_state=NS()))
        aco=self.scene().robot_state.attached_collision_objects[0]; acm=self.scene().allowed_collision_matrix
        result=proxy_update(req,aco,acm)
        self.assertTrue(result.scene.is_diff and result.scene.robot_state.is_diff)
        self.assertEqual(result.scene.world.collision_objects,[])
        self.assertEqual(result.scene.robot_state.attached_collision_objects,[aco])
        self.assertIs(result.scene.allowed_collision_matrix,acm)
    def test_proxy_readback(self):
        self.assertTrue(proxy_status(self.scene(),['target_box','counter','wall'])['passed'])
    def test_proxy_duplicate_world(self):
        scene=self.scene(); scene.world.collision_objects.append(NS(id='target_box'))
        self.assertFalse(proxy_status(scene,['target_box','counter','wall'])['passed'])
    def test_proxy_missing_support_allowance(self):
        scene=self.scene(); scene.allowed_collision_matrix.entry_values[0].enabled[1]=False
        self.assertFalse(proxy_status(scene,['target_box','counter','wall'])['passed'])
    def test_proxy_missing_obstacle(self):
        self.assertFalse(proxy_status(self.scene(),['target_box','counter','wall','workbench'])['passed'])
    def test_proxy_wrong_link(self):
        scene=self.scene(); scene.robot_state.attached_collision_objects[0].link_name='base_link'
        self.assertFalse(proxy_status(scene,['target_box','counter','wall'])['passed'])
    def test_no_hold_distinct_from_stale_telemetry(self):
        self.assertEqual(score_lift([], .77)['reason'],'insufficient lift hold samples')
if __name__=='__main__': unittest.main()
