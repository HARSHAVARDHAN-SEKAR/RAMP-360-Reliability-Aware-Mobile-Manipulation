# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""ROS-independent tests for final protocol isolation and integrated mission gates."""
import copy
import math
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest
BASE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(BASE/'experiments/v2/physical_robot'))
sys.path.insert(0,str(BASE/'scripts'))
from stand_off_seating import config,check_clearance
from repeat_stationary_transfer import configuration,experiment_commands,classify_report,tight_protocol
from test_stand_off_seating import stand_off_report
from integrated_mission_support import observed_geometry,look_candidates,require_health,pose_error,mission_pass
from run_integrated_mission import commands
from v2_release_report import collect
import tempfile

class FinalReleaseTests(unittest.TestCase):
    def test_tight_profile(self):
        self.assertEqual(config('tight')['nominal_stand_off_m'],.0001)
        self.assertEqual(config()['nominal_stand_off_m'],.00025)
        self.assertEqual(check_clearance(.00004,True,'tight'),.00004)
        self.assertEqual(check_clearance(.00016,True,'tight'),.00016)
        for v in (.000039,.000161,float('nan')):
            with self.assertRaises(RuntimeError): check_clearance(v,True,'tight')
        self.assertFalse(tight_protocol(39)); self.assertTrue(tight_protocol(40)); self.assertTrue(tight_protocol(44))
        self.assertFalse(tight_protocol(45))
        self.assertEqual(configuration(40)['protocol'],'tight_stand_off_v7')
        cmd=experiment_commands(Path('/run'),Path('/ref'),True,True,True,True,True,True)
        self.assertEqual(cmd['approach'][-2:],['--stand-off-profile','tight'])
    def test_tight_provenance(self):
        r=stand_off_report()
        self.assertEqual(classify_report(r,0,True,True,True,True,True,True)[0],'infrastructure_error')
        r['stand_off_seating']['configuration']=config('tight')
        r['stand_off_seating']['endpoint_verification']['nominal_proxy_clearance_m']=.0001
        r['stages']['lift_plan']['stand_off_plan'].update(planned_min_clearance_m=.0001,planned_end_clearance_m=.0001)
        self.assertEqual(classify_report(r,0,True,True,True,True,True,True)[0],'passed')
        self.assertEqual(classify_report(r,0,True,True,True,True,True)[0],'infrastructure_error')
        r['support_load_seating']['max_stationary_reported_z_n']=5.
        self.assertEqual(classify_report(r,0,True,True,True,True,True,True)[0],'infrastructure_error')
    def test_perception_changes_xy_yaw_only(self):
        geom={'boxes':[{'name':'counter','position':[0.7,0.,.35],'size':[.6,1.,.7],'yaw':0.},
                       {'name':'target_box','position':[.7,0.,.75],'size':[.06,.06,.1],'yaw':0.}],
              'pregrasp':[.7,0.,.89],'grasp':[.7,0.,.73],'tool_yaw':0.}
        g=observed_geometry(geom,[.73,.02,.755],.4)
        self.assertEqual(g['grasp'],[.73,.02,.73]); self.assertEqual(g['pregrasp'],[.73,.02,.89])
        self.assertEqual(g['boxes'][1]['position'],[.73,.02,.75]); self.assertEqual(g['tool_yaw'],.4)
        self.assertEqual(geom['boxes'][1]['position'],[.7,0.,.75])
        for bad in ([1.,0.,.75],[.7,0.,.8],[.7,math.nan,.75]):
            with self.assertRaises(ValueError): observed_geometry(geom,bad,0.)
        x,y,z=next(look_candidates(geom))[0]
        self.assertAlmostEqual(x,.645); self.assertAlmostEqual(y,0.); self.assertAlmostEqual(z,.975)
    def test_health_gate(self):
        h=NS(stamp=NS(sec=10,nanosec=0))
        health=NS(header=h,level=0,sigma_xy=.04,sigma_yaw=.05)
        safety=NS(header=h,state=0,enforcing=True,base_blocked=False,arm_stowed=True)
        latest={'health':(health,20.),'safety':(safety,20.)}
        require_health(latest,10.,20.,stowed=True)
        with self.assertRaises(RuntimeError): require_health(latest,12.,20.,stowed=True)
        with self.assertRaises(RuntimeError): require_health(latest,10.,22.,stowed=True)
        safety.arm_stowed=False
        with self.assertRaises(RuntimeError): require_health(latest,10.,20.,stowed=True)
        require_health(latest,10.,20.)
        health.level=1
        with self.assertRaises(RuntimeError): require_health(latest,10.,20.)
    def test_navigation_and_command_isolation(self):
        d,y=pose_error({'x':0,'y':0,'yaw':math.pi-.01},{'x':3,'y':4,'yaw':-math.pi+.01})
        self.assertEqual(d,5.); self.assertAlmostEqual(y,.02)
        c=commands(Path('/run'),{'start':{'x':1.,'y':2.,'yaw':.2}},False)
        self.assertIn('--force-seating',c['approach']); self.assertNotIn('--reference-pregrasp-run',c['approach'])
        self.assertNotIn('--high-preload',c['approach']); self.assertNotIn('--stand-off-seating',c['approach'])
        self.assertNotIn('--pick-yaw-index',c['approach'])
        self.assertIn('1.0',c['prepare']); self.assertIn('2.0',c['prepare'])
    def test_mission_pass_evidence(self):
        nav={'passed':True,'navigation_action_status':4,'measured_motion_m':2.,'safety_and_localization_handoff':True,'evaluation_only':{'gt_motion_m':2.}}
        names='open look observe measured_plan pregrasp descent contact_close contact_hold lift_plan lift lift_hold transport lower seat release placement_hold'.split()
        a={'stages':{n:{'passed':True} for n in names},'outcome':'stationary_physical_transfer_pass',
           'simulation_only':True,'attachment_used':False,'integrated_mission':True,'touchdown_policy':'force_seating',
           'loaded_center_control':{'profile':'low-bandwidth','nominal_closing_n':3.},
           'transport_time_scale':8,'lower_time_scale':16,'startup_sync':{'passed':True},
           'support_load_seating':{'rest_calibration_passed':True,'verified':True},
           'lift_evaluation':{'passed':True},'placement_evaluation':{'passed':True,'support_contact_fraction':1.}}
        a['stages']['observe']['source']='wrist_rgbd_base_relative'; a['stages']['lower']['touchdown_verified']=True
        self.assertTrue(mission_pass(nav,a)); self.assertFalse(mission_pass({},a))
        for stage in names:
            b=copy.deepcopy(a); b['stages'][stage]['passed']=False
            self.assertFalse(mission_pass(nav,b),stage)
        for k in ('attachment_used','simulation_only'):
            b=copy.deepcopy(a); b[k]=not b[k]; self.assertFalse(mission_pass(nav,b))
    def test_report_missing_is_not_success(self):
        with tempfile.TemporaryDirectory() as d:
            rows,cohorts,integrated=collect(Path(d))
            self.assertEqual(len(rows),35)
            self.assertTrue(all(c['passed']==0 and c['missing']==5 for c in cohorts))
            self.assertTrue(all(not r['passed'] and r['classification']=='missing' for r in integrated))
if __name__=='__main__': unittest.main()
