# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import copy
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from grasp_engagement import deep_geometry,reference_geometry_matches,PROFILE
from support_wrench import reported_target_force,nominal_weight,summarize_wrenches
from support_touchdown import SUPPORT_COLLISION,PAYLOAD_COLLISION
import repeat_stationary_transfer as repeat
from test_repeatability_runner import passing_report


def geometry():
    return {'pregrasp':[.1,.2,.91],'grasp':[.1,.2,.79],'tool_yaw':.17,
            'boxes':[{'name':'counter','position':[.1,.2,.36],'size':[4.,.6,.72],'yaw':0.},
                     {'name':'target_box','position':[.1,.2,.77],'size':[.06,.06,.10],'yaw':.17}]}


def msg(reverse=False,z=.49,n=4):
    def force(v):
        return NS(force=NS(x=0.,y=0.,z=v))
    return NS(contacts=[NS(collision1=NS(name=PAYLOAD_COLLISION if reverse else SUPPORT_COLLISION),
                            collision2=NS(name=SUPPORT_COLLISION if reverse else PAYLOAD_COLLISION),
                            positions=[NS() for _ in range(n)],
                            wrenches=[NS(body_1_wrench=force(z if reverse else -z),
                                         body_2_wrench=force(-z if reverse else z)) for _ in range(n)])])


class DeepEngagementTests(unittest.TestCase):
    def test_depth_and_clearance_and_preserve_pregrasp(self):
        old=geometry()
        new=deep_geometry(old)
        self.assertAlmostEqual(new['grasp'][2],.75)
        self.assertAlmostEqual(new['grasp'][2]-.72,.03)
        self.assertEqual(new['pregrasp'],old['pregrasp'])
        self.assertEqual(new['boxes'],old['boxes'])
        self.assertEqual(new['tool_yaw'],old['tool_yaw'])
        self.assertEqual(old['grasp'][2],.79)

    def test_only_exact_deep_intervention_may_reuse_pregrasp(self):
        reference={'geometry':geometry()}
        current={'geometry':deep_geometry(reference['geometry']),'grasp_profile':copy.deepcopy(PROFILE)}
        self.assertTrue(reference_geometry_matches(reference,current))
        for mutate in ('yaw','pregrasp','depth','environment','profile'):
            c=copy.deepcopy(current)
            if mutate=='yaw': c['geometry']['tool_yaw']+=.01
            if mutate=='pregrasp': c['geometry']['pregrasp'][2]+=.01
            if mutate=='depth': c['geometry']['grasp'][2]-=.001
            if mutate=='environment': c['geometry']['boxes'][0]['size'][0]+=.01
            if mutate=='profile': c['grasp_profile']['depth_m']+=.001
            self.assertFalse(reference_geometry_matches(reference,c),mutate)
        self.assertFalse(reference_geometry_matches(reference,{'geometry':current['geometry']}))
        self.assertFalse(reference_geometry_matches({},{}))
        self.assertTrue(reference_geometry_matches(reference,reference))

    def test_unknown_payload_or_support_rejected(self):
        for kind in ('height','support','nan','depth'):
            old=geometry()
            if kind=='height': old['boxes'][1]['size'][2]=.12
            if kind=='support': old['boxes'][0]['position'][2]+=.01
            if kind=='nan': old['grasp'][2]=math.nan
            if kind=='depth': old['grasp'][2]=.78
            with self.assertRaises(ValueError): deep_geometry(old)

    def test_force_order_and_sum(self):
        for reverse in (False,True):
            force,points=reported_target_force(msg(reverse))
            self.assertEqual(points,4)
            self.assertAlmostEqual(force[2],1.96)
            self.assertEqual(force[:2],[0.,0.])

    def test_force_missing_or_invalid_is_not_zero(self):
        self.assertIsNone(reported_target_force(None))
        self.assertIsNone(reported_target_force(NS(contacts=[])))
        self.assertIsNone(reported_target_force(msg(n=0)))
        self.assertIsNone(reported_target_force(msg(z=math.nan)))
        m=msg(); m.contacts[0].positions.pop()
        self.assertIsNone(reported_target_force(m))
        m=msg(); m.contacts[0].collision1.name='wrong'
        self.assertIsNone(reported_target_force(m))

    def test_explicit_and_default_nominal_gravity(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'world.sdf'
            for g,explicit in (('',False),('<gravity>0 0 -9.81</gravity>',True)):
                p.write_text(f'<sdf><world>{g}<model name="target_box"><link><inertial><mass>0.2</mass></inertial></link></model></world></sdf>')
                r=nominal_weight(p)
                self.assertEqual(r['gravity_from_sdf'],explicit)
                self.assertAlmostEqual(r['weight_n'],1.962 if explicit else 1.96)

    def test_rest_consistency_and_missing_samples(self):
        def row(phase,z,valid=True,contact=False):
            return dict(phase=phase,support_wrench_valid=valid,support_force_x_n=0.,
                        support_force_y_n=0.,support_force_z_n=z,any_target_contact=contact)
        rows=[row('open',1.96) for _ in range(25)]+[row('lower',4.0),row('lower',math.nan,False)]
        weight={'weight_n':1.96}
        r=summarize_wrenches(rows,weight)
        self.assertTrue(r['rest_consistent_with_nominal_weight'])
        self.assertEqual(r['phases']['lower']['valid_wrench_samples'],1)
        self.assertFalse(summarize_wrenches([row('open',-1.96)]*25,weight)['rest_consistent_with_nominal_weight'])
        self.assertFalse(summarize_wrenches([],weight)['rest_consistent_with_nominal_weight'])
        self.assertFalse(summarize_wrenches([row('open',1.96,contact=True)]*25,weight)['rest_consistent_with_nominal_weight'])

    def test_cohort_commands(self):
        self.assertFalse(repeat.deep_protocol(19))
        self.assertTrue(repeat.deep_protocol(20))
        self.assertEqual(repeat.configuration(20)['grasp_profile'],PROFILE)
        cmd=repeat.experiment_commands(Path('/run'),Path('/ref'),True,True)
        self.assertIn('--deep-grasp',cmd['prepare'])
        self.assertIn('--support-wrench-diagnostics',cmd['approach'])
        self.assertNotIn('--deep-grasp',repeat.experiment_commands(Path('/run'),Path('/ref'),True)['prepare'])
        self.assertEqual(repeat.trial_environment(20,{})['ROS_DOMAIN_ID'],'113')

    def test_deep_pass_cannot_use_old_report(self):
        r=passing_report()
        r.update(startup_sync={'passed':True},touchdown_policy='confirmed_contact')
        r['stages']['lower']['completion_mode']='trajectory_endpoint'
        self.assertEqual(repeat.classify_report(r,0,True,True)[0],'infrastructure_error')
        r.update(grasp_profile=PROFILE,support_wrench_diagnostics_requested=True,
                 support_wrench_diagnostic={'diagnostic_only':True},payload_tilt_evaluation={})
        self.assertEqual(repeat.classify_report(r,0,True,True)[0],'passed')
        self.assertEqual(repeat.classify_report(r,0,True)[0],'infrastructure_error')


if __name__=='__main__': unittest.main()
