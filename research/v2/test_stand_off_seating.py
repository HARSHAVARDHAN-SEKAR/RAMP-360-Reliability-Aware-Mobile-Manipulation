# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Offline regression tests for the simulation-only stand-off cohort."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from stand_off_seating import (config,check_clearance,stand_off_at_rest,STAND_OFF_M,
                               MIN_CLEARANCE_M,MAX_CLEARANCE_M,MAX_ARM_DRIFT_RAD)
from grasp_preload import profile
from plan_pick import ARM
from support_load_seating import config as load_config
from test_support_load_seating import force_report
import repeat_stationary_transfer as repeat


def preload_report():
    r=force_report()
    r['loaded_center_control']['nominal_closing_n']=4.
    r['support_load_seating']['configuration']=load_config(4.)
    r.update(grasp_preload=profile(),command_cap_n=4.5,
             finger_wrench_diagnostics_requested=True,finger_wrench_diagnostic={'diagnostic_only':True})
    return r


def stand_off_report():
    r=preload_report()
    lower=r['stages']['lower']
    lower.pop('force_stop_observation'); lower.pop('touchdown_cancel_accepted')
    reference=dict(zip(ARM,[0.]*6))
    lower.update(completion_mode='trajectory_endpoint',action_status=4,error_code=0,touchdown_arm_rad=reference)
    r['stages']['lift_plan']['stand_off_plan']={'planned_min_clearance_m':STAND_OFF_M,
                                              'planned_end_clearance_m':STAND_OFF_M}
    r['stages']['seat'].update(started_sim_s=4.5,precontact_start=True,stationary_arm_rad=reference)
    r['support_load_seating'].update(verified_sim_s=5.2,max_stationary_reported_z_n=2.1)
    r.update(touchdown_policy='stand_off_seating',stand_off_seating={
        'configuration':config(),'early_contact_absent':True,
        'first_support_observation':{'sim_s':5.,'source_stamp_s':4.99,'reported_z_n':1.},
        'endpoint_verification':{'passed':True,'planning_proxy_only':True,
            'nominal_proxy_clearance_m':STAND_OFF_M,'arm_reference_rad':reference}})
    return r


def classify(r):
    return repeat.classify_report(r,0,True,True,True,True,True)[0]


class StandOffTests(unittest.TestCase):
    def test_planned_and_terminal_clearances(self):
        for v in (MIN_CLEARANCE_M,STAND_OFF_M,MAX_CLEARANCE_M):
            self.assertEqual(check_clearance(v,terminal=True),v)
        self.assertEqual(check_clearance(.12),.12)
        for v in (0.,-1e-4,MIN_CLEARANCE_M-1e-6,math.nan,math.inf):
            with self.assertRaises(RuntimeError): check_clearance(v)
        with self.assertRaises(RuntimeError): check_clearance(MAX_CLEARANCE_M+1e-6,terminal=True)

    def test_rest_and_strict_drift(self):
        reference=[0.]*6
        self.assertTrue(stand_off_at_rest([MAX_ARM_DRIFT_RAD]*6,[0.]*6,reference))
        self.assertFalse(stand_off_at_rest([MAX_ARM_DRIFT_RAD*2]*6,[0.]*6,reference))
        self.assertFalse(stand_off_at_rest(reference,[.02]*6,reference))
        self.assertFalse(stand_off_at_rest(reference,[math.nan]*6,reference))
        self.assertFalse(stand_off_at_rest(reference,[0.]*6,[]))

    def test_cohort_isolation(self):
        for n in range(10,40):
            self.assertEqual(repeat.stand_off_protocol(n),n>=35)
        self.assertEqual(repeat.configuration(34)['protocol'],'higher_preload_v5')
        self.assertEqual(repeat.configuration(35)['protocol'],'stand_off_seating_v6')
        self.assertEqual(repeat.configuration(35)['support_load_policy'],load_config(4.))
        args=Path('/run'),Path('/ref/pick_transfer_07')
        self.assertNotIn('--stand-off-seating',repeat.experiment_commands(*args,True,True,True,True)['approach'])
        self.assertIn('--stand-off-seating',repeat.experiment_commands(*args,True,True,True,True,True)['approach'])
        with self.assertRaises(ValueError): repeat.experiment_commands(*args,True,True,True,False,True)

    def test_protocol_pass_and_historical_isolation(self):
        self.assertEqual(classify(stand_off_report()),'passed')
        self.assertEqual(classify(preload_report()),'infrastructure_error')
        self.assertEqual(repeat.classify_report(stand_off_report(),0,True,True,True,True)[0],'infrastructure_error')
        self.assertEqual(repeat.classify_report(preload_report(),0,True,True,True,True),('passed',None))
        self.assertEqual(repeat.classify_report(preload_report(),0,True,True,True,False,True)[0],'infrastructure_error')

    def test_early_contact_and_nonterminal_action_rejected(self):
        for field,value in (('stand_off_early_contact',True),('touchdown_cancel_requested',True),
                            ('completion_mode','contact_terminated'),('action_status',5),
                            ('force_stop_observation',{})):
            r=stand_off_report(); r['stages']['lower'][field]=value
            self.assertEqual(classify(r),'infrastructure_error',field)
        r=stand_off_report(); del r['stand_off_seating']['first_support_observation']
        self.assertEqual(classify(r),'infrastructure_error')
        r=stand_off_report(); r['stand_off_seating']['first_support_observation']['source_stamp_s']=4.49
        r['stand_off_seating']['first_support_observation']['sim_s']=4.51
        self.assertEqual(classify(r),'infrastructure_error')

    def test_clearance_drift_proof_and_overload_rejected(self):
        for key,value in (('nominal_proxy_clearance_m',0.),('nominal_proxy_clearance_m',.01),
                          ('passed',False),('arm_reference_rad',{})):
            r=stand_off_report(); r['stand_off_seating']['endpoint_verification'][key]=value
            self.assertEqual(classify(r),'infrastructure_error',key)
        r=stand_off_report(); r['stages']['lift_plan']['stand_off_plan']['planned_min_clearance_m']=0.
        self.assertEqual(classify(r),'infrastructure_error')
        r=stand_off_report(); r['stages']['seat']['stationary_arm_rad']=dict(zip(ARM,[1.]*6))
        self.assertEqual(classify(r),'infrastructure_error')
        r=stand_off_report(); r['support_load_seating']['max_stationary_reported_z_n']=5.
        self.assertEqual(classify(r),'infrastructure_error')
        r=stand_off_report(); r['stand_off_seating']['overload_observation']={'reported_z_n':5.}
        self.assertEqual(classify(r),'infrastructure_error')


if __name__=='__main__': unittest.main()
