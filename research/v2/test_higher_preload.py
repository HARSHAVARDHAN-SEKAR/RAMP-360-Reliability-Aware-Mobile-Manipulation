# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Higher-preload commissioning tests; ROS/Gazebo not required."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from grasp_preload import HIGH_CLOSING_N,validate_preload,profile,close_ramp_duration
from loaded_center import center_efforts
from support_load_seating import LoadSeating,seat_efforts,config
from finger_contact_wrench import finger_wrench,trace_fields
import repeat_stationary_transfer as repeat
from test_support_load_seating import force_report

FINGER='ramp::gripper_left_finger_link::gripper_left_finger_link_collision'
TARGET='target_box::link::c'

def expected(a,b):
    return {a,b}=={FINGER,TARGET}

def vec(x=0.,y=0.,z=0.):
    return NS(x=x,y=y,z=z)

def contact(reverse=False,normals=True):
    # Two contact points, target body force (0, 2, 1) N per point.
    w=NS(force=vec(0.,2.,1.)); other=NS(force=vec(0.,-2.,-1.))
    return NS(collision1=NS(name=TARGET if reverse else FINGER),
              collision2=NS(name=FINGER if reverse else TARGET),
              positions=[vec(),vec(.01,0.,0.)],
              normals=[vec(0.,2.,0.)]*2 if normals else [],
              wrenches=[NS(body_1_wrench=w if reverse else other,
                           body_2_wrench=other if reverse else w) for _ in range(2)])


class HigherPreloadTests(unittest.TestCase):
    def test_only_fixed_profiles_allowed(self):
        for x in (0.,2.,3.1,4.1,25.,math.nan,math.inf):
            with self.assertRaises(ValueError): validate_preload(x)
        self.assertEqual(validate_preload(3),3.)
        self.assertEqual(validate_preload(4),4.)
        self.assertEqual(close_ramp_duration(3.),4.)
        self.assertAlmostEqual(close_ramp_duration(4.),16./3.)
        self.assertEqual(profile()['command_cap_n'],4.5)

    def test_transport_centering_keeps_same_correction_and_mean(self):
        for positions in ([.001,-.001],[-.001,.001]):
            old,d1=center_efforts([0.,0.],positions,[0.,0.],profile='low-bandwidth')
            new,d2=center_efforts([0.,0.],positions,[0.,0.],profile='low-bandwidth',nominal_closing_n=4.)
            self.assertEqual(d1,d2)
            self.assertAlmostEqual(sum(new)/2,-4.)
            self.assertTrue(all(abs(x)<=4.5 for x in new))
            for a,b in zip(old,new): self.assertAlmostEqual(b-a,-1.)

    def test_high_preload_seating_does_not_step_down_and_retains_allowance(self):
        x=LoadSeating(0.,1.96,4.)
        self.assertEqual(x.mean,4.)
        self.assertAlmostEqual(x.update(.02,None,None),3.985)
        self.assertAlmostEqual(config(4.)['seating_timeout_sim_s'],4.5+1./.75)
        self.assertEqual(config()['seating_timeout_sim_s'],4.5)
        for i in range(2,280):
            x.update(i*.02,None,None)
        self.assertAlmostEqual(x.mean,.8)
        self.assertFalse(x.verified)
        self.assertEqual(x.report()['starting_mean_closing_n'],4.)
        for i in range(280,292):
            x.update(i*.02,None,None)
        with self.assertRaisesRegex(RuntimeError,'did not establish'):
            x.update(5.84,None,None)

    def test_high_seat_caps_and_freeze(self):
        x=LoadSeating(0.,1.96,4.)
        for i in range(1,12):
            x.update(i*.02,i*.02,1.96)
        self.assertTrue(x.verified)
        self.assertEqual(x.mean,4.)
        for mean in (.8,2.,4.):
            for d in (-100.,0.,100.):
                effort,delta=seat_efforts(mean,d,4.)
                self.assertTrue(all(-4.5<=a<=-.2 for a in effort))
                self.assertAlmostEqual(sum(effort)/2,-mean)
                self.assertLessEqual(abs(delta),.5)
        with self.assertRaises(ValueError): seat_efforts(4.,0.)

    def test_finger_wrench_convention_both_contact_orders(self):
        for reverse in (True,False):
            d=finger_wrench(NS(contacts=[contact(reverse)]),expected)
            self.assertEqual(d['points'],2)
            self.assertEqual(d['force_xyz_n'],(0.,4.,2.))
            self.assertAlmostEqual(d['normal_sum_n'],4.)
            self.assertAlmostEqual(d['tangential_sum_n'],2.)
            self.assertEqual(d['centroid_xyz_m'],(.005,0.,0.))
            self.assertAlmostEqual(d['point_span_m'],.01)
            row=trace_fields('left',2.,d)
            self.assertTrue(row['left_wrench_valid'])
            self.assertEqual(row['left_target_force_z_n'],2.)
            self.assertEqual(set(row),set(trace_fields('left',None,None)))

    def test_missing_normals_distinct_from_zero_forces(self):
        d=finger_wrench(NS(contacts=[contact(normals=False)]),expected)
        self.assertEqual(d['force_xyz_n'],(0.,4.,2.))
        self.assertIsNone(d['normal_sum_n'])
        self.assertIsNone(d['tangential_sum_n'])

    def test_invalid_finger_data_never_inferred_zero(self):
        self.assertIsNone(finger_wrench(None,expected))
        self.assertIsNone(finger_wrench(NS(contacts=[]),expected))
        c=contact(); c.wrenches.pop()
        self.assertIsNone(finger_wrench(NS(contacts=[c]),expected))
        c=contact(); c.collision2.name='unknown'
        self.assertIsNone(finger_wrench(NS(contacts=[c]),expected))
        c=contact(); c.wrenches[0].body_2_wrench.force.x=math.nan
        self.assertIsNone(finger_wrench(NS(contacts=[c]),expected))
        row=trace_fields('right',None,None)
        self.assertFalse(row['right_wrench_valid'])
        self.assertIsNone(row['right_target_force_z_n'])

    def test_cohorts_and_flags(self):
        for n in range(10,35):
            self.assertEqual(repeat.preload_protocol(n),n>=30)
            self.assertEqual(repeat.force_protocol(n),n>=25)
        self.assertEqual(repeat.configuration(29)['protocol'],'force_seating_v4')
        self.assertEqual(repeat.configuration(30)['protocol'],'higher_preload_v5')
        self.assertEqual(repeat.configuration(30)['support_load_policy'],config(4.))
        args=Path('/run'),Path('/ref/pick_transfer_07')
        self.assertNotIn('--high-preload',repeat.experiment_commands(*args,True,True,True)['approach'])
        self.assertIn('--high-preload',repeat.experiment_commands(*args,True,True,True,True)['approach'])
        with self.assertRaises(ValueError): repeat.experiment_commands(*args,True,True,False,True)

    def test_preload_classifier_distinguishes_historical_and_new_runs(self):
        r=force_report()
        self.assertEqual(repeat.classify_report(r,0,True,True,True)[0],'passed')
        self.assertEqual(repeat.classify_report(r,0,True,True,True,True)[0],'infrastructure_error')
        r['loaded_center_control']['nominal_closing_n']=HIGH_CLOSING_N
        r['support_load_seating']['configuration']=config(4.)
        r.update(grasp_preload=profile(),command_cap_n=4.5,
                 finger_wrench_diagnostics_requested=True,finger_wrench_diagnostic={'diagnostic_only':True})
        self.assertEqual(repeat.classify_report(r,0,True,True,True,True),('passed',None))
        self.assertEqual(repeat.classify_report(r,0,True,True,True)[0],'infrastructure_error')
        for field,value in (('command_cap_n',3.5),('grasp_preload',{}),('finger_wrench_diagnostics_requested',False)):
            bad=copy.deepcopy(r); bad[field]=value
            self.assertEqual(repeat.classify_report(bad,0,True,True,True,True)[0],'infrastructure_error',field)


if __name__=='__main__': unittest.main()
