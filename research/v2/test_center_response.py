# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from center_response import summarize_center, FINGERS
from loaded_center import center_efforts


class CenterResponseTests(unittest.TestCase):
    def setUp(self):
        self.report = {
            'loaded_reference_m':dict(zip(FINGERS,[0.,0.])),
            'loaded_center_control':{'enabled':True,'profile':'low-bandwidth',
                'kp_n_m':40.,'kd_ns_m':3.,'differential_cap_n':.5,
                'nominal_closing_n':3.,'phases':['transport','lower']},
            'loaded_fault_snapshot':{'phase':'transport','displacement':{'max_abs_m':.0011}}
        }

    def row(self,t,x,v=0.):
        u,d=center_efforts([0.,0.],[-x,x],[-v,v],profile='low-bandwidth')
        return dict(phase='transport',sim_s=t,left_m=-x,right_m=x,left_velocity=-v,
                    right_velocity=v,left_command_n=u[0],right_command_n=u[1],
                    center_correction_n=d,bilateral=True)

    def test_oscillation_and_fault(self):
        s=summarize_center([self.row(1.,.0001),self.row(1.02,-.0002),self.row(1.04,.0004)],self.report)
        t=s['stages']['transport']
        self.assertEqual(t['center_sign_changes'],2)
        self.assertAlmostEqual(t['center_max_abs_m'],.0004)
        self.assertAlmostEqual(t['sample_interval_median_s'],.02)
        self.assertAlmostEqual(t['max_command_equation_residual_n'],0.)
        self.assertEqual(t['correction_cap_samples'],0)
        self.assertEqual(s['fault_snapshot']['displacement']['max_abs_m'],.0011)
        self.assertTrue(t['all_bilateral'])

    def test_detect_mismatched_command(self):
        row=self.row(1.,.0001)
        row['left_command_n']=-3.2
        t=summarize_center([row],self.report)['stages']['transport']
        self.assertGreater(t['max_command_equation_residual_n'],.2)

    def test_missing_reference(self):
        self.assertFalse(summarize_center([], {})['available'])

    def test_reject_duplicate_time(self):
        with self.assertRaises(ValueError):
            summarize_center([self.row(1.,0.),self.row(1.,0.)],self.report)

    def test_reject_nonfinite(self):
        row=self.row(1.,0.)
        row['left_velocity']=float('nan')
        with self.assertRaises(ValueError):
            summarize_center([row],self.report)
