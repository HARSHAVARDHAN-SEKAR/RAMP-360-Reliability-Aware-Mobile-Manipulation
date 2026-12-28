# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from loaded_center import center_efforts, center_active, MAX_CENTER_EFFORT_N

class LoadedCenterTests(unittest.TestCase):
    def test_centered(self):
        self.assertEqual(center_efforts([.001,-.001],[.001,-.001],[0,0]),([-3.,-3.],0.))
    def test_symmetric_gap_not_corrected(self):
        self.assertEqual(center_efforts([0,0],[.0005,.0005],[.01,.01]),([-3.,-3.],0.))
    def test_negative_shift(self):
        u,d=center_efforts([0,0],[.0009,-.0009],[0,0]); self.assertLess(d,0); self.assertLess(u[0],-3); self.assertGreater(u[1],-3)
    def test_positive_shift(self):
        u,d=center_efforts([0,0],[-.0009,.0009],[0,0]); self.assertGreater(d,0); self.assertGreater(u[0],-3); self.assertLess(u[1],-3)
    def test_damping_direction(self):
        u,d=center_efforts([0,0],[0,0],[.002,-.002]); self.assertLess(d,0)
        u,d=center_efforts([0,0],[0,0],[-.002,.002]); self.assertGreater(d,0)
    def test_bounds_and_preload(self):
        for q in ([.01,-.01],[-.01,.01],[.0005,-.0005]):
            u,d=center_efforts([0,0],q,[0,0]); self.assertAlmostEqual(sum(u)/2,-3.); self.assertLessEqual(max(map(abs,u)),MAX_CENTER_EFFORT_N); self.assertLessEqual(max(u),-2.5)
    def test_nonfinite(self):
        for q,v in (([0,math.nan],[0,0]),([0,0],[0,math.inf]),([0,0],[0])):
            with self.assertRaises(ValueError): center_efforts([0,0],q,v)
    def test_opt_in_and_phase(self):
        for phase in ('open','contact_close','lift_plan','lift','lift_hold','release','placement_hold'):
            self.assertFalse(center_active(True,phase))
        for phase in ('transport','lower'):
            self.assertTrue(center_active(True,phase)); self.assertFalse(center_active(False,phase))

    def test_baseline_profile_unchanged(self):
        from loaded_center import center_profile
        self.assertEqual(center_profile('baseline').kp_n_m, 150.)
        self.assertEqual(center_profile('baseline').kd_ns_m, 1.)
        self.assertEqual(center_efforts([0,0],[-.0005,.0005],[-.002,.002]),
                         center_efforts([0,0],[-.0005,.0005],[-.002,.002],profile='baseline'))

    def test_low_bandwidth_stiffness_and_damping(self):
        from loaded_center import center_profile
        gains = center_profile('low-bandwidth')
        self.assertEqual((gains.kp_n_m,gains.kd_ns_m),(40.,3.))
        _, d = center_efforts([0,0],[-.0005,.0005],[0,0],profile='low-bandwidth')
        self.assertAlmostEqual(d,.02)
        _, d = center_efforts([0,0],[0,0],[-.01,.01],profile='low-bandwidth')
        self.assertAlmostEqual(d,.03)
        _, d = center_efforts([0,0],[0,0],[.01,-.01],profile='low-bandwidth')
        self.assertAlmostEqual(d,-.03)

    def test_low_bandwidth_caps_and_mean(self):
        for q,v in (([-.02,.02],[-.1,.1]),([.02,-.02],[.1,-.1]),([.001,.001],[.01,.01])):
            u,d = center_efforts([0,0],q,v,profile='low-bandwidth')
            self.assertLessEqual(abs(d),.5)
            self.assertAlmostEqual(sum(u)/2,-3.)
            self.assertLessEqual(max(map(abs,u)),3.5)
            self.assertLessEqual(max(u),-2.5)

    def test_low_bandwidth_rejects_nonfinite(self):
        with self.assertRaises(ValueError):
            center_efforts([0,0],[0,0],[0,math.nan],profile='low-bandwidth')

    def test_unknown_profile_rejected(self):
        with self.assertRaises(ValueError):
            center_efforts([0,0],[0,0],[0,0],profile='unknown')
