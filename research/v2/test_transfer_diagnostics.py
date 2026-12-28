# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from transfer_diagnostics import jaw_displacement,analyze,validate_transport_scale

class TransferDiagnosticsTests(unittest.TestCase):
    def test_symmetric_closure(self):
        d=jaw_displacement([0.,0.],[-.001,-.001]); self.assertAlmostEqual(d['gap_change_m'],-.002); self.assertAlmostEqual(d['center_change_m'],0.)
    def test_shift(self):
        d=jaw_displacement([0.,0.],[-.001,.001]); self.assertAlmostEqual(d['gap_change_m'],0.); self.assertAlmostEqual(d['center_change_m'],.001)
    def test_invalid(self):
        with self.assertRaises(ValueError): jaw_displacement([0.,0.],[math.nan,0.])
    def test_scale(self):
        self.assertEqual(validate_transport_scale(8),8.)
        for v in (3,13,math.nan,math.inf):
            with self.assertRaises(ValueError): validate_transport_scale(v)
    def test_stage_summary(self):
        def row(phase,t,l,r): return dict(phase=phase,sim_s=t,left_m=l,right_m=r,bilateral='True',object_z_m='nan')
        d=analyze([row('contact_hold',1,0,0),row('lift_hold',2,.0002,0),row('transport',3,.0009,-.0009)])
        self.assertAlmostEqual(d['stages']['transport']['max_displacement_m']['max_abs_m'],.0009); self.assertIsNone(d['stages']['transport']['last_object_z_m'])
    def test_missing_reference(self):
        with self.assertRaises(ValueError): analyze([])
