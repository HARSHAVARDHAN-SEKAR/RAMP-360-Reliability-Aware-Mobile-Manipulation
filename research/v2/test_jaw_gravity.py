# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from jaw_gravity import FingerGravity, GravityPI

class JawGravityTests(unittest.TestCase):
    def model(self):
        td=tempfile.TemporaryDirectory(); self.addCleanup(td.cleanup)
        p=Path(td.name)/'robot.urdf'
        p.write_text('''<robot name="test"><link name="base_footprint"/><link name="wrist"/>
        <link name="left"><inertial><mass value="0.08"/></inertial></link><link name="right"><inertial><mass value="0.08"/></inertial></link>
        <joint name="roll" type="revolute"><parent link="base_footprint"/><child link="wrist"/><axis xyz="1 0 0"/></joint>
        <joint name="l" type="prismatic"><parent link="wrist"/><child link="left"/><axis xyz="0 1 0"/></joint>
        <joint name="r" type="prismatic"><parent link="wrist"/><child link="right"/><axis xyz="0 -1 0"/></joint></robot>''')
        return FingerGravity(p,['l','r'])
    def test_horizontal(self):
        self.assertEqual(self.model().efforts({'roll':(0,0)}),[0.,0.])
    def test_opposed_vertical(self):
        a,b=self.model().efforts({'roll':(math.pi/2,0)})
        self.assertAlmostEqual(a,.7848); self.assertAlmostEqual(b,-.7848)
    def test_reverse_orientation(self):
        a,b=self.model().efforts({'roll':(-math.pi/2,0)})
        self.assertAlmostEqual(a,-.7848); self.assertAlmostEqual(b,.7848)
    def test_total_effort_limit(self):
        c=GravityPI(12,25,0,2)
        for _ in range(20): self.assertLessEqual(abs(c.step(.018,-.006,0,.02,.7848)),2)
        self.assertEqual(c.step(10,0,0,.02,.7848),2)
    def test_feedforward_at_zero_error(self):
        self.assertAlmostEqual(GravityPI(12,25,0,2).step(.018,.018,0,.02,.7848),.7848)
    def test_invalid_bias(self):
        with self.assertRaises(ValueError): GravityPI(12,25,0,2).step(.018,.018,0,.02,math.nan)
