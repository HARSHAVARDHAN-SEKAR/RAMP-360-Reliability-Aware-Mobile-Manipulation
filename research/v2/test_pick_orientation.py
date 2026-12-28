# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from plan_measured_pick import yaw_candidates
from approach_contact import measured_plan_command, verify_selected_yaw

class PickOrientationTests(unittest.TestCase):
    def test_default_search(self):
        self.assertEqual(yaw_candidates(),(0,1,2,3))
        self.assertNotIn('--pick-yaw-index',measured_plan_command(Path('run')))
    def test_single_candidate_no_fallback(self):
        for k in range(4):
            self.assertEqual(yaw_candidates(k),(k,))
            self.assertEqual(measured_plan_command(Path('run'),k)[-2:],['--pick-yaw-index',str(k)])
    def test_invalid_candidate(self):
        for k in (-1,4,True,2.0,'2'):
            with self.assertRaises(ValueError): yaw_candidates(k)
    def test_selected_index_guard(self):
        self.assertEqual(verify_selected_yaw(2,2),2)
        self.assertEqual(verify_selected_yaw(None,0),0)
        for requested,selected in ((2,0),(None,4),(2,None),(2,True)):
            with self.assertRaises(RuntimeError): verify_selected_yaw(requested,selected)
