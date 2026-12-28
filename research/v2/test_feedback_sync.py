# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from feedback_sync import FeedbackStampSkew,check_feedback_stamps,recover_open_feedback


class FeedbackSyncTests(unittest.TestCase):
    def test_existing_tolerances(self):
        for j,b in ((-.049,-.199),(.099,.199),(0.,0.)):
            self.assertTrue(check_feedback_stamps(1.,1.-j,1.-b)['joint_within_limit'])
        for j,b in ((-.051,0.),(.101,0.),(0.,-.201),(0.,.201)):
            with self.assertRaises(FeedbackStampSkew) as ctx:
                check_feedback_stamps(1.,1.-j,1.-b)
            self.assertAlmostEqual(ctx.exception.snapshot['joint_age_sim_s'],j)
            self.assertAlmostEqual(ctx.exception.snapshot['base_age_sim_s'],b)

    def test_nonfinite_rejected_json_safe(self):
        for x in (math.nan, math.inf, -math.inf):
            with self.assertRaises(FeedbackStampSkew) as ctx:
                check_feedback_stamps(1.,1.,x)
            self.assertIsNone(ctx.exception.snapshot['base_stamp_s'])

    def test_recover_after_fresh_callback(self):
        stamps=[1.,.8,1.]
        first=FeedbackStampSkew({'example':True})
        wall=[10.]
        def spin():
            wall[0]+=.001
            stamps[0]+=.001
            stamps[1]+= .06
        def feedback():
            return check_feedback_stamps(*stamps)
        out,n=recover_open_feedback(first,feedback,spin,lambda:stamps[0],lambda:wall[0])
        self.assertEqual(n,2)
        self.assertTrue(out['joint_within_limit'])

    def test_reject_if_wall_or_sim_budget_exceeded(self):
        first=FeedbackStampSkew({})
        for wall_delta,sim_delta in ((.11,.001),(.001,.051)):
            wall=[10.]; sim=[1.]
            def spin(): wall[0]+=wall_delta; sim[0]+=sim_delta
            with self.assertRaises(FeedbackStampSkew):
                recover_open_feedback(first,lambda:'fresh',spin,lambda:sim[0],lambda:wall[0])

    def test_callback_budget_stops_even_with_static_clock(self):
        first=FeedbackStampSkew({}); count=[0]
        def spin(): count[0]+=1
        def feedback(): raise first
        with self.assertRaises(FeedbackStampSkew):
            recover_open_feedback(first,feedback,spin,lambda:1.,lambda:10.)
        self.assertEqual(count[0],64)

    def test_non_timestamp_fault_propagates_immediately(self):
        first=FeedbackStampSkew({}); calls=[0]
        def spin(): calls[0]+=1
        def feedback(): raise RuntimeError('Finger exceeds physical travel bounds')
        with self.assertRaisesRegex(RuntimeError,'physical travel'):
            recover_open_feedback(first,feedback,spin,lambda:1.,lambda:10.)
        self.assertEqual(calls[0],1)


if __name__=='__main__': unittest.main()
