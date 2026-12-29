# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from support_touchdown import TouchdownConfirmation,TouchdownSettle,CONFIRM_DURATION_S
from feedback_sync import StartupFeedbackGate,FeedbackStampSkew,recover_open_feedback,check_feedback_stamps
import repeat_stationary_transfer as repeat
from test_repeatability_runner import passing_report


class ConfirmedTouchdownTests(unittest.TestCase):
    def test_one_burst_does_not_confirm_by_age_alone(self):
        g=TouchdownConfirmation()
        # As in failed runs 12 and 14: a short burst, then no new messages.
        self.assertFalse(g.update(1.,True,1.,100))
        self.assertFalse(g.update(1.02,True,1.02,110))
        for t in (1.04,1.06,1.08,1.10,1.12,2.0,6.0):
            self.assertFalse(g.update(t,t<=1.12,1.02,110))
        self.assertIsNone(g.report()['confirmed_sim_s'])
        self.assertAlmostEqual(g.report()['max_observed_contact_span_s'],.02)

    def test_sustained_new_hits_confirm(self):
        g=TouchdownConfirmation()
        for i in range(10):
            t=1.+i*.01
            self.assertFalse(g.update(t,True,t,10+i))
        self.assertTrue(g.update(1.10,True,1.10,20))
        self.assertAlmostEqual(g.report()['confirmed_sim_s'],1.10)
        self.assertGreaterEqual(g.report()['max_observed_contact_span_s']+1e-12,CONFIRM_DURATION_S)

    def test_break_requires_new_contiguous_episode(self):
        g=TouchdownConfirmation()
        for i in range(5): self.assertFalse(g.update(i*.01,True,i*.01,i+1))
        self.assertFalse(g.update(.12,False,.04,5))
        for i in range(10):
            t=.2+i*.01
            self.assertFalse(g.update(t,True,t,6+i))
        self.assertTrue(g.update(.3,True,.3,16))
        self.assertEqual(g.report()['episodes'],2)

    def test_hit_counter_reset_and_invalid_times_do_not_confirm(self):
        g=TouchdownConfirmation()
        self.assertFalse(g.update(1.,True,1.,10))
        self.assertFalse(g.update(1.02,True,1.02,1))
        self.assertFalse(g.update(1.04,True,math.nan,2))
        self.assertFalse(g.update(1.06,True,1.08,3))
        self.assertIsNone(g.report()['confirmed_sim_s'])

    def test_post_stop_gate_is_independent(self):
        g=TouchdownConfirmation()
        for i in range(11): g.update(i*.01,True,i*.01,i+1)
        self.assertIsNotNone(g.confirmed_sim_s)
        settle=TouchdownSettle()
        q=[0.]*6
        self.assertFalse(settle.update(.2,False,11,q,q))
        self.assertFalse(settle.update(.3,True,13,q,[.02]*6))
        self.assertFalse(settle.update(.4,True,15,q,q))
        self.assertTrue(settle.update(.51,True,17,q,q))

    def test_startup_needs_sustained_progress_not_repeated_sample(self):
        g=StartupFeedbackGate()
        self.assertFalse(g.update(4.,4.,4.,10.))
        self.assertFalse(g.update(4.,4.,4.,11.))
        self.assertFalse(g.update(4.4,4.4,4.4,11.4))
        self.assertTrue(g.update(4.51,4.5,4.5,11.51))

    def test_startup_skew_resets_stability(self):
        g=StartupFeedbackGate()
        self.assertFalse(g.update(4.,4.,4.,10.))
        self.assertFalse(g.update(4.49,4.48,4.48,10.49))
        # Actual run 13 mismatch.
        self.assertFalse(g.update(4.65,4.53,4.52,10.65))
        self.assertEqual(g.resets,1)
        self.assertFalse(g.update(4.7,4.69,4.68,10.7))
        self.assertFalse(g.update(5.,4.99,4.98,11.))
        self.assertTrue(g.update(5.21,5.2,5.2,11.21))

    def test_initial_uncommanded_retry_only_extends_wait_not_stamp_limits(self):
        def replay(initial):
            clock=[4.65]; wall=[10.]; stamps=[4.53,4.52]
            first=FeedbackStampSkew({})
            def spin():
                wall[0]+=.01; clock[0]+=.004
                if wall[0]>=10.19: stamps[:]=[clock[0]-.01,clock[0]-.02]
            return recover_open_feedback(first,lambda:check_feedback_stamps(clock[0],*stamps),
                                         spin,lambda:clock[0],lambda:wall[0],
                                         initial_uncommanded=initial)
        with self.assertRaises(FeedbackStampSkew): replay(False)
        snapshot,calls=replay(True)
        self.assertTrue(snapshot['joint_within_limit'])
        self.assertGreater(calls,10)

    def test_separate_intervention_cohort(self):
        self.assertFalse(repeat.corrected_protocol(14))
        self.assertTrue(repeat.corrected_protocol(15))
        self.assertNotIn('confirmed_touchdown',repeat.configuration(10))
        cfg=repeat.configuration(15)
        self.assertTrue(cfg['confirmed_touchdown'])
        self.assertTrue(cfg['stable_startup'])
        cmd=repeat.experiment_commands(Path('/run'),Path('/ref'),True)['approach']
        self.assertEqual(cmd[-2:],['--confirmed-touchdown','--stable-startup'])
        self.assertEqual(repeat.trial_environment(19,{})['ROS_DOMAIN_ID'],'112')

    def test_corrected_pass_requires_policy_and_provenance(self):
        r=passing_report()
        self.assertEqual(repeat.classify_report(r,0,True)[0],'infrastructure_error')
        r['startup_sync']={'passed':True}
        r['touchdown_policy']='confirmed_contact'
        r['stages']['lower']['completion_mode']='contact_terminated'
        self.assertEqual(repeat.classify_report(r,0,True)[0],'infrastructure_error')
        r['stages']['lower']['touchdown_confirmation']={'confirmed_sim_s':100.,
                                                       'max_observed_contact_span_s':.1}
        self.assertEqual(repeat.classify_report(r,0,True)[0],'passed')
        self.assertEqual(repeat.classify_report(r,0)[0],'infrastructure_error')
        r['stages']['lower']['completion_mode']='trajectory_endpoint'
        r['stages']['lower'].pop('touchdown_confirmation')
        self.assertEqual(repeat.classify_report(r,0,True)[0],'passed')
        r['stages']['lower']['touchdown_verified']=False
        self.assertEqual(repeat.classify_report(r,0,True)[0],'infrastructure_error')


if __name__=='__main__': unittest.main()
