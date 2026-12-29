# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Tests of the opt-in simulated stationary load transfer; no ROS required."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from support_load_seating import (LoadSeating, config, fresh_load, supporting_stop,
                                  seat_efforts, MIN_SEAT_N)
from grasp_engagement import PROFILE
import repeat_stationary_transfer as repeat
from test_repeatability_runner import passing_report


WEIGHT=1.96


class LoadSeatingTests(unittest.TestCase):
    def test_run20_compression_is_stop_not_support(self):
        # The downward run20 reaction was ~7.032 N, then zero at rest.
        self.assertTrue(supporting_stop(139.09,139.09,7.032,WEIGHT))
        self.assertFalse(supporting_stop(139.29,139.29,0.,WEIGHT))
        seat=LoadSeating(139.29,WEIGHT)
        self.assertAlmostEqual(seat.update(139.31,139.31,0.),2.985)
        self.assertFalse(seat.verified)
        with self.assertRaisesRegex(RuntimeError,'Excessive stationary'):
            seat.update(139.33,139.33,7.032)

    def test_freshness_and_stop_requires_positive(self):
        self.assertTrue(fresh_load(2.,1.98,WEIGHT))
        for stamp,z in ((1.9,WEIGHT),(2.01,WEIGHT),(2.,math.nan),(None,None)):
            self.assertFalse(fresh_load(2.,stamp,z))
            self.assertFalse(supporting_stop(2.,stamp,z,WEIGHT))
        self.assertFalse(supporting_stop(2.,2.,.19*WEIGHT,WEIGHT))
        self.assertTrue(supporting_stop(2.,2.,.2*WEIGHT,WEIGHT))

    def test_ramp_and_freeze_at_stable_load(self):
        seat=LoadSeating(0.,WEIGHT)
        for i in range(1,51):
            seat.update(i*.02,None,None)
        self.assertAlmostEqual(seat.mean,2.25)
        for i in range(51,62):
            seat.update(i*.02,i*.02,WEIGHT)
        self.assertTrue(seat.verified)
        self.assertAlmostEqual(seat.mean,2.25)
        self.assertGreaterEqual(seat.report()['stable_load_span_sim_s'],.20-1e-12)

    def test_repeated_stale_and_interrupted_load_never_confirm(self):
        seat=LoadSeating(0.,WEIGHT)
        for i in range(1,14):
            seat.update(i*.02,.02,WEIGHT)
        self.assertFalse(seat.verified)
        for i in range(14,32):
            t=i*.02
            seat.update(t,t,WEIGHT if i%4 else 0.)
        self.assertFalse(seat.verified)

    def test_gap_resets_confirmation_even_if_both_values_in_band(self):
        seat=LoadSeating(0.,WEIGHT)
        seat.update(.02,.02,WEIGHT)
        seat.update(.04,.04,WEIGHT)
        seat.update(.10,.10,WEIGHT)
        self.assertEqual(seat.report()['stable_load_observations'],1)
        self.assertFalse(seat.verified)

    def test_no_open_effort_and_caps(self):
        for mean in (MIN_SEAT_N,1.5,3.):
            for requested in (-100.,0.,100.):
                effort,correction=seat_efforts(mean,requested)
                self.assertAlmostEqual(sum(effort)/2,-mean)
                self.assertLessEqual(max(map(abs,effort)),3.5)
                self.assertTrue(all(x<=-.2 for x in effort))
                self.assertLessEqual(abs(correction),.5)
        for mean in (0.,.79,3.1,math.nan):
            with self.assertRaises(ValueError): seat_efforts(mean,0.)

    def test_ramp_bounded_and_timeout(self):
        seat=LoadSeating(0.,WEIGHT)
        for i in range(1,226):
            self.assertGreaterEqual(seat.update(i*.02,None,None),MIN_SEAT_N)
        self.assertAlmostEqual(seat.mean,MIN_SEAT_N)
        with self.assertRaisesRegex(RuntimeError,'did not establish'):
            seat.update(4.52,None,None)

    def test_above_band_does_not_reduce_squeeze(self):
        seat=LoadSeating(0.,WEIGHT)
        self.assertEqual(seat.update(.02,.02,1.8*WEIGHT),3.)
        self.assertFalse(seat.verified)

    def test_verified_load_loss_fails_closed(self):
        seat=LoadSeating(0.,WEIGHT)
        for i in range(1,12):
            seat.update(i*.02,i*.02,WEIGHT)
        self.assertTrue(seat.verified)
        with self.assertRaisesRegex(RuntimeError,'load lost'):
            seat.update(.24,.24,0.)

    def test_time_regressions_and_gaps_rejected(self):
        for t in (-.01,.11,math.nan):
            with self.assertRaisesRegex(RuntimeError,'interval'):
                LoadSeating(0.,WEIGHT).update(t,t,WEIGHT)


def force_report():
    r=passing_report()
    r.update(touchdown_policy='force_seating',startup_sync={'passed':True},
             grasp_profile=copy.deepcopy(PROFILE),support_wrench_diagnostics_requested=True,
             support_wrench_diagnostic={'diagnostic_only':False,'rest_consistent_with_nominal_weight':True},
             payload_tilt_evaluation={})
    r['stages']['lower'].update(completion_mode='contact_terminated',action_status=5,
                              touchdown_cancel_accepted=True,
                              force_stop_observation={'sim_s':5.,'source_stamp_s':4.99,'reported_z_n':1.})
    r['stages']['seat']={'passed':True}
    r['support_load_seating']={'configuration':config(),'rest_calibration_passed':True,
                              'verified':True,'stable_load_observations':11,
                              'stable_load_span_sim_s':.20,'weight_n':WEIGHT}
    return r


class ForceProtocolTests(unittest.TestCase):
    def test_isolated_cohort_and_command_flags(self):
        for n in range(10,30):
            self.assertEqual(repeat.force_protocol(n),n>=25)
            self.assertEqual(repeat.deep_protocol(n),n>=20)
            self.assertEqual(repeat.corrected_protocol(n),n>=15)
        self.assertEqual(repeat.configuration(25)['protocol'],'force_seating_v4')
        self.assertEqual(repeat.configuration(20)['protocol'],'deep_engagement_v3')
        args=Path('/run'),Path('/ref/pick_transfer_07')
        self.assertNotIn('--force-seating',repeat.experiment_commands(*args,True,True)['approach'])
        c=repeat.experiment_commands(*args,True,True,True)
        self.assertIn('--force-seating',c['approach'])
        self.assertIn('--support-wrench-diagnostics',c['approach'])
        self.assertIn('--deep-grasp',c['prepare'])
        with self.assertRaises(ValueError): repeat.experiment_commands(*args,True,False,True)

    def test_force_report_must_prove_load_transfer(self):
        r=force_report()
        self.assertEqual(repeat.classify_report(r,0,True,True,True),('passed',None))
        self.assertEqual(repeat.classify_report(r,0,True,True)[0],'infrastructure_error')
        for field,value in (('verified',False),('rest_calibration_passed',False),
                            ('stable_load_observations',2),('stable_load_span_sim_s',.1),
                            ('configuration',{}),('weight_n',math.nan)):
            bad=copy.deepcopy(r); bad['support_load_seating'][field]=value
            self.assertEqual(repeat.classify_report(bad,0,True,True,True)[0],'infrastructure_error',field)
        for key,value in (('reported_z_n',.01),('source_stamp_s',4.9)):
            bad=copy.deepcopy(r); bad['stages']['lower']['force_stop_observation'][key]=value
            self.assertEqual(repeat.classify_report(bad,0,True,True,True)[0],'infrastructure_error',key)
        bad=copy.deepcopy(r); bad['stages']['seat']['passed']=False
        self.assertEqual(repeat.classify_report(bad,0,True,True,True)[0],'infrastructure_error')
        bad=copy.deepcopy(r); bad['stages']['lower']['touchdown_cancel_accepted']=False
        self.assertEqual(repeat.classify_report(bad,0,True,True,True)[0],'infrastructure_error')


if __name__=='__main__': unittest.main()
