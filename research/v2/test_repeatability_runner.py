# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import copy
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
import repeat_stationary_transfer as repeat


def passing_report():
    return {
        'outcome':repeat.PASS,'simulation_only':True,'attachment_used':False,
        'requested_yaw_index':1,'selected_yaw_index':1,
        'selected_pregrasp_strategy':'reference_joint',
        'transport_time_scale':8,'lower_time_scale':16,
        'support_touchdown_requested':True,'support_initial_contact_verified':True,
        'reference_pregrasp_run':'/some/results/pick_transfer_07',
        'loaded_center_control':{'enabled':True,'profile':'low-bandwidth','kp_n_m':40.,
                                'kd_ns_m':3.,'differential_cap_n':.5,'nominal_closing_n':3.},
        'stages':{k:{'passed':True,**({'touchdown_verified':True} if k=='lower' else {})}
                  for k in ('open','measured_plan','pregrasp','descent','contact_close','contact_hold',
                            'lift_plan','lift','lift_hold','transport','lower','release','placement_hold')},
        'lift_evaluation':{'passed':True,'min_object_rise_m':.118},
        'placement_evaluation':{'passed':True,'max_horizontal_error_m':.0058,
                                'support_contact_fraction':1.}
    }


class RepeatabilityTests(unittest.TestCase):
    def test_isolated_environments_and_frozen_commands(self):
        env={'ROS_DOMAIN_ID':'9','GZ_PARTITION':'previous','OTHER':'preserved'}
        isolated=[repeat.trial_environment(n,env) for n in range(10,15)]
        self.assertEqual([x['ROS_DOMAIN_ID'] for x in isolated],[str(n) for n in range(103,108)])
        self.assertEqual(len({x['GZ_PARTITION'] for x in isolated}),5)
        self.assertEqual(env['ROS_DOMAIN_ID'],'9')
        self.assertTrue(all(x['OTHER']=='preserved' for x in isolated))
        cmds=repeat.experiment_commands(Path('/run'),Path('/ref/pick_transfer_07'))
        self.assertEqual(cmds['prepare'][2:],['--out','/run','--x','3.662','--y','4.788','--yaw-deg','120','--support-touchdown'])
        self.assertIn('gui:=true',cmds['gazebo'])
        self.assertEqual(cmds['approach'][2:],['--run','/run','--execute-simulation','--lift-simulation',
                    '--transfer-simulation','--transport-time-scale','8','--lower-time-scale','16',
                    '--center-control','--center-profile','low-bandwidth','--pick-yaw-index','1',
                    '--reference-pregrasp-run','/ref/pick_transfer_07','--support-touchdown'])

    def test_pass_requires_exact_protocol(self):
        report=passing_report()
        self.assertEqual(repeat.classify_report(report,0),('passed',None))
        for key,value in [('attachment_used',True),('selected_yaw_index',0),('lower_time_scale',4),
                          ('reference_pregrasp_run','/ref/wrong'),('simulation_only',False),
                          ('selected_pregrasp_strategy','pose'),('support_initial_contact_verified',False)]:
            mod=copy.deepcopy(report); mod[key]=value
            self.assertEqual(repeat.classify_report(mod,0)[0],'infrastructure_error',key)
        for key in ('transport','release','lower'):
            mod=copy.deepcopy(report); mod['stages'][key]['passed']=False
            self.assertEqual(repeat.classify_report(mod,0)[0],'infrastructure_error',key)
        mod=copy.deepcopy(report); mod['loaded_center_control']['kp_n_m']=150.
        self.assertEqual(repeat.classify_report(mod,0)[0],'infrastructure_error')
        self.assertEqual(repeat.classify_report(report,2)[0],'infrastructure_error')

    def test_non_pass_missing_and_corrupt_reports(self):
        self.assertEqual(repeat.classify_report({'outcome':'invalid_run','reason':'guard'},2),
                         ('trial_failed','guard'))
        self.assertEqual(repeat.classify_report({'outcome':'invalid_run'},0)[0],'infrastructure_error')
        self.assertEqual(repeat.classify_report(None,2)[0],'infrastructure_error')
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); self.assertIsNone(repeat.read_report(root))
            for content in ('not JSON','[]','null'):
                (root/'approach_report.json').write_text(content)
                self.assertIsNone(repeat.read_report(root))

    def test_summary_preserves_all_outcomes_and_missing_trials(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            records=[{'run_number':10,'classification':'passed','cleanup_ok':True},
                     {'run_number':11,'classification':'trial_failed','cleanup_ok':True},
                     {'run_number':12,'classification':'infrastructure_error','cleanup_ok':False}]
            summary=repeat.summarize(root,[10,11,12,13,14],records)
            self.assertEqual(summary['not_attempted'],[13,14])
            self.assertEqual(summary['counts'],{'passed':1,'trial_failed':1,'infrastructure_error':1,'interrupted':0})
            self.assertAlmostEqual(summary['pass_fraction_of_planned'],.2)
            self.assertAlmostEqual(summary['pass_fraction_of_attempted'],1/3)
            self.assertFalse(summary['all_planned_passed'])
            self.assertFalse(summary['all_cleanup_ok'])
            self.assertEqual(json.loads((root/'summary.json').read_text()),summary)
            with (root/'summary.csv').open() as f:
                self.assertEqual(len(list(csv.DictReader(f))),3)

    def test_wait_detects_dependency_exit(self):
        proc=Mock(); proc.poll.return_value=None
        dependency=Mock(); dependency.poll.return_value=1
        with self.assertRaisesRegex(RuntimeError,'Gazebo'):
            repeat.wait_process(proc,10,(('Gazebo',dependency),))
        with self.assertRaises(TimeoutError): repeat.wait_process(proc,0)

    def test_process_group_cleanup(self):
        with tempfile.TemporaryDirectory() as d:
            proc=repeat.start_process([sys.executable,'-c','import time; time.sleep(20)'],
                                      Path(d)/'child.log',repeat.trial_environment(10))
            try:
                self.assertTrue(repeat.stop_group(proc,grace_s=2.))
                self.assertIsNotNone(proc.poll())
            finally:
                repeat.stop_group(proc,grace_s=.1)

    def test_launch_order_and_cleanup_mocked(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); batch=root/'batch'; batch.mkdir()
            run=root/'pick_transfer_10'
            paths=[]; procs=[]
            def fake_start(command,path,env):
                paths.append(path.name)
                proc=Mock(); procs.append(proc)
                if path.name.startswith('prepare_'):
                    run.mkdir()
                if path.name=='execution.log':
                    (run/'approach_report.json').write_text(json.dumps(passing_report()))
                return proc
            args=Mock(startup_timeout=180.,trial_timeout=900.)
            with patch.object(repeat,'start_process',side_effect=fake_start), \
                 patch.object(repeat,'wait_process',return_value=0), \
                 patch.object(repeat,'stop_group',return_value=True) as stop:
                record,interrupted=repeat.run_trial(10,root,root/'pick_transfer_07',batch,args)
            self.assertEqual(paths,['prepare_10.log','launch.log','gazebo_readiness.log',
                                    'moveit.log','readiness.log','execution.log'])
            self.assertEqual([c.args[0] for c in stop.call_args_list],list(reversed(procs)))
            self.assertEqual(record['classification'],'passed')
            self.assertFalse(interrupted)
            self.assertTrue((run/'repeatability_result.json').is_file())

    def test_gazebo_readiness_failure_does_not_start_moveit(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); batch=root/'batch'; batch.mkdir()
            run=root/'pick_transfer_10'; paths=[]
            def fake_start(command,path,env):
                paths.append(path.name)
                if path.name.startswith('prepare_'): run.mkdir()
                return Mock()
            args=Mock(startup_timeout=180.,trial_timeout=900.)
            with patch.object(repeat,'start_process',side_effect=fake_start), \
                 patch.object(repeat,'wait_process',side_effect=[0,2]), \
                 patch.object(repeat,'stop_group',return_value=True):
                record,interrupted=repeat.run_trial(10,root,root/'pick_transfer_07',batch,args)
            self.assertEqual(paths,['prepare_10.log','launch.log','gazebo_readiness.log'])
            self.assertEqual(record['classification'],'infrastructure_error')
            self.assertTrue(record['cleanup_ok'])
            self.assertFalse(interrupted)

    def test_guard_does_not_execute_without_simulation_opt_in(self):
        with patch.object(sys,'argv',['runner']):
            with self.assertRaises(SystemExit) as exc: repeat.main()
        self.assertEqual(exc.exception.code,2)

    def test_guard_preserves_existing_trial(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            ref=root/'pick_transfer_07'
            for item in ('approach_report.json','manifest.json','robot.urdf',
                         'measured_plan/pick_plan_report.json','measured_plan/pregrasp_plan_1.json'):
                p=ref/item; p.parent.mkdir(parents=True,exist_ok=True); p.touch()
            baseline=root/'pick_transfer_09'; baseline.mkdir()
            (baseline/'approach_report.json').write_text(json.dumps(passing_report()))
            (root/'pick_transfer_10').mkdir()
            with patch.object(sys,'argv',['runner','--execute-simulation','--root',d]):
                with self.assertRaises(SystemExit) as exc: repeat.main()
            self.assertEqual(exc.exception.code,2)
            self.assertFalse((root/'repeatability_10_14').exists())


if __name__=='__main__': unittest.main()
