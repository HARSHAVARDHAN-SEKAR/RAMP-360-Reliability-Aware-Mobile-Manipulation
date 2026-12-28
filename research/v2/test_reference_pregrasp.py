# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/physical_robot'))
from plan_measured_pick import (ARM, geometry_hash, pose_constraints_valid,
    pregrasp_attempts, read_reference_pregrasp)
from approach_contact import measured_plan_command


class ReferencePregraspTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.ref=self.root/'previous'; self.current=self.root/'current'
        self.ref.mkdir(); self.current.mkdir(); (self.ref/'measured_plan').mkdir()
        self.manifest=dict(scenario='demo',mode='stationary_pick_plan_only',
            start={'x':1.,'y':2.,'yaw':0.},geometry={'pregrasp':[.1,.2,.3]},
            collision_names={'left':'l','right':'r'},effort_limit_n=25.,
            joint_lower_m=-.006,joint_upper_m=.02)
        self.model='<robot name="ramp"><link name="base"/>'+''.join(
            f'<joint name="{n}"><limit lower="-6" upper="6"/></joint>' for n in ARM)
        for directory in (self.ref,self.current):
            (directory/'manifest.json').write_text(json.dumps(self.manifest))
            # The only difference is the generated Gazebo controller path.
            (directory/'robot.urdf').write_text(self.model+f'<gazebo><plugin><parameters>{directory}/controllers.yaml</parameters></plugin></gazebo></robot>')
        self.plan=self.ref/'measured_plan/pick_plan_report.json'
        self.plan.write_text(json.dumps({'outcome':'nominal_pick_path_planned','selected_yaw_index':1}))
        self.execution=self.ref/'approach_report.json'
        self.execution.write_text(json.dumps({'simulation_only':True,'selected_yaw_index':1,
            'outcome':'invalid_run','stages':{'pregrasp':{'passed':True},'descent':{'passed':True}}}))
        self.trajectory=self.ref/'measured_plan/pregrasp_plan_1.json'
        self.joint_goal=[-.4,-.3,-.2,.1,.2,.3]
        self.write_trajectory(ARM,self.joint_goal)

    def write_trajectory(self,names,positions):
        self.trajectory.write_text(json.dumps({'joint_trajectory':{
            'joint_names':names,'points':[{'positions':[0.]*6},{'positions':positions}]}}))

    def test_executed_reference_acceptance(self):
        result=read_reference_pregrasp(self.ref,self.current,1)
        self.assertEqual(list(result['joint_goal_rad']),ARM)
        self.assertEqual(list(result['joint_goal_rad'].values()),self.joint_goal)
        self.assertEqual(len(result['source_plan_sha256']),64)
        self.assertEqual(geometry_hash(self.ref/'robot.urdf'),geometry_hash(self.current/'robot.urdf'))

    def test_reordered_joint_names(self):
        self.write_trajectory(list(reversed(ARM)),list(reversed(self.joint_goal)))
        self.assertEqual(list(read_reference_pregrasp(self.ref,self.current,1)['joint_goal_rad'].values()),self.joint_goal)

    def test_wrong_yaw_rejected(self):
        with self.assertRaises(ValueError):
            read_reference_pregrasp(self.ref,self.current,2)

    def test_reference_not_executed_rejected(self):
        data=json.loads(self.execution.read_text())
        data['stages']['descent']['passed']=False
        self.execution.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            read_reference_pregrasp(self.ref,self.current,1)

    def test_manifest_difference_rejected(self):
        self.manifest['start']['x']=3.
        (self.current/'manifest.json').write_text(json.dumps(self.manifest))
        with self.assertRaises(ValueError):
            read_reference_pregrasp(self.ref,self.current,1)

    def test_robot_geometry_change_rejected(self):
        (self.current/'robot.urdf').write_text(self.model+'<link name="new_link"/></robot>')
        with self.assertRaises(ValueError):
            read_reference_pregrasp(self.ref,self.current,1)

    def test_duplicate_names_and_nonfinite_and_limits(self):
        for names,values in (([ARM[0]]*6,self.joint_goal),(ARM,[float('nan')]*6),(ARM,[7.]*6)):
            self.write_trajectory(names,values)
            with self.assertRaises(ValueError):
                read_reference_pregrasp(self.ref,self.current,1)

    def test_bounded_same_yaw_sequence(self):
        self.assertEqual(pregrasp_attempts(1,True),
                         ((1,'reference_joint',20.),(1,'reference_joint',20.),(1,'pose',20.)))
        self.assertEqual(pregrasp_attempts(1),((1,'pose',8.),))
        self.assertEqual(tuple(k for k,_,_ in pregrasp_attempts()),tuple(range(4)))
        with self.assertRaises(ValueError):
            pregrasp_attempts(None,True)

    def test_pose_constraints_fail_closed(self):
        for validity,flags,expected in ((True,[True,True],True),(True,[],False),
            (True,[True],False),(True,[True,False],False),(False,[True,True],False)):
            response=SimpleNamespace(valid=validity,constraint_result=[SimpleNamespace(result=v) for v in flags])
            self.assertEqual(pose_constraints_valid(response),expected)

    def test_child_command_forwards_reference(self):
        cmd=measured_plan_command(self.current/'measured_plan',1,self.ref)
        self.assertEqual(cmd[-4:],['--pick-yaw-index','1','--reference-pregrasp-run',str(self.ref.resolve())])
        self.assertNotIn('--reference-pregrasp-run',measured_plan_command(self.current/'measured_plan',1))
        with self.assertRaises(ValueError):
            measured_plan_command(self.current/'measured_plan',None,self.ref)
