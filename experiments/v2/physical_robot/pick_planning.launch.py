# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Planning-only MoveIt server using the actual effort-gripper description."""
import importlib.util
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    run=Path(LaunchConfiguration('run_dir').perform(context)).resolve()
    if json.loads((run/'manifest.json').read_text())['mode']!='stationary_pick_plan_only':
        raise ValueError('Use prepare_pick.py first')
    path=Path(share('ramp_moveit_config'))/'launch/moveit_common.py'
    spec=importlib.util.spec_from_file_location('ramp_moveit_common',path)
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    cfg=mod.build_moveit_config(sim=True).to_dict()
    cfg['robot_description']=ParameterValue((run/'robot.urdf').read_text(),value_type=str)
    ctl=cfg['moveit_simple_controller_manager']; ctl['controller_names']=['arm_controller']; ctl.pop('gripper_controller',None)
    cfg['allow_trajectory_execution']=False
    cfg['moveit_manage_controllers']=False
    cfg['use_sim_time']=True
    return [Node(package='moveit_ros_move_group',executable='move_group',output='screen',parameters=[cfg])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('run_dir'),OpaqueFunction(function=setup)])
