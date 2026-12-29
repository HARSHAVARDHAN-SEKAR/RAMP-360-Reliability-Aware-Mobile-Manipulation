# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Navigation and perception only: no emulated-grasp supervisor or second simulator."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    scenario=str(Path(share('ramp_gazebo'))/'scenarios/demo_open.yaml')
    core=str(Path(share('ramp_core'))/'config/ramp_core.yaml')
    detector=str(Path(share('ramp_perception'))/'config/box_detector.yaml')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share('ramp_navigation'))/'launch/navigation.launch.py')),
            launch_arguments={'scenario':'demo_open'}.items()),
        Node(package='ramp_planner',executable='base_placement_node',name='base_placement',output='screen',
             parameters=[{'scenario_file':scenario,'default_method':'robust','seed':1,'core_config':core,'use_sim_time':True}]),
        Node(package='ramp_perception',executable='box_detector_node',name='box_detector',output='screen',
             parameters=[detector,{'target_frame':'base_footprint','use_sim_time':True}]),
        Node(package='ramp_supervisor',executable='safety_monitor_node',name='safety_monitor',output='screen',
             parameters=[{'use_sim_time':True,'enforcing':True,'base_dynamic_guard':True}]),
    ])
