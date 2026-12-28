# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Base-placement service on its own (no simulator needed).

    ros2 launch ramp_planner planner.launch.py scenario:=demo_clutter
    ros2 service call /ramp/select_base_pose ramp_interfaces/srv/SelectBasePose "{...}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    sc_file = os.path.join(get_package_share_directory("ramp_gazebo"), "scenarios",
                           f"{scenario}.yaml")
    return [Node(
        package="ramp_planner", executable="base_placement_node", name="base_placement",
        output="screen",
        parameters=[{"scenario_file": sc_file,
                     "default_method": LaunchConfiguration("method").perform(context),
                     "use_sim_time": LaunchConfiguration("use_sim_time").perform(context) == "true"}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="demo_clutter"),
        DeclareLaunchArgument("method", default_value="robust"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
