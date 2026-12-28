# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""EKF (odom -> base_footprint) + localisation-health monitor.

    ros2 launch ramp_state_estimation state_estimation.launch.py

Included by ramp_navigation/navigation.launch.py.  Run it on its own next to
ramp_gazebo/sim.launch.py when you only want to drive with teleop (the diff-drive controller
does not publish odom -> base_footprint itself).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("ramp_state_estimation"), "config", "ekf.yaml")
    return LaunchDescription([
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             output="screen", parameters=[cfg],
             remappings=[("odometry/filtered", "/odometry/filtered")]),
        Node(package="ramp_state_estimation", executable="localization_health_node",
             name="localization_health", output="screen", parameters=[cfg]),
    ])
