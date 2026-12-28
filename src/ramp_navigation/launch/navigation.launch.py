# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""EKF + map server + AMCL + Nav2 servers for one scenario.

    ros2 launch ramp_navigation navigation.launch.py scenario:=demo_clutter

Frames: robot_localization's EKF publishes odom -> base_footprint (wheel odometry + IMU),
AMCL publishes map -> odom.  AMCL is initialised at the scenario start pose (the robot is
spawned there in Gazebo).
Velocity chain: controller/behaviour servers -> cmd_vel_nav -> velocity_smoother ->
/ramp/cmd_vel_request -> safety monitor (ramp_supervisor) -> /diff_drive_controller/cmd_vel
(TwistStamped).  Without the safety monitor, set cmd_vel_out:=/diff_drive_controller/cmd_vel.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    params = LaunchConfiguration("params_file").perform(context)
    nav_share = get_package_share_directory("ramp_navigation")
    map_yaml = os.path.join(nav_share, "maps", f"{scenario}.yaml")
    with open(os.path.join(get_package_share_directory("ramp_gazebo"), "scenarios",
                           f"{scenario}.yaml")) as f:
        start = yaml.safe_load(f)["start"]

    cmd_vel_out = LaunchConfiguration("cmd_vel_out").perform(context)
    common = {"use_sim_time": True}
    vel_remap = [("cmd_vel", "cmd_vel_nav")]
    nodes = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ramp_state_estimation"), "launch",
            "state_estimation.launch.py"))),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[params, common, {"yaml_filename": map_yaml}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
             parameters=[params, common, {
                 "set_initial_pose": True,
                 "initial_pose.x": float(start["x"]),
                 "initial_pose.y": float(start["y"]),
                 "initial_pose.yaw": float(start["yaw"])}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[common, {"autostart": True, "node_names": ["map_server", "amcl"]}]),

        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[params, common], remappings=vel_remap),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             output="screen", parameters=[params, common]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             output="screen", parameters=[params, common], remappings=vel_remap),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             output="screen", parameters=[params, common]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother",
             name="velocity_smoother", output="screen", parameters=[params, common],
             remappings=[("cmd_vel", "cmd_vel_nav"),
                         ("cmd_vel_smoothed", cmd_vel_out)]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[common, {"autostart": True, "node_names": [
                 "controller_server", "planner_server", "behavior_server",
                 "bt_navigator", "velocity_smoother"]}]),
    ]
    return nodes


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("ramp_navigation"), "config", "nav2_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="demo_clutter"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("cmd_vel_out", default_value="/ramp/cmd_vel_request",
                              description="where the smoothed Nav2 command goes"),
        OpaqueFunction(function=_setup),
    ])
