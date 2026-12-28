# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""MoveIt move_group for RAMP-360.

    ros2 launch ramp_moveit_config move_group.launch.py            # with Gazebo (default)
    ros2 launch ramp_moveit_config move_group.launch.py sim:=false # standalone demo, mock hardware
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _common():
    path = os.path.join(get_package_share_directory("ramp_moveit_config"), "launch", "moveit_common.py")
    spec = importlib.util.spec_from_file_location("moveit_common", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _setup(context):
    sim = LaunchConfiguration("sim").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    cfg = _common().build_moveit_config(sim=sim)
    nodes = [
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[cfg.to_dict(), {"use_sim_time": sim}],
        )
    ]
    if not sim:
        # Standalone demo: mock hardware, our own controller manager and state publisher.
        ctrl = os.path.join(get_package_share_directory("ramp_control"), "config", "controllers.yaml")
        nodes += [
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 parameters=[cfg.robot_description]),
            Node(package="controller_manager", executable="ros2_control_node",
                 parameters=[ctrl, {"use_sim_time": False}], output="screen",
                 remappings=[("~/robot_description", "/robot_description")]),
        ] + [
            Node(package="controller_manager", executable="spawner", arguments=[c])
            for c in ("joint_state_broadcaster", "arm_controller", "gripper_controller")
        ]
    if use_rviz:
        rviz = os.path.join(get_package_share_directory("ramp_moveit_config"), "config", "moveit.rviz")
        nodes.append(Node(
            package="rviz2", executable="rviz2", arguments=["-d", rviz],
            parameters=[cfg.robot_description, cfg.robot_description_semantic,
                        cfg.robot_description_kinematics, cfg.planning_pipelines,
                        cfg.joint_limits, {"use_sim_time": sim}],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
