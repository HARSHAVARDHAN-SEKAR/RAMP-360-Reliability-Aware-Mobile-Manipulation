# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Measure Nav2 arrival error in Gazebo (feeds the robust planner's noise model).

    ros2 launch ramp_bringup goal_error_study.launch.py scenario:=demo_open n_goals:=40
    python3 scripts/fit_exec_noise.py ~/ramp_results/goal_error_demo_open.csv
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    scenario = arg("scenario")
    gui = arg("gui").lower() == "true"
    out = arg("results_csv") or os.path.expanduser(f"~/ramp_results/goal_error_{scenario}.csv")
    sc_file = os.path.join(get_package_share_directory("ramp_gazebo"), "scenarios", f"{scenario}.yaml")
    include = lambda pkg, f, **kw: IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", f)),
        launch_arguments={k: str(v) for k, v in kw.items()}.items())
    study = Node(
        package="ramp_task", executable="goal_error_study.py", name="goal_error_study",
        output="screen",
        parameters=[{"use_sim_time": True, "scenario_file": sc_file,
                     "n_goals": int(arg("n_goals")), "seed": int(arg("seed")), "results_csv": out}])
    # Same velocity chain as the missions: Nav2 -> safety monitor -> wheels (the arm stays
    # stowed, so the monitor passes every command through).
    monitor = Node(package="ramp_supervisor", executable="safety_monitor_node", name="safety_monitor",
                   output="screen", parameters=[{"use_sim_time": True, "enforcing": True}])
    return [
        include("ramp_gazebo", "sim.launch.py", scenario=scenario, gui=str(gui).lower()),
        include("ramp_navigation", "navigation.launch.py", scenario=scenario),
        monitor,
        TimerAction(period=10.0, actions=[study]),
        RegisterEventHandler(OnProcessExit(
            target_action=study, on_exit=[EmitEvent(event=Shutdown(reason="study finished"))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="demo_open"),
        DeclareLaunchArgument("n_goals", default_value="30"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("results_csv", default_value=""),
        OpaqueFunction(function=_setup),
    ])
