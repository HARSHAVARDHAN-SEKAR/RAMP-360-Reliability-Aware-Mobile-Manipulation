# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Complete pick-and-place mission in Gazebo.

Simulation + EKF/AMCL/Nav2 + MoveIt + base placement + box detector + safety monitor +
BehaviorTree supervisor.

    ros2 launch ramp_bringup full_task.launch.py scenario:=demo_clutter method:=robust
    ros2 launch ramp_bringup full_task.launch.py method:=robust recovery:=recover fault:=stale_prior
    ros2 launch ramp_bringup full_task.launch.py gui:=false rviz:=false      # headless trial

recovery  none | refuse | recover   (see ramp_supervisor/include/ramp_supervisor/mission.hpp)
fault     none | stale_prior | kidnap | intruder   (test harness, see docs/experiments.md)
safety    auto (= enforcing unless recovery:=none) | true | false

The supervisor appends one row to results_csv (and every Nav2 arrival to arrivals_csv) and,
with shutdown_after:=true (default when gui:=false), ends the whole launch so trials can be
scripted (scripts/run_gazebo_trials.sh).
"""
import importlib.util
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


def _moveit_config():
    path = os.path.join(get_package_share_directory("ramp_moveit_config"), "launch", "moveit_common.py")
    spec = importlib.util.spec_from_file_location("moveit_common", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.build_moveit_config(sim=True)


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    scenario, method, seed = arg("scenario"), arg("method"), int(arg("seed"))
    recovery, fault = arg("recovery"), arg("fault")
    gui = arg("gui").lower() == "true"
    rviz = arg("rviz").lower() == "true"
    run_mission = arg("run_mission").lower() == "true"
    shutdown_after = arg("shutdown_after").lower()
    shutdown_after = (not gui) if shutdown_after == "auto" else shutdown_after == "true"
    safety = arg("safety").lower()
    enforcing = (recovery != "none") if safety == "auto" else safety == "true"
    results_csv = arg("results_csv") or os.path.expanduser("~/ramp_results/missions.csv")
    arrivals_csv = arg("arrivals_csv") or os.path.join(os.path.dirname(results_csv), "arrivals.csv")
    core_config = arg("core_config") or os.path.join(
        get_package_share_directory("ramp_core"), "config", "ramp_core.yaml")

    sc_file = os.path.join(get_package_share_directory("ramp_gazebo"), "scenarios", f"{scenario}.yaml")
    detector_cfg = os.path.join(get_package_share_directory("ramp_perception"), "config", "box_detector.yaml")
    moveit = _moveit_config()
    include = lambda pkg, f, **kw: IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", f)),
        launch_arguments={k: str(v) for k, v in kw.items()}.items())

    actions = [
        include("ramp_gazebo", "sim.launch.py", scenario=scenario, gui=str(gui).lower(),
                pedestrian=arg("pedestrian"), pedestrian_mesh=arg("pedestrian_mesh"),
                pedestrian_delay_s=arg("pedestrian_delay_s")),
        include("ramp_navigation", "navigation.launch.py", scenario=scenario),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit.to_dict(), {"use_sim_time": True}]),
        Node(package="ramp_planner", executable="base_placement_node", name="base_placement",
             output="screen",
             parameters=[{"scenario_file": sc_file, "default_method": method, "seed": seed,
                          "core_config": core_config, "use_sim_time": True}]),
        Node(package="ramp_perception", executable="box_detector_node", name="box_detector",
             output="screen", parameters=[detector_cfg, {"use_sim_time": True}]),
        Node(package="ramp_supervisor", executable="safety_monitor_node", name="safety_monitor",
             output="screen", parameters=[{"use_sim_time": True, "enforcing": enforcing,
                          "base_dynamic_guard": arg("base_dynamic_guard").lower() == "true"}]),
    ]

    if rviz:
        actions.append(Node(
            package="rviz2", executable="rviz2", output="log",
            arguments=["-d", os.path.join(get_package_share_directory("ramp_bringup"), "rviz", "ramp.rviz")],
            parameters=[moveit.robot_description, moveit.robot_description_semantic,
                        moveit.robot_description_kinematics, {"use_sim_time": True}]))

    if run_mission:
        mission = Node(
            package="ramp_supervisor", executable="mission_supervisor_node", name="mission_supervisor",
            output="screen",
            parameters=[moveit.to_dict(), {
                "use_sim_time": True, "scenario_file": sc_file, "scenario_name": scenario,
                "method": method, "seed": seed, "recovery": recovery, "fault": fault,
                "place": arg("place").lower() == "true",
                "active_view": arg("active_view").lower() == "true",
                "view_retry_guard": arg("view_retry_guard").lower() == "true",
                "results_csv": results_csv, "arrivals_csv": arrivals_csv,
                "core_config": core_config, "bt_log_dir": arg("bt_log_dir")}])
        # Give Gazebo, the controllers and the Nav2 lifecycle a head start; the node also
        # waits for every server it needs.
        actions.append(TimerAction(period=float(arg("mission_delay")), actions=[mission]))
        if shutdown_after:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason="mission finished"))])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="demo_clutter"),
        DeclareLaunchArgument("method", default_value="robust",
                              description="sequential | reachability | robust"),
        DeclareLaunchArgument("recovery", default_value="recover",
                              description="none | refuse | recover"),
        DeclareLaunchArgument("fault", default_value="none",
                              description="none | stale_prior | kidnap | intruder"),
        DeclareLaunchArgument("safety", default_value="auto",
                              description="auto | true | false (safety monitor enforcing)"),
        DeclareLaunchArgument("place", default_value="true",
                              description="false: pick only"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("run_mission", default_value="true"),
        DeclareLaunchArgument("shutdown_after", default_value="auto",
                              description="true | false | auto (= not gui)"),
        DeclareLaunchArgument("mission_delay", default_value="15.0"),
        DeclareLaunchArgument("pedestrian", default_value="false",
                              description="animated, sensor-visible, non-contact actor in demo_open"),
        DeclareLaunchArgument("pedestrian_mesh", default_value="",
                              description="absolute path to the downloaded Gazebo walk.dae"),
        DeclareLaunchArgument("pedestrian_delay_s", default_value="22.0",
                              description="actor start delay in simulation seconds"),
        DeclareLaunchArgument("base_dynamic_guard", default_value="false",
                              description="experimental map-filtered LiDAR base velocity interlock"),
        DeclareLaunchArgument("active_view", default_value="false",
                              description="experimental recovery-only next-view scoring"),
        DeclareLaunchArgument("view_retry_guard", default_value="false",
                              description="bound active selections and suppress similar retries; requires active_view"),
        DeclareLaunchArgument("results_csv", default_value=""),
        DeclareLaunchArgument("arrivals_csv", default_value="",
                              description="default: arrivals.csv next to results_csv"),
        DeclareLaunchArgument("bt_log_dir", default_value="",
                              description="write a Groot2 .btlog of the mission here"),
        DeclareLaunchArgument("core_config", default_value="",
                              description="ramp_core YAML (robot, planner, noise); default: ramp_core's"),
        OpaqueFunction(function=_setup),
    ])
