# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Gazebo Harmonic + RAMP-360 robot + controllers + bridge.

    ros2 launch ramp_gazebo sim.launch.py scenario:=demo_clutter
    ros2 launch ramp_gazebo sim.launch.py scenario:=demo_clutter gui:=false   # headless

The robot is spawned at the scenario's start pose (read from
ramp_gazebo/scenarios/<scenario>.yaml), so map == Gazebo world frame.
"""
import os
import math
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _actor_world(world, mesh, delay):
    """Copy the world, adding a native animated actor without changing the map."""
    if not os.path.isabs(mesh) or not os.path.isfile(mesh):
        raise RuntimeError("pedestrian_mesh must be an existing absolute walk.dae path")
    if not math.isfinite(delay) or delay < 0:
        raise RuntimeError("pedestrian_delay_s must be finite and nonnegative")
    tree = ET.parse(world)
    scene = tree.getroot().find("world")
    if scene is None:
        raise RuntimeError("World element not found")
    actor = ET.SubElement(scene, "actor", name="ramp_walking_person")
    ET.SubElement(actor, "pose").text = "0 0 0 0 0 0"
    skin = ET.SubElement(actor, "skin")
    ET.SubElement(skin, "filename").text = mesh
    ET.SubElement(skin, "scale").text = "1.0"
    anim = ET.SubElement(actor, "animation", name="walk")
    ET.SubElement(anim, "filename").text = mesh
    ET.SubElement(anim, "interpolate_x").text = "true"
    script = ET.SubElement(actor, "script")
    ET.SubElement(script, "loop").text = "true"
    ET.SubElement(script, "delay_start").text = str(delay)
    ET.SubElement(script, "auto_start").text = "true"
    trajectory = ET.SubElement(script, "trajectory", id="0", type="walk", tension="1.0")
    # Continuous pedestrian route in the world frame.
    for t, x, yaw in [
        (0.0, 1.8, 0.0),
        (6.0, 5.4, 0.0),
        (7.0, 5.4, math.pi),
        (13.0, 1.8, math.pi),
        (14.0, 1.8, 0.0)
    ]:
        waypoint = ET.SubElement(trajectory, "waypoint")
        ET.SubElement(waypoint, "time").text = str(t)
        ET.SubElement(waypoint, "pose").text = f"{x} 3.25 1.0 0 0 {yaw}"
    with tempfile.NamedTemporaryFile(prefix="ramp_actor_", suffix=".sdf", delete=False) as f:
        tree.write(f, encoding="utf-8", xml_declaration=True)
        return f.name


def _cleanup_actor_world(context, path):
    if os.path.exists(path):
        os.unlink(path)
    return []


def _setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"

    gz_share = get_package_share_directory("ramp_gazebo")
    world = os.path.join(gz_share, "worlds", f"{scenario}.sdf")
    extra_actions = []
    if LaunchConfiguration("pedestrian").perform(context).lower() == "true":
        if scenario != "demo_open":
            raise RuntimeError("The walking-person crossing is defined for demo_open only")
        world = _actor_world(world, LaunchConfiguration("pedestrian_mesh").perform(context),
                             float(LaunchConfiguration("pedestrian_delay_s").perform(context)))
        extra_actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=_cleanup_actor_world, kwargs={"path": world})])))
    sc_file = os.path.join(get_package_share_directory("ramp_gazebo"), "scenarios",
                           f"{scenario}.yaml")
    with open(sc_file) as f:
        start = yaml.safe_load(f)["start"]

    xacro_file = os.path.join(get_package_share_directory("ramp_description"), "urdf", "ramp.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " sim:=true"]), value_type=str)

    gz_args = f"-r -v 2 {world}" if gui else f"-r -s --headless-rendering -v 2 {world}"
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())

    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher", output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    spawn = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-world", "ramp", "-name", "ramp", "-topic", "robot_description",
                   "-x", str(start["x"]), "-y", str(start["y"]), "-z", "0.02",
                   "-Y", str(start["yaw"])])

    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        parameters=[{"config_file": os.path.join(gz_share, "config", "bridge.yaml"),
                     "use_sim_time": True}])

    # One spawner for every controller: parallel spawners race on the controller manager
    # under load (seen in headless batch runs: "Failed to configure controller").  Generous
    # service timeouts: on a loaded machine load_controller can take longer than the 10 s default.
    spawners = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["joint_state_broadcaster", "diff_drive_controller", "arm_controller",
                   "gripper_controller", "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "120", "--service-call-timeout", "60",
                   "--switch-timeout", "60"])

    return extra_actions + [
        gz, rsp, spawn, bridge,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawners])),
    ]


def generate_launch_description():
    # Let Gazebo resolve package:// mesh URIs (UR5e meshes and ours) and the worlds'
    # model://ramp_textures/... textures (ramp_gazebo/models).
    res = os.pathsep.join([
        os.path.dirname(get_package_share_directory("ur_description")),
        os.path.dirname(get_package_share_directory("ramp_description")),
        os.path.join(get_package_share_directory("ramp_gazebo"), "models"),
        os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
    ])
    # A Gazebo server can outlive its launch (seen when shutdown escalates to SIGTERM). Give
    # every launch its own transport partition so a leftover server can never feed this one.
    partition = os.environ.get("GZ_PARTITION") or f"ramp_{os.getpid()}"
    return LaunchDescription([
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", res),
        SetEnvironmentVariable("GZ_PARTITION", partition),
        DeclareLaunchArgument("scenario", default_value="demo_clutter",
                              description="name of worlds/<scenario>.sdf"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("pedestrian", default_value="false"),
        DeclareLaunchArgument("pedestrian_mesh", default_value=""),
        DeclareLaunchArgument("pedestrian_delay_s", default_value="22.0"),
        OpaqueFunction(function=_setup),
    ])
