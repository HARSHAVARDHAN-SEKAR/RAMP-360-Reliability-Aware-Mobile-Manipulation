# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Separate commissioning launch. Never starts the emulated mission supervisor."""
import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    run=Path(LaunchConfiguration('run_dir').perform(context)).resolve()
    gui=LaunchConfiguration('gui').perform(context).lower()=='true'
    cfg=json.loads((run/'manifest.json').read_text()); start=cfg['start']
    res=os.pathsep.join([str(Path(share('ur_description')).parent),str(Path(share('ramp_description')).parent),str(Path(share('ramp_gazebo'))/'models'),os.environ.get('GZ_SIM_RESOURCE_PATH','')])
    gz_args=f'-r -v 3 {run / "world.sdf"}' if gui else f'-r -s --headless-rendering -v 3 {run / "world.sdf"}'
    gz=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':gz_args,'on_exit_shutdown':'true'}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',output='screen',parameters=[{'robot_description':ParameterValue((run/'robot.urdf').read_text(),value_type=str),'use_sim_time':True}])
    spawn=Node(package='ros_gz_sim',executable='create',output='screen',arguments=['-world','ramp','-name','ramp','-file',str(run/'robot.sdf'),'-x',str(start['x']),'-y',str(start['y']),'-z','0.02','-Y',str(start['yaw'])])
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',parameters=[{'config_file':str(run/'bridge.yaml'),'use_sim_time':True}])
    spawners=Node(package='controller_manager',executable='spawner',output='screen',arguments=['joint_state_broadcaster','diff_drive_controller','arm_controller','gripper_effort_controller','--controller-manager','/controller_manager','--controller-manager-timeout','120','--service-call-timeout','60','--switch-timeout','60'])
    def spawned(event,context):
        return [spawners] if event.returncode==0 else [EmitEvent(event=Shutdown(reason='robot spawn failed'))]
    def controllers(event,context):
        return [] if event.returncode==0 else [EmitEvent(event=Shutdown(reason='controller spawner failed'))]
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',res),SetEnvironmentVariable('GZ_PARTITION',os.environ.get('GZ_PARTITION') or f'ramp_physical_{os.getpid()}'),gz,rsp,bridge,RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=spawned)),RegisterEventHandler(OnProcessExit(target_action=spawners,on_exit=controllers)),spawn]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('run_dir'),DeclareLaunchArgument('gui',default_value='true'),OpaqueFunction(function=setup)])
