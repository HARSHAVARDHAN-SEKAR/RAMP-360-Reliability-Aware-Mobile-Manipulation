# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Shared MoveIt configuration builder (imported by move_group.launch.py and by
ramp_bringup launch files, so every node sees the same robot_description)."""
from moveit_configs_utils import MoveItConfigsBuilder


def build_moveit_config(sim: bool = True):
    return (
        MoveItConfigsBuilder("ramp", package_name="ramp_moveit_config")
        .robot_description(mappings={"sim": "true" if sim else "false"})
        .robot_description_semantic(file_path="config/ramp.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
