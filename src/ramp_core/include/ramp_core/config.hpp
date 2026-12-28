// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// YAML loaders for the robot model, planner and noise parameters.  Missing keys keep the
// compiled-in defaults, so a config file only needs to list what it changes.
#pragma once

#include "ramp_core/execution_model.hpp"
#include "ramp_core/planners.hpp"
#include "ramp_core/robot_model.hpp"
#include "ramp_core/scenario.hpp"

#include <string>

namespace YAML
{
class Node;
}

namespace ramp
{

void loadRobotModel(const YAML::Node & n, RobotModel & robot);
void loadPlannerParams(const YAML::Node & n, PlannerParams & params);
void loadNoiseModel(const YAML::Node & n, NoiseModel & noise);
void loadScenarioParams(const YAML::Node & n, ScenarioParams & params);

/// Load `robot`, `planner` and `noise` sections from one file (any may be absent).
void loadCoreConfig(
  const std::string & path, RobotModel & robot, PlannerParams & planner, NoiseModel & noise);

}  // namespace ramp
