// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// A scenario is the single source of truth for one task: room, counter, optional overhead
// shelf board, floor clutter, the object, the robot's start pose and, optionally, a place
// target on a second surface (pick-and-place missions).  The same
// YAML file drives the kinematic benchmark, the ROS planner node and (via
// scripts/scenario_to_world.py) the Gazebo world and the Nav2 map.
#pragma once

#include "ramp_core/scene.hpp"
#include "ramp_core/types.hpp"

#include <cstdint>
#include <string>

namespace YAML
{
class Node;
}

namespace ramp
{

struct ScenarioParams
{
  double room_x{8.0};
  double room_y{6.0};
  double counter_x0{2.0};
  double counter_x1{6.0};
  double counter_depth{0.60};
  double counter_h_min{0.70};
  double counter_h_max{0.80};
  double obj_depth_min{0.08};    ///< object distance behind the front edge
  double obj_depth_max{0.50};
  double overhead_prob{0.35};
  double overhead_gap_min{0.50};  ///< overhead board height above the counter top (uniform)
  double overhead_gap_max{0.65};
  double overhead_depth{0.40};   ///< board covers the back part of the counter
  int clutter_max{3};
  double clutter_spread{1.2};    ///< clutter within +/- this of the object along x
};

/// Optional second half of the task: where the picked box is to be put down.
struct PlaceTask
{
  bool enabled{false};
  ObjectState object;          ///< the box resting at the drop point (centre, yaw, size)
  SurfaceEdge edge;            ///< front edge of the place surface (method A)
  double region_half{0.10};    ///< [m] placed = box centre within +/- this of the target in x and y
};

struct Scenario
{
  int id{0};
  Scene scene;
  ObjectState object;     ///< ground truth
  SurfaceEdge edge;
  Pose2D start;
  double counter_height{0.75};
  bool has_overhead{false};
  PlaceTask place;        ///< absent in benchmark scenarios; added for the Gazebo missions
};

Scenario generateScenario(int id, uint64_t seed, const ScenarioParams & p);

void saveScenario(const Scenario & s, const std::string & path);
Scenario loadScenario(const std::string & path);
Scenario scenarioFromYaml(const YAML::Node & node);
YAML::Node scenarioToYaml(const Scenario & s);

}  // namespace ramp
