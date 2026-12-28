// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Can the arm, standing on a given base pose, execute a top-down grasp at a given TCP
// target?  "Execute" means: an IK solution exists for both the pre-grasp (above) and the
// grasp pose on the SAME branch (so the straight descent does not need a configuration
// flip), within joint limits, above a manipulability threshold, and with enough clearance.
#pragma once

#include "ramp_core/robot_model.hpp"
#include "ramp_core/scene.hpp"
#include "ramp_core/types.hpp"

namespace ramp
{

struct GraspCheckParams
{
  double clearance_min{0.03};     ///< [m] minimum capsule clearance
  double manip_min{0.008};        ///< minimum |det J| at grasp and pre-grasp
  double pregrasp_height{0.12};   ///< [m] pre-grasp is this far above the grasp
  int yaw_symmetry{4};            ///< box symmetry: try yaw + k*2pi/n for k = 0..n-1
};

struct GraspCheckResult
{
  bool feasible{false};
  FailReason reason{FailReason::Unreachable};  ///< furthest stage reached if infeasible
  double manipulability{0.0};   ///< min over grasp/pre-grasp of the chosen solution
  double clearance{-1.0};       ///< min over grasp/pre-grasp of the chosen solution
  int branch{-1};
  double tcp_yaw_in_base{0.0};
  Joints q_grasp{};
  Joints q_pregrasp{};
};

/// TCP pose for a top-down grasp: tool z points down, tool x along `yaw`.
Iso3 topDownTcp(const Vec3 & position, double yaw);

/// Check a top-down grasp.
/// @param base             pose of base_link in the map (the pose the robot is really at)
/// @param tcp_in_base      commanded TCP position in base_link
/// @param yaw_in_base      commanded gripper yaw in base_link
/// @param first_feasible   stop at the first feasible solution (Monte Carlo mode) instead of
///                         searching for the best-conditioned one
GraspCheckResult checkTopDownGrasp(
  const RobotModel & robot, const Scene & scene, const Pose2D & base,
  const Vec3 & tcp_in_base, double yaw_in_base, const GraspCheckParams & params,
  bool first_feasible = false);

/// Wrist camera geometry for look poses (see ramp_description/urdf/sensors.xacro).
struct LookParams
{
  double camera_forward{0.055};     ///< camera optical centre ahead of the tool axis, along tool x
  double camera_behind_tcp{0.125};  ///< camera optical centre behind the TCP, along tool z
};

/// Arm configuration that puts the wrist camera `height` above `target_in_base`, looking
/// straight down.  Tries the four gripper yaws yaw_in_base + k*pi/2 (the camera offset turns
/// with the tool) and returns the best-conditioned feasible one; `q_grasp` holds the joints.
GraspCheckResult checkLookPose(
  const RobotModel & robot, const Scene & scene, const Pose2D & base,
  const Vec3 & target_in_base, double yaw_in_base, double height, const LookParams & look,
  const GraspCheckParams & params);

}  // namespace ramp
