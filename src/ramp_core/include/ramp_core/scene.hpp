// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Static obstacles (axis-aligned boxes in the map frame) and the two collision queries
// the planner needs: does the base footprint fit, and how much clearance does the arm have.
// The arm is approximated by capsules along the DH segments; MoveIt performs the exact
// mesh-level check at execution time.
#pragma once

#include "ramp_core/robot_model.hpp"
#include "ramp_core/types.hpp"

#include <limits>
#include <vector>

namespace ramp
{

struct Scene
{
  std::vector<Box> boxes;          ///< static obstacles, map frame
  Vec2 bounds_min{-50.0, -50.0};   ///< base footprint must stay inside these bounds
  Vec2 bounds_max{50.0, 50.0};

  /// True if the footprint (inflated by `margin`) leaves the bounds or overlaps a box
  /// that reaches into the height band [0, base_height].
  bool baseCollides(const RobotModel & robot, const Pose2D & base, double margin) const;

  /// Minimum clearance (distance minus capsule radius) between the arm + gripper and the
  /// scene, the floor and the robot's own deck.  If `stop_below` is finite, the search
  /// returns as soon as a clearance below it is found (used in the Monte Carlo loop).
  double armClearance(
    const RobotModel & robot, const Pose2D & base, const Joints & q,
    double stop_below = -std::numeric_limits<double>::infinity()) const;
};

/// 2-D separating-axis test between an oriented rectangle and an axis-aligned rectangle.
bool orientedRectOverlapsAabb(
  const Vec2 & centre, double theta, double half_len, double half_wid,
  const Vec2 & box_min, const Vec2 & box_max);

}  // namespace ramp
