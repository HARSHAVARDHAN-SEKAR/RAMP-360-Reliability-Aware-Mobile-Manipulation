// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Basic geometric types shared by every part of ramp_core.
// Conventions: map frame is z-up, angles in radians, lengths in metres.
#pragma once

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace ramp
{

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Iso3 = Eigen::Isometry3d;
using Joints = std::array<double, 6>;

/// Wrap an angle to (-pi, pi].
double wrapAngle(double a);

/// Planar pose of the mobile base (base_link) in the map frame.
struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};

  Pose2D() = default;
  Pose2D(double x_, double y_, double theta_)
  : x(x_), y(y_), theta(theta_) {}

  /// this (+) other, where `other` is expressed in this pose's frame.
  Pose2D compose(const Pose2D & other) const;
  Pose2D inverse() const;
  /// Point from this pose's local frame to the parent frame.
  Vec2 transformPoint(const Vec2 & p) const;
  /// Point from the parent frame into this pose's local frame.
  Vec2 inverseTransformPoint(const Vec2 & p) const;
  /// 3-D isometry with the given height.
  Iso3 toIso3(double z = 0.0) const;
  double distanceTo(const Pose2D & other) const;
};

/// Axis-aligned box, expressed in whatever frame it is stored in.
struct Box
{
  std::string name;
  Vec3 min{Vec3::Zero()};
  Vec3 max{Vec3::Zero()};

  Box() = default;
  Box(std::string n, const Vec3 & lo, const Vec3 & hi)
  : name(std::move(n)), min(lo), max(hi) {}

  /// Signed distance from p to the box surface (negative inside).
  double signedDistance(const Vec3 & p) const;
  bool overlapsZ(double z0, double z1) const {return max.z() > z0 && min.z() < z1;}
  Vec3 centre() const {return 0.5 * (min + max);}
  Vec3 size() const {return max - min;}
};

/// Box-shaped object resting on a horizontal surface.
struct ObjectState
{
  Vec3 position{Vec3::Zero()};   ///< geometric centre, map frame
  double yaw{0.0};               ///< rotation about the vertical axis
  Vec3 size{0.06, 0.06, 0.10};   ///< x, y, z extent

  /// Grasp point: on the vertical axis, `depth_below_top` under the top face.
  Vec3 graspPoint(double depth_below_top) const
  {
    return {position.x(), position.y(), position.z() + 0.5 * size.z() - depth_below_top};
  }
};

/// Front edge of the surface the object stands on (used by the sequential baseline).
struct SurfaceEdge
{
  Vec2 point{Vec2::Zero()};   ///< any point on the edge line
  Vec2 normal{0.0, -1.0};     ///< unit normal pointing from the surface into free space
};

/// Why a placement or a simulated execution failed.  Ordered roughly by pipeline stage.
enum class FailReason
{
  None,
  NoCandidate,        ///< planner found no admissible base pose
  Rejected,           ///< planner refused: predicted success below threshold
  BaseCollision,      ///< base footprint overlaps an obstacle at the pose actually reached
  Unreachable,        ///< no IK solution for grasp + pre-grasp
  LowManipulability,  ///< IK exists, but every solution is too close to a singularity
  ArmCollision,       ///< IK exists and is well-conditioned, but clearance is too small
  GraspMiss           ///< arm reached its commanded pose but missed the object
};

const char * toString(FailReason r);

}  // namespace ramp
