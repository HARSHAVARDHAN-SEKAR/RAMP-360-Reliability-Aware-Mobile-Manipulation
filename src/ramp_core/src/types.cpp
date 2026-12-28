// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/types.hpp"

#include <algorithm>

namespace ramp
{

double wrapAngle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

Pose2D Pose2D::compose(const Pose2D & o) const
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  return {x + c * o.x - s * o.y, y + s * o.x + c * o.y, wrapAngle(theta + o.theta)};
}

Pose2D Pose2D::inverse() const
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  return {-(c * x + s * y), -(-s * x + c * y), wrapAngle(-theta)};
}

Vec2 Pose2D::transformPoint(const Vec2 & p) const
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  return {x + c * p.x() - s * p.y(), y + s * p.x() + c * p.y()};
}

Vec2 Pose2D::inverseTransformPoint(const Vec2 & p) const
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const double dx = p.x() - x;
  const double dy = p.y() - y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

Iso3 Pose2D::toIso3(double z) const
{
  Iso3 T = Iso3::Identity();
  T.translation() = Vec3(x, y, z);
  T.linear() = Eigen::AngleAxisd(theta, Vec3::UnitZ()).toRotationMatrix();
  return T;
}

double Pose2D::distanceTo(const Pose2D & o) const
{
  return std::hypot(o.x - x, o.y - y);
}

double Box::signedDistance(const Vec3 & p) const
{
  const Vec3 c = centre();
  const Vec3 h = 0.5 * (max - min);
  const Vec3 q = (p - c).cwiseAbs() - h;
  const double outside = q.cwiseMax(0.0).norm();
  const double inside = std::min(std::max({q.x(), q.y(), q.z()}), 0.0);
  return outside + inside;
}

const char * toString(FailReason r)
{
  switch (r) {
    case FailReason::None: return "none";
    case FailReason::NoCandidate: return "no_candidate";
    case FailReason::Rejected: return "rejected";
    case FailReason::BaseCollision: return "base_collision";
    case FailReason::Unreachable: return "unreachable";
    case FailReason::LowManipulability: return "low_manipulability";
    case FailReason::ArmCollision: return "arm_collision";
    case FailReason::GraspMiss: return "grasp_miss";
  }
  return "unknown";
}

}  // namespace ramp
