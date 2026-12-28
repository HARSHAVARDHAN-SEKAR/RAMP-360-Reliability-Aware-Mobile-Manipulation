// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/execution_model.hpp"

#include <algorithm>
#include <cmath>

namespace ramp
{

namespace
{
double clippedNormal(double sigma, double clip, Rng & rng)
{
  if (sigma <= 0.0) {
    return 0.0;
  }
  std::normal_distribution<double> N(0.0, sigma);
  for (int i = 0; i < 32; ++i) {
    const double v = N(rng);
    if (std::abs(v) <= clip) {
      return v;
    }
  }
  return std::clamp(N(rng), -clip, clip);
}

double normal(double sigma, Rng & rng)
{
  if (sigma <= 0.0) {
    return 0.0;
  }
  std::normal_distribution<double> N(0.0, sigma);
  return N(rng);
}
}  // namespace

double approachAngle(const Pose2D & from, const Pose2D & goal)
{
  const double dx = goal.x - from.x;
  const double dy = goal.y - from.y;
  return std::hypot(dx, dy) < 1e-6 ? goal.theta : std::atan2(dy, dx);
}

Pose2D sampleArrivalError(const NoiseModel & n, Rng & rng, double approach_in_goal)
{
  // Radial clip on the position error (the goal checker tests a Euclidean distance).
  double ex = 0.0;
  double ey = 0.0;
  if (n.exec_sigma_xy > 0.0) {
    for (int i = 0; i < 32; ++i) {
      ex = normal(n.exec_sigma_xy, rng);
      ey = normal(n.exec_sigma_xy, rng);
      if (std::hypot(ex, ey) <= n.exec_clip_xy) {
        break;
      }
    }
    const double r = std::hypot(ex, ey);
    if (r > n.exec_clip_xy) {
      ex *= n.exec_clip_xy / r;
      ey *= n.exec_clip_xy / r;
    }
  }
  const double eth = clippedNormal(n.exec_sigma_yaw, n.exec_clip_yaw, rng);
  return {n.exec_bias_x + n.exec_bias_approach * std::cos(approach_in_goal) + ex,
    n.exec_bias_y + n.exec_bias_approach * std::sin(approach_in_goal) + ey,
    n.exec_bias_yaw + eth};
}

ObjectState sampleObjectGivenEstimate(const ObjectState & est, const NoiseModel & n, Rng & rng)
{
  ObjectState o = est;
  o.position.x() += normal(n.obj_sigma_xy, rng);
  o.position.y() += normal(n.obj_sigma_xy, rng);
  o.position.z() += normal(n.obj_sigma_z, rng);
  return o;
}

ExecutionOutcome simulateExecution(
  const RobotModel & robot, const Scene & scene, const ExecutionParams & params,
  const NoiseModel & noise, const Pose2D & goal,
  const ObjectState & object_true, const ObjectState & object_believed, Rng & rng,
  double approach_world)
{
  ExecutionOutcome out;
  // Draw every random number up front, in a fixed order, so that two calls with the same
  // seed see the same disturbances regardless of which branch is taken below
  // (common random numbers across candidates and methods).
  const double approach_in_goal =
    std::isnan(approach_world) ? 0.0 : wrapAngle(approach_world - goal.theta);
  const Pose2D arrival_err = sampleArrivalError(noise, rng, approach_in_goal);
  const Pose2D loc_err(
    normal(noise.loc_sigma_xy, rng), normal(noise.loc_sigma_xy, rng),
    normal(noise.loc_sigma_yaw, rng));
  const Vec3 rel_err(
    normal(noise.rel_sigma, rng), normal(noise.rel_sigma, rng), normal(noise.rel_sigma, rng));

  const Pose2D base = goal.compose(arrival_err);
  out.base_reached = base;
  if (scene.baseCollides(robot, base, 0.0)) {
    out.reason = FailReason::BaseCollision;
    return out;
  }

  const Vec3 grasp_true = object_true.graspPoint(params.grasp_depth);
  Vec3 tcp_in_base;
  double yaw_in_base;
  if (noise.reperceive) {
    // Relative measurement from where the robot actually is.
    const Vec3 meas = grasp_true + rel_err;
    const Vec2 p = base.inverseTransformPoint(meas.head<2>());
    tcp_in_base = Vec3(p.x(), p.y(), meas.z());
    yaw_in_base = wrapAngle(object_true.yaw - base.theta);
  } else {
    // Believed object, expressed through the believed base pose.
    const Pose2D believed_base = base.compose(loc_err);
    const Vec3 g = object_believed.graspPoint(params.grasp_depth);
    const Vec2 p = believed_base.inverseTransformPoint(g.head<2>());
    tcp_in_base = Vec3(p.x(), p.y(), g.z());
    yaw_in_base = wrapAngle(object_believed.yaw - believed_base.theta);
  }

  const GraspCheckResult r = checkTopDownGrasp(
    robot, scene, base, tcp_in_base, yaw_in_base, params.grasp, /*first_feasible=*/ true);
  out.clearance = r.clearance;
  out.manipulability = r.manipulability;
  if (!r.feasible) {
    out.reason = r.reason;
    return out;
  }

  // Where the TCP really ends up, versus where the object really is.
  const Vec2 tcp_world = base.transformPoint(tcp_in_base.head<2>());
  out.grasp_error_xy = (tcp_world - grasp_true.head<2>()).norm();
  const double err_z = std::abs(tcp_in_base.z() - grasp_true.z());
  if (out.grasp_error_xy > params.tolerance.xy || err_z > params.tolerance.z) {
    out.reason = FailReason::GraspMiss;
    return out;
  }
  out.success = true;
  out.reason = FailReason::None;
  return out;
}

HereEstimate successFromHere(
  const RobotModel & robot, const Scene & scene, const ExecutionParams & params,
  const Pose2D & base, const Vec3 & tcp_in_base, double yaw_in_base, double sigma_xy,
  double sigma_z)
{
  HereEstimate out;
  out.grasp = checkTopDownGrasp(robot, scene, base, tcp_in_base, yaw_in_base, params.grasp, false);
  // Radial error of an isotropic 2-D Gaussian is Rayleigh distributed.
  const double sxy = std::max(sigma_xy, 1e-9);
  const double sz = std::max(sigma_z, 1e-9);
  const double p_xy = 1.0 - std::exp(-0.5 * std::pow(params.tolerance.xy / sxy, 2));
  const double p_z = std::erf(params.tolerance.z / (sz * std::sqrt(2.0)));
  out.p_tolerance = p_xy * p_z;
  out.p_success = out.grasp.feasible ? out.p_tolerance : 0.0;
  return out;
}

}  // namespace ramp
