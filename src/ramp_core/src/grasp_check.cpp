// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/grasp_check.hpp"

#include <algorithm>

namespace ramp
{

Iso3 topDownTcp(const Vec3 & position, double yaw)
{
  const Vec3 z(0.0, 0.0, -1.0);
  const Vec3 x(std::cos(yaw), std::sin(yaw), 0.0);
  const Vec3 y = z.cross(x);
  Iso3 T = Iso3::Identity();
  T.linear().col(0) = x;
  T.linear().col(1) = y;
  T.linear().col(2) = z;
  T.translation() = position;
  return T;
}

namespace
{
int stageOf(FailReason r)
{
  switch (r) {
    case FailReason::Unreachable: return 0;
    case FailReason::LowManipulability: return 1;
    case FailReason::ArmCollision: return 2;
    case FailReason::None: return 3;
    default: return -1;
  }
}
}  // namespace

GraspCheckResult checkTopDownGrasp(
  const RobotModel & robot, const Scene & scene, const Pose2D & base,
  const Vec3 & tcp_in_base, double yaw_in_base, const GraspCheckParams & params,
  bool first_feasible)
{
  GraspCheckResult best;
  best.reason = FailReason::Unreachable;
  double best_score = -1.0;

  const Iso3 T_arm_base = robot.armBaseInBase().inverse();
  const Iso3 T_tcp_flange = Iso3(Eigen::Translation3d(0.0, 0.0, -robot.tcp_offset));
  const int n_yaw = std::max(1, params.yaw_symmetry);

  for (int k = 0; k < n_yaw; ++k) {
    const double yaw = wrapAngle(yaw_in_base + 2.0 * M_PI * k / n_yaw);
    const Iso3 T_grasp = T_arm_base * topDownTcp(tcp_in_base, yaw) * T_tcp_flange;
    const Vec3 pre = tcp_in_base + Vec3(0.0, 0.0, params.pregrasp_height);
    const Iso3 T_pre = T_arm_base * topDownTcp(pre, yaw) * T_tcp_flange;

    const auto ik_g = robot.kin.inverse(T_grasp);
    if (ik_g.count() == 0) {
      continue;
    }
    const auto ik_p = robot.kin.inverse(T_pre);

    for (int b = 0; b < 8; ++b) {
      if (!ik_g.valid[b] || !ik_p.valid[b]) {
        continue;
      }
      if (!robot.withinLimits(ik_g.q[b]) || !robot.withinLimits(ik_p.q[b])) {
        continue;
      }
      FailReason reason = FailReason::None;
      const double m = std::min(
        robot.kin.manipulability(ik_g.q[b]), robot.kin.manipulability(ik_p.q[b]));
      double clr = -1.0;
      if (m < params.manip_min) {
        reason = FailReason::LowManipulability;
      } else {
        const double stop = first_feasible ? params.clearance_min : -1e9;
        clr = scene.armClearance(robot, base, ik_g.q[b], stop);
        if (clr >= params.clearance_min) {
          clr = std::min(clr, scene.armClearance(robot, base, ik_p.q[b], stop));
        }
        if (clr < params.clearance_min) {
          reason = FailReason::ArmCollision;
        }
      }

      if (reason == FailReason::None) {
        // Prefer well-conditioned solutions; clearance beyond 10 cm does not add value.
        const double score = m + 0.05 * std::min(clr, 0.10);
        if (!best.feasible || score > best_score) {
          best.feasible = true;
          best.reason = FailReason::None;
          best.manipulability = m;
          best.clearance = clr;
          best.branch = b;
          best.tcp_yaw_in_base = yaw;
          best.q_grasp = ik_g.q[b];
          best.q_pregrasp = ik_p.q[b];
          best_score = score;
        }
        if (first_feasible) {
          return best;
        }
      } else if (!best.feasible && stageOf(reason) > stageOf(best.reason)) {
        best.reason = reason;
        best.manipulability = m;
        best.clearance = clr;
      }
    }
  }
  return best;
}

GraspCheckResult checkLookPose(
  const RobotModel & robot, const Scene & scene, const Pose2D & base,
  const Vec3 & target_in_base, double yaw_in_base, double height, const LookParams & look,
  const GraspCheckParams & params)
{
  GraspCheckParams single = params;
  single.yaw_symmetry = 1;
  single.pregrasp_height = 0.0;   // one pose, no descent
  GraspCheckResult best;
  for (int k = 0; k < 4; ++k) {
    const double yaw = wrapAngle(yaw_in_base + k * M_PI / 2.0);
    const Vec3 tcp = target_in_base + Vec3(0.0, 0.0, height - look.camera_behind_tcp) -
      look.camera_forward * Vec3(std::cos(yaw), std::sin(yaw), 0.0);
    const GraspCheckResult r = checkTopDownGrasp(robot, scene, base, tcp, yaw, single, false);
    if (r.feasible && (!best.feasible || r.manipulability > best.manipulability)) {
      best = r;
    } else if (!best.feasible && static_cast<int>(r.reason) > static_cast<int>(best.reason)) {
      best.reason = r.reason;   // report the furthest stage any yaw reached
    }
  }
  return best;
}

}  // namespace ramp
