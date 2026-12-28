// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/scene.hpp"

#include <algorithm>
#include <cmath>

namespace ramp
{

bool orientedRectOverlapsAabb(
  const Vec2 & c, double theta, double hl, double hw,
  const Vec2 & bmin, const Vec2 & bmax)
{
  const Vec2 u(std::cos(theta), std::sin(theta));
  const Vec2 v(-u.y(), u.x());
  const Vec2 bc = 0.5 * (bmin + bmax);
  const Vec2 bh = 0.5 * (bmax - bmin);
  const Vec2 d = bc - c;
  const Vec2 axes[4] = {Vec2::UnitX(), Vec2::UnitY(), u, v};
  for (const auto & L : axes) {
    const double r_obb = hl * std::abs(u.dot(L)) + hw * std::abs(v.dot(L));
    const double r_box = bh.x() * std::abs(L.x()) + bh.y() * std::abs(L.y());
    if (std::abs(d.dot(L)) > r_obb + r_box) {
      return false;
    }
  }
  return true;
}

bool Scene::baseCollides(const RobotModel & robot, const Pose2D & base, double margin) const
{
  const double hl = 0.5 * robot.base_length + margin;
  const double hw = 0.5 * robot.base_width + margin;
  // Bounds: all four corners must be inside.
  for (int sx = -1; sx <= 1; sx += 2) {
    for (int sy = -1; sy <= 1; sy += 2) {
      const Vec2 p = base.transformPoint(Vec2(sx * hl, sy * hw));
      if (p.x() < bounds_min.x() || p.y() < bounds_min.y() ||
        p.x() > bounds_max.x() || p.y() > bounds_max.y())
      {
        return true;
      }
    }
  }
  const Vec2 c(base.x, base.y);
  for (const auto & b : boxes) {
    if (!b.overlapsZ(0.0, robot.base_height)) {
      continue;
    }
    if (orientedRectOverlapsAabb(c, base.theta, hl, hw, b.min.head<2>(), b.max.head<2>())) {
      return true;
    }
  }
  return false;
}

double Scene::armClearance(
  const RobotModel & robot, const Pose2D & base, const Joints & q, double stop_below) const
{
  const Iso3 T_world_base = base.toIso3(0.0);
  const Iso3 T_world_arm = T_world_base * robot.armBaseInBase();
  const auto F = robot.kin.frames(q);

  // Capsule end points in the world frame.
  std::array<Vec3, 8> pts;
  for (int i = 0; i < 7; ++i) {
    pts[i] = T_world_arm * F[i].translation();
  }
  // Gripper capsule: flange -> TCP minus the finger tips that are meant to touch the object.
  pts[7] = T_world_arm * (F[6] * Vec3(0.0, 0.0, robot.tcp_offset - robot.finger_allowance));

  const Box deck = robot.deckBox();
  const Iso3 T_base_world = T_world_base.inverse();
  double best = std::numeric_limits<double>::infinity();
  constexpr double kStep = 0.02;

  for (int s = 0; s < 7; ++s) {
    const Vec3 & a = pts[s];
    const Vec3 & b = pts[s + 1];
    const double r = robot.link_radius[s];
    const double len = (b - a).norm();
    const int n = std::max(1, static_cast<int>(std::ceil(len / kStep)));
    for (int k = 0; k <= n; ++k) {
      const Vec3 p = a + (b - a) * (static_cast<double>(k) / n);
      double d = p.z() - r;  // floor
      for (const auto & box : boxes) {
        d = std::min(d, box.signedDistance(p) - r);
      }
      // Self-collision with the deck; the first segment is bolted onto it.
      if (s > 0) {
        d = std::min(d, deck.signedDistance(T_base_world * p) - r);
      }
      best = std::min(best, d);
      if (best < stop_below) {
        return best;
      }
    }
  }
  return best;
}

}  // namespace ramp
