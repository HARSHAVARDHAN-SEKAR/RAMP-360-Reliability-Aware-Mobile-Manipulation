// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_perception/box_fit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ramp_perception
{
namespace
{
struct Rect
{
  double area{std::numeric_limits<double>::infinity()};
  double angle{0.0};
  double u0{0}, u1{0}, v0{0}, v1{0};
};

Rect rectAt(const std::vector<Eigen::Vector2d> & xy, double a)
{
  const double c = std::cos(a), s = std::sin(a);
  Rect r;
  r.angle = a;
  r.u0 = r.v0 = std::numeric_limits<double>::infinity();
  r.u1 = r.v1 = -std::numeric_limits<double>::infinity();
  for (const auto & p : xy) {
    const double u = c * p.x() + s * p.y();
    const double v = -s * p.x() + c * p.y();
    r.u0 = std::min(r.u0, u);
    r.u1 = std::max(r.u1, u);
    r.v0 = std::min(r.v0, v);
    r.v1 = std::max(r.v1, v);
  }
  r.area = (r.u1 - r.u0) * (r.v1 - r.v0);
  return r;
}

double wrapMod90(double a)
{
  const double q = M_PI / 2.0;
  a = std::fmod(a + M_PI / 4.0, q);
  if (a < 0) {
    a += q;
  }
  return a - M_PI / 4.0;
}
}  // namespace

double meanYawMod90(const std::vector<double> & yaws)
{
  double s = 0.0, c = 0.0;
  for (double y : yaws) {
    s += std::sin(4.0 * y);
    c += std::cos(4.0 * y);
  }
  return wrapMod90(std::atan2(s, c) / 4.0);
}

BoxFit fitUprightBox(const std::vector<Eigen::Vector3d> & points, const BoxFitParams & params)
{
  BoxFit out;
  if (static_cast<int>(points.size()) < params.min_top_points) {
    return out;
  }
  std::vector<double> z;
  z.reserve(points.size());
  for (const auto & p : points) {
    z.push_back(p.z());
  }
  // Highest points, robust to a few outliers.  Not a lower percentile: when only part of the
  // top face is in view, the side face can hold most of the points.
  const size_t k = static_cast<size_t>(0.99 * static_cast<double>(z.size() - 1));
  std::nth_element(z.begin(), z.begin() + static_cast<long>(k), z.end());
  const double z_top = z[k];

  std::vector<Eigen::Vector2d> top;
  double z_sum = 0.0;
  for (const auto & p : points) {
    if (std::abs(p.z() - z_top) <= params.top_band) {
      top.emplace_back(p.x(), p.y());
      z_sum += p.z();
    }
  }
  out.n_top = static_cast<int>(top.size());
  if (out.n_top < params.min_top_points) {
    return out;
  }
  const double z_face = z_sum / out.n_top;

  Rect best;
  for (int d = 0; d < 90; ++d) {
    const Rect r = rectAt(top, d * M_PI / 180.0);
    if (r.area < best.area) {
      best = r;
    }
  }
  const double a0 = best.angle;
  for (int d = -10; d <= 10; ++d) {
    const Rect r = rectAt(top, a0 + d * 0.1 * M_PI / 180.0);
    if (r.area < best.area) {
      best = r;
    }
  }
  const double um = 0.5 * (best.u0 + best.u1), vm = 0.5 * (best.v0 + best.v1);
  const double c = std::cos(best.angle), s = std::sin(best.angle);
  out.centre = Eigen::Vector3d(c * um - s * vm, s * um + c * vm, z_face - 0.5 * params.size.z());
  out.yaw = wrapMod90(best.angle);
  const double du = best.u1 - best.u0, dv = best.v1 - best.v0;
  out.footprint = Eigen::Vector2d(std::max(du, dv), std::min(du, dv));
  const double want_long = std::max(params.size.x(), params.size.y());
  const double want_short = std::min(params.size.x(), params.size.y());
  out.partial = out.footprint.x() < want_long - params.partial_shrink ||
    out.footprint.y() < want_short - params.partial_shrink;
  out.ok = true;
  return out;
}

}  // namespace ramp_perception
