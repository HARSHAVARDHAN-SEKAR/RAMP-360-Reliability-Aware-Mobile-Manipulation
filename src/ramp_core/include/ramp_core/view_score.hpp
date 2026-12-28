// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ramp {
// Conservative, yaw-independent footprint of a top-down rectangular RGB-D camera.
// This is an analytical surrogate, not a measured visibility/noise model.
struct ViewScore { double visibility; double information; double utility; };
inline ViewScore scoreTopDownView(double h, double dx, double dy, double radius,
    double sigma, double joint_travel, double time_weight = 0.04) {
  if (!std::isfinite(h) || !std::isfinite(dx) || !std::isfinite(dy) ||
      !std::isfinite(radius) || !std::isfinite(sigma) || !std::isfinite(joint_travel) ||
      !std::isfinite(time_weight) || h <= 0.07 || radius < 0 || sigma <= 0 ||
      joint_travel < 0 || time_weight < 0) {
    throw std::invalid_argument("invalid view geometry or uncertainty");
  }
  // HFOV=1.204 rad, 320x240 pixels. Inscribed square in the circular footprint.
  const double half = h * std::tan(1.204 / 2.0) * (240.0/320.0) / std::sqrt(2.0) - radius;
  if (half <= 0) return {0, 0, -time_weight * joint_travel};
  const auto cdf = [](double z) { return 0.5 * (1.0 + std::erf(z / std::sqrt(2.0))); };
  const auto axis = [&](double d) {
    return std::clamp(cdf((d + half)/sigma) - cdf((d-half)/sigma), 0.0, 1.0);
  };
  const double visibility = axis(dx)*axis(dy);
  // Depth-noise floor + range-dependent lateral pixel scale; hypothesis only.
  const double meas_sigma = std::hypot(0.004, 2.0*h*std::tan(1.204/2.0)/320.0);
  const double information = std::log1p((sigma*sigma)/(meas_sigma*meas_sigma));
  return {visibility, information, visibility*information - time_weight*joint_travel};
}
}  // namespace ramp
