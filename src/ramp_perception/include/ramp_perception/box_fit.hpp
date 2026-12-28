// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Pose of a known, upright box from 3-D points of it seen from above (map frame, z up).
//
//   1. top face  = points within `top_band` of the highest points (99th percentile of z)
//   2. footprint = minimum-area rectangle of the top-face points (1 deg sweep, 0.1 deg refine)
//   3. centre    = rectangle centre; z = top - height / 2; yaw = rectangle angle, in
//                  [-pi/4, pi/4) because a square box looks the same every 90 deg
//
// The rectangle centre is used rather than the centroid because it does not move when part
// of the top face is sampled more densely than the rest (perspective, partial occlusion).
#pragma once

#include <Eigen/Core>

#include <vector>

namespace ramp_perception
{

struct BoxFitParams
{
  Eigen::Vector3d size{0.06, 0.06, 0.10};   ///< known box extent x, y, z [m]
  double top_band{0.008};                    ///< [m] thickness of the top-face slab
  int min_top_points{25};
  double partial_shrink{0.012};              ///< footprint this much smaller than the box -> partial
};

struct BoxFit
{
  bool ok{false};
  Eigen::Vector3d centre{Eigen::Vector3d::Zero()};
  double yaw{0.0};
  Eigen::Vector2d footprint{Eigen::Vector2d::Zero()};  ///< measured rectangle (long, short)
  int n_top{0};
  bool partial{false};   ///< footprint smaller than the box: part of the top face is not seen
};

BoxFit fitUprightBox(const std::vector<Eigen::Vector3d> & points, const BoxFitParams & params);

/// Circular mean for angles with 90-degree symmetry (returned in [-pi/4, pi/4)).
double meanYawMod90(const std::vector<double> & yaws);

}  // namespace ramp_perception
