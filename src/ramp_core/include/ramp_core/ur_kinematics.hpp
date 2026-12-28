// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Closed-form kinematics for Universal Robots e-Series arms (standard DH convention).
//
// Frame 0 is the DH base frame (the UR "base" frame, which is ur_base_link rotated
// by pi about z in ur_description).  Frame 6 is the flange (ur_tool0 / ur_flange
// up to a fixed rotation about z, which does not matter for the reachability checks
// done here because the gripper yaw is searched over anyway).
#pragma once

#include "ramp_core/types.hpp"

#include <array>

namespace ramp
{

struct DHParams
{
  std::array<double, 6> d{};
  std::array<double, 6> a{};
  std::array<double, 6> alpha{};

  /// Published UR5e DH parameters (Universal Robots, "DH parameters for calculations
  /// of kinematics and dynamics").
  static DHParams UR5e();
};

class URKinematics
{
public:
  /// Solutions indexed by branch b = 4*shoulder + 2*wrist + elbow (each 0 or 1).
  struct IKSolutions
  {
    std::array<Joints, 8> q{};
    std::array<bool, 8> valid{};
    int count() const;
  };

  explicit URKinematics(const DHParams & p = DHParams::UR5e());

  static Iso3 dhTransform(double theta, double d, double a, double alpha);
  /// Transform from frame i to frame i+1 for joint angle theta (i = 0..5).
  Iso3 link(int i, double theta) const;

  /// Flange pose in the DH base frame.
  Iso3 forward(const Joints & q) const;
  /// frames[0] = identity, frames[i] = T_0i for i = 1..6.
  std::array<Iso3, 7> frames(const Joints & q) const;

  /// Analytic inverse kinematics (up to 8 solutions).  Every returned solution is
  /// checked by forward kinematics; branches that fail the check are marked invalid.
  /// `q6_when_singular` is used for joint 6 when sin(q5) ~ 0 (wrist singularity).
  IKSolutions inverse(const Iso3 & T06, double q6_when_singular = 0.0) const;

  /// Geometric Jacobian (6x6) of the flange in the base frame: rows = [v; w].
  Eigen::Matrix<double, 6, 6> jacobian(const Joints & q) const;
  /// Yoshikawa manipulability sqrt(det(J J^T)) = |det J| for a square Jacobian.
  double manipulability(const Joints & q) const;

  const DHParams & params() const {return p_;}

private:
  DHParams p_;
};

}  // namespace ramp
