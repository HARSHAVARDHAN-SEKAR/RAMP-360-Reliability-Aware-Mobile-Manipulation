// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Geometry of the mobile manipulator as seen by the base-placement planner.
// Must stay consistent with ramp_description/urdf/ramp.urdf.xacro (see docs/architecture.md).
#pragma once

#include "ramp_core/types.hpp"
#include "ramp_core/ur_kinematics.hpp"

namespace ramp
{

struct RobotModel
{
  // Rectangular footprint centred on base_link (x forward).
  double base_length{0.60};
  double base_width{0.50};
  double base_height{0.40};   ///< top of the deck the arm is bolted to

  // Position of ur_base_link in base_link, and yaw of the DH base frame relative to
  // base_link.  ur_description rotates its DH "base" frame by pi about z with respect to
  // ur_base_link, so with ur_base_link mounted at yaw 0 the DH frame has yaw pi.
  Vec3 arm_mount{0.15, 0.0, 0.70};   // 0.40 m deck + 0.30 m column
  double arm_mount_yaw{M_PI};

  double tcp_offset{0.16};        ///< flange -> TCP (between the finger tips), along tool z
  double finger_allowance{0.05};  ///< bottom part of the gripper allowed to touch the object

  // UR5e limits from ur_description/config/ur5e/joint_limits.yaml.
  Joints q_min{-2 * M_PI, -2 * M_PI, -M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI};
  Joints q_max{2 * M_PI, 2 * M_PI, M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI};

  // Capsule radii of the 6 DH segments (o0-o1 ... o5-o6) plus the gripper (o6-TCP).
  std::array<double, 7> link_radius{0.075, 0.060, 0.050, 0.045, 0.045, 0.045, 0.045};

  URKinematics kin{};

  /// Pose of the DH base frame in base_link.
  Iso3 armBaseInBase() const;
  /// Deck (chassis) box in base_link, used for arm self-collision.
  Box deckBox() const;
  bool withinLimits(const Joints & q) const;
};

}  // namespace ramp
