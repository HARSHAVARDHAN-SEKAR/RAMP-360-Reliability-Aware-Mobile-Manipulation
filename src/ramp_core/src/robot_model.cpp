// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/robot_model.hpp"

namespace ramp
{

Iso3 RobotModel::armBaseInBase() const
{
  Iso3 T = Iso3::Identity();
  T.translation() = arm_mount;
  T.linear() = Eigen::AngleAxisd(arm_mount_yaw, Vec3::UnitZ()).toRotationMatrix();
  return T;
}

Box RobotModel::deckBox() const
{
  return Box(
    "deck",
    Vec3(-0.5 * base_length, -0.5 * base_width, 0.0),
    Vec3(0.5 * base_length, 0.5 * base_width, base_height));
}

bool RobotModel::withinLimits(const Joints & q) const
{
  for (int i = 0; i < 6; ++i) {
    if (q[i] < q_min[i] || q[i] > q_max[i]) {
      return false;
    }
  }
  return true;
}

}  // namespace ramp
