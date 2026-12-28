// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_perception/box_fit.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

using namespace ramp_perception;

namespace
{
/// Sampled surface of an upright box seen from above: top face plus one visible side.
std::vector<Eigen::Vector3d> boxPoints(
  const Eigen::Vector3d & c, double yaw, const Eigen::Vector3d & size, double step, double noise,
  double keep_top_fraction = 1.0)
{
  std::mt19937 rng(3);
  std::normal_distribution<double> N(0.0, noise);
  std::vector<Eigen::Vector3d> pts;
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  auto add = [&](double u, double v, double w) {
      pts.emplace_back(c.x() + cy * u - sy * v + N(rng), c.y() + sy * u + cy * v + N(rng), c.z() + w + N(rng));
    };
  for (double u = -size.x() / 2; u <= size.x() / 2 + 1e-9; u += step) {
    for (double v = -size.y() / 2; v <= size.y() / 2 + 1e-9; v += step) {
      if ((u + size.x() / 2) / size.x() <= keep_top_fraction) {
        add(u, v, size.z() / 2);
      }
    }
  }
  for (double v = -size.y() / 2; v <= size.y() / 2 + 1e-9; v += step) {      // side face
    for (double w = -size.z() / 2; w < size.z() / 2 - 0.01; w += step) {
      add(size.x() / 2, v, w);
    }
  }
  return pts;
}
}  // namespace

TEST(BoxFit, RecoversCentreAndYaw)
{
  BoxFitParams p;
  const Eigen::Vector3d c(3.2, 5.5, 0.80);
  for (double yaw : {0.0, 0.3, -0.6, 1.2}) {
    const BoxFit f = fitUprightBox(boxPoints(c, yaw, p.size, 0.002, 0.0005), p);
    ASSERT_TRUE(f.ok);
    EXPECT_NEAR(f.centre.x(), c.x(), 0.003);
    EXPECT_NEAR(f.centre.y(), c.y(), 0.003);
    EXPECT_NEAR(f.centre.z(), c.z(), 0.003);
    // 90-degree symmetric: compare modulo pi/2
    const double d = std::remainder(f.yaw - yaw, M_PI / 2.0);
    EXPECT_NEAR(d, 0.0, 0.03) << "yaw " << yaw;
    EXPECT_FALSE(f.partial);
  }
}

TEST(BoxFit, FlagsAPartiallySeenTopFace)
{
  BoxFitParams p;
  const BoxFit f = fitUprightBox(boxPoints({1, 1, 0.8}, 0.2, p.size, 0.002, 0.0, 0.6), p);
  ASSERT_TRUE(f.ok);
  EXPECT_TRUE(f.partial);
}

TEST(BoxFit, KeepsTheTopHeightWhenTheSideDominates)
{
  // 30 % of the top face in view, but a densely sampled side face: z must still be the top's.
  BoxFitParams p;
  const BoxFit f = fitUprightBox(boxPoints({1, 1, 0.8}, 0.0, p.size, 0.002, 0.0, 0.3), p);
  ASSERT_TRUE(f.ok);
  EXPECT_NEAR(f.centre.z(), 0.8, 0.004);
  EXPECT_TRUE(f.partial);
}

TEST(BoxFit, RejectsTooFewPoints)
{
  BoxFitParams p;
  std::vector<Eigen::Vector3d> few(10, Eigen::Vector3d(1, 1, 1));
  EXPECT_FALSE(fitUprightBox(few, p).ok);
}

TEST(BoxFit, MeanYawWrapsAtNinetyDegrees)
{
  // -44 deg and +44 deg are 2 deg apart modulo 90 deg; their mean is +-45 deg, not 0.
  const double m = meanYawMod90({-44.0 * M_PI / 180.0, 44.0 * M_PI / 180.0});
  EXPECT_NEAR(std::abs(m), M_PI / 4.0, 1e-6);
  EXPECT_NEAR(meanYawMod90({0.1, 0.12}), 0.11, 1e-6);
}
