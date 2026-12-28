// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/ur_kinematics.hpp"

#include <gtest/gtest.h>

#include <random>

using namespace ramp;

namespace
{
Joints randomJoints(std::mt19937 & g)
{
  std::uniform_real_distribution<double> u(-M_PI, M_PI);
  Joints q;
  for (auto & v : q) {
    v = u(g);
  }
  return q;
}

double maxAngleError(const Joints & a, const Joints & b)
{
  double e = 0.0;
  for (int i = 0; i < 6; ++i) {
    e = std::max(e, std::abs(wrapAngle(a[i] - b[i])));
  }
  return e;
}
}  // namespace

TEST(Kinematics, ZeroPoseMatchesPublishedUR5eGeometry)
{
  // At q = 0 the UR5e flange is at (a2 + a3, -(d4 + d6), d1 - d5) in the DH base frame.
  URKinematics k;
  const Vec3 p = k.forward({0, 0, 0, 0, 0, 0}).translation();
  EXPECT_NEAR(p.x(), -0.425 - 0.3922, 1e-9);
  EXPECT_NEAR(p.y(), -(0.1333 + 0.0996), 1e-9);
  EXPECT_NEAR(p.z(), 0.1625 - 0.0997, 1e-9);
}

TEST(Kinematics, InverseRecoversTheOriginalConfiguration)
{
  URKinematics k;
  std::mt19937 g(42);
  for (int n = 0; n < 5000; ++n) {
    const Joints q = randomJoints(g);
    const auto sols = k.inverse(k.forward(q));
    bool found = false;
    for (int b = 0; b < 8; ++b) {
      if (sols.valid[b] && maxAngleError(sols.q[b], q) < 1e-6) {
        found = true;
      }
    }
    ASSERT_TRUE(found) << "configuration " << n << " not recovered";
  }
}

TEST(Kinematics, EverySolutionReproducesThePose)
{
  URKinematics k;
  std::mt19937 g(7);
  for (int n = 0; n < 2000; ++n) {
    const Iso3 T = k.forward(randomJoints(g));
    const auto sols = k.inverse(T);
    for (int b = 0; b < 8; ++b) {
      if (!sols.valid[b]) {
        continue;
      }
      const Iso3 Tb = k.forward(sols.q[b]);
      EXPECT_LT((Tb.translation() - T.translation()).norm(), 1e-6);
      EXPECT_LT((Tb.linear() - T.linear()).norm(), 1e-6);
    }
  }
}

TEST(Kinematics, UnreachablePoseHasNoSolution)
{
  URKinematics k;
  Iso3 T = Iso3::Identity();
  T.translation() = Vec3(2.0, 0.0, 0.3);   // far beyond the 0.85 m reach
  EXPECT_EQ(k.inverse(T).count(), 0);
}

TEST(Kinematics, JacobianMatchesFiniteDifferences)
{
  URKinematics k;
  std::mt19937 g(3);
  const double h = 1e-7;
  for (int n = 0; n < 50; ++n) {
    const Joints q = randomJoints(g);
    const auto J = k.jacobian(q);
    const Iso3 T = k.forward(q);
    for (int i = 0; i < 6; ++i) {
      Joints qp = q;
      qp[i] += h;
      const Iso3 Tp = k.forward(qp);
      const Vec3 v = (Tp.translation() - T.translation()) / h;
      const Eigen::Matrix3d dR = (Tp.linear() * T.linear().transpose() - Eigen::Matrix3d::Identity()) / h;
      const Vec3 w(dR(2, 1), dR(0, 2), dR(1, 0));
      EXPECT_LT((v - J.block<3, 1>(0, i)).norm(), 1e-5);
      EXPECT_LT((w - J.block<3, 1>(3, i)).norm(), 1e-5);
    }
  }
}

TEST(Kinematics, ManipulabilityVanishesAtWristSingularity)
{
  URKinematics k;
  // q5 = 0 aligns joint 4 and joint 6 axes.
  EXPECT_LT(k.manipulability({0.3, -1.2, 1.4, -0.5, 0.0, 0.4}), 1e-9);
  EXPECT_GT(k.manipulability({0.3, -1.2, 1.4, -0.5, 1.2, 0.4}), 1e-3);
}

TEST(Angles, WrapIntoHalfOpenInterval)
{
  EXPECT_NEAR(wrapAngle(3 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(wrapAngle(-M_PI), M_PI, 1e-12);
  EXPECT_NEAR(wrapAngle(0.25), 0.25, 1e-12);
  EXPECT_NEAR(wrapAngle(-7.0), -7.0 + 2 * M_PI, 1e-12);
}
