// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/scene.hpp"

#include <gtest/gtest.h>

using namespace ramp;

TEST(Pose2D, ComposeWithInverseIsIdentity)
{
  const Pose2D a(1.2, -0.7, 2.5);
  const Pose2D id = a.compose(a.inverse());
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.theta, 0.0, 1e-12);
  const Vec2 p(0.3, 0.4);
  EXPECT_LT((a.inverseTransformPoint(a.transformPoint(p)) - p).norm(), 1e-12);
}

TEST(Box, SignedDistance)
{
  const Box b("b", Vec3(0, 0, 0), Vec3(1, 1, 1));
  EXPECT_NEAR(b.signedDistance(Vec3(0.5, 0.5, 0.5)), -0.5, 1e-12);
  EXPECT_NEAR(b.signedDistance(Vec3(2.0, 0.5, 0.5)), 1.0, 1e-12);
  EXPECT_NEAR(b.signedDistance(Vec3(2.0, 2.0, 0.5)), std::sqrt(2.0), 1e-12);
}

TEST(Collision, OrientedRectangleAgainstBox)
{
  // 0.6 x 0.5 rectangle; box face at x = 1.0.
  const Vec2 bmin(1.0, -1.0);
  const Vec2 bmax(2.0, 1.0);
  EXPECT_FALSE(orientedRectOverlapsAabb(Vec2(0.65, 0.0), 0.0, 0.3, 0.25, bmin, bmax));
  EXPECT_TRUE(orientedRectOverlapsAabb(Vec2(0.75, 0.0), 0.0, 0.3, 0.25, bmin, bmax));
  // Rotating by 45 degrees makes the half-diagonal reach further.
  EXPECT_TRUE(orientedRectOverlapsAabb(Vec2(0.65, 0.0), M_PI / 4, 0.3, 0.25, bmin, bmax));
  // Diagonal near-miss that only the rectangle's own axes can separate.
  EXPECT_FALSE(orientedRectOverlapsAabb(Vec2(0.55, 1.45), M_PI / 4, 0.3, 0.05, bmin, bmax));
}

TEST(Collision, BaseRespectsBoundsAndMargin)
{
  RobotModel robot;
  Scene scene;
  scene.bounds_min = Vec2(0, 0);
  scene.bounds_max = Vec2(5, 5);
  scene.boxes.emplace_back("counter", Vec3(0, 4.0, 0), Vec3(5, 5, 0.75));
  EXPECT_FALSE(scene.baseCollides(robot, Pose2D(2.5, 3.5, M_PI / 2), 0.0));   // front at 3.80
  EXPECT_TRUE(scene.baseCollides(robot, Pose2D(2.5, 3.5, M_PI / 2), 0.25));   // inflated
  EXPECT_TRUE(scene.baseCollides(robot, Pose2D(0.1, 2.0, 0.0), 0.0));         // out of bounds
}

TEST(Collision, LowBoxDoesNotBlockTheBaseButBlocksTheArmBelowIt)
{
  RobotModel robot;
  Scene scene;
  // Overhead board above the base: the footprint fits under it.
  scene.boxes.emplace_back("board", Vec3(-1, -1, 1.6), Vec3(1, 1, 1.65));
  EXPECT_FALSE(scene.baseCollides(robot, Pose2D(0, 0, 0), 0.05));
  // Arm stretched straight up (q2 = -pi/2) reaches into it.
  const Joints up{0.0, -M_PI / 2, 0.0, -M_PI / 2, 0.0, 0.0};
  EXPECT_LT(scene.armClearance(robot, Pose2D(0, 0, 0), up), 0.0);
}

TEST(Collision, ArmDetectsItsOwnDeckAndTheFloor)
{
  RobotModel robot;
  Scene empty;
  // Folded elbow-up "ready" pose, well clear of everything.
  const Joints ready{0.0, -1.6, 1.4, -1.4, -1.57, 0.0};
  EXPECT_GT(empty.armClearance(robot, Pose2D(), ready), 0.05);
  // Upper arm swung down and back over the deck.
  const Joints into_deck{0.0, 0.9, 0.3, 0.0, 1.57, 0.0};
  EXPECT_LT(empty.armClearance(robot, Pose2D(), into_deck), 0.0);
}
