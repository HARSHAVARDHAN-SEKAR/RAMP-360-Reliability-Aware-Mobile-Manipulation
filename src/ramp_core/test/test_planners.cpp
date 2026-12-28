// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/planners.hpp"
#include "ramp_core/scenario.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>

using namespace ramp;

namespace
{
/// Open room with one counter; object 0.20 m behind the edge.
Scenario simpleScenario(double obj_depth = 0.20)
{
  Scenario s;
  s.scene.bounds_min = Vec2(0, 0);
  s.scene.bounds_max = Vec2(8, 6);
  s.scene.boxes.emplace_back("counter", Vec3(2, 5.4, 0), Vec3(6, 6, 0.75));
  s.counter_height = 0.75;
  s.object.position = Vec3(4.0, 5.4 + obj_depth, 0.80);
  s.object.yaw = 0.3;
  s.edge.point = Vec2(2, 5.4);
  s.edge.normal = Vec2(0, -1);
  s.start = Pose2D(4.0, 2.0, 0.0);
  return s;
}
}  // namespace

TEST(Candidates, GridSize)
{
  CandidateParams p;
  p.r_min = 0.5;
  p.r_max = 1.0;
  p.r_step = 0.25;                 // 3 radii
  p.bearing_step_deg = 30.0;       // 12 bearings
  p.heading_offsets_deg = {0.0, 45.0};
  const auto c = generateCandidates(Vec2(1, 1), p);
  EXPECT_EQ(c.size(), 3u * 12u * 2u);
  // Offset 0 faces the object.
  const auto & first = c.front();
  EXPECT_NEAR(wrapAngle(std::atan2(1 - first.y, 1 - first.x) - first.theta), 0.0, 1e-9);
}

TEST(Sequential, StandsOffAlongTheEdgeNormalFacingTheSurface)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  SequentialPlanner A(robot, s.scene, params);
  const PlanResult r = A.plan({s.start, s.object, s.edge});
  EXPECT_TRUE(r.ok);
  EXPECT_NEAR(r.goal.x, 4.0, 1e-9);
  EXPECT_NEAR(r.goal.y, 5.4 - params.seq_edge_standoff, 1e-9);
  EXPECT_NEAR(r.goal.theta, M_PI / 2, 1e-9);
}

TEST(Reachability, FindsANominallyFeasiblePose)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  ReachabilityPlanner B(robot, s.scene, params);
  const PlanResult r = B.plan({s.start, s.object, s.edge});
  ASSERT_TRUE(r.ok);
  EXPECT_GT(r.n_feasible, 0);
  EXPECT_GE(r.clearance, params.execution.grasp.clearance_min);
  EXPECT_FALSE(s.scene.baseCollides(robot, r.goal, params.base_margin));
}

TEST(Robust, RefusesAnObjectOutOfReach)
{
  Scenario s = simpleScenario();
  // 3 m deep counter: object 1.5 m behind the edge cannot be reached from anywhere.
  s.scene.boxes[0] = Box("counter", Vec3(2, 3.0, 0), Vec3(6, 6, 0.75));
  s.object.position = Vec3(4.0, 4.5, 0.80);
  s.edge.point = Vec2(2, 3.0);
  RobotModel robot;
  PlannerParams params;
  NoiseModel noise;
  RobustPlanner C(robot, s.scene, params, noise, 1);
  const PlanResult r = C.plan({s.start, s.object, s.edge});
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.rejected);
  EXPECT_EQ(r.reason, FailReason::NoCandidate);
}

TEST(Robust, WithoutNoiseEveryFeasibleCandidateSucceeds)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  NoiseModel noise;
  noise.exec_sigma_xy = noise.exec_sigma_yaw = 0.0;
  noise.loc_sigma_xy = noise.loc_sigma_yaw = 0.0;
  noise.obj_sigma_xy = noise.obj_sigma_z = 0.0;
  noise.rel_sigma = 0.0;
  RobustPlanner C(robot, s.scene, params, noise, 1);
  const PlanResult r = C.plan({s.start, s.object, s.edge});
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.est_success, 1.0);
}

TEST(Robust, IsDeterministicForAGivenSeed)
{
  const Scenario s = simpleScenario(0.35);
  RobotModel robot;
  PlannerParams params;
  NoiseModel noise;
  RobustPlanner C1(robot, s.scene, params, noise, 99);
  RobustPlanner C2(robot, s.scene, params, noise, 99);
  const PlanResult a = C1.plan({s.start, s.object, s.edge});
  const PlanResult b = C2.plan({s.start, s.object, s.edge});
  EXPECT_DOUBLE_EQ(a.goal.x, b.goal.x);
  EXPECT_DOUBLE_EQ(a.goal.y, b.goal.y);
  EXPECT_DOUBLE_EQ(a.est_success, b.est_success);
}

TEST(Robust, PredictedSuccessMatchesIndependentSimulation)
{
  // The planner's estimate must agree with fresh draws from the same model, otherwise
  // the p_min threshold means nothing.
  const Scenario s = simpleScenario(0.35);
  RobotModel robot;
  PlannerParams params;
  params.mc_stage2 = 600;
  NoiseModel noise;
  noise.exec_sigma_xy = 0.10;
  noise.exec_sigma_yaw = 0.10;
  RobustPlanner C(robot, s.scene, params, noise, 5);
  const PlanResult r = C.plan({s.start, s.object, s.edge});
  ASSERT_GE(r.est_success, 0.0);
  int ok = 0;
  const int n = 2000;
  for (int i = 0; i < n; ++i) {
    Rng rng(123456789ULL + static_cast<uint64_t>(i));
    const ObjectState truth = sampleObjectGivenEstimate(s.object, noise, rng);
    ok += simulateExecution(
      robot, s.scene, params.execution, noise, r.goal, truth, s.object, rng).success ? 1 : 0;
  }
  // Selection bias (we pick the max of noisy estimates) makes the estimate slightly
  // optimistic; with 624 samples it should stay within a few percent.
  EXPECT_NEAR(r.est_success, static_cast<double>(ok) / n, 0.06);
}

TEST(Scenario, YamlRoundTrip)
{
  ScenarioParams p;
  const Scenario a = generateScenario(11, 3, p);
  const auto path = (std::filesystem::temp_directory_path() / "ramp_scenario_test.yaml").string();
  saveScenario(a, path);
  const Scenario b = loadScenario(path);
  std::remove(path.c_str());
  EXPECT_EQ(a.id, b.id);
  ASSERT_EQ(a.scene.boxes.size(), b.scene.boxes.size());
  EXPECT_NEAR(a.object.position.x(), b.object.position.x(), 1e-4);
  EXPECT_NEAR(a.start.theta, b.start.theta, 1e-4);
  EXPECT_EQ(a.has_overhead, b.has_overhead);
}

TEST(Scenario, GenerationIsReproducible)
{
  ScenarioParams p;
  const Scenario a = generateScenario(4, 17, p);
  const Scenario b = generateScenario(4, 17, p);
  EXPECT_DOUBLE_EQ(a.object.position.x(), b.object.position.x());
  EXPECT_EQ(a.scene.boxes.size(), b.scene.boxes.size());
}

TEST(ExecutionModel, ArrivalBiasShiftsTheMeanInTheGoalFrame)
{
  NoiseModel n;
  n.exec_sigma_xy = 0.03;
  n.exec_sigma_yaw = 0.02;
  n.exec_bias_x = -0.08;   // stops short
  n.exec_bias_yaw = 0.01;
  Rng rng(9);
  double sx = 0.0, sy = 0.0, st = 0.0;
  const int N = 20000;
  for (int i = 0; i < N; ++i) {
    const Pose2D e = sampleArrivalError(n, rng);
    sx += e.x;
    sy += e.y;
    st += e.theta;
  }
  EXPECT_NEAR(sx / N, -0.08, 0.002);
  EXPECT_NEAR(sy / N, 0.0, 0.002);
  EXPECT_NEAR(st / N, 0.01, 0.001);
  // Composed in the goal frame: facing +y, stopping short means a smaller y.
  const Pose2D reached = Pose2D(0, 0, M_PI / 2).compose(Pose2D(-0.08, 0, 0));
  EXPECT_NEAR(reached.y, -0.08, 1e-12);
}

TEST(ExecutionModel, ApproachBiasPointsBackAlongTheApproach)
{
  NoiseModel n;
  n.exec_sigma_xy = 0.0;
  n.exec_sigma_yaw = 0.0;
  n.exec_bias_approach = -0.05;
  Rng rng(1);
  // Approaching from the goal's left (approach direction = -90 deg in the goal frame means
  // the robot travelled towards -y): stopping short leaves it at +y.
  const Pose2D e = sampleArrivalError(n, rng, -M_PI / 2);
  EXPECT_NEAR(e.x, 0.0, 1e-12);
  EXPECT_NEAR(e.y, 0.05, 1e-12);
  EXPECT_NEAR(approachAngle(Pose2D(0, 0, 0), Pose2D(0, 2, 1.0)), M_PI / 2, 1e-12);
}

TEST(Scenario, PlaceTaskRoundTrip)
{
  Scenario a = simpleScenario();
  a.place.enabled = true;
  a.place.object = a.object;
  a.place.object.position = Vec3(7.6, 2.1, 0.80);
  a.place.edge.point = Vec2(7.4, 2.1);
  a.place.edge.normal = Vec2(-1, 0);
  a.place.region_half = 0.08;
  const auto path = (std::filesystem::temp_directory_path() / "ramp_place_test.yaml").string();
  saveScenario(a, path);
  const Scenario b = loadScenario(path);
  std::remove(path.c_str());
  ASSERT_TRUE(b.place.enabled);
  EXPECT_NEAR(b.place.object.position.x(), 7.6, 1e-4);
  EXPECT_NEAR(b.place.edge.normal.x(), -1.0, 1e-9);
  EXPECT_NEAR(b.place.region_half, 0.08, 1e-9);
  EXPECT_NEAR(b.place.object.size.z(), a.object.size.z(), 1e-9);
  // Benchmark scenarios have no place section.
  ScenarioParams p;
  const Scenario c = generateScenario(3, 5, p);
  saveScenario(c, path);
  EXPECT_FALSE(loadScenario(path).place.enabled);
  std::remove(path.c_str());
}

TEST(FromHere, ToleranceFactorIsRayleighTimesGaussian)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  ReachabilityPlanner B(robot, s.scene, params);
  const PlanResult r = B.plan({s.start, s.object, s.edge});
  ASSERT_TRUE(r.ok);
  const Vec3 g = s.object.graspPoint(params.execution.grasp_depth);
  const Vec2 p = r.goal.inverseTransformPoint(g.head<2>());
  const Vec3 tcp(p.x(), p.y(), g.z());
  const double yaw = wrapAngle(s.object.yaw - r.goal.theta);

  // A perfect measurement: the grasp is certain if it is feasible.
  const HereEstimate perfect = successFromHere(
    robot, s.scene, params.execution, r.goal, tcp, yaw, 0.0, 0.0);
  EXPECT_TRUE(perfect.grasp.feasible);
  EXPECT_NEAR(perfect.p_success, 1.0, 1e-9);

  // sigma_xy = tolerance: P(r < sigma) = 1 - exp(-1/2) for a Rayleigh radius.
  const double tol = params.execution.tolerance.xy;
  const HereEstimate noisy = successFromHere(
    robot, s.scene, params.execution, r.goal, tcp, yaw, tol, 1e-6);
  EXPECT_NEAR(noisy.p_success, 1.0 - std::exp(-0.5), 1e-6);

  // Out of reach: zero, whatever the measurement quality.
  const HereEstimate far = successFromHere(
    robot, s.scene, params.execution, r.goal, tcp + Vec3(1.5, 0, 0), yaw, 0.0, 0.0);
  EXPECT_FALSE(far.grasp.feasible);
  EXPECT_DOUBLE_EQ(far.p_success, 0.0);
}

TEST(LookPose, PutsTheCameraAboveTheTarget)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  ReachabilityPlanner B(robot, s.scene, params);
  const PlanResult r = B.plan({s.start, s.object, s.edge});
  ASSERT_TRUE(r.ok);
  const Vec3 top = s.object.position + Vec3(0, 0, 0.5 * s.object.size.z());
  const Vec2 p = r.goal.inverseTransformPoint(top.head<2>());
  const Vec3 target(p.x(), p.y(), top.z());
  LookParams look;
  const GraspCheckResult g = checkLookPose(
    robot, s.scene, r.goal, target, 0.0, 0.25, look, params.execution.grasp);
  ASSERT_TRUE(g.feasible);
  // Forward kinematics: camera = flange + (forward, 0, tcp_offset - behind) in the flange frame.
  const Iso3 flange = robot.armBaseInBase() * robot.kin.forward(g.q_grasp);
  const Vec3 cam = flange * Vec3(look.camera_forward, 0.0, robot.tcp_offset - look.camera_behind_tcp);
  EXPECT_NEAR(cam.x(), target.x(), 1e-6);
  EXPECT_NEAR(cam.y(), target.y(), 1e-6);
  EXPECT_NEAR(cam.z(), target.z() + 0.25, 1e-6);
  // Looking down: flange z axis points to -z.
  EXPECT_NEAR(flange.linear().col(2).z(), -1.0, 1e-6);
}

TEST(Clearance, ZeroMarginNoiseFindsDeterministicFeasiblePose)
{
  const Scenario s = simpleScenario();
  RobotModel robot;
  PlannerParams params;
  NoiseModel n;
  n.exec_sigma_xy = n.exec_sigma_yaw = 0.0;
  ClearancePlanner planner(robot, s.scene, params, n);
  auto a = planner.plan({s.start, s.object, s.edge});
  auto b = planner.plan({s.start, s.object, s.edge});
  ASSERT_TRUE(a.ok);
  EXPECT_EQ(a.goal.x, b.goal.x);
  EXPECT_EQ(a.goal.y, b.goal.y);
  EXPECT_GE(a.clearance, params.execution.grasp.clearance_min);
  EXPECT_FALSE(s.scene.baseCollides(robot, a.goal, params.base_margin));
  EXPECT_EQ(a.est_success, -1.0); // deterministic method does not predict probabilities
}
