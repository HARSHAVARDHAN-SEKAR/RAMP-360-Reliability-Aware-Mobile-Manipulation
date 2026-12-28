// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Stochastic model of what happens between "the planner picked base pose G" and
// "the gripper closes".  The same model is used in two places:
//   * inside the robust planner, to estimate P(success | G) by Monte Carlo, and
//   * in the benchmark, with independent random numbers, to score every method.
//
// Error sources (all zero-mean Gaussian unless stated):
//   exec_*  where Nav2 really stops relative to the goal: Gaussian noise in the goal frame
//           (clipped at the goal-checker tolerance) plus biases.  The important one is
//           exec_bias_approach: Nav2's stateful goal checker accepts the FIRST pose inside its
//           tolerance circle, so the robot stops short along the direction it arrived from
//           (measured in Gazebo, see results/gazebo/).  Dominant term.
//   loc_*   localisation error at arrival (only matters in open-loop mode).
//   obj_*   error of the object estimate available BEFORE driving (what the planner uses).
//   rel_*   error of re-perceiving the object from the arrival pose (closed-loop mode).
#pragma once

#include "ramp_core/grasp_check.hpp"
#include "ramp_core/robot_model.hpp"
#include "ramp_core/scene.hpp"
#include "ramp_core/types.hpp"

#include <limits>
#include <random>

namespace ramp
{

using Rng = std::mt19937_64;

struct NoiseModel
{
  double exec_sigma_xy{0.05};
  double exec_sigma_yaw{0.05};
  double exec_clip_xy{0.25};    ///< Nav2 SimpleGoalChecker xy_goal_tolerance
  double exec_clip_yaw{0.25};   ///< Nav2 SimpleGoalChecker yaw_goal_tolerance
  double exec_bias_x{0.0};      ///< mean arrival error along the goal heading (<0: stops short)
  double exec_bias_y{0.0};      ///< mean arrival error to the goal's left
  double exec_bias_yaw{0.0};
  double exec_bias_approach{0.0};  ///< along the approach direction (<0: stops short)
  double loc_sigma_xy{0.03};
  double loc_sigma_yaw{0.02};
  double obj_sigma_xy{0.02};
  double obj_sigma_z{0.01};
  double rel_sigma{0.005};
  /// true: re-perceive the object from the arrival pose before reaching (closed loop).
  /// false: reach for the pre-drive estimate using the localisation estimate (open loop).
  bool reperceive{true};
};

struct GraspTolerance
{
  double xy{0.02};   ///< [m] lateral TCP error the gripper opening can absorb
  double z{0.02};    ///< [m] vertical TCP error the finger length can absorb
};

struct ExecutionParams
{
  GraspCheckParams grasp;
  GraspTolerance tolerance;
  double grasp_depth{0.03};   ///< grasp point below the object's top face
};

struct ExecutionOutcome
{
  bool success{false};
  FailReason reason{FailReason::None};
  Pose2D base_reached;
  double grasp_error_xy{0.0};
  double clearance{0.0};
  double manipulability{0.0};
};

/// Direction of the final approach to `goal` when driving from `from` (straight-line proxy
/// for the end of the Nav2 path); the goal heading if the two coincide.
double approachAngle(const Pose2D & from, const Pose2D & goal);

/// Arrival error (in the goal frame).  `approach_in_goal` is the approach direction
/// expressed in the goal frame (0 = arriving along the goal heading).
Pose2D sampleArrivalError(const NoiseModel & n, Rng & rng, double approach_in_goal = 0.0);
/// A hypothesis of the true object given its estimate (planner's belief).
ObjectState sampleObjectGivenEstimate(const ObjectState & estimate, const NoiseModel & n, Rng & rng);

/// Reliability of attempting the grasp from where the base already stands (the supervisor's
/// check after the wrist camera has measured the object).
///   P = [grasp feasible at the measured target: IK, limits, manipulability, clearance]
///       x P(|e_xy| < tol_xy) x P(|e_z| < tol_z)
/// with the measurement error e ~ N(0, diag(sigma_xy^2, sigma_xy^2, sigma_z^2)) relative to
/// the base.  Localisation error does not enter: object and arm are both measured from the
/// base.  Closed form, no sampling.
struct HereEstimate
{
  double p_success{0.0};
  double p_tolerance{0.0};      ///< the second and third factor
  GraspCheckResult grasp;       ///< the first factor (feasible / reason / IK solution)
};
HereEstimate successFromHere(
  const RobotModel & robot, const Scene & scene, const ExecutionParams & params,
  const Pose2D & base, const Vec3 & tcp_in_base, double yaw_in_base, double sigma_xy,
  double sigma_z);

/// Simulate one execution from base goal `goal`.
/// @param object_true      where the object really is
/// @param object_believed  the pre-drive estimate the robot planned with
/// @param approach_world   final approach direction in the map frame (see approachAngle);
///                         NaN = along the goal heading
ExecutionOutcome simulateExecution(
  const RobotModel & robot, const Scene & scene, const ExecutionParams & params,
  const NoiseModel & noise, const Pose2D & goal,
  const ObjectState & object_true, const ObjectState & object_believed, Rng & rng,
  double approach_world = std::numeric_limits<double>::quiet_NaN());

}  // namespace ramp
