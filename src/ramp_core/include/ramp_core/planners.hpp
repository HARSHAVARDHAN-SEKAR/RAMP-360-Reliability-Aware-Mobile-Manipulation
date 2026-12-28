// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Three base-placement strategies, compared in the benchmark:
//   A  SequentialPlanner   - fixed stand-off in front of the surface edge (common default)
//   B  ReachabilityPlanner - best nominally feasible candidate (reachability-map style)
//   C  RobustPlanner       - maximise the Monte-Carlo estimate of P(success); refuse the
//                            task if the best estimate is below p_min (chance constraint)
// Related work: C is an implementation of the idea behind Action-Related Places
// (Stulp, Fedrizzi, Moesenlechner & Beetz, JAIR 43, 2012), with an analytic success model
// instead of a learned one.
#pragma once

#include "ramp_core/execution_model.hpp"
#include "ramp_core/grasp_check.hpp"
#include "ramp_core/robot_model.hpp"
#include "ramp_core/scene.hpp"
#include "ramp_core/types.hpp"

#include <memory>
#include <string>
#include <vector>

namespace ramp
{

struct CandidateParams
{
  double r_min{0.45};              ///< [m] object -> base_link distance
  double r_max{1.05};
  double r_step{0.075};
  double bearing_step_deg{15.0};
  std::vector<double> heading_offsets_deg{-60.0, -30.0, 0.0, 30.0, 60.0};
};

/// Ring of base poses around the object; heading offset 0 = facing the object.
std::vector<Pose2D> generateCandidates(const Vec2 & object_xy, const CandidateParams & p);

struct PlannerParams
{
  CandidateParams candidates;
  ExecutionParams execution;
  double base_margin{0.05};          ///< [m] footprint inflation for candidate admission
  double seq_edge_standoff{0.40};    ///< [m] base_link distance from the edge (method A)
  double nav_weight{0.10};           ///< score penalty per metre driven (method B tie-breaks)
  double manip_ref{0.06};            ///< manipulability that counts as "fully conditioned"
  int mc_stage1{24};                 ///< Monte Carlo samples per candidate, first pass
  int mc_stage2{200};                ///< additional samples for the survivors
  int keep_stage2{10};               ///< survivors of the first pass
  double p_min{0.80};                ///< refuse the task below this predicted success
  double tie_eps{0.03};              ///< success estimates closer than this count as a tie
};

struct PlanRequest
{
  Pose2D start;
  ObjectState object_estimate;
  SurfaceEdge edge;
};

struct CandidateScore
{
  Pose2D pose;
  bool nominal_feasible{false};
  FailReason nominal_reason{FailReason::None};
  double manipulability{0.0};
  double clearance{0.0};
  double nav_dist{0.0};
  double score{0.0};             ///< reachability score (method B)
  double est_success{-1.0};      ///< Monte Carlo estimate (method C), -1 if not evaluated
  int n_samples{0};
};

struct PlanResult
{
  bool ok{false};          ///< a goal was produced and the method chose to attempt it
  bool rejected{false};    ///< the method refused (no candidate, or predicted success low)
  FailReason reason{FailReason::None};
  Pose2D goal;
  double est_success{-1.0};
  double nav_dist{0.0};
  double manipulability{0.0};
  double clearance{0.0};
  double plan_ms{0.0};
  int n_candidates{0};
  int n_feasible{0};
  std::vector<CandidateScore> candidates;   ///< filled when keep_candidates is set
};

class Planner
{
public:
  Planner(const RobotModel & robot, const Scene & scene, const PlannerParams & params)
  : robot_(robot), scene_(scene), params_(params) {}
  virtual ~Planner() = default;
  virtual std::string name() const = 0;
  virtual PlanResult plan(const PlanRequest & req) = 0;
  void setKeepCandidates(bool keep) {keep_candidates_ = keep;}

protected:
  /// Admissible candidates (inside bounds, footprint clear) with nominal grasp checks.
  std::vector<CandidateScore> scoreNominal(const PlanRequest & req) const;
  CandidateScore evaluateNominal(const Pose2D & pose, const PlanRequest & req) const;

  const RobotModel & robot_;
  const Scene & scene_;
  PlannerParams params_;
  bool keep_candidates_{false};
};

class SequentialPlanner : public Planner
{
public:
  using Planner::Planner;
  std::string name() const override {return "A_sequential";}
  PlanResult plan(const PlanRequest & req) override;
};

class ReachabilityPlanner : public Planner
{
public:
  using Planner::Planner;
  std::string name() const override {return "B_reachability";}
  PlanResult plan(const PlanRequest & req) override;
};

/// Deterministic comparison: fixed measured bias and axial/yaw margins, no Monte Carlo.
class ClearancePlanner : public Planner
{
public:
  ClearancePlanner(const RobotModel & robot, const Scene & scene,
    const PlannerParams & params, const NoiseModel & noise)
  : Planner(robot, scene, params), noise_(noise) {}
  std::string name() const override {return "D_clearance";}
  PlanResult plan(const PlanRequest & req) override;
private:
  NoiseModel noise_;
};

class RobustPlanner : public Planner
{
public:
  RobustPlanner(
    const RobotModel & robot, const Scene & scene, const PlannerParams & params,
    const NoiseModel & assumed_noise, uint64_t seed, std::string label = "C_robust")
  : Planner(robot, scene, params), noise_(assumed_noise), seed_(seed), label_(std::move(label)) {}
  std::string name() const override {return label_;}
  PlanResult plan(const PlanRequest & req) override;
  void setSeed(uint64_t seed) {seed_ = seed;}
  void setNoise(const NoiseModel & n) {noise_ = n;}

private:
  /// Run samples [first, first + n) of the common-random-number stream on one candidate.
  int countSuccesses(const Pose2D & goal, const PlanRequest & req, int first, int n) const;

  NoiseModel noise_;
  uint64_t seed_;
  std::string label_;
};

std::unique_ptr<Planner> makePlanner(
  const std::string & method, const RobotModel & robot, const Scene & scene,
  const PlannerParams & params, const NoiseModel & noise, uint64_t seed);

}  // namespace ramp
