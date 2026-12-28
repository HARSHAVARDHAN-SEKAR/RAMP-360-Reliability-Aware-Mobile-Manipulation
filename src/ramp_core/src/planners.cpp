// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/planners.hpp"

#include <algorithm>
#include <chrono>
#include <numeric>
#include <stdexcept>

namespace ramp
{

namespace
{
using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

/// splitmix64: decorrelates seeds that differ by small integers.
uint64_t mix(uint64_t x)
{
  x += 0x9E3779B97F4A7C15ULL;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
  return x ^ (x >> 31);
}
}  // namespace

std::vector<Pose2D> generateCandidates(const Vec2 & obj, const CandidateParams & p)
{
  std::vector<Pose2D> out;
  const int n_bearing = std::max(1, static_cast<int>(std::round(360.0 / p.bearing_step_deg)));
  for (double r = p.r_min; r <= p.r_max + 1e-9; r += p.r_step) {
    for (int k = 0; k < n_bearing; ++k) {
      const double beta = 2.0 * M_PI * k / n_bearing;
      const Vec2 b = obj + r * Vec2(std::cos(beta), std::sin(beta));
      const double facing = std::atan2(obj.y() - b.y(), obj.x() - b.x());
      for (double off : p.heading_offsets_deg) {
        out.emplace_back(b.x(), b.y(), wrapAngle(facing + off * M_PI / 180.0));
      }
    }
  }
  return out;
}

CandidateScore Planner::evaluateNominal(const Pose2D & pose, const PlanRequest & req) const
{
  CandidateScore c;
  c.pose = pose;
  c.nav_dist = req.start.distanceTo(pose);
  const Vec3 g = req.object_estimate.graspPoint(params_.execution.grasp_depth);
  const Vec2 p = pose.inverseTransformPoint(g.head<2>());
  const GraspCheckResult r = checkTopDownGrasp(
    robot_, scene_, pose, Vec3(p.x(), p.y(), g.z()),
    wrapAngle(req.object_estimate.yaw - pose.theta), params_.execution.grasp, false);
  c.nominal_feasible = r.feasible;
  c.nominal_reason = r.reason;
  c.manipulability = r.manipulability;
  c.clearance = r.clearance;
  c.score = std::min(r.manipulability / params_.manip_ref, 1.0) - params_.nav_weight * c.nav_dist;
  return c;
}

std::vector<CandidateScore> Planner::scoreNominal(const PlanRequest & req) const
{
  std::vector<CandidateScore> out;
  for (const auto & pose : generateCandidates(
      req.object_estimate.position.head<2>(), params_.candidates))
  {
    if (scene_.baseCollides(robot_, pose, params_.base_margin)) {
      continue;
    }
    out.push_back(evaluateNominal(pose, req));
  }
  return out;
}

// ---------------------------------------------------------------- A: sequential
PlanResult SequentialPlanner::plan(const PlanRequest & req)
{
  const auto t0 = Clock::now();
  PlanResult res;
  const Vec2 n = req.edge.normal.normalized();
  const Vec2 o = req.object_estimate.position.head<2>();
  const Vec2 on_edge = o - (o - req.edge.point).dot(n) * n;
  const Vec2 b = on_edge + params_.seq_edge_standoff * n;
  res.goal = Pose2D(b.x(), b.y(), std::atan2(-n.y(), -n.x()));
  const CandidateScore c = evaluateNominal(res.goal, req);
  res.ok = true;   // the sequential pipeline always attempts
  res.nav_dist = c.nav_dist;
  res.manipulability = c.manipulability;
  res.clearance = c.clearance;
  res.n_candidates = 1;
  res.n_feasible = c.nominal_feasible ? 1 : 0;
  if (keep_candidates_) {
    res.candidates.push_back(c);
  }
  res.plan_ms = msSince(t0);
  return res;
}

// ---------------------------------------------------------------- B: reachability
PlanResult ReachabilityPlanner::plan(const PlanRequest & req)
{
  const auto t0 = Clock::now();
  PlanResult res;
  auto cands = scoreNominal(req);
  res.n_candidates = static_cast<int>(cands.size());
  const CandidateScore * best = nullptr;
  for (const auto & c : cands) {
    if (!c.nominal_feasible) {
      continue;
    }
    ++res.n_feasible;
    if (!best || c.score > best->score) {
      best = &c;
    }
  }
  if (!best) {
    res.rejected = true;
    res.reason = FailReason::NoCandidate;
  } else {
    res.ok = true;
    res.goal = best->pose;
    res.nav_dist = best->nav_dist;
    res.manipulability = best->manipulability;
    res.clearance = best->clearance;
  }
  if (keep_candidates_) {
    res.candidates = std::move(cands);
  }
  res.plan_ms = msSince(t0);
  return res;
}

// Deterministic, bias-aware margin baseline. All sampled envelope points must
// satisfy the existing geometric tests. This is NOT a continuous safety guarantee.
PlanResult ClearancePlanner::plan(const PlanRequest & req)
{
  const auto t0 = Clock::now();
  PlanResult res;
  auto cands = scoreNominal(req);
  res.n_candidates = static_cast<int>(cands.size());
  const CandidateScore * best = nullptr;
  for (auto & c : cands) {
    if (!c.nominal_feasible) {continue;}
    const double beta = wrapAngle(approachAngle(req.start, c.pose) - c.pose.theta);
    const Pose2D bias(noise_.exec_bias_x + noise_.exec_bias_approach * std::cos(beta),
      noise_.exec_bias_y + noise_.exec_bias_approach * std::sin(beta), noise_.exec_bias_yaw);
    const double d = noise_.exec_sigma_xy;
    const double a = noise_.exec_sigma_yaw;
    const std::vector<Pose2D> offsets{{0,0,0},{d,0,0},{-d,0,0},{0,d,0},{0,-d,0},
      {0,0,a},{0,0,-a}};
    bool feasible = true;
    double clearance = c.clearance, manip = c.manipulability;
    for (const auto & offset : offsets) {
      const Pose2D reached = c.pose.compose(Pose2D(bias.x + offset.x,
        bias.y + offset.y, bias.theta + offset.theta));
      if (scene_.baseCollides(robot_, reached, params_.base_margin)) {
        feasible = false; break;
      }
      const auto check = evaluateNominal(reached, req);
      if (!check.nominal_feasible) {feasible = false; break;}
      clearance = std::min(clearance, check.clearance);
      manip = std::min(manip, check.manipulability);
    }
    if (!feasible) {continue;}
    ++res.n_feasible;
    c.score = std::min(manip / params_.manip_ref, 1.0) +
      std::min(clearance / 0.10, 1.0) - params_.nav_weight * c.nav_dist;
    c.clearance = clearance;
    c.manipulability = manip;
    if (!best || c.score > best->score) {best = &c;}
  }
  if (best) {
    res.ok = true;
    res.goal = best->pose;
    res.nav_dist = best->nav_dist;
    res.manipulability = best->manipulability;
    res.clearance = best->clearance;
  } else {
    res.rejected = true;
    res.reason = FailReason::NoCandidate;
  }
  if (keep_candidates_) {res.candidates = std::move(cands);}
  res.plan_ms = msSince(t0);
  return res;
}

// ---------------------------------------------------------------- C: robust
int RobustPlanner::countSuccesses(
  const Pose2D & goal, const PlanRequest & req, int first, int n) const
{
  int s = 0;
  for (int i = first; i < first + n; ++i) {
    // Sample i uses the same stream for every candidate: common random numbers make the
    // comparison between candidates far less noisy than independent draws would.
    Rng rng(mix(seed_ ^ mix(static_cast<uint64_t>(i))));
    const ObjectState hypothesis = sampleObjectGivenEstimate(req.object_estimate, noise_, rng);
    const ExecutionOutcome o = simulateExecution(
      robot_, scene_, params_.execution, noise_, goal, hypothesis, req.object_estimate, rng,
      approachAngle(req.start, goal));
    s += o.success ? 1 : 0;
  }
  return s;
}

PlanResult RobustPlanner::plan(const PlanRequest & req)
{
  const auto t0 = Clock::now();
  PlanResult res;
  auto cands = scoreNominal(req);
  res.n_candidates = static_cast<int>(cands.size());

  std::vector<int> feas;
  for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
    if (cands[i].nominal_feasible) {
      feas.push_back(i);
    }
  }
  res.n_feasible = static_cast<int>(feas.size());
  if (feas.empty()) {
    res.rejected = true;
    res.reason = FailReason::NoCandidate;
    if (keep_candidates_) {
      res.candidates = std::move(cands);
    }
    res.plan_ms = msSince(t0);
    return res;
  }

  // Successive halving: a cheap pass over every feasible candidate, then a long pass
  // over the most promising ones.
  std::vector<int> succ(cands.size(), 0);
  for (int i : feas) {
    succ[i] = countSuccesses(cands[i].pose, req, 0, params_.mc_stage1);
    cands[i].n_samples = params_.mc_stage1;
    cands[i].est_success = static_cast<double>(succ[i]) / params_.mc_stage1;
  }
  std::sort(
    feas.begin(), feas.end(), [&](int a, int b) {
      if (cands[a].est_success != cands[b].est_success) {
        return cands[a].est_success > cands[b].est_success;
      }
      return cands[a].score > cands[b].score;
    });
  const int keep = std::min<int>(params_.keep_stage2, static_cast<int>(feas.size()));
  for (int k = 0; k < keep; ++k) {
    const int i = feas[k];
    succ[i] += countSuccesses(cands[i].pose, req, params_.mc_stage1, params_.mc_stage2);
    cands[i].n_samples = params_.mc_stage1 + params_.mc_stage2;
    cands[i].est_success = static_cast<double>(succ[i]) / cands[i].n_samples;
  }

  // Highest estimated success among the refined candidates; ties broken by the
  // reachability score (shorter drive, better conditioning).
  double p_best = -1.0;
  for (int k = 0; k < keep; ++k) {
    p_best = std::max(p_best, cands[feas[k]].est_success);
  }
  int chosen = -1;
  for (int k = 0; k < keep; ++k) {
    const int i = feas[k];
    if (cands[i].est_success >= p_best - params_.tie_eps &&
      (chosen < 0 || cands[i].score > cands[chosen].score))
    {
      chosen = i;
    }
  }

  const auto & c = cands[chosen];
  res.goal = c.pose;
  res.est_success = c.est_success;
  res.nav_dist = c.nav_dist;
  res.manipulability = c.manipulability;
  res.clearance = c.clearance;
  if (c.est_success < params_.p_min) {
    res.rejected = true;
    res.reason = FailReason::Rejected;
  } else {
    res.ok = true;
  }
  if (keep_candidates_) {
    res.candidates = std::move(cands);
  }
  res.plan_ms = msSince(t0);
  return res;
}

std::unique_ptr<Planner> makePlanner(
  const std::string & method, const RobotModel & robot, const Scene & scene,
  const PlannerParams & params, const NoiseModel & noise, uint64_t seed)
{
  if (method == "sequential" || method == "A") {
    return std::make_unique<SequentialPlanner>(robot, scene, params);
  }
  if (method == "reachability" || method == "B") {
    return std::make_unique<ReachabilityPlanner>(robot, scene, params);
  }
  if (method == "clearance" || method == "D") {
    return std::make_unique<ClearancePlanner>(robot, scene, params, noise);
  }
  if (method == "robust" || method == "C") {
    return std::make_unique<RobustPlanner>(robot, scene, params, noise, seed);
  }
  throw std::invalid_argument("unknown planner method: " + method);
}

}  // namespace ramp
