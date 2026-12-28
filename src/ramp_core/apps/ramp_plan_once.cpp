// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Plan one scenario with one method and print the decision; optionally dump every scored
// candidate to CSV (handy for plots and for checking the planner without ROS).
//
//   ramp_plan_once --config config/ramp_core.yaml --scenario experiments/scenarios/s007.yaml
//                  --method robust [--candidates out.csv] [--trials 500]
#include "ramp_core/config.hpp"
#include "ramp_core/planners.hpp"
#include "ramp_core/scenario.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>

using namespace ramp;

int main(int argc, char ** argv)
{
  std::string config;
  std::string scenario_path;
  std::string method = "robust";
  std::string cand_csv;
  int trials = 0;
  int gen_id = -1;
  uint64_t seed = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {throw std::runtime_error("missing value for " + a);}
        return argv[++i];
      };
    if (a == "--config") {config = next();}
    else if (a == "--scenario") {scenario_path = next();}
    else if (a == "--generate") {gen_id = std::stoi(next());}
    else if (a == "--method") {method = next();}
    else if (a == "--candidates") {cand_csv = next();}
    else if (a == "--trials") {trials = std::stoi(next());}
    else if (a == "--seed") {seed = std::stoull(next());}
    else {
      std::cerr << "usage: ramp_plan_once --config F (--scenario F | --generate ID) "
        "[--method sequential|reachability|robust] [--candidates CSV] [--trials N] [--seed S]\n";
      return 2;
    }
  }

  RobotModel robot;
  PlannerParams params;
  NoiseModel noise;
  ScenarioParams sp;
  if (!config.empty()) {
    loadCoreConfig(config, robot, params, noise);
    loadScenarioParams(YAML::LoadFile(config)["scenarios"], sp);
  }
  Scenario sc = scenario_path.empty() ? generateScenario(std::max(gen_id, 0), seed, sp) :
    loadScenario(scenario_path);

  auto planner = makePlanner(method, robot, sc.scene, params, noise, seed);
  planner->setKeepCandidates(!cand_csv.empty());
  PlanRequest req{sc.start, sc.object, sc.edge};
  const PlanResult r = planner->plan(req);

  std::printf(
    "scenario %d  method %s\n  ok=%d rejected=%d reason=%s\n  goal=(%.3f, %.3f, %.1f deg)\n"
    "  est_success=%.3f manip=%.4f clearance=%.3f nav=%.2f m\n  candidates=%d feasible=%d"
    "  time=%.1f ms\n",
    sc.id, planner->name().c_str(), r.ok, r.rejected, toString(r.reason),
    r.goal.x, r.goal.y, r.goal.theta * 180.0 / M_PI, r.est_success, r.manipulability,
    r.clearance, r.nav_dist, r.n_candidates, r.n_feasible, r.plan_ms);

  if (trials > 0 && (r.ok || r.rejected)) {
    int ok = 0;
    for (int t = 0; t < trials; ++t) {
      Rng rng(seed * 1000003ULL + static_cast<uint64_t>(t) + 77);
      // The estimate is the truth here; this measures execution robustness of the goal only.
      const auto o = simulateExecution(
        robot, sc.scene, params.execution, noise, r.goal, sc.object, sc.object, rng,
        approachAngle(sc.start, r.goal));
      ok += o.success ? 1 : 0;
    }
    std::printf("  simulated success at chosen goal: %d/%d\n", ok, trials);
  }

  if (!cand_csv.empty()) {
    std::ofstream f(cand_csv);
    f << "x,y,theta,nominal_feasible,nominal_reason,manipulability,clearance,nav_dist,score,"
      "est_success,n_samples\n";
    for (const auto & c : r.candidates) {
      f << c.pose.x << "," << c.pose.y << "," << c.pose.theta << "," << c.nominal_feasible << ","
        << toString(c.nominal_reason) << "," << c.manipulability << "," << c.clearance << ","
        << c.nav_dist << "," << c.score << "," << c.est_success << "," << c.n_samples << "\n";
    }
  }
  return 0;
}
