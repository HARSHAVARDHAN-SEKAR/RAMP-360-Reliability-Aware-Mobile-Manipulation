// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Kinematic Monte Carlo benchmark (no simulator).  For every scenario x episode x noise
// level x mode, each method plans from the SAME object estimate and its goal is executed
// with the SAME random disturbances (common random numbers), so differences between
// methods are not sampling noise.
//
//   ramp_benchmark --config config/ramp_core.yaml --experiment experiments/benchmark.yaml
//                  --out results/kinematic [--threads 4] [--scenarios N] [--episodes N]
#include "ramp_core/config.hpp"
#include "ramp_core/planners.hpp"
#include "ramp_core/scenario.hpp"

#include <yaml-cpp/yaml.h>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace ramp;
namespace fs = std::filesystem;

namespace
{
uint64_t mix(uint64_t x)
{
  x += 0x9E3779B97F4A7C15ULL;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
  return x ^ (x >> 31);
}
uint64_t key(uint64_t a, uint64_t b, uint64_t c = 0, uint64_t d = 0, uint64_t e = 0)
{
  return mix(a ^ mix(b ^ mix(c ^ mix(d ^ mix(e)))));
}

struct Level
{
  std::string name;
  double exec_sigma_xy{0.0};
  double exec_sigma_yaw{0.0};
  double exec_bias_x{0.0};   ///< levels define their own bias (default 0), independent of the config
  double exec_bias_y{0.0};
  double exec_bias_yaw{0.0};
  double exec_bias_approach{0.0};
};

struct Row
{
  int scenario;
  bool has_overhead;
  int n_clutter;
  double obj_depth;
  bool solvable;
  std::string mode;
  std::string level;
  double exec_sigma;
  int episode;
  std::string method;
  PlanResult plan;
  bool attempted;
  ExecutionOutcome exec;
  int shadow_success{-1};   ///< refused goals of C are executed anyway, for calibration only
};

std::string fmt(double v, int prec = 4)
{
  std::ostringstream o;
  o << std::fixed << std::setprecision(prec) << v;
  return o.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path;
  std::string experiment_path;
  std::string out_dir = "results/kinematic";
  int threads = 0;
  int n_scen_override = -1;
  int n_ep_override = -1;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {throw std::runtime_error("missing value for " + a);}
        return argv[++i];
      };
    if (a == "--config") {config_path = next();}
    else if (a == "--experiment") {experiment_path = next();}
    else if (a == "--out") {out_dir = next();}
    else if (a == "--threads") {threads = std::stoi(next());}
    else if (a == "--scenarios") {n_scen_override = std::stoi(next());}
    else if (a == "--episodes") {n_ep_override = std::stoi(next());}
    else {
      std::cerr << "usage: ramp_benchmark --config F --experiment F [--out DIR] [--threads N]"
        " [--scenarios N] [--episodes N]\n";
      return 2;
    }
  }
  if (config_path.empty() || experiment_path.empty()) {
    std::cerr << "--config and --experiment are required\n";
    return 2;
  }

  RobotModel robot;
  PlannerParams params;
  NoiseModel base_noise;
  ScenarioParams scen_params;
  loadCoreConfig(config_path, robot, params, base_noise);
  loadScenarioParams(YAML::LoadFile(config_path)["scenarios"], scen_params);

  const YAML::Node ex = YAML::LoadFile(experiment_path);
  // The experiment may pin noise values, so its results do not change when the config's
  // noise model is later updated with measured values.
  loadNoiseModel(ex["noise"], base_noise);
  const uint64_t seed = ex["seed"].as<uint64_t>(2026);
  const int n_scen = n_scen_override > 0 ? n_scen_override : ex["n_scenarios"].as<int>(60);
  const int n_ep = n_ep_override > 0 ? n_ep_override : ex["episodes_per_scenario"].as<int>(8);
  std::vector<std::string> modes = ex["modes"].as<std::vector<std::string>>();
  std::vector<std::string> methods = ex["methods"].as<std::vector<std::string>>();
  std::vector<Level> levels;
  for (const auto & l : ex["levels"]) {
    levels.push_back({l["name"].as<std::string>(), l["exec_sigma_xy"].as<double>(),
        l["exec_sigma_yaw"].as<double>(), l["exec_bias_x"].as<double>(0.0),
        l["exec_bias_y"].as<double>(0.0), l["exec_bias_yaw"].as<double>(0.0),
        l["exec_bias_approach"].as<double>(0.0)});
  }
  const std::string fixed_level = ex["fixed_model_level"].as<std::string>("L2");
  Level fixed{"", base_noise.exec_sigma_xy, base_noise.exec_sigma_yaw, 0.0, 0.0, 0.0, 0.0};
  for (const auto & l : levels) {
    if (l.name == fixed_level) {
      fixed = l;
    }
  }

#ifdef _OPENMP
  if (threads > 0) {
    omp_set_num_threads(threads);
  }
#endif

  fs::create_directories(fs::path(out_dir) / "scenarios");
  std::vector<Scenario> scenarios;
  std::vector<bool> solvable(n_scen, false);
  for (int s = 0; s < n_scen; ++s) {
    scenarios.push_back(generateScenario(s, seed, scen_params));
    std::ostringstream name;
    name << "s" << std::setw(3) << std::setfill('0') << s << ".yaml";
    saveScenario(scenarios.back(), (fs::path(out_dir) / "scenarios" / name.str()).string());
  }

  const auto t0 = std::chrono::steady_clock::now();
  std::vector<std::vector<Row>> per_scenario(n_scen);
  int done = 0;

#pragma omp parallel for schedule(dynamic, 1)
  for (int s = 0; s < n_scen; ++s) {
    const Scenario & sc = scenarios[s];
    // Ground-truth solvability: is any candidate nominally feasible for the TRUE object?
    {
      ReachabilityPlanner oracle(robot, sc.scene, params);
      solvable[s] = oracle.plan({sc.start, sc.object, sc.edge}).ok;
    }
    int n_clutter = 0;
    for (const auto & b : sc.scene.boxes) {
      n_clutter += b.name.rfind("clutter", 0) == 0 ? 1 : 0;
    }
    const double obj_depth = (sc.object.position.head<2>() - sc.edge.point).dot(-sc.edge.normal);

    std::vector<Row> rows;
    for (std::size_t mi = 0; mi < modes.size(); ++mi) {
      for (std::size_t li = 0; li < levels.size(); ++li) {
        NoiseModel noise = base_noise;
        noise.reperceive = (modes[mi] == "closed_loop");
        noise.exec_sigma_xy = levels[li].exec_sigma_xy;
        noise.exec_sigma_yaw = levels[li].exec_sigma_yaw;
        noise.exec_bias_x = levels[li].exec_bias_x;
        noise.exec_bias_y = levels[li].exec_bias_y;
        noise.exec_bias_yaw = levels[li].exec_bias_yaw;
        noise.exec_bias_approach = levels[li].exec_bias_approach;
        NoiseModel assumed_fixed = noise;
        assumed_fixed.exec_sigma_xy = fixed.exec_sigma_xy;
        assumed_fixed.exec_sigma_yaw = fixed.exec_sigma_yaw;
        assumed_fixed.exec_bias_x = fixed.exec_bias_x;
        assumed_fixed.exec_bias_y = fixed.exec_bias_y;
        assumed_fixed.exec_bias_yaw = fixed.exec_bias_yaw;
        assumed_fixed.exec_bias_approach = fixed.exec_bias_approach;

        for (int e = 0; e < n_ep; ++e) {
          // Same object estimate for every method, mode and level of this episode.
          Rng rng_est(key(seed, 11, s, e));
          const ObjectState est = sampleObjectGivenEstimate(sc.object, noise, rng_est);
          const PlanRequest req{sc.start, est, sc.edge};

          for (const auto & m : methods) {
            std::unique_ptr<Planner> planner;
            const uint64_t pseed = key(seed, 23, s, e, li * 16 + mi);
            if (m == "A_sequential") {
              planner = std::make_unique<SequentialPlanner>(robot, sc.scene, params);
            } else if (m == "B_reachability") {
              planner = std::make_unique<ReachabilityPlanner>(robot, sc.scene, params);
            } else if (m == "D_clearance") {
              planner = std::make_unique<ClearancePlanner>(robot, sc.scene, params, assumed_fixed);
            } else if (m == "C_robust") {
              planner = std::make_unique<RobustPlanner>(robot, sc.scene, params, noise, pseed);
            } else if (m == "C_fixed_model") {
              planner = std::make_unique<RobustPlanner>(
                robot, sc.scene, params, assumed_fixed, pseed, "C_fixed_model");
            } else {
              throw std::runtime_error("unknown method " + m);
            }
            Row row{s, sc.has_overhead, n_clutter, obj_depth, false, modes[mi], levels[li].name,
              levels[li].exec_sigma_xy, e, m, planner->plan(req), false, {}};
            row.attempted = row.plan.ok;
            if (row.attempted) {
              // Same disturbances for every method (common random numbers).
              Rng rng_exec(key(seed, 37, s, e, li * 16 + mi));
              row.exec = simulateExecution(
                robot, sc.scene, params.execution, noise, row.plan.goal, sc.object, est,
                rng_exec, approachAngle(sc.start, row.plan.goal));
            } else {
              row.exec.reason = row.plan.reason;
              if (row.plan.reason == FailReason::Rejected) {
                // Shadow run: what would have happened had the refused goal been attempted?
                Rng rng_exec(key(seed, 37, s, e, li * 16 + mi));
                row.shadow_success = simulateExecution(
                  robot, sc.scene, params.execution, noise, row.plan.goal, sc.object, est,
                  rng_exec, approachAngle(sc.start, row.plan.goal)).success ? 1 : 0;
              }
            }
            rows.push_back(std::move(row));
          }
        }
      }
    }
    for (auto & r : rows) {
      r.solvable = solvable[s];
    }
    per_scenario[s] = std::move(rows);
#pragma omp critical
    {
      ++done;
      std::fprintf(stderr, "\r  scenarios done: %d/%d", done, n_scen);
    }
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::fprintf(stderr, "\n");

  const fs::path csv = fs::path(out_dir) / "episodes.csv";
  std::ofstream f(csv);
  f << "scenario,has_overhead,n_clutter,obj_depth,solvable,mode,level,exec_sigma,episode,method,"
    "attempted,rejected,plan_reason,goal_x,goal_y,goal_theta,est_success,nav_dist,"
    "manipulability,clearance,plan_ms,n_candidates,n_feasible,success,fail_reason,"
    "grasp_error_xy,shadow_success\n";
  std::size_t n_rows = 0;
  for (const auto & rows : per_scenario) {
    for (const auto & r : rows) {
      const auto & p = r.plan;
      f << r.scenario << "," << r.has_overhead << "," << r.n_clutter << "," << fmt(r.obj_depth, 3)
        << "," << r.solvable << "," << r.mode << "," << r.level << "," << fmt(r.exec_sigma, 3)
        << "," << r.episode << "," << r.method << "," << r.attempted << "," << p.rejected << ","
        << toString(p.reason) << "," << fmt(p.goal.x) << "," << fmt(p.goal.y) << ","
        << fmt(p.goal.theta) << "," << fmt(p.est_success) << "," << fmt(p.nav_dist, 3) << ","
        << fmt(p.manipulability) << "," << fmt(p.clearance) << "," << fmt(p.plan_ms, 2) << ","
        << p.n_candidates << "," << p.n_feasible << "," << r.exec.success << ","
        << toString(r.exec.reason) << "," << fmt(r.exec.grasp_error_xy) << "," << r.shadow_success
        << "\n";
      ++n_rows;
    }
  }

  YAML::Node info;
  info["generated_by"] = "ramp_benchmark";
  const std::time_t now = std::time(nullptr);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", std::localtime(&now));
  info["timestamp"] = std::string(buf);
  info["config"] = config_path;
  info["experiment"] = experiment_path;
  info["seed"] = seed;
  info["n_scenarios"] = n_scen;
  info["episodes_per_scenario"] = n_ep;
  info["rows"] = n_rows;
  info["wall_time_s"] = secs;
#ifdef _OPENMP
  info["threads"] = omp_get_max_threads();
#else
  info["threads"] = 1;
#endif
  std::ofstream(fs::path(out_dir) / "run_info.yaml") << info << "\n";
  std::printf("wrote %zu rows to %s in %.1f s\n", n_rows, csv.string().c_str(), secs);
  return 0;
}
