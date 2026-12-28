// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/config.hpp"

#include <yaml-cpp/yaml.h>

namespace ramp
{

namespace
{
template<typename T>
void get(const YAML::Node & n, const char * key, T & out)
{
  if (n && n[key]) {
    out = n[key].as<T>();
  }
}

void getVec3(const YAML::Node & n, const char * key, Vec3 & out)
{
  if (n && n[key]) {
    const auto v = n[key].as<std::vector<double>>();
    out = Vec3(v.at(0), v.at(1), v.at(2));
  }
}

template<std::size_t N>
void getArray(const YAML::Node & n, const char * key, std::array<double, N> & out)
{
  if (n && n[key]) {
    const auto v = n[key].as<std::vector<double>>();
    for (std::size_t i = 0; i < N && i < v.size(); ++i) {
      out[i] = v[i];
    }
  }
}
}  // namespace

void loadRobotModel(const YAML::Node & n, RobotModel & r)
{
  if (!n) {
    return;
  }
  get(n, "base_length", r.base_length);
  get(n, "base_width", r.base_width);
  get(n, "base_height", r.base_height);
  getVec3(n, "arm_mount", r.arm_mount);
  get(n, "arm_mount_yaw", r.arm_mount_yaw);
  get(n, "tcp_offset", r.tcp_offset);
  get(n, "finger_allowance", r.finger_allowance);
  getArray(n, "q_min", r.q_min);
  getArray(n, "q_max", r.q_max);
  getArray(n, "link_radius", r.link_radius);
}

void loadPlannerParams(const YAML::Node & n, PlannerParams & p)
{
  if (!n) {
    return;
  }
  const auto c = n["candidates"];
  get(c, "r_min", p.candidates.r_min);
  get(c, "r_max", p.candidates.r_max);
  get(c, "r_step", p.candidates.r_step);
  get(c, "bearing_step_deg", p.candidates.bearing_step_deg);
  get(c, "heading_offsets_deg", p.candidates.heading_offsets_deg);

  const auto g = n["grasp"];
  get(g, "clearance_min", p.execution.grasp.clearance_min);
  get(g, "manip_min", p.execution.grasp.manip_min);
  get(g, "pregrasp_height", p.execution.grasp.pregrasp_height);
  get(g, "yaw_symmetry", p.execution.grasp.yaw_symmetry);
  get(g, "grasp_depth", p.execution.grasp_depth);
  get(g, "tolerance_xy", p.execution.tolerance.xy);
  get(g, "tolerance_z", p.execution.tolerance.z);

  get(n, "base_margin", p.base_margin);
  get(n, "seq_edge_standoff", p.seq_edge_standoff);
  get(n, "nav_weight", p.nav_weight);
  get(n, "manip_ref", p.manip_ref);
  get(n, "mc_stage1", p.mc_stage1);
  get(n, "mc_stage2", p.mc_stage2);
  get(n, "keep_stage2", p.keep_stage2);
  get(n, "p_min", p.p_min);
  get(n, "tie_eps", p.tie_eps);
}

void loadNoiseModel(const YAML::Node & n, NoiseModel & m)
{
  if (!n) {
    return;
  }
  get(n, "exec_sigma_xy", m.exec_sigma_xy);
  get(n, "exec_sigma_yaw", m.exec_sigma_yaw);
  get(n, "exec_clip_xy", m.exec_clip_xy);
  get(n, "exec_clip_yaw", m.exec_clip_yaw);
  get(n, "exec_bias_x", m.exec_bias_x);
  get(n, "exec_bias_y", m.exec_bias_y);
  get(n, "exec_bias_yaw", m.exec_bias_yaw);
  get(n, "exec_bias_approach", m.exec_bias_approach);
  get(n, "loc_sigma_xy", m.loc_sigma_xy);
  get(n, "loc_sigma_yaw", m.loc_sigma_yaw);
  get(n, "obj_sigma_xy", m.obj_sigma_xy);
  get(n, "obj_sigma_z", m.obj_sigma_z);
  get(n, "rel_sigma", m.rel_sigma);
  get(n, "reperceive", m.reperceive);
}

void loadScenarioParams(const YAML::Node & n, ScenarioParams & p)
{
  if (!n) {
    return;
  }
  get(n, "room_x", p.room_x);
  get(n, "room_y", p.room_y);
  get(n, "counter_x0", p.counter_x0);
  get(n, "counter_x1", p.counter_x1);
  get(n, "counter_depth", p.counter_depth);
  get(n, "counter_h_min", p.counter_h_min);
  get(n, "counter_h_max", p.counter_h_max);
  get(n, "obj_depth_min", p.obj_depth_min);
  get(n, "obj_depth_max", p.obj_depth_max);
  get(n, "overhead_prob", p.overhead_prob);
  get(n, "overhead_gap_min", p.overhead_gap_min);
  get(n, "overhead_gap_max", p.overhead_gap_max);
  get(n, "overhead_depth", p.overhead_depth);
  get(n, "clutter_max", p.clutter_max);
  get(n, "clutter_spread", p.clutter_spread);
}

void loadCoreConfig(
  const std::string & path, RobotModel & robot, PlannerParams & planner, NoiseModel & noise)
{
  const YAML::Node root = YAML::LoadFile(path);
  loadRobotModel(root["robot"], robot);
  loadPlannerParams(root["planner"], planner);
  loadNoiseModel(root["noise"], noise);
}

}  // namespace ramp
