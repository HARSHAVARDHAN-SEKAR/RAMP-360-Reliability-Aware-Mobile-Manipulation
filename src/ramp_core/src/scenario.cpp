// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/scenario.hpp"

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <random>
#include <stdexcept>

namespace ramp
{

namespace
{
uint64_t mixSeed(uint64_t x)
{
  x += 0x9E3779B97F4A7C15ULL;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
  return x ^ (x >> 31);
}

YAML::Node vec3Node(const Vec3 & v)
{
  YAML::Node n(YAML::NodeType::Sequence);
  n.SetStyle(YAML::EmitterStyle::Flow);
  n.push_back(v.x());
  n.push_back(v.y());
  n.push_back(v.z());
  return n;
}

Vec3 vec3From(const YAML::Node & n)
{
  return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};
}
}  // namespace

Scenario generateScenario(int id, uint64_t seed, const ScenarioParams & p)
{
  std::mt19937_64 rng(mixSeed(seed ^ mixSeed(static_cast<uint64_t>(id))));
  auto U = [&](double a, double b) {return std::uniform_real_distribution<double>(a, b)(rng);};

  Scenario s;
  s.id = id;
  const double W = p.room_x;
  const double H = p.room_y;
  const double t = 0.10;   // wall thickness
  auto & boxes = s.scene.boxes;
  boxes.emplace_back("wall_south", Vec3(-t, -t, 0.0), Vec3(W + t, 0.0, 2.0));
  boxes.emplace_back("wall_north", Vec3(-t, H, 0.0), Vec3(W + t, H + t, 2.0));
  boxes.emplace_back("wall_west", Vec3(-t, 0.0, 0.0), Vec3(0.0, H, 2.0));
  boxes.emplace_back("wall_east", Vec3(W, 0.0, 0.0), Vec3(W + t, H, 2.0));
  s.scene.bounds_min = Vec2(0.0, 0.0);
  s.scene.bounds_max = Vec2(W, H);

  s.counter_height = U(p.counter_h_min, p.counter_h_max);
  const double y_front = H - p.counter_depth;
  boxes.emplace_back(
    "counter", Vec3(p.counter_x0, y_front, 0.0), Vec3(p.counter_x1, H, s.counter_height));
  s.edge.point = Vec2(p.counter_x0, y_front);
  s.edge.normal = Vec2(0.0, -1.0);

  s.has_overhead = U(0.0, 1.0) < p.overhead_prob;
  if (s.has_overhead) {
    const double z0 = s.counter_height + U(p.overhead_gap_min, p.overhead_gap_max);
    boxes.emplace_back(
      "overhead_board", Vec3(p.counter_x0, H - p.overhead_depth, z0),
      Vec3(p.counter_x1, H, z0 + 0.03));
  }

  // Object on the counter.
  const double obj_x = U(p.counter_x0 + 0.3, p.counter_x1 - 0.3);
  const double obj_depth = U(p.obj_depth_min, p.obj_depth_max);
  s.object.size = Vec3(0.06, 0.06, 0.10);
  s.object.position = Vec3(obj_x, y_front + obj_depth, s.counter_height + 0.5 * s.object.size.z());
  s.object.yaw = U(-M_PI, M_PI);

  // Floor clutter in front of the counter (bins, a trolley, a pallet...).
  const int n_clutter = std::uniform_int_distribution<int>(0, p.clutter_max)(rng);
  for (int i = 0; i < n_clutter; ++i) {
    const double w = U(0.25, 0.50);
    const double d = U(0.25, 0.50);
    const double h = U(0.30, 1.00);
    const double cx = obj_x + U(-p.clutter_spread, p.clutter_spread);
    const double cy = y_front - U(0.5 * d, 1.1);
    boxes.emplace_back(
      "clutter_" + std::to_string(i), Vec3(cx - 0.5 * w, cy - 0.5 * d, 0.0),
      Vec3(cx + 0.5 * w, cy + 0.5 * d, h));
  }

  // Start pose somewhere in the open part of the room.
  s.start = Pose2D(U(0.8, W - 0.8), U(0.8, 2.4), U(-M_PI, M_PI));
  return s;
}

YAML::Node scenarioToYaml(const Scenario & s)
{
  YAML::Node n;
  n["id"] = s.id;
  n["counter_height"] = s.counter_height;
  n["has_overhead"] = s.has_overhead;
  n["bounds_min"] = std::vector<double>{s.scene.bounds_min.x(), s.scene.bounds_min.y()};
  n["bounds_max"] = std::vector<double>{s.scene.bounds_max.x(), s.scene.bounds_max.y()};
  n["bounds_min"].SetStyle(YAML::EmitterStyle::Flow);
  n["bounds_max"].SetStyle(YAML::EmitterStyle::Flow);
  for (const auto & b : s.scene.boxes) {
    YAML::Node bn;
    bn["name"] = b.name;
    bn["min"] = vec3Node(b.min);
    bn["max"] = vec3Node(b.max);
    n["boxes"].push_back(bn);
  }
  n["object"]["position"] = vec3Node(s.object.position);
  n["object"]["yaw"] = s.object.yaw;
  n["object"]["size"] = vec3Node(s.object.size);
  n["edge"]["point"] = std::vector<double>{s.edge.point.x(), s.edge.point.y()};
  n["edge"]["normal"] = std::vector<double>{s.edge.normal.x(), s.edge.normal.y()};
  n["edge"]["point"].SetStyle(YAML::EmitterStyle::Flow);
  n["edge"]["normal"].SetStyle(YAML::EmitterStyle::Flow);
  n["start"]["x"] = s.start.x;
  n["start"]["y"] = s.start.y;
  n["start"]["yaw"] = s.start.theta;
  if (s.place.enabled) {
    n["place"]["position"] = vec3Node(s.place.object.position);
    n["place"]["yaw"] = s.place.object.yaw;
    n["place"]["edge"]["point"] = std::vector<double>{s.place.edge.point.x(), s.place.edge.point.y()};
    n["place"]["edge"]["normal"] =
      std::vector<double>{s.place.edge.normal.x(), s.place.edge.normal.y()};
    n["place"]["edge"]["point"].SetStyle(YAML::EmitterStyle::Flow);
    n["place"]["edge"]["normal"].SetStyle(YAML::EmitterStyle::Flow);
    n["place"]["region_half"] = s.place.region_half;
  }
  return n;
}

Scenario scenarioFromYaml(const YAML::Node & n)
{
  Scenario s;
  s.id = n["id"].as<int>(0);
  s.counter_height = n["counter_height"].as<double>(0.75);
  s.has_overhead = n["has_overhead"].as<bool>(false);
  const auto bmin = n["bounds_min"].as<std::vector<double>>();
  const auto bmax = n["bounds_max"].as<std::vector<double>>();
  s.scene.bounds_min = Vec2(bmin.at(0), bmin.at(1));
  s.scene.bounds_max = Vec2(bmax.at(0), bmax.at(1));
  for (const auto & bn : n["boxes"]) {
    s.scene.boxes.emplace_back(
      bn["name"].as<std::string>(), vec3From(bn["min"]), vec3From(bn["max"]));
  }
  s.object.position = vec3From(n["object"]["position"]);
  s.object.yaw = n["object"]["yaw"].as<double>(0.0);
  if (n["object"]["size"]) {
    s.object.size = vec3From(n["object"]["size"]);
  }
  const auto ep = n["edge"]["point"].as<std::vector<double>>();
  const auto en = n["edge"]["normal"].as<std::vector<double>>();
  s.edge.point = Vec2(ep.at(0), ep.at(1));
  s.edge.normal = Vec2(en.at(0), en.at(1)).normalized();
  s.start = Pose2D(
    n["start"]["x"].as<double>(), n["start"]["y"].as<double>(), n["start"]["yaw"].as<double>());
  if (const YAML::Node pl = n["place"]) {
    s.place.enabled = true;
    s.place.object.position = vec3From(pl["position"]);
    s.place.object.yaw = pl["yaw"].as<double>(0.0);
    s.place.object.size = s.object.size;
    const auto pp = pl["edge"]["point"].as<std::vector<double>>();
    const auto pn = pl["edge"]["normal"].as<std::vector<double>>();
    s.place.edge.point = Vec2(pp.at(0), pp.at(1));
    s.place.edge.normal = Vec2(pn.at(0), pn.at(1)).normalized();
    s.place.region_half = pl["region_half"].as<double>(0.10);
  }
  return s;
}

void saveScenario(const Scenario & s, const std::string & path)
{
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
  YAML::Emitter e;
  e.SetDoublePrecision(5);
  e << scenarioToYaml(s);
  f << "# RAMP-360 scenario (generated by ramp_benchmark). Units: m, rad. Frame: map.\n";
  f << e.c_str() << "\n";
}

Scenario loadScenario(const std::string & path)
{
  return scenarioFromYaml(YAML::LoadFile(path));
}

}  // namespace ramp
