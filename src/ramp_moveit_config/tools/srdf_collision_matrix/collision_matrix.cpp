// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Generate the <disable_collisions> block of the SRDF the way the MoveIt Setup Assistant
// does: adjacent links, pairs that always collide, and pairs that never collide over N
// random joint configurations.  Also reports whether named states are self-collision free.
//
//   collision_matrix ramp.urdf ramp.srdf.in N > disable_block.xml
#include <moveit/collision_detection/collision_common.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>

namespace
{
std::string readFile(const std::string & p)
{
  std::ifstream f(p);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

using Pair = std::pair<std::string, std::string>;
Pair ordered(const std::string & a, const std::string & b) {return a < b ? Pair{a, b} : Pair{b, a};}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "usage: collision_matrix URDF SRDF_SKELETON N_SAMPLES\n";
    return 2;
  }
  const std::string urdf_xml = readFile(argv[1]);
  const std::string srdf_xml = readFile(argv[2]);
  const int n = std::stoi(argv[3]);

  auto urdf_model = urdf::parseURDF(urdf_xml);
  auto srdf_model = std::make_shared<srdf::Model>();
  srdf_model->initString(*urdf_model, srdf_xml);
  auto model = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
  planning_scene::PlanningScene scene(model);

  // Links that carry collision geometry.
  std::vector<std::string> links;
  for (const auto * l : model->getLinkModelsWithCollisionGeometry()) {
    links.push_back(l->getName());
  }
  std::set<Pair> adjacent;
  for (const auto * l : model->getLinkModelsWithCollisionGeometry()) {
    const auto * p = l->getParentLinkModel();
    while (p && p->getShapes().empty()) {
      p = p->getParentLinkModel();
    }
    if (p) {
      adjacent.insert(ordered(l->getName(), p->getName()));
    }
  }

  auto contacts = [&](moveit::core::RobotState & st) {
      collision_detection::CollisionRequest req;
      req.contacts = true;
      req.max_contacts = 1000;
      req.max_contacts_per_pair = 1;
      collision_detection::CollisionResult res;
      collision_detection::AllowedCollisionMatrix acm;  // empty: check everything
      st.update();
      scene.checkSelfCollision(req, res, st, acm);
      std::set<Pair> out;
      for (const auto & c : res.contacts) {
        out.insert(ordered(c.first.first, c.first.second));
      }
      return out;
    };

  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  const auto default_hits = contacts(state);

  std::map<Pair, int> hits;
  random_numbers::RandomNumberGenerator rng(12345);
  for (int i = 0; i < n; ++i) {
    state.setToRandomPositions(model->getJointModelGroup("arm"), rng);
    state.setToRandomPositions(model->getJointModelGroup("gripper"), rng);
    for (const auto & p : contacts(state)) {
      ++hits[p];
    }
  }

  std::ostringstream xml;
  int n_adj = 0, n_def = 0, n_always = 0, n_never = 0;
  for (std::size_t i = 0; i < links.size(); ++i) {
    for (std::size_t j = i + 1; j < links.size(); ++j) {
      const Pair p = ordered(links[i], links[j]);
      const int h = hits.count(p) ? hits[p] : 0;
      std::string reason;
      if (adjacent.count(p)) {reason = "Adjacent"; ++n_adj;}
      else if (default_hits.count(p)) {reason = "Default"; ++n_def;}
      else if (h == n) {reason = "Always"; ++n_always;}
      else if (h == 0) {reason = "Never"; ++n_never;}
      if (!reason.empty()) {
        xml << "  <disable_collisions link1=\"" << p.first << "\" link2=\"" << p.second
            << "\" reason=\"" << reason << "\"/>\n";
      }
    }
  }
  std::cout << xml.str();

  // Named states must be collision free once the matrix is applied.
  collision_detection::AllowedCollisionMatrix acm;
  for (std::size_t i = 0; i < links.size(); ++i) {
    for (std::size_t j = i + 1; j < links.size(); ++j) {
      const Pair p = ordered(links[i], links[j]);
      const int h = hits.count(p) ? hits[p] : 0;
      if (adjacent.count(p) || default_hits.count(p) || h == n || h == 0) {
        acm.setEntry(p.first, p.second, true);
      }
    }
  }
  for (const auto & group_state : srdf_model->getGroupStates()) {
    state.setToDefaultValues();
    for (const auto & [joint, values] : group_state.joint_values_) {
      state.setJointPositions(joint, values);
    }
    state.update();
    collision_detection::CollisionRequest req;
    req.contacts = true;
    req.max_contacts = 10;
    collision_detection::CollisionResult res;
    scene.checkSelfCollision(req, res, state, acm);
    std::cerr << "state " << group_state.group_ << "/" << group_state.name_ << ": "
              << (res.collision ? "IN COLLISION" : "collision free");
    for (const auto & c : res.contacts) {
      std::cerr << "  [" << c.first.first << " - " << c.first.second << "]";
    }
    std::cerr << "\n";
  }
  std::cerr << "links with geometry: " << links.size() << ", samples: " << n
            << ", disabled: adjacent " << n_adj << ", default " << n_def << ", always "
            << n_always << ", never " << n_never << "\n";
  return 0;
}
