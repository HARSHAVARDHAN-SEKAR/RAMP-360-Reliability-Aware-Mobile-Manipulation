// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_supervisor/bt_nodes.hpp"

#include <string>

namespace ramp_supervisor
{
namespace
{
BT::NodeStatus status(bool ok) {return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;}

template<typename T>
T input(BT::TreeNode & n, const std::string & port, const T & def)
{
  const auto v = n.getInput<T>(port);
  return v ? v.value() : def;
}
}  // namespace

void registerNodes(BT::BehaviorTreeFactory & f, Mission & m)
{
  // ---- actions
  f.registerSimpleAction("PlanBasePose", [&m](BT::TreeNode & n) {
      return status(m.planBasePose(
        input<std::string>(n, "task", "pick"), input<std::string>(n, "estimate", "prior") == "measured",
        input<bool>(n, "recovery", false)));
    }, {BT::InputPort<std::string>("task", "pick | place"),
      BT::InputPort<std::string>("estimate", "prior | measured (pick only)"),
      BT::InputPort<bool>("recovery", "true when this is a re-plan")});

  f.registerSimpleAction("NavigateToBase", [&m](BT::TreeNode &) {return status(m.navigateToBase());});

  f.registerSimpleAction("Relocalise", [&m](BT::TreeNode &) {return status(m.relocalise());});

  f.registerSimpleAction("LookAndDetect", [&m](BT::TreeNode & n) {
      return status(m.lookAndDetect(
        input<double>(n, "height", 0.30), input<std::string>(n, "centre", "estimate") == "measured",
        input<std::string>(n, "recovery", "")));
    }, {BT::InputPort<double>("height", "camera height above the box top [m]"),
      BT::InputPort<std::string>("centre", "estimate | measured"),
      BT::InputPort<std::string>("recovery", "empty, relook or regrasp")});

  f.registerSimpleAction("ExecutePick", [&m](BT::TreeNode &) {return status(m.executePick());});
  f.registerSimpleAction("ExecutePlace", [&m](BT::TreeNode &) {return status(m.executePlace());});
  f.registerSimpleAction("VerifyPlacement", [&m](BT::TreeNode &) {return status(m.verifyPlacement());});
  f.registerSimpleAction("StowArm", [&m](BT::TreeNode &) {return status(m.stowArm());});
  f.registerSimpleAction("WaitSafetyClear", [&m](BT::TreeNode &) {return status(m.waitSafetyClear());});

  // ---- conditions
  f.registerSimpleCondition("LocalisationOk", [&m](BT::TreeNode &) {return status(m.localisationOk());});
  f.registerSimpleCondition("DetectionComplete", [&m](BT::TreeNode &) {return status(m.detectionComplete());});
  f.registerSimpleCondition("ReliableFromHere", [&m](BT::TreeNode & n) {
      return status(m.reliableFromHere(input<std::string>(n, "task", "pick")));
    }, {BT::InputPort<std::string>("task", "pick | place")});
  f.registerSimpleCondition("RecoveryEnabled", [&m](BT::TreeNode &) {return status(m.recoveryEnabled());});
  f.registerSimpleCondition("HasPlaceTask", [&m](BT::TreeNode &) {return status(m.hasPlaceTask());});
  f.registerSimpleCondition("LastFailureIs", [&m](BT::TreeNode & n) {
      return status(m.lastFailureIs(input<std::string>(n, "kind", "")));
    }, {BT::InputPort<std::string>("kind")});
}

}  // namespace ramp_supervisor
