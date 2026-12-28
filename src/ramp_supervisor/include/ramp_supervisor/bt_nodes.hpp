// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "ramp_supervisor/mission.hpp"

#include <behaviortree_cpp/bt_factory.h>

namespace ramp_supervisor
{
/// Register every RAMP-360 leaf (actions and conditions) with the factory.  Each leaf is a
/// thin adapter onto one Mission method; see behavior_trees/pick_and_place.xml for the tree.
void registerNodes(BT::BehaviorTreeFactory & factory, Mission & mission);
}  // namespace ramp_supervisor
