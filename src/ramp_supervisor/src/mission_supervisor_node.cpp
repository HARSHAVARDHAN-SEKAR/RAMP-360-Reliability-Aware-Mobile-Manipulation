// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Runs one pick-and-place mission as a behaviour tree and appends one row to results_csv.
//
//   ros2 run ramp_supervisor mission_supervisor_node --ros-args -p scenario_file:=...
//       -p method:=robust -p recovery:=recover -p fault:=stale_prior   (one line)
//
// The tree ticks in the main thread; ROS callbacks run in a MultiThreadedExecutor.  With
// bt_log_dir set, the run is also written as a Groot2 log (.btlog) for replay.
#include "ramp_supervisor/bt_nodes.hpp"
#include "ramp_supervisor/mission.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/loggers/bt_file_logger_v2.h>
#include <rclcpp/rclcpp.hpp>

#include <filesystem>
#include <memory>
#include <string>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("mission_supervisor", opts);
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});

  auto param = [&node](const std::string & name, const std::string & def) {
      if (!node->has_parameter(name)) {
        node->declare_parameter<std::string>(name, def);
      }
      return node->get_parameter(name).as_string();
    };
  const std::string tree_file = param("tree_file",
      ament_index_cpp::get_package_share_directory("ramp_supervisor") + "/behavior_trees/pick_and_place.xml");
  const std::string log_dir = param("bt_log_dir", "");

  int rc = 1;
  {
    std::unique_ptr<ramp_supervisor::Mission> mission;
    bool ok = false;
    try {
      mission = std::make_unique<ramp_supervisor::Mission>(node);
      mission->init();
      BT::BehaviorTreeFactory factory;
      ramp_supervisor::registerNodes(factory, *mission);
      factory.registerBehaviorTreeFromFile(tree_file);
      auto tree = factory.createTree("PickAndPlace");
      auto bb = tree.rootBlackboard();
      bb->set("approach_attempts", mission->approachAttempts());
      bb->set("arm_attempts", mission->armAttempts());
      bb->set("look_height", node->get_parameter("look_height").as_double());
      bb->set("look_height_wide", node->get_parameter("look_height_wide").as_double());
      std::unique_ptr<BT::FileLogger2> bt_log;
      if (!log_dir.empty()) {
        std::filesystem::create_directories(log_dir);
        const std::string f = log_dir + "/mission_" + std::to_string(std::time(nullptr)) + ".btlog";
        bt_log = std::make_unique<BT::FileLogger2>(tree, f);
      }
      ok = tree.tickWhileRunning() == BT::NodeStatus::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node->get_logger(), "mission aborted: %s", e.what());
      if (mission) {
        mission->error(e.what());
      }
    }
    if (mission) {
      mission->finish(ok);
      rc = mission->record().outcome == "success" ? 0 : 1;
    }
  }
  exec.cancel();
  spinner.join();
  rclcpp::shutdown();
  return rc;
}
