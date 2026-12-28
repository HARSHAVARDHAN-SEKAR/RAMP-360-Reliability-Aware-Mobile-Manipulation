// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// ROS 2 wrapper around ramp_core: service /ramp/select_base_pose + RViz markers.
//
// The static scene (counter, workbench, shelf board, clutter, walls) comes from the scenario
// file, i.e. the planner assumes a known map of the furniture - the same assumption Nav2's
// static map makes.  The object pose comes in with every request.
//
// task "pick":  closed-loop model (the wrist camera re-measures the box after arrival).
// task "place": open-loop model - the drop point is only known in the map, so the robot puts
//               the box down through its localisation estimate; success = inside the place
//               region instead of inside the gripper tolerance.
#include "ramp_core/config.hpp"
#include "ramp_core/planners.hpp"
#include "ramp_core/scenario.hpp"
#include "ramp_interfaces/srv/select_base_pose.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <memory>
#include <string>

using ramp_interfaces::srv::SelectBasePose;

namespace
{
std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

/// Red (0) -> amber (0.5) -> green (1).
std_msgs::msg::ColorRGBA successColor(double p)
{
  p = std::clamp(p, 0.0, 1.0);
  return p < 0.5 ? rgba(0.86f, 0.24f + static_cast<float>(p) * 0.9f, 0.24f, 0.9f) :
         rgba(0.86f - static_cast<float>(p - 0.5) * 1.6f, 0.69f, 0.24f + static_cast<float>(p - 0.5) * 0.3f, 0.9f);
}

geometry_msgs::msg::Quaternion yawQuat(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}
}  // namespace

class BasePlacementNode : public rclcpp::Node
{
public:
  BasePlacementNode()
  : Node("base_placement")
  {
    const std::string default_cfg =
      ament_index_cpp::get_package_share_directory("ramp_core") + "/config/ramp_core.yaml";
    const auto cfg = declare_parameter<std::string>("core_config", default_cfg);
    const auto scenario = declare_parameter<std::string>("scenario_file", "");
    default_method_ = declare_parameter<std::string>("default_method", "robust");
    frame_ = declare_parameter<std::string>("frame_id", "map");
    seed_ = static_cast<uint64_t>(declare_parameter<int>("seed", 1));

    if (scenario.empty()) {
      throw std::runtime_error("parameter scenario_file is required");
    }
    ramp::loadCoreConfig(cfg, robot_, params_, noise_);
    scenario_ = ramp::loadScenario(scenario);
    // Place model: no re-perception of the drop point, which is known exactly in the map;
    // the box only has to land inside the place region (z: it is released 1 cm above the
    // surface, the fingers absorb the rest).
    place_params_ = params_;
    place_params_.execution.tolerance.xy = scenario_.place.region_half;
    place_params_.execution.tolerance.z = declare_parameter<double>("place_tolerance_z", 0.03);
    place_noise_ = noise_;
    place_noise_.reperceive = false;
    place_noise_.obj_sigma_xy = 0.0;
    place_noise_.obj_sigma_z = 0.0;
    RCLCPP_INFO(
      get_logger(), "loaded %s and scenario %d (%zu obstacles); default method '%s'",
      cfg.c_str(), scenario_.id, scenario_.scene.boxes.size(), default_method_.c_str());

    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/ramp/planner/markers", rclcpp::QoS(1).transient_local());
    service_ = create_service<SelectBasePose>(
      "/ramp/select_base_pose",
      [this](const std::shared_ptr<SelectBasePose::Request> req,
      std::shared_ptr<SelectBasePose::Response> res) {handle(*req, *res);});
    publishScene();
  }

private:
  void handle(const SelectBasePose::Request & req, SelectBasePose::Response & res)
  {
    const std::string method = req.method.empty() ? default_method_ : req.method;
    ramp::PlanRequest pr;
    pr.start = ramp::Pose2D(req.start_x, req.start_y, req.start_yaw);
    pr.object_estimate.position = ramp::Vec3(
      req.object_pose.pose.position.x, req.object_pose.pose.position.y,
      req.object_pose.pose.position.z);
    pr.object_estimate.yaw = tf2::getYaw(req.object_pose.pose.orientation);
    pr.object_estimate.size = (req.object_size[0] > 0.0) ?
      ramp::Vec3(req.object_size[0], req.object_size[1], req.object_size[2]) :
      scenario_.object.size;
    const bool place = req.task == "place";
    if (place && !scenario_.place.enabled) {
      res.success = false;
      res.message = "task 'place' requested but the scenario has no place section";
      return;
    }
    if (!place && !req.task.empty() && req.task != "pick") {
      res.success = false;
      res.message = "unknown task '" + req.task + "' (pick | place)";
      return;
    }
    pr.edge = place ? scenario_.place.edge : scenario_.edge;

    std::unique_ptr<ramp::Planner> planner;
    try {
      planner = ramp::makePlanner(
        method, robot_, scenario_.scene, place ? place_params_ : params_,
        place ? place_noise_ : noise_, seed_++);
    } catch (const std::exception & e) {
      res.success = false;
      res.message = e.what();
      return;
    }
    planner->setKeepCandidates(true);
    const ramp::PlanResult r = planner->plan(pr);

    res.success = r.ok;
    res.rejected = r.rejected;
    res.base_goal.header.frame_id = frame_;
    res.base_goal.header.stamp = now();
    res.base_goal.pose.position.x = r.goal.x;
    res.base_goal.pose.position.y = r.goal.y;
    res.base_goal.pose.orientation = yawQuat(r.goal.theta);
    res.estimated_success = r.est_success;
    res.manipulability = r.manipulability;
    res.clearance = r.clearance;
    res.planning_time_ms = r.plan_ms;
    res.n_candidates = r.n_candidates;
    res.n_feasible = r.n_feasible;
    res.message = planner->name() + ": " + ramp::toString(r.reason);
    RCLCPP_INFO(
      get_logger(),
      "[%s] %s -> ok=%d rejected=%d goal=(%.2f, %.2f, %.0f deg) P=%.2f feasible=%d/%d in %.0f ms",
      place ? "place" : "pick", planner->name().c_str(), r.ok, r.rejected, r.goal.x, r.goal.y, r.goal.theta * 57.2958,
      r.est_success, r.n_feasible, r.n_candidates, r.plan_ms);
    publishCandidates(r, pr);
  }

  void publishScene()
  {
    visualization_msgs::msg::MarkerArray arr;
    int id = 0;
    for (const auto & b : scenario_.scene.boxes) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame_;
      m.ns = "scene";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CUBE;
      const auto c = b.centre();
      const auto s = b.size();
      m.pose.position.x = c.x();
      m.pose.position.y = c.y();
      m.pose.position.z = c.z();
      m.pose.orientation.w = 1.0;
      m.scale.x = s.x();
      m.scale.y = s.y();
      m.scale.z = s.z();
      m.color = b.name.rfind("wall", 0) == 0 ? rgba(0.7f, 0.7f, 0.7f, 0.25f) :
        rgba(0.55f, 0.42f, 0.30f, 0.6f);
      arr.markers.push_back(m);
    }
    markers_pub_->publish(arr);
  }

  void publishCandidates(const ramp::PlanResult & r, const ramp::PlanRequest & pr)
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame_;
    clear.ns = "candidates";
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear);
    int id = 0;
    for (const auto & c : r.candidates) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame_;
      m.ns = "candidates";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::ARROW;
      m.pose.position.x = c.pose.x;
      m.pose.position.y = c.pose.y;
      m.pose.position.z = 0.02;
      m.pose.orientation = yawQuat(c.pose.theta);
      m.scale.x = 0.18;
      m.scale.y = 0.025;
      m.scale.z = 0.025;
      if (!c.nominal_feasible) {
        m.color = rgba(0.6f, 0.6f, 0.6f, 0.25f);
      } else {
        m.color = successColor(c.est_success >= 0.0 ? c.est_success : 0.5);
      }
      arr.markers.push_back(m);
    }
    visualization_msgs::msg::Marker goal;
    goal.header.frame_id = frame_;
    goal.ns = "chosen_goal";
    goal.id = 0;
    goal.type = visualization_msgs::msg::Marker::ARROW;
    goal.pose.position.x = r.goal.x;
    goal.pose.position.y = r.goal.y;
    goal.pose.position.z = 0.05;
    goal.pose.orientation = yawQuat(r.goal.theta);
    goal.scale.x = 0.45;
    goal.scale.y = 0.07;
    goal.scale.z = 0.07;
    goal.color = r.rejected ? rgba(0.86f, 0.24f, 0.24f, 1.0f) : rgba(0.15f, 0.49f, 0.88f, 1.0f);
    arr.markers.push_back(goal);

    visualization_msgs::msg::Marker obj;
    obj.header.frame_id = frame_;
    obj.ns = "object_estimate";
    obj.id = 0;
    obj.type = visualization_msgs::msg::Marker::CUBE;
    obj.pose.position.x = pr.object_estimate.position.x();
    obj.pose.position.y = pr.object_estimate.position.y();
    obj.pose.position.z = pr.object_estimate.position.z();
    obj.pose.orientation = yawQuat(pr.object_estimate.yaw);
    obj.scale.x = pr.object_estimate.size.x();
    obj.scale.y = pr.object_estimate.size.y();
    obj.scale.z = pr.object_estimate.size.z();
    obj.color = rgba(0.85f, 0.25f, 0.20f, 0.5f);
    arr.markers.push_back(obj);
    markers_pub_->publish(arr);
  }

  ramp::RobotModel robot_;
  ramp::PlannerParams params_;
  ramp::NoiseModel noise_;
  ramp::PlannerParams place_params_;
  ramp::NoiseModel place_noise_;
  ramp::Scenario scenario_;
  std::string default_method_;
  std::string frame_;
  uint64_t seed_{1};
  rclcpp::Service<SelectBasePose>::SharedPtr service_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BasePlacementNode>());
  rclcpp::shutdown();
  return 0;
}
