// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
#include "ramp_supervisor/mission.hpp"

#include "ramp_core/execution_model.hpp"
#include "ramp_core/view_score.hpp"
#include <algorithm>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
using ramp_interfaces::msg::LocalizationHealth;
using ramp_interfaces::msg::SafetyState;
using ramp_interfaces::srv::DetectObject;
using ramp_interfaces::srv::SelectBasePose;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Spin = nav2_msgs::action::Spin;
using BackUp = nav2_msgs::action::BackUp;

namespace ramp_supervisor
{
namespace
{
constexpr double kGripperOpen = 0.02;
constexpr double kGripperOnBox = 0.003;

geometry_msgs::msg::Quaternion yawQuat(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

geometry_msgs::msg::Pose toPose(const ramp::Iso3 & T)
{
  geometry_msgs::msg::Pose p;
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  const Eigen::Quaterniond q(T.linear());
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

/// Angle difference for a box that looks the same every 90 degrees.
double yawErrMod90(double a, double b)
{
  return std::abs(std::remainder(a - b, M_PI / 2.0));
}

/// The two world edits the emulated grasp and the intruder fault need, via the `gz` CLI.
class GzWorld
{
public:
  explicit GzWorld(std::string world)
  : world_(std::move(world)) {}

  bool removeModel(const std::string & name) const
  {
    return call("/world/" + world_ + "/remove", "gz.msgs.Entity", "name: \"" + name + "\" type: MODEL");
  }

  bool spawnSdf(const std::string & name, const std::string & sdf_file, const ramp::Iso3 & T) const
  {
    const Eigen::Quaterniond q(T.linear());
    std::ostringstream req;
    req << "sdf_filename: \"" << sdf_file << "\" name: \"" << name << "\" pose: {position: {x: "
        << T.translation().x() << ", y: " << T.translation().y() << ", z: " << T.translation().z()
        << "}, orientation: {x: " << q.x() << ", y: " << q.y() << ", z: " << q.z() << ", w: "
        << q.w() << "}}";
    return call("/world/" + world_ + "/create", "gz.msgs.EntityFactory", req.str());
  }

private:
  bool call(const std::string & service, const std::string & reqtype, const std::string & req) const
  {
    const std::string cmd = "gz service -s " + service + " --reqtype " + reqtype +
      " --reptype gz.msgs.Boolean --timeout 5000 --req '" + req + "' 2>&1";
    std::array<char, 256> buf{};
    std::string out;
    FILE * pipe = popen(cmd.c_str(), "r");
    if (!pipe) {
      return false;
    }
    while (fgets(buf.data(), buf.size(), pipe)) {
      out += buf.data();
    }
    pclose(pipe);
    return out.find("data: true") != std::string::npos;
  }

  std::string world_;
};

/// Ordered (column, value) pairs, so the CSV header and the row can never drift apart.
class CsvRow
{
public:
  template<typename T>
  void add(const std::string & name, const T & v)
  {
    std::ostringstream s;
    s << v;
    names_.push_back(name);
    values_.push_back(s.str());
  }
  void add(const std::string & name, bool v) {add(name, v ? 1 : 0);}
  void addPose(const std::string & prefix, const ramp::Pose2D & p)
  {
    add(prefix + "_x", p.x);
    add(prefix + "_y", p.y);
    add(prefix + "_yaw", p.theta);
  }
  void append(const std::string & path) const
  {
    namespace fs = std::filesystem;
    if (fs::path(path).has_parent_path()) {
      fs::create_directories(fs::path(path).parent_path());
    }
    const bool header = !fs::exists(path);
    std::ofstream f(path, std::ios::app);
    if (header) {
      for (size_t i = 0; i < names_.size(); ++i) {
        f << (i ? "," : "") << names_[i];
      }
      f << "\n";
    }
    for (size_t i = 0; i < values_.size(); ++i) {
      std::string v = values_[i];
      for (auto & c : v) {
        if (c == ',' || c == '\n') {
          c = ';';
        }
      }
      f << (i ? "," : "") << v;
    }
    f << "\n";
  }

private:
  std::vector<std::string> names_, values_;
};

std::string boxSdf(const ramp::Vec3 & s, const std::string & name)
{
  const double m = 0.2;
  const std::string path = "/tmp/ramp_" + name + "_" + std::to_string(getpid()) + ".sdf";
  std::ofstream f(path);
  f << "<?xml version=\"1.0\"?><sdf version=\"1.9\"><model name=\"" << name << "\"><link name=\"link\">"
    << "<inertial><mass>" << m << "</mass><inertia><ixx>" << m * (s.y() * s.y() + s.z() * s.z()) / 12
    << "</ixx><iyy>" << m * (s.x() * s.x() + s.z() * s.z()) / 12 << "</iyy><izz>"
    << m * (s.x() * s.x() + s.y() * s.y()) / 12 << "</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>"
    << "</inertia></inertial>"
    << "<collision name=\"c\"><geometry><box><size>" << s.x() << " " << s.y() << " " << s.z()
    << "</size></box></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>"
    << "</surface></collision>"
    << "<visual name=\"v\"><geometry><box><size>" << s.x() << " " << s.y()
    << " " << s.z() << "</size></box></geometry><material><ambient>0.85 0.25 0.2 1</ambient>"
    << "<diffuse>0.85 0.25 0.2 1</diffuse></material></visual></link>"
    // Ground truth of the box for scoring (same topic as the world's target_box).
    << "<plugin filename=\"gz-sim-odometry-publisher-system\" name=\"gz::sim::systems::OdometryPublisher\">"
    << "<odom_frame>map</odom_frame><odom_topic>/ramp/ground_truth/object</odom_topic>"
    << "<tf_topic>/ramp/ground_truth/object_tf</tf_topic><odom_publish_frequency>10</odom_publish_frequency>"
    << "<dimensions>3</dimensions></plugin></model></sdf>\n";
  return path;
}

std::string intruderSdf()
{
  // A standing person in work clothes and a hi-vis vest: two legs (what the 0.43 m LiDAR
  // plane sees), torso, arms, head.  Static: it appears, stays, and is removed.
  const std::string path = "/tmp/ramp_intruder_" + std::to_string(getpid()) + ".sdf";
  auto box = [](const char * n, double x, double y, double z, double sx, double sy, double sz, const char * rgb) {
      std::ostringstream o;
      o << "<visual name=\"" << n << "\"><pose>" << x << " " << y << " " << z << " 0 0 0</pose><geometry><box><size>"
        << sx << " " << sy << " " << sz << "</size></box></geometry><material><ambient>" << rgb << " 1</ambient><diffuse>"
        << rgb << " 1</diffuse></material></visual>"
        << "<collision name=\"c_" << n << "\"><pose>" << x << " " << y << " " << z << " 0 0 0</pose><geometry><box><size>"
        << sx << " " << sy << " " << sz << "</size></box></geometry></collision>";
      return o.str();
    };
  auto cyl = [](const char * n, double x, double y, double z, double r, double l, const char * rgb) {
      std::ostringstream o;
      o << "<visual name=\"" << n << "\"><pose>" << x << " " << y << " " << z << " 0 0 0</pose><geometry><cylinder><radius>"
        << r << "</radius><length>" << l << "</length></cylinder></geometry><material><ambient>" << rgb
        << " 1</ambient><diffuse>" << rgb << " 1</diffuse></material></visual>"
        << "<collision name=\"c_" << n << "\"><pose>" << x << " " << y << " " << z << " 0 0 0</pose><geometry><cylinder><radius>"
        << r << "</radius><length>" << l << "</length></cylinder></geometry></collision>";
      return o.str();
    };
  std::ofstream f(path);
  f << "<?xml version=\"1.0\"?><sdf version=\"1.9\"><model name=\"intruder\"><static>true</static><link name=\"link\">"
    << cyl("leg_l", 0.0, 0.10, -0.40, 0.075, 0.90, "0.15 0.20 0.32")
    << cyl("leg_r", 0.0, -0.10, -0.40, 0.075, 0.90, "0.15 0.20 0.32")
    << box("shoe_l", 0.05, 0.10, -0.82, 0.26, 0.11, 0.07, "0.12 0.12 0.12")
    << box("shoe_r", 0.05, -0.10, -0.82, 0.26, 0.11, 0.07, "0.12 0.12 0.12")
    << box("torso", 0.0, 0.0, 0.33, 0.24, 0.42, 0.58, "0.18 0.24 0.38")
    << box("vest", 0.0, 0.0, 0.36, 0.26, 0.44, 0.40, "0.85 0.90 0.15")
    << cyl("arm_l", 0.0, 0.26, 0.28, 0.05, 0.60, "0.18 0.24 0.38")
    << cyl("arm_r", 0.0, -0.26, 0.28, 0.05, 0.60, "0.18 0.24 0.38")
    << "<visual name=\"head\"><pose>0 0 0.76 0 0 0</pose><geometry><sphere><radius>0.11</radius></sphere></geometry>"
    << "<material><ambient>0.80 0.64 0.52 1</ambient><diffuse>0.80 0.64 0.52 1</diffuse></material></visual>"
    << "<visual name=\"helmet\"><pose>0 0 0.83 0 0 0</pose><geometry><sphere><radius>0.115</radius></sphere></geometry>"
    << "<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>"
    << "</link></model></sdf>\n";
  return path;
}
}  // namespace

// ============================================================================ setup
Mission::Mission(rclcpp::Node::SharedPtr node)
: node_(std::move(node))
{
  auto param = [this](const std::string & name, auto def) {
      using T = decltype(def);
      if (!node_->has_parameter(name)) {
        node_->declare_parameter<T>(name, def);
      }
      return node_->get_parameter(name).get_value<T>();
    };
  const std::string home = std::getenv("HOME") ? std::getenv("HOME") : "/tmp";
  const std::string core_config = param("core_config", ament_index_cpp::get_package_share_directory("ramp_core") +
    "/config/ramp_core.yaml");
  const std::string scenario_file = param("scenario_file", std::string());
  scenario_name_ = param("scenario_name", std::string("unnamed"));
  method_ = param("method", std::string("robust"));
  seed_ = param("seed", int64_t{1});
  results_csv_ = param("results_csv", home + "/ramp_results/missions.csv");
  arrivals_csv_ = param("arrivals_csv", std::string());
  world_ = param("world_name", std::string("ramp"));
  const std::string mode = param("recovery", std::string("recover"));
  fault_ = param("fault", std::string("none"));
  do_place_ = param("place", true);
  active_view_ = param("active_view", false);
  view_retry_guard_ = param("view_retry_guard", false);
  p_min_here_ = param("p_min_here", 0.80);
  nav_timeout_s_ = param("nav_timeout_s", 180.0);
  look_height_ = param("look_height", 0.30);
  look_height_wide_ = param("look_height_wide", 0.42);
  prior_offset_m_ = param("prior_offset_m", 0.25);
  kidnap_dxy_ = param("kidnap_dxy", 0.30);
  kidnap_dyaw_ = param("kidnap_dyaw", 0.15);
  intruder_delay_s_ = param("intruder_delay_s", 1.0);
  intruder_duration_s_ = param("intruder_duration_s", 8.0);
  arm_sigma_ = param("arm_sigma", 0.003);
  max_approach_attempts_ = static_cast<int>(param("max_approach_attempts", int64_t{3}));
  max_arm_attempts_ = static_cast<int>(param("max_arm_attempts", int64_t{3}));

  if (scenario_file.empty()) {
    throw std::runtime_error("parameter scenario_file is required");
  }
  if (mode == "none") {
    mode_ = RecoveryMode::None;
  } else if (mode == "refuse") {
    mode_ = RecoveryMode::Refuse;
  } else if (mode == "recover") {
    mode_ = RecoveryMode::Recover;
  } else {
    throw std::runtime_error("recovery must be none | refuse | recover, got '" + mode + "'");
  }
  if (fault_ != "none" && fault_ != "stale_prior" && fault_ != "kidnap" && fault_ != "intruder") {
    throw std::runtime_error("fault must be none | stale_prior | kidnap | intruder, got '" + fault_ + "'");
  }
  ramp::loadCoreConfig(core_config, robot_, params_, noise_);
  scenario_ = ramp::loadScenario(scenario_file);
  rng_.seed(static_cast<uint64_t>(seed_) * 7919ULL + 17ULL);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions so;
  so.callback_group = cb_group_;

  gt_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/ramp/ground_truth/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      ramp::Pose2D p(m->pose.pose.position.x, m->pose.pose.position.y, tf2::getYaw(m->pose.pose.orientation));
      std::lock_guard<std::mutex> lk(mutex_);
      if (!gt_checked_) {
        // The first message must match the spawn pose; otherwise another simulation is
        // publishing on this domain and its ground truth must not be used for scoring.
        const double d = std::hypot(p.x - scenario_.start.x, p.y - scenario_.start.y);
        gt_checked_ = true;
        gt_valid_ = d < 0.5;
        if (!gt_valid_) {
          RCLCPP_ERROR(node_->get_logger(), "ground truth %.2f m from the spawn pose: another simulation?", d);
        }
      }
      if (gt_valid_) {
        gt_base_ = p;
      }
    }, so);
  gt_obj_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/ramp/ground_truth/object", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      ramp::ObjectState o = scenario_.object;
      o.position = ramp::Vec3(m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z);
      o.yaw = tf2::getYaw(m->pose.pose.orientation);
      std::lock_guard<std::mutex> lk(mutex_);
      gt_obj_ = o;
    }, so);
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      const Eigen::Vector2d p(m->pose.pose.position.x, m->pose.pose.position.y);
      std::lock_guard<std::mutex> lk(mutex_);
      if (last_odom_xy_) {
        odom_dist_ += (p - *last_odom_xy_).norm();
      }
      last_odom_xy_ = p;
    }, so);
  health_sub_ = node_->create_subscription<LocalizationHealth>(
    "/localization_health", rclcpp::QoS(1).transient_local(),
    [this](LocalizationHealth::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lk(mutex_);
      health_ = *m;
    }, so);
  safety_sub_ = node_->create_subscription<SafetyState>(
    "/ramp/safety/state", 10, [this](SafetyState::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lk(mutex_);
      safety_ = *m;
      rec_.min_dynamic_range = std::min(rec_.min_dynamic_range, m->min_dynamic_range);
    }, so);

  stage_pub_ = node_->create_publisher<std_msgs::msg::String>("/ramp/mission/stage", rclcpp::QoS(10).transient_local());
  initialpose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
  detach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/ramp/gripper/detach", 10);

  planner_client_ = node_->create_client<SelectBasePose>("/ramp/select_base_pose", rclcpp::ServicesQoS(), cb_group_);
  detect_client_ = node_->create_client<DetectObject>("/ramp/detect_object", rclcpp::ServicesQoS(), cb_group_);
  nav_active_client_ = node_->create_client<std_srvs::srv::Trigger>(
    "/lifecycle_manager_navigation/is_active", rclcpp::ServicesQoS(), cb_group_);
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose", cb_group_);
  spin_client_ = rclcpp_action::create_client<Spin>(node_, "spin", cb_group_);
  backup_client_ = rclcpp_action::create_client<BackUp>(node_, "backup", cb_group_);
}

void Mission::init()
{
  setStage("wait_for_system");
  RCLCPP_INFO(node_->get_logger(), "mission: method=%s recovery=%s fault=%s place=%d seed=%ld",
    method_.c_str(), mode_ == RecoveryMode::None ? "none" : (mode_ == RecoveryMode::Refuse ? "refuse" : "recover"),
    fault_.c_str(), hasPlaceTask(), static_cast<long>(seed_));
  if (!planner_client_->wait_for_service(120s)) {throw std::runtime_error("planner service not available");}
  if (!detect_client_->wait_for_service(120s)) {throw std::runtime_error("detector service not available");}
  if (!nav_client_->wait_for_action_server(180s)) {throw std::runtime_error("navigate_to_pose not available");}
  if (!spin_client_->wait_for_action_server(60s) || !backup_client_->wait_for_action_server(60s)) {
    throw std::runtime_error("Nav2 spin / backup behaviours not available");
  }
  if (!waitNavActive(300.0)) {throw std::runtime_error("Nav2 lifecycle never became active");}
  for (int i = 0; i < 300 && !groundTruthBase(); ++i) {std::this_thread::sleep_for(100ms);}
  if (!groundTruthBase()) {throw std::runtime_error("no ground truth odometry");}
  auto start = believedPose(60.0);
  if (!start) {throw std::runtime_error("no map -> base_footprint transform (AMCL)");}
  rec_.start = *start;

  using moveit::planning_interface::MoveGroupInterface;
  arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
  gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");
  arm_->setPoseReferenceFrame("base_footprint");
  arm_->setEndEffectorLink("tcp_link");
  arm_->setPlanningTime(5.0);
  arm_->setNumPlanningAttempts(3);
  arm_->setMaxVelocityScalingFactor(0.3);
  arm_->setMaxAccelerationScalingFactor(0.3);
  // The controllers may still be spawning: MoveIt cannot execute anything until the joint
  // state broadcaster publishes every joint.
  bool have_state = false;
  for (int i = 0; i < 60 && !have_state && rclcpp::ok(); ++i) {
    have_state = arm_->getCurrentState(2.0) != nullptr && gripper_->getCurrentState(2.0) != nullptr;
  }
  if (!have_state) {
    throw std::runtime_error("no complete joint state from the controllers");
  }

  // The task request: where the box is believed to be before driving.
  std::normal_distribution<double> N(0.0, 1.0);
  prior_ = scenario_.object;
  if (fault_ == "stale_prior") {
    // The box was moved along the counter after the request was made.  Shift the request
    // towards the middle of the counter so the stale position is still on the counter.
    const ramp::Vec2 n = scenario_.edge.normal.normalized();
    ramp::Vec2 t(-n.y(), n.x());
    const ramp::Vec2 to_mid = ramp::Vec2(4.0, 3.0) - scenario_.object.position.head<2>();
    if (t.dot(to_mid) < 0) {
      t = -t;
    }
    prior_.position.head<2>() += prior_offset_m_ * t;
  }
  prior_.position.x() += noise_.obj_sigma_xy * N(rng_);
  prior_.position.y() += noise_.obj_sigma_xy * N(rng_);
  prior_.position.z() += noise_.obj_sigma_z * N(rng_);
  rec_.t_start = nowS();
  setupPlanningScene(*start);
}

// ============================================================================ BT leaves
bool Mission::planBasePose(const std::string & task, bool use_measured, bool is_recovery)
{
  setStage(std::string(is_recovery ? "replan_" : "plan_") + task);
  task_ = task;
  if (is_recovery) {
    beginRecovery();
    ++rec_.n_replans;
  }
  const auto start = believedPose();
  if (!start) {
    fail("no_localisation", "no map -> base_footprint");
    return false;
  }
  ramp::ObjectState est;
  if (task == "pick") {
    est = (use_measured && measured_) ? *measured_ : prior_;
    look_estimate_ = est;
  } else {
    est = scenario_.place.object;
    est.position.z() += place_drop_;
  }
  auto req = std::make_shared<SelectBasePose::Request>();
  req->object_pose.header.frame_id = "map";
  req->object_pose.pose.position.x = est.position.x();
  req->object_pose.pose.position.y = est.position.y();
  req->object_pose.pose.position.z = est.position.z();
  req->object_pose.pose.orientation = yawQuat(est.yaw);
  req->object_size = {est.size.x(), est.size.y(), est.size.z()};
  req->start_x = start->x;
  req->start_y = start->y;
  req->start_yaw = start->theta;
  req->method = method_;
  req->task = task;
  auto fut = planner_client_->async_send_request(req);
  if (fut.wait_for(60s) != std::future_status::ready) {
    fail("planner_timeout", task);
    return false;
  }
  const auto res = fut.get();
  ++rec_.n_plans;
  if (task == "pick" && rec_.pick_est_success < 0 && !is_recovery) {
    rec_.pick_est_success = res->estimated_success;
    rec_.pick_plan_ms = res->planning_time_ms;
  }
  if (task == "place" && rec_.place_est_success < 0) {
    rec_.place_est_success = res->estimated_success;
  }
  if (!res->success) {
    fail(std::string(task == "place" ? "place_" : "") + (res->rejected ? "refused" : "planner_failed"),
      res->message);
    return false;
  }
  goal_ = ramp::Pose2D(res->base_goal.pose.position.x, res->base_goal.pose.position.y,
      tf2::getYaw(res->base_goal.pose.orientation));
  RCLCPP_INFO(node_->get_logger(), "%s base goal (%.2f, %.2f, %.0f deg) P=%.2f",
    task.c_str(), goal_.x, goal_.y, goal_.theta * 57.2958, res->estimated_success);
  return true;
}

bool Mission::navigateToBase()
{
  if (!goStow()) {
    return false;
  }
  setStage("drive_to_" + task_);
  const double t0 = nowS();
  nav_from_ = believedPose().value_or(goal_);
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = node_->now();
  goal.pose.pose.position.x = goal_.x;
  goal.pose.pose.position.y = goal_.y;
  goal.pose.pose.orientation = yawQuat(goal_.theta);
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr handle;
  for (int attempt = 0; attempt < 3 && !handle; ++attempt) {
    auto gh = nav_client_->async_send_goal(goal);
    if (gh.wait_for(30s) == std::future_status::ready) {
      handle = gh.get();
    }
    if (!handle) {
      RCLCPP_WARN(node_->get_logger(), "NavigateToPose goal rejected, retrying in 5 s");
      std::this_thread::sleep_for(5s);
    }
  }
  const std::string prefix = task_ == "place" ? "place_" : "";
  if (!handle) {
    fail(prefix + "nav_rejected", "");
    return false;
  }
  auto res = nav_client_->async_get_result(handle);
  if (res.wait_for(std::chrono::duration<double>(nav_timeout_s_)) != std::future_status::ready) {
    nav_client_->async_cancel_all_goals();
    fail(prefix + "nav_timeout", "");
    return false;
  }
  const double dt = nowS() - t0;
  rec_.nav_s += dt;
  if (res.get().code != rclcpp_action::ResultCode::SUCCEEDED) {
    fail(prefix + "nav_failed", "");
    return false;
  }
  std::this_thread::sleep_for(1500ms);   // let the base settle before measuring anything
  recordArrival(task_, dt);
  if (fault_ == "kidnap" && task_ == "pick" && !kidnap_done_) {
    injectKidnap();
  }
  const auto b = believedPose();
  if (b) {
    setupPlanningScene(*b);
  }
  return true;
}

bool Mission::localisationOk()
{
  setStage("check_localisation_" + task_);
  std::this_thread::sleep_for(1000ms);
  std::optional<LocalizationHealth> h;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    h = health_;
  }
  if (h && task_ == "pick") {
    rec_.loc_level_pick = h->level;
    rec_.loc_sigma_pick = h->sigma_xy;
  }
  if (mode_ == RecoveryMode::None) {
    return true;
  }
  if (h && h->level == LocalizationHealth::OK) {
    return true;
  }
  fail("localisation_degraded", h ? h->message : "no health message");
  return false;
}

bool Mission::relocalise()
{
  setStage("relocalise");
  beginRecovery();
  ++rec_.n_relocalisations;
  // Back away from the furniture first: a 0.60 x 0.50 m base cannot turn on the spot right
  // next to a counter.  Then a full turn gives AMCL a scan of the whole room.
  BackUp::Goal bu;
  bu.target.x = 0.35;
  bu.speed = 0.15;
  bu.time_allowance.sec = 20;
  auto gh = backup_client_->async_send_goal(bu);
  if (gh.wait_for(10s) == std::future_status::ready && gh.get()) {
    auto r = backup_client_->async_get_result(gh.get());
    r.wait_for(30s);
  }
  Spin::Goal sp;
  sp.target_yaw = static_cast<float>(2.0 * M_PI);
  sp.time_allowance.sec = 60;
  auto gs = spin_client_->async_send_goal(sp);
  bool spun = false;
  if (gs.wait_for(10s) == std::future_status::ready && gs.get()) {
    auto r = spin_client_->async_get_result(gs.get());
    spun = r.wait_for(90s) == std::future_status::ready &&
      r.get().code == rclcpp_action::ResultCode::SUCCEEDED;
  }
  std::this_thread::sleep_for(1500ms);
  std::optional<LocalizationHealth> h;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    h = health_;
  }
  if (h && h->level == LocalizationHealth::OK) {
    RCLCPP_INFO(node_->get_logger(), "re-localised (sigma_xy %.3f m)%s", h->sigma_xy, spun ? "" : ", spin incomplete");
    return true;
  }
  fail("localisation_degraded", "still degraded after re-localising");
  return false;
}

bool Mission::lookAndDetect(double height, bool centre_on_measured, const std::string & recovery_kind)
{
  setStage(recovery_kind.empty() ? "look_" + task_ : recovery_kind);
  if (!recovery_kind.empty()) {
    beginRecovery();
    if (recovery_kind == "regrasp") {
      ++rec_.n_regrasps;
    } else {
      ++rec_.n_relooks;
    }
  }
  const auto base = believedPose();
  if (!base) {
    fail("no_localisation", "");
    return false;
  }
  const ramp::ObjectState target = (centre_on_measured && measured_) ? *measured_ :
    (look_estimate_ ? *look_estimate_ : prior_);
  const ramp::Vec3 top = target.position + ramp::Vec3(0, 0, 0.5 * target.size.z());
  const ramp::Vec2 p = base->inverseTransformPoint(top.head<2>());
  const ramp::Vec3 target_in_base(p.x(), p.y(), top.z());
  const double yaw_in_base = ramp::wrapAngle(target.yaw - base->theta);

  ramp::GraspCheckResult look;
  const bool view_recovery = task_ == "pick" && !recovery_kind.empty() &&
      mode_ == RecoveryMode::Recover;
  const auto view_started = std::chrono::steady_clock::now();
  bool active_selected = false;
  // Optional recovery-only view selection. No simulator truth enters the score.
  // Actual arm motion still goes through MoveIt and the existing safety supervisor.
  if (active_view_ && view_recovery) {
    const auto current = arm_->getCurrentJointValues();
    const double sigma = measured_ && measured_partial_ ?
      std::clamp(measured_sigma_xy_ * 3.0, 0.02, 0.15) :
      std::clamp(noise_.obj_sigma_xy, 0.02, 0.15);
    const double radius = 0.5 * std::hypot(target.size.x(), target.size.y());
    double best = -std::numeric_limits<double>::infinity();
    double best_visibility = 0.0;
    std::optional<ramp::ViewAttempt> best_attempt;
    int guard_rejected = 0;
    if (current.size() == 6 && (!view_retry_guard_ || view_attempts_.budgetAvailable())) {
      for (double h : {0.24, 0.30, 0.36, 0.42, 0.48}) {
        for (const auto & offset : std::array<ramp::Vec2, 5>{
            ramp::Vec2(0, 0), ramp::Vec2(.06, 0), ramp::Vec2(-.06, 0),
            ramp::Vec2(0, .06), ramp::Vec2(0, -.06)}) {
          ramp::Vec3 centre = target_in_base;
          centre.head<2>() += offset;
          auto cand = ramp::checkLookPose(robot_, scenario_.scene, *base, centre,
              yaw_in_base, h, look_, params_.execution.grasp);
          if (!cand.feasible) {continue;}
          // Reject central line-of-sight obstructions by known static furniture.
          const ramp::Vec2 xy = base->transformPoint(centre.head<2>());
          const ramp::Vec3 camera(xy.x(), xy.y(), centre.z() + h);
          const ramp::Vec2 obj_xy = base->transformPoint(target_in_base.head<2>());
          const ramp::Vec3 aim(obj_xy.x(), obj_xy.y(), target_in_base.z());
          bool blocked = false;
          for (int j = 0; j < 20 && !blocked; ++j) {
            const double t = j / 20.0;
            const ramp::Vec3 ray = (1.0-t)*camera + t*aim;
            for (const auto & box : scenario_.scene.boxes) {
              if ((ray.array() >= box.min.array()).all() &&
                  (ray.array() <= box.max.array()).all()) {blocked = true; break;}
            }
          }
          if (blocked) {continue;}
          double travel = 0;
          for (size_t j = 0; j < current.size(); ++j) {
            travel += std::abs(cand.q_grasp[j] - current[j]);
          }
          const auto score = ramp::scoreTopDownView(h, offset.x(), offset.y(), radius,
              sigma, travel);
          const ramp::ViewAttempt attempt{base->x, base->y, base->theta, cand.q_grasp};
          if (view_retry_guard_ && !view_attempts_.allows(attempt, score.visibility, score.utility)) {
            ++guard_rejected;
            continue;
          }
          if (score.visibility > 0 && score.utility > best) {
            best = score.utility;
            best_visibility = score.visibility;
            best_attempt = attempt;
            look = cand;
            RCLCPP_INFO(node_->get_logger(),
                "V2_VIEW candidate_best h=%.2f dx=%.2f dy=%.2f vis=%.3f gain=%.3f utility=%.3f",
                h, offset.x(), offset.y(), score.visibility, score.information, score.utility);
          }
        }
      }
    }
    if (view_retry_guard_) {
      // Count attempts before executing motion: failures consume budget too.
      if (look.feasible && (!best_attempt ||
          !view_attempts_.remember(*best_attempt, best_visibility, best))) {
        look = ramp::GraspCheckResult{};
      }
      RCLCPP_INFO(node_->get_logger(), "V2_VIEW_GUARD used=%zu rejected=%d budget_available=%d",
          view_attempts_.count(), guard_rejected, static_cast<int>(view_attempts_.budgetAvailable()));
    }
    active_selected = look.feasible;
    RCLCPP_INFO(node_->get_logger(), "V2_VIEW selection=%s score=%.3f",
        active_selected ? "active" : "fixed_fallback", best);
  }
  for (double h : {height, height - 0.06, height - 0.12}) {
    if (look.feasible) {break;}
    look = ramp::checkLookPose(robot_, scenario_.scene, *base, target_in_base, yaw_in_base, h, look_,
        params_.execution.grasp);
    if (look.feasible) {
      break;
    }
  }
  bool detected = false;
  if (look.feasible && moveArmToJoints(look.q_grasp, "look")) {
    std::this_thread::sleep_for(500ms);
    auto req = std::make_shared<DetectObject::Request>();
    req->not_before = node_->now();
    req->n_frames = 3;
    req->timeout_s = 20.0;
    auto fut = detect_client_->async_send_request(req);
    if (fut.wait_for(30s) == std::future_status::ready) {
      const auto res = fut.get();
      if (res->success) {
        ramp::ObjectState m = scenario_.object;
        m.position = ramp::Vec3(res->pose.pose.pose.position.x, res->pose.pose.pose.position.y,
            res->pose.pose.pose.position.z);
        m.yaw = tf2::getYaw(res->pose.pose.pose.orientation);
        measured_ = m;
        measured_sigma_xy_ = std::sqrt(res->pose.pose.covariance[0]);
        measured_sigma_z_ = std::sqrt(res->pose.pose.covariance[14]);
        measured_partial_ = res->partial;
        detected = true;
        if (task_ == "pick") {
          rec_.det_ok = true;
          rec_.det_partial = res->partial;
          rec_.det_n_points = res->n_points;
          rec_.det_sigma_xy = measured_sigma_xy_;
          // Detector error relative to the base (what the grasp uses: the localisation
          // error cancels), and in the map (includes AMCL's error).
          const auto gt = groundTruthObject();
          const auto gtb = groundTruthBase();
          if (gt && gtb) {
            const ramp::Vec2 meas_rel = base->inverseTransformPoint(m.position.head<2>());
            const ramp::Vec2 true_rel = gtb->inverseTransformPoint(gt->position.head<2>());
            rec_.det_err_xy = (meas_rel - true_rel).norm();
            rec_.det_err_map_xy = (gt->position.head<2>() - m.position.head<2>()).norm();
            rec_.det_err_z = std::abs(gt->position.z() - m.position.z());
            rec_.det_err_yaw = yawErrMod90(gt->yaw - gtb->theta, m.yaw - base->theta);
          }
        }
        RCLCPP_INFO(node_->get_logger(), "detected: %s", res->message.c_str());
      } else {
        last_failure_msg_ = res->message;
      }
    }
  } else if (!look.feasible) {
    last_failure_msg_ = std::string("no look pose: ") + ramp::toString(look.reason);
  }
  if (view_recovery) {
    const double wall_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - view_started).count();
    const char * status = detected ? (measured_partial_ ? "partial" : "complete") :
        (last_failure_kind_ == "protective_stop" ? "protective_stop" : "no_detection");
    RCLCPP_INFO(node_->get_logger(), "V2_VIEW_RESULT selection=%s outcome=%s wall_s=%.3f",
        active_selected ? "active" : "fixed", status, wall_s);
  }
  if (detected) {
    return true;
  }
  if (last_failure_kind_ == "protective_stop") {
    return false;
  }
  if (mode_ == RecoveryMode::None && task_ == "pick") {
    // No checks: reach for the pre-drive estimate, as the original pipeline would.
    measured_ = look_estimate_ ? *look_estimate_ : prior_;
    measured_sigma_xy_ = noise_.obj_sigma_xy;
    measured_sigma_z_ = noise_.obj_sigma_z;
    measured_partial_ = false;
    rec_.det_used_prior = true;
    RCLCPP_WARN(node_->get_logger(), "box not seen; using the pre-drive estimate (recovery=none)");
    return true;
  }
  fail("not_detected", last_failure_msg_);
  return false;
}

bool Mission::detectionComplete()
{
  if (mode_ == RecoveryMode::None) {
    return true;
  }
  if (measured_ && !measured_partial_) {
    return true;
  }
  fail("partial_view", "box only partly in view");
  return false;
}

bool Mission::reliableFromHere(const std::string & task)
{
  setStage("check_" + task);
  const auto base = believedPose();
  if (!base) {
    fail("no_localisation", "");
    return false;
  }
  ramp::HereEstimate est;
  if (task == "pick") {
    if (!measured_) {
      fail("not_detected", "no measurement");
      return false;
    }
    const ramp::Vec3 g = measured_->graspPoint(params_.execution.grasp_depth);
    const ramp::Vec2 p = base->inverseTransformPoint(g.head<2>());
    est = ramp::successFromHere(robot_, scenario_.scene, params_.execution, *base,
        ramp::Vec3(p.x(), p.y(), g.z()), ramp::wrapAngle(measured_->yaw - base->theta),
        std::hypot(measured_sigma_xy_, arm_sigma_), std::hypot(measured_sigma_z_, arm_sigma_));
    rec_.p_here_pick = est.p_success;
  } else {
    ramp::ObjectState t = scenario_.place.object;
    t.position.z() += place_drop_;
    const ramp::Vec3 g = t.graspPoint(params_.execution.grasp_depth);
    const ramp::Vec2 p = base->inverseTransformPoint(g.head<2>());
    ramp::ExecutionParams ex = params_.execution;
    ex.tolerance.xy = scenario_.place.region_half;
    ex.tolerance.z = 0.03;
    // Open loop: the drop point is reached through the localisation estimate.  Its error is
    // the calibrated one (noise.loc_sigma_xy, measured against ground truth); AMCL's own
    // covariance is more conservative and is only used to gate on health (localisationOk).
    const double s_loc = noise_.loc_sigma_xy;
    est = ramp::successFromHere(robot_, scenario_.scene, ex, *base, ramp::Vec3(p.x(), p.y(), g.z()),
        ramp::wrapAngle(t.yaw - base->theta), std::hypot(s_loc, arm_sigma_), arm_sigma_);
    rec_.p_here_place = est.p_success;
  }
  RCLCPP_INFO(node_->get_logger(), "%s from here: P=%.3f (%s, tolerance factor %.3f)", task.c_str(),
    est.p_success, est.grasp.feasible ? "feasible" : ramp::toString(est.grasp.reason), est.p_tolerance);
  if (mode_ == RecoveryMode::None || est.p_success >= p_min_here_) {
    endRecovery();
    return true;
  }
  char buf[96];
  std::snprintf(buf, sizeof(buf), "P=%.2f < %.2f (%s)", est.p_success, p_min_here_,
    est.grasp.feasible ? "tolerance" : ramp::toString(est.grasp.reason));
  fail(task == "pick" ? "unreliable_here" : "place_unreliable_here", buf);
  return false;
}

bool Mission::executePick()
{
  setStage("pick");
  const double t0 = nowS();
  struct Timer
  {
    Mission * m;
    double t0;
    ~Timer() {m->rec_.arm_s += m->nowS() - t0;}
  } timer{this, t0};

  if (fault_ == "intruder" && !intruder_done_) {
    startIntruder();
  }
  if (pick_phase_ < 4) {
    const auto base = believedPose();
    if (!base || !measured_) {
      fail("no_localisation", "");
      return false;
    }
    const ramp::Vec3 g = measured_->graspPoint(params_.execution.grasp_depth);
    const ramp::Vec2 p = base->inverseTransformPoint(g.head<2>());
    const ramp::Vec3 tcp(p.x(), p.y(), g.z());
    const double yaw = ramp::wrapAngle(measured_->yaw - base->theta);
    moveGripper(kGripperOpen);
    // First choice: the planner's analytic IK solution as a joint goal (same model that scored
    // the base pose).  Fallback: MoveIt pose goals for the four symmetric gripper yaws.
    bool ok = false;
    const ramp::GraspCheckResult ik = ramp::checkTopDownGrasp(
      robot_, scenario_.scene, *base, tcp, yaw, params_.execution.grasp, false);
    have_grasp_q_ = false;
    if (ik.feasible) {
      grasp_tcp_ = ramp::topDownTcp(tcp, ik.tcp_yaw_in_base);
      grasp_q_ = ik.q_grasp;
      have_grasp_q_ = true;
      ok = moveArmToJoints(ik.q_pregrasp, "pre-grasp");
      rec_.ik_source = "analytic";
      if (!ok && last_failure_kind_ == "protective_stop") {
        return false;
      }
    }
    for (int k = 0; k < 4 && !ok; ++k) {
      const double y = ramp::wrapAngle(yaw + k * M_PI / 2.0);
      const ramp::Vec3 pre = tcp + ramp::Vec3(0, 0, params_.execution.grasp.pregrasp_height);
      arm_->setPoseTarget(toPose(ramp::topDownTcp(pre, y)));
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      if (static_cast<bool>(arm_->plan(plan))) {
        grasp_tcp_ = ramp::topDownTcp(tcp, y);
        have_grasp_q_ = false;
        rec_.ik_source = "moveit";
        ok = executeWithSafety([&]() {return static_cast<bool>(arm_->execute(plan));}, "pre-grasp");
        if (!ok && last_failure_kind_ == "protective_stop") {
          return false;
        }
      }
    }
    if (!ok) {
      fail("arm_unreachable", "no pre-grasp plan");
      return false;
    }
    pick_phase_ = 1;
    if (!descend(grasp_tcp_, have_grasp_q_ ? &grasp_q_ : nullptr, "descent")) {
      return false;
    }
    std::this_thread::sleep_for(500ms);

    // Score the grasp: the real TCP (ground-truth base + forward kinematics) against the real box.
    const auto tcp_tf = lookup("base_footprint", "tcp_link");
    const auto gt_base = groundTruthBase();
    const auto gt_obj = groundTruthObject();
    if (!tcp_tf || !gt_base || !gt_obj) {
      fail("error", "no ground truth for scoring");
      return false;
    }
    const ramp::Vec2 tcp_xy = gt_base->transformPoint(
      ramp::Vec2(tcp_tf->transform.translation.x, tcp_tf->transform.translation.y));
    const ramp::Vec3 g_true = gt_obj->graspPoint(params_.execution.grasp_depth);
    rec_.grasp_err_xy = (tcp_xy - g_true.head<2>()).norm();
    rec_.grasp_err_z = std::abs(tcp_tf->transform.translation.z - g_true.z());
    if (rec_.grasp_err_xy > params_.execution.tolerance.xy || rec_.grasp_err_z > params_.execution.tolerance.z) {
      ramp::Iso3 up = grasp_tcp_;
      up.translation().z() += params_.execution.grasp.pregrasp_height;
      moveArmCartesian(up, "retreat");
      pick_phase_ = 0;
      char buf[64];
      std::snprintf(buf, sizeof(buf), "err %.3f m xy, %.3f m z", rec_.grasp_err_xy, rec_.grasp_err_z);
      fail("grasp_miss", buf);
      return false;
    }

    // Emulated grasp: swap the free box for one that the wrist's DetachableJoint welds on.
    const double tcp_yaw = gt_base->theta + tf2::getYaw(tcp_tf->transform.rotation);
    ramp::Iso3 box_pose = ramp::Iso3::Identity();
    box_pose.translation() = ramp::Vec3(tcp_xy.x(), tcp_xy.y(),
        tcp_tf->transform.translation.z - (0.5 * scenario_.object.size.z() - params_.execution.grasp_depth));
    box_pose.linear() = Eigen::AngleAxisd(tcp_yaw, ramp::Vec3::UnitZ()).toRotationMatrix();
    GzWorld gz(world_);
    if (!gz.removeModel("target_box") || !gz.spawnSdf("grasped_box", boxSdf(scenario_.object.size, "grasped_box"), box_pose)) {
      RCLCPP_WARN(node_->get_logger(), "gz world edit failed - grasp is scored but not shown");
    }
    moveGripper(kGripperOnBox);
    moveit_msgs::msg::AttachedCollisionObject att;
    att.link_name = "tcp_link";
    att.object.header.frame_id = "tcp_link";
    att.object.id = "grasped_box";
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {scenario_.object.size.x(), scenario_.object.size.y(), scenario_.object.size.z()};
    geometry_msgs::msg::Pose bp;
    bp.position.z = 0.5 * scenario_.object.size.z() - params_.execution.grasp_depth;
    bp.orientation.w = 1.0;
    att.object.primitives.push_back(box);
    att.object.primitive_poses.push_back(bp);
    att.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    att.touch_links = {"tcp_link", "gripper_base_link", "gripper_left_finger_link", "gripper_right_finger_link"};
    moveit::planning_interface::PlanningSceneInterface().applyAttachedCollisionObject(att);
    rec_.picked = true;
    pick_phase_ = 4;
  }
  if (pick_phase_ == 4) {
    ramp::Iso3 up = grasp_tcp_;
    up.translation().z() += params_.execution.grasp.pregrasp_height;
    if (!moveArmCartesian(up, "lift")) {
      return false;
    }
    pick_phase_ = 5;
  }
  if (pick_phase_ == 5) {
    if (!goStow()) {
      return false;
    }
    pick_phase_ = 6;
  }
  endRecovery();
  return true;
}

bool Mission::executePlace()
{
  setStage("place");
  struct Timer
  {
    Mission * m;
    double t0;
    ~Timer() {m->rec_.arm_s += m->nowS() - t0;}
  } timer{this, nowS()};

  if (place_phase_ == 0) {
    const auto base = believedPose();
    if (!base) {
      fail("no_localisation", "");
      return false;
    }
    ramp::ObjectState t = scenario_.place.object;
    t.position.z() += place_drop_;
    const ramp::Vec3 g = t.graspPoint(params_.execution.grasp_depth);
    const ramp::Vec2 p = base->inverseTransformPoint(g.head<2>());
    const ramp::Vec3 tcp(p.x(), p.y(), g.z());
    const ramp::GraspCheckResult ik = ramp::checkTopDownGrasp(robot_, scenario_.scene, *base, tcp,
        ramp::wrapAngle(t.yaw - base->theta), params_.execution.grasp, false);
    if (!ik.feasible) {
      fail("place_unreachable", ramp::toString(ik.reason));
      return false;
    }
    place_tcp_ = ramp::topDownTcp(tcp, ik.tcp_yaw_in_base);
    place_q_ = ik.q_grasp;
    if (!moveArmToJoints(ik.q_pregrasp, "pre-place")) {
      return false;
    }
    place_phase_ = 1;
  }
  if (place_phase_ == 1) {
    if (!descend(place_tcp_, &place_q_, "place_descent")) {
      return false;
    }
    place_phase_ = 2;
  }
  if (place_phase_ == 2) {
    moveGripper(kGripperOpen);
    detach_pub_->publish(std_msgs::msg::Empty());
    std::this_thread::sleep_for(800ms);
    arm_->detachObject("grasped_box");
    moveit::planning_interface::PlanningSceneInterface().removeCollisionObjects({"grasped_box"});
    rec_.released = true;
    place_phase_ = 3;
  }
  if (place_phase_ == 3) {
    ramp::Iso3 up = place_tcp_;
    up.translation().z() += params_.execution.grasp.pregrasp_height;
    if (!moveArmCartesian(up, "retreat")) {
      return false;
    }
    place_phase_ = 4;
  }
  endRecovery();
  return true;
}

bool Mission::verifyPlacement()
{
  setStage("verify_place");
  // Look at the drop point and measure where the box really is.
  measured_.reset();
  look_estimate_ = scenario_.place.object;
  const bool seen = lookAndDetect(look_height_, false, "");
  if (seen && measured_) {
    const ramp::Vec2 d = measured_->position.head<2>() - scenario_.place.object.position.head<2>();
    rec_.place_det_err_xy = d.norm();
    rec_.place_verified = std::abs(d.x()) <= scenario_.place.region_half &&
      std::abs(d.y()) <= scenario_.place.region_half;
  }
  goStow();
  if (mode_ == RecoveryMode::None || rec_.place_verified) {
    return true;
  }
  fail("place_unverified", seen ? "box outside the place region" : "box not seen at the drop point");
  return false;
}

bool Mission::stowArm()
{
  setStage("stow");
  return goStow();
}

bool Mission::waitSafetyClear()
{
  setStage("wait_safety");
  beginRecovery();
  ++rec_.n_safety_resumes;
  const auto deadline = std::chrono::steady_clock::now() + 90s;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (safety_ && safety_->state == SafetyState::OK) {
        RCLCPP_INFO(node_->get_logger(), "protective zone clear, resuming");
        return true;
      }
    }
    std::this_thread::sleep_for(200ms);
  }
  fail("safety_timeout", "zone not clear after 90 s");
  return false;
}

void Mission::setStage(const std::string & stage)
{
  stage_ = stage;
  std_msgs::msg::String m;
  m.data = stage;
  stage_pub_->publish(m);
  RCLCPP_INFO(node_->get_logger(), "[stage] %s", stage.c_str());
}

void Mission::error(const std::string & what)
{
  fail("error", what);
}

// ============================================================================ helpers
void Mission::fail(const std::string & kind, const std::string & msg)
{
  last_failure_kind_ = kind;
  last_failure_msg_ = msg;
  fail_stage_ = stage_;
  RCLCPP_WARN(node_->get_logger(), "FAIL %s at %s: %s", kind.c_str(), stage_.c_str(), msg.c_str());
}

void Mission::beginRecovery()
{
  if (recovery_t0_ < 0.0) {
    recovery_t0_ = nowS();
  }
}

void Mission::endRecovery()
{
  if (recovery_t0_ >= 0.0) {
    rec_.recovery_s += nowS() - recovery_t0_;
    recovery_t0_ = -1.0;
  }
}

std::optional<geometry_msgs::msg::TransformStamped> Mission::lookup(
  const std::string & target, const std::string & source, double timeout_s)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    try {
      return tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      std::this_thread::sleep_for(100ms);
    }
  }
  return std::nullopt;
}

std::optional<ramp::Pose2D> Mission::believedPose(double timeout_s)
{
  const auto t = lookup("map", "base_footprint", timeout_s);
  if (!t) {
    return std::nullopt;
  }
  return ramp::Pose2D(t->transform.translation.x, t->transform.translation.y, tf2::getYaw(t->transform.rotation));
}

std::optional<ramp::Pose2D> Mission::groundTruthBase()
{
  std::lock_guard<std::mutex> lk(mutex_);
  return gt_base_;
}

std::optional<ramp::ObjectState> Mission::groundTruthObject()
{
  std::lock_guard<std::mutex> lk(mutex_);
  return gt_obj_;
}

bool Mission::waitNavActive(double timeout_s)
{
  const auto t0 = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    if (nav_active_client_->wait_for_service(1s)) {
      auto fut = nav_active_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
      if (fut.wait_for(5s) == std::future_status::ready && fut.get()->success) {
        return true;
      }
    }
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > timeout_s) {
      return false;
    }
    std::this_thread::sleep_for(1s);
  }
  return false;
}

void Mission::setupPlanningScene(const ramp::Pose2D & believed)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  std::vector<moveit_msgs::msg::CollisionObject> objs;
  const ramp::Pose2D inv = believed.inverse();
  // Every box, every time: the scene is expressed in base_footprint, so an object that is
  // not refreshed after a drive stays where it was *relative to the robot* - a phantom
  // (a far-away counter once appeared over the workbench's drop zone that way).
  for (const auto & b : scenario_.scene.boxes) {
    const ramp::Vec3 c = b.centre();
    moveit_msgs::msg::CollisionObject o;
    o.header.frame_id = "base_footprint";
    o.id = b.name;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    const ramp::Vec3 s = b.size();
    box.dimensions = {s.x(), s.y(), s.z()};
    const ramp::Vec2 p = inv.transformPoint(c.head<2>());
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = c.z();
    pose.orientation = yawQuat(inv.theta);
    o.primitives.push_back(box);
    o.primitive_poses.push_back(pose);
    o.operation = moveit_msgs::msg::CollisionObject::ADD;
    objs.push_back(o);
  }
  psi.applyCollisionObjects(objs);
}

bool Mission::executeWithSafety(const std::function<bool()> & motion, const std::string & what)
{
  uint32_t stops_before = 0;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (safety_) {
      stops_before = safety_->n_protective_stops;
    }
  }
  if (motion()) {
    return true;
  }
  std::this_thread::sleep_for(300ms);
  bool stopped = false;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    stopped = safety_ && (safety_->n_protective_stops > stops_before ||
      safety_->state == SafetyState::PROTECTIVE_STOP);
  }
  if (stopped) {
    fail("protective_stop", what);
  } else {
    fail("arm_execution_failed", what);
  }
  return false;
}

bool Mission::moveArmToJoints(const ramp::Joints & q, const std::string & what)
{
  arm_->setJointValueTarget(std::vector<double>(q.begin(), q.end()));
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (!static_cast<bool>(arm_->plan(plan))) {
    fail(what == "look" ? "look_unplannable" : "arm_unreachable", what + ": no collision-free path");
    return false;
  }
  return executeWithSafety([&]() {return static_cast<bool>(arm_->execute(plan));}, what);
}

bool Mission::moveArmCartesian(const ramp::Iso3 & target, const std::string & what)
{
  moveit_msgs::msg::RobotTrajectory traj;
  const double frac = arm_->computeCartesianPath({toPose(target)}, 0.005, traj, true);
  if (frac < 0.95) {
    fail(what == "descent" ? "descent_blocked" : (what == "place_descent" ? "place_descent_blocked" :
      (what == "lift" ? "lift_blocked" : what + "_blocked")), "cartesian fraction " + std::to_string(frac));
    return false;
  }
  return executeWithSafety([&]() {return static_cast<bool>(arm_->execute(traj));}, what);
}

bool Mission::descend(const ramp::Iso3 & target, const ramp::Joints * q_target, const std::string & what)
{
  if (moveArmCartesian(target, what)) {
    return true;
  }
  if (last_failure_kind_ == "protective_stop" || !q_target) {
    return false;
  }
  // The straight-line path can stop short when the numerical IK of the Cartesian planner
  // loses the branch near the end; the analytic solution of the end pose is known, so
  // plan a collision-checked joint-space motion to it instead.
  RCLCPP_WARN(node_->get_logger(), "%s: straight line incomplete, joint-space move to the IK solution", what.c_str());
  const std::string kind = last_failure_kind_, msg = last_failure_msg_;
  if (moveArmToJoints(*q_target, what)) {
    ++rec_.n_joint_descents;
    return true;
  }
  if (last_failure_kind_ != "protective_stop") {
    fail(kind, msg + "; joint-space move also failed");
  }
  return false;
}

bool Mission::moveGripper(double opening)
{
  gripper_->setJointValueTarget(std::vector<double>{opening, opening});
  return static_cast<bool>(gripper_->move());
}

bool Mission::goStow()
{
  // Already folded (within 3 deg on every joint)?  Then there is nothing to plan.
  const auto cur = arm_->getCurrentJointValues();
  const std::vector<double> stow{M_PI, -2.0, 2.4, -2.0, -1.5708, 0.0};
  bool at = cur.size() == stow.size();
  for (size_t i = 0; at && i < cur.size(); ++i) {
    at = std::abs(ramp::wrapAngle(cur[i] - stow[i])) < 0.05;
  }
  if (at) {
    return true;
  }
  arm_->setNamedTarget("stow");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (!static_cast<bool>(arm_->plan(plan))) {
    fail("stow_unplannable", "no path to stow");
    return false;
  }
  return executeWithSafety([&]() {return static_cast<bool>(arm_->execute(plan));}, "stow");
}

void Mission::recordArrival(const std::string & task, double nav_s)
{
  const auto reached = groundTruthBase();
  const auto believed = believedPose();
  if (!reached) {
    return;
  }
  if (task == "pick") {
    rec_.pick_arrived = true;
    rec_.pick_goal = goal_;
    rec_.pick_reached = *reached;
    rec_.pick_believed = believed.value_or(*reached);
  } else {
    rec_.place_arrived = true;
    rec_.place_goal = goal_;
    rec_.place_reached = *reached;
    rec_.place_believed = believed.value_or(*reached);
  }
  if (arrivals_csv_.empty()) {
    return;
  }
  CsvRow r;
  r.add("wall_time", std::time(nullptr));
  r.add("scenario", scenario_name_);
  r.add("method", method_);
  r.add("recovery", mode_ == RecoveryMode::None ? "none" : (mode_ == RecoveryMode::Refuse ? "refuse" : "recover"));
  r.add("fault", fault_);
  r.add("seed", seed_);
  r.add("task", task);
  r.add("from_x", nav_from_.x);
  r.add("from_y", nav_from_.y);
  r.addPose("goal", goal_);
  r.addPose("reached", *reached);
  r.addPose("believed", believed.value_or(*reached));
  r.add("nav_s", nav_s);
  r.append(arrivals_csv_);
}

void Mission::injectKidnap()
{
  const auto b = believedPose();
  if (!b) {
    return;
  }
  // Test harness: tell AMCL the robot is somewhere it is not, with a wide covariance, as a
  // wheel slip or a bump would.  The robot must notice before it reaches across the counter.
  const ramp::Pose2D wrong = b->compose(ramp::Pose2D(kidnap_dxy_, 0.5 * kidnap_dxy_, kidnap_dyaw_));
  geometry_msgs::msg::PoseWithCovarianceStamped m;
  m.header.frame_id = "map";
  m.header.stamp = node_->now();
  m.pose.pose.position.x = wrong.x;
  m.pose.pose.position.y = wrong.y;
  m.pose.pose.orientation = yawQuat(wrong.theta);
  m.pose.covariance[0] = m.pose.covariance[7] = 0.25 * 0.25;
  m.pose.covariance[35] = 0.25 * 0.25;
  initialpose_pub_->publish(m);
  kidnap_done_ = true;
  RCLCPP_WARN(node_->get_logger(), "FAULT kidnap: AMCL re-initialised %.2f m / %.2f rad off", std::hypot(kidnap_dxy_, 0.5 * kidnap_dxy_), kidnap_dyaw_);
  std::this_thread::sleep_for(2000ms);
}

void Mission::startIntruder()
{
  intruder_done_ = true;
  intruder_thread_ = std::thread([this]() {
      std::this_thread::sleep_for(std::chrono::duration<double>(intruder_delay_s_));
      const auto base = groundTruthBase();
      if (!base) {
        return;
      }
      // Beside the robot, on whichever side is further from the furniture.
      ramp::Pose2D best;
      double best_d = -1.0;
      for (double side : {1.0, -1.0}) {
        const ramp::Vec2 p = base->transformPoint(ramp::Vec2(0.25, side * 0.72));
        double d = 1e9;
        for (const auto & b : scenario_.scene.boxes) {
          d = std::min(d, b.signedDistance(ramp::Vec3(p.x(), p.y(), 0.5)));
        }
        if (d > best_d) {
          best_d = d;
          best = ramp::Pose2D(p.x(), p.y(), 0.0);
        }
      }
      ramp::Iso3 T = ramp::Iso3::Identity();
      T.translation() = ramp::Vec3(best.x, best.y, 0.85);
      // facing the robot
      T.linear() = Eigen::AngleAxisd(std::atan2(base->y - best.y, base->x - best.x), ramp::Vec3::UnitZ())
        .toRotationMatrix();
      GzWorld gz(world_);
      const bool ok = gz.spawnSdf("intruder", intruderSdf(), T);
      RCLCPP_WARN(node_->get_logger(), "FAULT intruder at (%.2f, %.2f), %.2f m from furniture: %s",
        best.x, best.y, best_d, ok ? "spawned" : "spawn FAILED");
      std::this_thread::sleep_for(std::chrono::duration<double>(intruder_duration_s_));
      gz.removeModel("intruder");
      RCLCPP_WARN(node_->get_logger(), "FAULT intruder removed");
    });
}

// ============================================================================ result
void Mission::finish(bool tree_succeeded)
{
  if (intruder_thread_.joinable()) {
    intruder_thread_.join();
  }
  endRecovery();
  rec_.mission_s = nowS() - rec_.t_start;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    rec_.nav_dist = odom_dist_;
    if (safety_) {
      rec_.safety_stops = safety_->n_protective_stops;
      rec_.safety_violation_s = safety_->violation_time_s;
    }
  }
  // Ground-truth scoring of the whole task.
  const auto gt = groundTruthObject();
  if (rec_.released && gt) {
    const ramp::Vec3 d = gt->position - scenario_.place.object.position;
    rec_.place_err_xy = d.head<2>().norm();
    rec_.placed_true = std::abs(d.x()) <= scenario_.place.region_half &&
      std::abs(d.y()) <= scenario_.place.region_half && std::abs(d.z()) < 0.03;
  }
  if (tree_succeeded) {
    const bool truly = hasPlaceTask() ? rec_.placed_true : rec_.picked;
    rec_.outcome = truly ? "success" : "false_success";
  } else {
    rec_.outcome = last_failure_kind_.empty() ? "error" : last_failure_kind_;
    rec_.fail_stage = fail_stage_;
  }
  rec_.message = rec_.outcome == "success" ? "" : last_failure_msg_;   // recovered failures are not the result
  setStage("done");

  const char * mode = mode_ == RecoveryMode::None ? "none" : (mode_ == RecoveryMode::Refuse ? "refuse" : "recover");
  CsvRow r;
  r.add("wall_time", std::time(nullptr));
  r.add("scenario", scenario_name_);
  r.add("scenario_id", scenario_.id);
  r.add("method", method_);
  r.add("recovery", std::string(mode));
  r.add("fault", fault_);
  r.add("seed", seed_);
  r.add("outcome", rec_.outcome);
  r.add("fail_stage", rec_.fail_stage);
  r.add("mission_s", rec_.mission_s);
  r.add("nav_s", rec_.nav_s);
  r.add("arm_s", rec_.arm_s);
  r.add("recovery_s", rec_.recovery_s);
  r.add("nav_dist", rec_.nav_dist);
  r.add("n_plans", rec_.n_plans);
  r.add("n_replans", rec_.n_replans);
  r.add("n_relooks", rec_.n_relooks);
  r.add("n_relocalisations", rec_.n_relocalisations);
  r.add("n_safety_resumes", rec_.n_safety_resumes);
  r.add("n_regrasps", rec_.n_regrasps);
  r.add("pick_est_success", rec_.pick_est_success);
  r.add("pick_plan_ms", rec_.pick_plan_ms);
  r.add("pick_arrived", rec_.pick_arrived);
  r.addPose("pick_goal", rec_.pick_goal);
  r.addPose("pick_reached", rec_.pick_reached);
  const ramp::Pose2D ea = rec_.pick_goal.inverse().compose(rec_.pick_reached);
  r.add("pick_arrival_dx", rec_.pick_arrived ? ea.x : 0.0);
  r.add("pick_arrival_dy", rec_.pick_arrived ? ea.y : 0.0);
  r.add("pick_arrival_dyaw", rec_.pick_arrived ? ea.theta : 0.0);
  r.add("pick_loc_err_xy", rec_.pick_arrived ?
    std::hypot(rec_.pick_believed.x - rec_.pick_reached.x, rec_.pick_believed.y - rec_.pick_reached.y) : -1.0);
  r.add("pick_loc_err_yaw", rec_.pick_arrived ? ramp::wrapAngle(rec_.pick_believed.theta - rec_.pick_reached.theta) : 0.0);
  r.add("loc_level_pick", rec_.loc_level_pick);
  r.add("loc_sigma_pick", rec_.loc_sigma_pick);
  r.add("det_ok", rec_.det_ok);
  r.add("det_partial", rec_.det_partial);
  r.add("det_used_prior", rec_.det_used_prior);
  r.add("det_n_points", rec_.det_n_points);
  r.add("det_err_xy", rec_.det_err_xy);
  r.add("det_err_map_xy", rec_.det_err_map_xy);
  r.add("det_err_z", rec_.det_err_z);
  r.add("det_err_yaw", rec_.det_err_yaw);
  r.add("det_sigma_xy", rec_.det_sigma_xy);
  r.add("p_here_pick", rec_.p_here_pick);
  r.add("picked", rec_.picked);
  r.add("grasp_err_xy", rec_.grasp_err_xy);
  r.add("grasp_err_z", rec_.grasp_err_z);
  r.add("ik_source", rec_.ik_source);
  r.add("n_joint_descents", rec_.n_joint_descents);
  r.add("place_est_success", rec_.place_est_success);
  r.add("place_arrived", rec_.place_arrived);
  r.addPose("place_goal", rec_.place_goal);
  r.addPose("place_reached", rec_.place_reached);
  const ramp::Pose2D ep = rec_.place_goal.inverse().compose(rec_.place_reached);
  r.add("place_arrival_dx", rec_.place_arrived ? ep.x : 0.0);
  r.add("place_arrival_dy", rec_.place_arrived ? ep.y : 0.0);
  r.add("place_arrival_dyaw", rec_.place_arrived ? ep.theta : 0.0);
  r.add("place_loc_err_xy", rec_.place_arrived ?
    std::hypot(rec_.place_believed.x - rec_.place_reached.x, rec_.place_believed.y - rec_.place_reached.y) : -1.0);
  r.add("p_here_place", rec_.p_here_place);
  r.add("released", rec_.released);
  r.add("place_err_xy", rec_.place_err_xy);
  r.add("placed_true", rec_.placed_true);
  r.add("place_verified", rec_.place_verified);
  r.add("place_det_err_xy", rec_.place_det_err_xy);
  r.add("safety_stops", rec_.safety_stops);
  r.add("safety_violation_s", rec_.safety_violation_s);
  r.add("min_dynamic_range", std::isfinite(rec_.min_dynamic_range) ? rec_.min_dynamic_range : -1.0);
  r.addPose("start", rec_.start);
  r.add("message", rec_.message);
  r.append(results_csv_);
  RCLCPP_INFO(node_->get_logger(), "MISSION RESULT: %s (%s) in %.0f s, %d replans, %d re-looks, %d re-localisations, "
    "%d safety resumes, recovery %.0f s", rec_.outcome.c_str(), rec_.message.c_str(), rec_.mission_s,
    rec_.n_replans, rec_.n_relooks, rec_.n_relocalisations, rec_.n_safety_resumes, rec_.recovery_s);
}

}  // namespace ramp_supervisor
