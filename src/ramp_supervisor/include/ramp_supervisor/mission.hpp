// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Everything the behaviour tree's leaves act on: ROS clients, the robot's beliefs (base pose,
// measured object), the mission record that becomes one CSV row, and the fault-injection hooks
// used by the experiments.  Each public action is one BT leaf (see bt_nodes.cpp and
// behavior_trees/pick_and_place.xml); it returns true on success and, on failure, records why
// in `last_failure` / `last_failure_kind`.
//
// Recovery modes (parameter `recovery`):
//   none     no runtime checks: the robot always attempts (the original pipeline).  If the box
//            is not seen, it reaches for the pre-drive estimate.  The safety monitor only logs.
//   refuse   checks (localisation health, complete detection, P(success) from here) and
//            refuses safely when one fails.  The safety monitor enforces protective stops.
//   recover  the same checks, plus recovery: re-localise and drive back, look again with a
//            wider view or re-centred, re-plan the base pose with the measured object, resume
//            after a protective stop, re-measure and re-grasp after a miss.
//
// Ground truth (Gazebo) is used only to score the mission and by the fault injector.
#pragma once

#include "ramp_core/config.hpp"
#include "ramp_core/grasp_check.hpp"
#include "ramp_core/scenario.hpp"
#include "ramp_core/view_retry_guard.hpp"
#include "ramp_interfaces/msg/localization_health.hpp"
#include "ramp_interfaces/msg/safety_state.hpp"
#include "ramp_interfaces/srv/detect_object.hpp"
#include "ramp_interfaces/srv/select_base_pose.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>

namespace ramp_supervisor
{

enum class RecoveryMode {None, Refuse, Recover};

/// One mission = one CSV row.  -1 / empty = did not happen.
struct MissionRecord
{
  std::string outcome{"not_started"};
  std::string fail_stage;
  std::string message;
  double t_start{0}, mission_s{0}, nav_s{0}, arm_s{0}, recovery_s{0}, nav_dist{0};
  int n_plans{0}, n_replans{0}, n_relooks{0}, n_relocalisations{0}, n_safety_resumes{0}, n_regrasps{0};
  // pick
  double pick_est_success{-1}, pick_plan_ms{0};
  ramp::Pose2D pick_goal, pick_reached, pick_believed;
  bool pick_arrived{false};
  bool det_ok{false}, det_partial{false}, det_used_prior{false};
  int det_n_points{0};
  double det_err_xy{-1}, det_err_map_xy{-1}, det_err_z{-1}, det_err_yaw{-1}, det_sigma_xy{-1};
  double p_here_pick{-1};
  int loc_level_pick{-1};
  double loc_sigma_pick{-1};
  bool picked{false};
  double grasp_err_xy{-1}, grasp_err_z{-1};
  std::string ik_source;
  int n_joint_descents{0};   ///< descents that needed the joint-space fallback
  // place
  double place_est_success{-1};
  ramp::Pose2D place_goal, place_reached, place_believed;
  bool place_arrived{false};
  double p_here_place{-1};
  bool released{false}, placed_true{false}, place_verified{false};
  double place_err_xy{-1}, place_det_err_xy{-1};
  // safety
  uint32_t safety_stops{0};
  double safety_violation_s{0}, min_dynamic_range{std::numeric_limits<double>::infinity()};
  ramp::Pose2D start;
};

class Mission
{
public:
  explicit Mission(rclcpp::Node::SharedPtr node);

  /// Wait for every server and topic; create the MoveIt interfaces.  Throws on failure.
  void init();

  // ---- BT leaves ---------------------------------------------------------------------
  bool planBasePose(const std::string & task, bool use_measured, bool is_recovery);
  bool navigateToBase();
  bool localisationOk();
  bool relocalise();
  bool lookAndDetect(double height, bool centre_on_measured, const std::string & recovery_kind);
  bool detectionComplete();
  bool reliableFromHere(const std::string & task);
  bool executePick();
  bool executePlace();
  bool verifyPlacement();
  bool stowArm();
  bool waitSafetyClear();
  bool lastFailureIs(const std::string & kind) const {return last_failure_kind_ == kind;}
  bool recoveryEnabled() const {return mode_ == RecoveryMode::Recover;}
  bool hasPlaceTask() const {return scenario_.place.enabled && do_place_;}
  void setStage(const std::string & stage);
  /// Record an unexpected exception as the mission outcome.
  void error(const std::string & what);

  /// Score with ground truth, fill the record and append it to the CSV.
  void finish(bool tree_succeeded);
  int approachAttempts() const {return mode_ == RecoveryMode::Recover ? max_approach_attempts_ : 1;}
  int armAttempts() const {return mode_ == RecoveryMode::Recover ? max_arm_attempts_ : 1;}
  const MissionRecord & record() const {return rec_;}

private:
  // helpers
  void fail(const std::string & kind, const std::string & msg);
  std::optional<ramp::Pose2D> believedPose(double timeout_s = 5.0);
  std::optional<geometry_msgs::msg::TransformStamped> lookup(
    const std::string & target, const std::string & source, double timeout_s = 5.0);
  std::optional<ramp::Pose2D> groundTruthBase();
  std::optional<ramp::ObjectState> groundTruthObject();
  bool waitNavActive(double timeout_s);
  void setupPlanningScene(const ramp::Pose2D & believed);
  bool moveArmToJoints(const ramp::Joints & q, const std::string & what);
  bool moveArmCartesian(const ramp::Iso3 & target, const std::string & what);
  /// Straight down to `target`; if that path is incomplete, a joint-space move to q_target.
  bool descend(const ramp::Iso3 & target, const ramp::Joints * q_target, const std::string & what);
  bool moveGripper(double opening);
  bool executeWithSafety(const std::function<bool()> & motion, const std::string & what);
  bool goStow();
  void injectKidnap();
  void startIntruder();
  void recordArrival(const std::string & task, double nav_s);
  void beginRecovery();
  void endRecovery();
  double nowS() {return node_->now().seconds();}

  rclcpp::Node::SharedPtr node_;
  RecoveryMode mode_{RecoveryMode::Recover};
  std::string method_, scenario_name_, results_csv_, arrivals_csv_, world_, fault_;
  int64_t seed_{1};
  bool do_place_{true};
  bool active_view_{false}, view_retry_guard_{false};
  ramp::ViewRetryGuard view_attempts_;
  int max_approach_attempts_{3}, max_arm_attempts_{3};
  double p_min_here_{0.80}, nav_timeout_s_{180.0}, look_height_{0.30}, look_height_wide_{0.42};
  double prior_offset_m_{0.0}, kidnap_dxy_{0.30}, kidnap_dyaw_{0.15};
  double intruder_delay_s_{1.0}, intruder_duration_s_{8.0};
  double arm_sigma_{0.003};      ///< arm calibration error on top of the detector's [m]
  double place_drop_{0.01};      ///< release height above the place surface [m]

  ramp::RobotModel robot_;
  ramp::PlannerParams params_;
  ramp::NoiseModel noise_;
  ramp::Scenario scenario_;
  ramp::LookParams look_;
  std::mt19937_64 rng_;

  // beliefs
  ramp::ObjectState prior_;                 ///< pre-drive estimate (task request)
  std::optional<ramp::ObjectState> measured_;
  std::optional<ramp::ObjectState> look_estimate_;   ///< estimate the current base goal was planned for
  double measured_sigma_xy_{0.0}, measured_sigma_z_{0.0};
  bool measured_partial_{false};
  ramp::Pose2D goal_, nav_from_;
  std::string task_{"pick"};
  int pick_phase_{0}, place_phase_{0};
  ramp::Joints grasp_q_{}, place_q_{};
  bool have_grasp_q_{false};
  ramp::Iso3 grasp_tcp_{ramp::Iso3::Identity()}, place_tcp_{ramp::Iso3::Identity()};
  bool kidnap_done_{false}, intruder_done_{false};
  double recovery_t0_{-1.0};

  std::string last_failure_kind_, last_failure_msg_, stage_, fail_stage_;
  MissionRecord rec_;

  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Client<ramp_interfaces::srv::SelectBasePose>::SharedPtr planner_client_;
  rclcpp::Client<ramp_interfaces::srv::DetectObject>::SharedPtr detect_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav_active_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<nav2_msgs::action::Spin>::SharedPtr spin_client_;
  rclcpp_action::Client<nav2_msgs::action::BackUp>::SharedPtr backup_client_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_sub_, gt_obj_sub_, odom_sub_;
  rclcpp::Subscription<ramp_interfaces::msg::LocalizationHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<ramp_interfaces::msg::SafetyState>::SharedPtr safety_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stage_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach_pub_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_, gripper_;

  std::mutex mutex_;
  std::optional<ramp::Pose2D> gt_base_;
  std::optional<ramp::ObjectState> gt_obj_;
  bool gt_checked_{false}, gt_valid_{false};
  std::optional<ramp_interfaces::msg::LocalizationHealth> health_;
  std::optional<ramp_interfaces::msg::SafetyState> safety_;
  std::optional<Eigen::Vector2d> last_odom_xy_;
  double odom_dist_{0.0};
  std::thread intruder_thread_;
};

}  // namespace ramp_supervisor
