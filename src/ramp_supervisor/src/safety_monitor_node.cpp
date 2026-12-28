// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Safety monitor: a separate node with authority over the motors, independent of the
// mission logic.
//
//   1. Base gate.  Nav2's command (/ramp/cmd_vel_request) is passed to the wheels only while
//      the arm is folded inside the footprint (stow / carry pose).  Otherwise the base is held.
//   2. Protective zone.  LiDAR returns that the static map does not explain (a person, a cart)
//      within zone_radius of the base, while the arm is out of its stow pose, put the monitor
//      in PROTECTIVE_STOP: every arm trajectory is cancelled through the controller's action
//      interface, and the state stays PROTECTIVE_STOP until the zone has been clear for
//      clear_time_s.  The supervisor waits for OK before it moves the arm again.
//
// With enforcing:=false (the "no safety monitor" baseline) nothing is held or cancelled; the
// node only measures how long the arm moved while the zone was occupied (violation_time_s).
//
// This is a software illustration of the idea behind zone-based safety scanners, not a safety
// function: a real system implements it in certified hardware (ISO 13849 / IEC 61508).
#include "ramp_interfaces/msg/safety_state.hpp"

#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using ramp_interfaces::msg::SafetyState;

class SafetyMonitorNode : public rclcpp::Node
{
public:
  SafetyMonitorNode()
  : Node("safety_monitor")
  {
    enforcing_ = declare_parameter<bool>("enforcing", true);
    base_guard_enabled_ = declare_parameter<bool>("base_dynamic_guard", false);
    base_clear_time_ = declare_parameter<double>("base_clear_time_s", 0.6);
    base_scan_timeout_ = declare_parameter<double>("base_scan_timeout_s", 0.35);
    zone_radius_ = declare_parameter<double>("zone_radius", 0.95);
    static_tol_ = declare_parameter<double>("static_tolerance", 0.15);
    min_points_ = declare_parameter<int>("min_points", 4);
    clear_time_ = declare_parameter<double>("clear_time_s", 2.0);
    stow_tol_ = declare_parameter<double>("stow_tolerance", 0.10);
    moving_vel_ = declare_parameter<double>("moving_velocity", 0.02);
    stow_ = declare_parameter<std::vector<double>>("stow", {M_PI, -2.0, 2.4, -2.0, -1.5708, 0.0});
    arm_joints_ = declare_parameter<std::vector<std::string>>("arm_joints", {
      "ur_shoulder_pan_joint", "ur_shoulder_lift_joint", "ur_elbow_joint",
      "ur_wrist_1_joint", "ur_wrist_2_joint", "ur_wrist_3_joint"});
    const std::string cancel_srv = declare_parameter<std::string>(
      "cancel_service", "/arm_controller/follow_joint_trajectory/_action/cancel_goal");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/diff_drive_controller/cmd_vel", 10);
    state_pub_ = create_publisher<SafetyState>("/ramp/safety/state", 10);
    cancel_client_ = create_client<action_msgs::srv::CancelGoal>(cancel_srv);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        map_ = m;
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {onScan(*m);});
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 20, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {onJoints(*m);});
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/ramp/cmd_vel_request", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {onCmd(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "safety monitor up (%s), zone %.2f m", enforcing_ ? "ENFORCING" : "observe only",
      zone_radius_);
    if (base_guard_enabled_) {
      RCLCPP_INFO(get_logger(), "experimental base dynamic-obstacle guard enabled: zone %.2f m, scan timeout %.2f s, clear %.2f s",
        zone_radius_, base_scan_timeout_, base_clear_time_);
    }
  }

private:
  bool staticCell(double x, double y) const
  {
    // Occupied map cell within static_tolerance of (x, y)?  Unknown counts as static too.
    const auto & info = map_->info;
    const double res = info.resolution;
    const int ci = static_cast<int>(std::floor((x - info.origin.position.x) / res));
    const int cj = static_cast<int>(std::floor((y - info.origin.position.y) / res));
    const int k = static_cast<int>(std::ceil(static_tol_ / res));
    for (int dj = -k; dj <= k; ++dj) {
      for (int di = -k; di <= k; ++di) {
        const int i = ci + di, j = cj + dj;
        if (i < 0 || j < 0 || i >= static_cast<int>(info.width) || j >= static_cast<int>(info.height)) {
          return true;
        }
        const int8_t v = map_->data[static_cast<size_t>(j) * info.width + static_cast<size_t>(i)];
        if (v < 0 || v > 50) {
          return true;
        }
      }
    }
    return false;
  }

  void onScan(const sensor_msgs::msg::LaserScan & s)
  {
    geometry_msgs::msg::TransformStamped t_ml, t_mb;
    try {
      t_ml = tf_buffer_->lookupTransform("map", s.header.frame_id, tf2::TimePointZero);
      t_mb = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    if (!map_) {
      return;
    }
    const double lx = t_ml.transform.translation.x, ly = t_ml.transform.translation.y;
    const double lyaw = tf2::getYaw(t_ml.transform.rotation);
    const double bx = t_mb.transform.translation.x, by = t_mb.transform.translation.y;
    int n = 0;
    double dmin = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      const double r = s.ranges[i];
      if (!std::isfinite(r) || r < s.range_min || r > s.range_max) {
        continue;
      }
      const double a = lyaw + s.angle_min + static_cast<double>(i) * s.angle_increment;
      const double x = lx + r * std::cos(a), y = ly + r * std::sin(a);
      const double d = std::hypot(x - bx, y - by);
      if (d > zone_radius_ || staticCell(x, y)) {
        continue;
      }
      ++n;
      dmin = std::min(dmin, d);
    }
    zone_occupied_ = n >= min_points_;
    min_dynamic_range_ = dmin;
    last_scan_ = now();
    // Only the optional base guard uses these timestamps. Keep original arm experiment
    // semantics unchanged. A missing/stale scan or gap resets the clear interval.
    if (base_guard_enabled_) {
      const rclcpp::Time stamp(s.header.stamp, get_clock()->get_clock_type());
      const double age = (last_scan_ - stamp).seconds();
      const bool valid = stamp.nanoseconds() > 0 && age >= -0.02 && age < base_scan_timeout_;
      if (!valid) {
        base_scan_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        base_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      } else {
        const bool gap = base_scan_stamp_.nanoseconds() == 0 ||
          (stamp - base_scan_stamp_).seconds() > base_scan_timeout_ || stamp < base_scan_stamp_;
        base_scan_stamp_ = stamp;
        if (zone_occupied_) {
          base_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        } else if (gap || base_clear_since_.nanoseconds() == 0) {
          base_clear_since_ = stamp;
        }
      }
    }
  }

  void onJoints(const sensor_msgs::msg::JointState & js)
  {
    std::map<std::string, size_t> idx;
    for (size_t i = 0; i < js.name.size(); ++i) {
      idx[js.name[i]] = i;
    }
    bool stowed = true, moving = false, complete = true;
    for (size_t k = 0; k < arm_joints_.size(); ++k) {
      const auto it = idx.find(arm_joints_[k]);
      if (it == idx.end()) {
        complete = false;
        break;
      }
      const double q = js.position[it->second];
      if (std::abs(std::remainder(q - stow_[k], 2.0 * M_PI)) > stow_tol_) {
        stowed = false;
      }
      if (it->second < js.velocity.size() && std::abs(js.velocity[it->second]) > moving_vel_) {
        moving = true;
      }
    }
    if (!complete) {
      return;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    arm_stowed_ = stowed;
    arm_moving_ = moving;
  }

  void onCmd(const geometry_msgs::msg::TwistStamped & cmd)
  {
    bool hold = false, arm_hold = false, dynamic_hold = false;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      const bool nonzero = std::abs(cmd.twist.linear.x) > 1e-3 || std::abs(cmd.twist.angular.z) > 1e-3;
      arm_hold = enforcing_ && !arm_stowed_ && nonzero;
      if (enforcing_ && base_guard_enabled_) {
        const auto t = now();
        const double age = (t - base_scan_stamp_).seconds();
        const bool fresh = base_scan_stamp_.nanoseconds() > 0 && age >= -0.02 && age < base_scan_timeout_;
        const bool clear = fresh && !zone_occupied_ && base_clear_since_.nanoseconds() > 0 &&
          (t - base_clear_since_).seconds() >= base_clear_time_;
        dynamic_hold = !clear && nonzero;
        if (dynamic_hold && !base_guard_stopped_) {
          base_guard_stopped_ = true;
          const char * reason = !fresh ? "stale/missing scan" :
            (zone_occupied_ ? "unmapped obstacle" : "waiting for clear zone");
          RCLCPP_WARN(get_logger(), "BASE GUARD STOP: %s, range %.3f m", reason, min_dynamic_range_);
        } else if (clear && base_guard_stopped_) {
          base_guard_stopped_ = false;
          RCLCPP_INFO(get_logger(), "BASE GUARD CLEAR: velocity commands permitted");
        }
      }
      hold = arm_hold || dynamic_hold;
      base_blocked_ = hold;
    }
    if (hold) {
      geometry_msgs::msg::TwistStamped zero;
      zero.header = cmd.header;
      // A new zero command is safe to timestamp now; never refresh stale nonzero commands.
      if (base_guard_enabled_) {zero.header.stamp = now();}
      cmd_pub_->publish(zero);
      if (arm_hold) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "base command held: arm is not stowed");
      }
    } else {
      cmd_pub_->publish(cmd);
    }
  }

  void cancelArm()
  {
    if (!cancel_client_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<action_msgs::srv::CancelGoal::Request>();   // zero id + stamp: cancel all
    cancel_client_->async_send_request(req);
  }

  void tick()
  {
    const auto t = now();
    SafetyState s;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      const double dt = last_tick_.nanoseconds() > 0 ? (t - last_tick_).seconds() : 0.0;
      last_tick_ = t;
      const bool fresh = last_scan_.nanoseconds() > 0 && (t - last_scan_).seconds() < 0.6;
      const bool occupied = fresh && zone_occupied_;
      if (occupied) {
        last_occupied_ = t;
      }
      if (occupied && arm_moving_) {
        violation_time_ += dt;
      }
      const bool hazard = occupied && !arm_stowed_;
      if (enforcing_) {
        if (hazard && state_ == SafetyState::OK) {
          state_ = SafetyState::PROTECTIVE_STOP;
          ++n_stops_;
          RCLCPP_WARN(get_logger(), "PROTECTIVE STOP: obstacle %.2f m from the base, arm out", min_dynamic_range_);
        }
        if (state_ == SafetyState::PROTECTIVE_STOP) {
          if (arm_moving_ && (t - last_cancel_).seconds() > 0.3) {
            cancelArm();
            last_cancel_ = t;
          }
          if ((t - last_occupied_).seconds() > clear_time_) {
            state_ = SafetyState::OK;
            RCLCPP_INFO(get_logger(), "zone clear for %.1f s: OK", clear_time_);
          }
        }
      }
      s.header.stamp = t;
      s.state = state_;
      s.arm_stowed = arm_stowed_;
      s.base_blocked = base_blocked_;
      s.min_dynamic_range = occupied ? min_dynamic_range_ : std::numeric_limits<double>::infinity();
      s.enforcing = enforcing_;
      s.n_protective_stops = n_stops_;
      s.violation_time_s = violation_time_;
      s.message = occupied ? "zone occupied" : "zone clear";
    }
    state_pub_->publish(s);
  }

  bool enforcing_;
  bool base_guard_enabled_{false}, base_guard_stopped_{false};
  double base_clear_time_{0.6}, base_scan_timeout_{0.35};
  rclcpp::Time base_scan_stamp_{0, 0, RCL_ROS_TIME}, base_clear_since_{0, 0, RCL_ROS_TIME};
  double zone_radius_, static_tol_, clear_time_, stow_tol_, moving_vel_;
  int min_points_;
  std::vector<double> stow_;
  std::vector<std::string> arm_joints_;

  std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  bool zone_occupied_{false}, arm_stowed_{true}, arm_moving_{false}, base_blocked_{false};
  double min_dynamic_range_{std::numeric_limits<double>::infinity()};
  uint8_t state_{SafetyState::OK};
  uint32_t n_stops_{0};
  double violation_time_{0.0};
  rclcpp::Time last_scan_{0, 0, RCL_ROS_TIME}, last_occupied_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_cancel_{0, 0, RCL_ROS_TIME}, last_tick_{0, 0, RCL_ROS_TIME};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<SafetyState>::SharedPtr state_pub_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_client_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
