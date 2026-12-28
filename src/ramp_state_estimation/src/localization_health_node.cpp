// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Localisation health from AMCL's pose covariance -> /localization_health.
//
//   OK        sigma_xy < ok_sigma_xy and sigma_yaw < ok_sigma_yaw
//   LOST      sigma_xy > lost_sigma_xy, or no AMCL pose received yet
//   DEGRADED  anything in between
//
// sigma_xy is the square root of the largest eigenvalue of the 2x2 position covariance, i.e.
// the 1-sigma error along the worst direction.  AMCL only publishes when it updates (after
// the robot has moved), so the level reflects the latest filter update; that is exactly what
// a spin-in-place recovery refreshes.
#include "ramp_interfaces/msg/localization_health.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>

using ramp_interfaces::msg::LocalizationHealth;

class LocalizationHealthNode : public rclcpp::Node
{
public:
  LocalizationHealthNode()
  : Node("localization_health")
  {
    ok_xy_ = declare_parameter<double>("ok_sigma_xy", 0.14);
    ok_yaw_ = declare_parameter<double>("ok_sigma_yaw", 0.14);
    lost_xy_ = declare_parameter<double>("lost_sigma_xy", 0.50);
    const double rate = declare_parameter<double>("publish_rate", 5.0);
    pub_ = create_publisher<LocalizationHealth>("/localization_health", rclcpp::QoS(1).transient_local());
    sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      // Volatile: matches AMCL whether it latches amcl_pose or not.
      "/amcl_pose", rclcpp::QoS(5).reliable(),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {onPose(*m);});
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {publish();});
  }

private:
  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped & m)
  {
    const auto & c = m.pose.covariance;
    // Largest eigenvalue of [[a b][b d]].
    const double a = c[0], b = c[1], d = c[7];
    const double tr = 0.5 * (a + d);
    const double lmax = tr + std::sqrt(std::max(0.0, 0.25 * (a - d) * (a - d) + b * b));
    std::lock_guard<std::mutex> lk(mutex_);
    sigma_xy_ = std::sqrt(std::max(0.0, lmax));
    sigma_yaw_ = std::sqrt(std::max(0.0, c[35]));
    have_pose_ = true;
  }

  void publish()
  {
    LocalizationHealth h;
    h.header.stamp = now();
    h.header.frame_id = "map";
    std::lock_guard<std::mutex> lk(mutex_);
    h.sigma_xy = sigma_xy_;
    h.sigma_yaw = sigma_yaw_;
    char buf[128];
    if (!have_pose_) {
      h.level = LocalizationHealth::LOST;
      h.message = "no AMCL pose yet";
    } else if (sigma_xy_ > lost_xy_) {
      h.level = LocalizationHealth::LOST;
      std::snprintf(buf, sizeof(buf), "sigma_xy %.3f m > %.2f", sigma_xy_, lost_xy_);
      h.message = buf;
    } else if (sigma_xy_ < ok_xy_ && sigma_yaw_ < ok_yaw_) {
      h.level = LocalizationHealth::OK;
      h.message = "ok";
    } else {
      h.level = LocalizationHealth::DEGRADED;
      std::snprintf(buf, sizeof(buf), "sigma_xy %.3f m, sigma_yaw %.3f rad", sigma_xy_, sigma_yaw_);
      h.message = buf;
    }
    if (h.level != last_level_) {
      RCLCPP_INFO(get_logger(), "localisation %s (%s)",
        h.level == 0 ? "OK" : (h.level == 1 ? "DEGRADED" : "LOST"), h.message.c_str());
      last_level_ = h.level;
    }
    pub_->publish(h);
  }

  double ok_xy_, ok_yaw_, lost_xy_;
  std::mutex mutex_;
  double sigma_xy_{0.0};
  double sigma_yaw_{0.0};
  bool have_pose_{false};
  uint8_t last_level_{255};
  rclcpp::Publisher<LocalizationHealth>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationHealthNode>());
  rclcpp::shutdown();
  return 0;
}
