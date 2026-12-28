// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Box detector on the wrist RGB-D camera.
//
//   service  /ramp/detect_object   (ramp_interfaces/srv/DetectObject)
//   topic    /ramp/object_pose     every successful detection, for RViz and logging
//
// Per frame: red pixels of the organised cloud -> map frame (TF at the cloud's stamp) ->
// fitUprightBox (top face, minimum-area rectangle).  A request averages the first n_frames
// detections stamped after `not_before`, i.e. after the arm has stopped at its look pose.
//
// The camera is only subscribed while a request is open.  The Gazebo bridge is lazy and
// Gazebo does not render a camera nobody listens to, so the camera costs nothing while the
// robot drives.
//
// Covariance: a fixed per-axis model (parameters sigma_xy, sigma_z, sigma_yaw), fitted from
// detections versus Gazebo ground truth with scripts/fit_perception_error.py; widened when the
// frames disagree more than that, and by partial_inflation when the top face is only partly
// in view.
#include "ramp_interfaces/srv/detect_object.hpp"
#include "ramp_perception/box_fit.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using ramp_interfaces::srv::DetectObject;
using namespace std::chrono_literals;

namespace
{
struct Detection
{
  rclcpp::Time stamp;
  ramp_perception::BoxFit fit;
  bool on_border{false};
};

int fieldOffset(const sensor_msgs::msg::PointCloud2 & m, const std::string & name)
{
  for (const auto & f : m.fields) {
    if (f.name == name) {
      return static_cast<int>(f.offset);
    }
  }
  return -1;
}
}  // namespace

class BoxDetectorNode : public rclcpp::Node
{
public:
  BoxDetectorNode()
  : Node("box_detector")
  {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/wrist_camera/points");
    target_frame_ = declare_parameter<std::string>("target_frame", "map");
    const auto size = declare_parameter<std::vector<double>>("object_size", {0.06, 0.06, 0.10});
    fit_params_.size = Eigen::Vector3d(size.at(0), size.at(1), size.at(2));
    fit_params_.top_band = declare_parameter<double>("top_band", 0.008);
    fit_params_.min_top_points = declare_parameter<int>("min_top_points", 25);
    red_min_ = declare_parameter<int>("red_min", 80);
    red_ratio_ = declare_parameter<double>("red_ratio", 1.6);
    border_px_ = declare_parameter<int>("border_px", 2);
    sigma_xy_ = declare_parameter<double>("sigma_xy", 0.004);
    sigma_z_ = declare_parameter<double>("sigma_z", 0.004);
    sigma_yaw_ = declare_parameter<double>("sigma_yaw", 0.04);
    partial_inflation_ = declare_parameter<double>("partial_inflation", 4.0);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/ramp/object_pose", 10);

    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sub_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_ = create_service<DetectObject>(
      "/ramp/detect_object",
      [this](const std::shared_ptr<DetectObject::Request> req,
      std::shared_ptr<DetectObject::Response> res) {handle(*req, *res);},
      rclcpp::ServicesQoS(), srv_group_);
    RCLCPP_INFO(get_logger(), "box detector ready (%s -> %s)", cloud_topic_.c_str(), target_frame_.c_str());
  }

private:
  void handle(const DetectObject::Request & req, DetectObject::Response & res)
  {
    const int want = std::max(1, req.n_frames);
    {
      std::lock_guard<std::mutex> lk(mutex_);
      detections_.clear();
      not_before_ = rclcpp::Time(req.not_before, RCL_ROS_TIME);
      frames_seen_ = 0;
    }
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = sub_group_;
    // Reliable: a 320 x 240 cloud is 1.8 MB, and best-effort delivery drops most of them.
    auto sub = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::QoS(2).reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {onCloud(*m);}, opts);

    std::unique_lock<std::mutex> lk(mutex_);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(req.timeout_s > 0 ? req.timeout_s : 10.0);
    cv_.wait_until(lk, deadline, [&]() {return static_cast<int>(detections_.size()) >= want;});
    const std::vector<Detection> dets = detections_;
    const int seen = frames_seen_;
    lk.unlock();
    sub.reset();

    if (static_cast<int>(dets.size()) < want) {
      res.success = false;
      res.message = "box found in " + std::to_string(dets.size()) + " of " + std::to_string(seen) +
        " frames (wanted " + std::to_string(want) + ")";
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
      return;
    }

    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    std::vector<double> yaws;
    bool partial = false;
    int n_points = 0;
    for (const auto & d : dets) {
      mean += d.fit.centre;
      yaws.push_back(d.fit.yaw);
      partial = partial || d.fit.partial || d.on_border;
      n_points += d.fit.n_top;
    }
    mean /= static_cast<double>(dets.size());
    Eigen::Vector3d var = Eigen::Vector3d::Zero();
    for (const auto & d : dets) {
      var += (d.fit.centre - mean).cwiseAbs2();
    }
    if (dets.size() > 1) {
      var /= static_cast<double>(dets.size() - 1);
    }
    const double yaw = ramp_perception::meanYawMod90(yaws);
    const double k = partial ? partial_inflation_ : 1.0;
    const double vxy = k * k * std::max(sigma_xy_ * sigma_xy_, std::max(var.x(), var.y()));
    const double vz = k * k * std::max(sigma_z_ * sigma_z_, var.z());

    auto & p = res.pose;
    p.header.frame_id = target_frame_;
    p.header.stamp = dets.back().stamp;
    p.pose.pose.position.x = mean.x();
    p.pose.pose.position.y = mean.y();
    p.pose.pose.position.z = mean.z();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    p.pose.pose.orientation.x = q.x();
    p.pose.pose.orientation.y = q.y();
    p.pose.pose.orientation.z = q.z();
    p.pose.pose.orientation.w = q.w();
    std::fill(p.pose.covariance.begin(), p.pose.covariance.end(), 0.0);
    p.pose.covariance[0] = vxy;
    p.pose.covariance[7] = vxy;
    p.pose.covariance[14] = vz;
    p.pose.covariance[21] = 1e6;   // roll / pitch: assumed upright, not measured
    p.pose.covariance[28] = 1e6;
    p.pose.covariance[35] = k * k * sigma_yaw_ * sigma_yaw_;
    res.n_points = n_points / static_cast<int>(dets.size());
    res.partial = partial;
    res.success = true;
    char buf[160];
    std::snprintf(buf, sizeof(buf), "box at (%.3f, %.3f, %.3f) yaw %.1f deg, %d top points/frame%s",
      mean.x(), mean.y(), mean.z(), yaw * 57.2958, res.n_points, partial ? ", PARTIAL view" : "");
    res.message = buf;
    RCLCPP_INFO(get_logger(), "%s", buf);
    pose_pub_->publish(p);
  }

  void onCloud(const sensor_msgs::msg::PointCloud2 & m)
  {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      ++frames_seen_;
      if (rclcpp::Time(m.header.stamp, RCL_ROS_TIME) < not_before_) {
        return;
      }
    }
    const int ox = fieldOffset(m, "x"), oy = fieldOffset(m, "y"), oz = fieldOffset(m, "z");
    int orgb = fieldOffset(m, "rgb");
    if (orgb < 0) {
      orgb = fieldOffset(m, "rgba");
    }
    if (ox < 0 || oy < 0 || oz < 0 || orgb < 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cloud has no x/y/z/rgb fields");
      return;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(
        target_frame_, m.header.frame_id, m.header.stamp, rclcpp::Duration::from_seconds(0.5));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", e.what());
      return;
    }
    const Eigen::Isometry3d T = tf2::transformToEigen(tf);

    std::vector<Eigen::Vector3d> pts;
    bool on_border = false;
    const int W = static_cast<int>(m.width), H = static_cast<int>(m.height);
    for (int r = 0; r < H; ++r) {
      for (int c = 0; c < W; ++c) {
        const uint8_t * pt = &m.data[static_cast<size_t>(r) * m.row_step + static_cast<size_t>(c) * m.point_step];
        float x, y, z, rgbf;
        std::memcpy(&x, pt + ox, 4);
        std::memcpy(&y, pt + oy, 4);
        std::memcpy(&z, pt + oz, 4);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;
        }
        std::memcpy(&rgbf, pt + orgb, 4);
        uint32_t rgb;
        std::memcpy(&rgb, &rgbf, 4);
        const int R = (rgb >> 16) & 0xff, G = (rgb >> 8) & 0xff, B = rgb & 0xff;
        if (R < red_min_ || R < red_ratio_ * G || R < red_ratio_ * B) {
          continue;
        }
        if (r < border_px_ || r >= H - border_px_ || c < border_px_ || c >= W - border_px_) {
          on_border = true;
        }
        pts.push_back(T * Eigen::Vector3d(x, y, z));
      }
    }
    const ramp_perception::BoxFit fit = ramp_perception::fitUprightBox(pts, fit_params_);
    if (!fit.ok) {
      return;
    }
    std::lock_guard<std::mutex> lk(mutex_);
    detections_.push_back({rclcpp::Time(m.header.stamp, RCL_ROS_TIME), fit, on_border});
    cv_.notify_all();
  }

  std::string cloud_topic_, target_frame_;
  ramp_perception::BoxFitParams fit_params_;
  int red_min_{80};
  double red_ratio_{1.6};
  int border_px_{2};
  double sigma_xy_, sigma_z_, sigma_yaw_, partial_inflation_;

  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<Detection> detections_;
  rclcpp::Time not_before_{0, 0, RCL_ROS_TIME};
  int frames_seen_{0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr srv_group_, sub_group_;
  rclcpp::Service<DetectObject>::SharedPtr service_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BoxDetectorNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
