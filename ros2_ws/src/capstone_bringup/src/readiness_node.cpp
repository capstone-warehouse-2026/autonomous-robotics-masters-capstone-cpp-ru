#include "capstone_bringup/readiness_node.hpp"

#include <algorithm>
#include <chrono>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace capstone_bringup {

namespace {

using namespace std::chrono_literals;

constexpr double kClockAdvance = 0.05;

}  // namespace

ReadinessNode::ReadinessNode() : rclcpp::Node("system_readiness") {
  stale_s_ = declare_parameter<double>("stale_s", 0.5);
  timeout_s_ = declare_parameter<double>("timeout_s", 60.0);
  require_obstacles_ = declare_parameter<bool>("require_obstacles", true);
  if (!(stale_s_ > 0.0) || !(timeout_s_ > 0.0)) {
    throw std::invalid_argument("system_readiness: stale_s and timeout_s must be positive");
  }

  clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(10), [this](const rosgraph_msgs::msg::Clock &message) {
        const double stamp = stamp_seconds(message.clock);
        if (!have_clock_) {
          first_clock_ = stamp;
          have_clock_ = true;
        }
        last_clock_ = stamp;
      });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/state/odom", rclcpp::QoS(10), [this](const nav_msgs::msg::Odometry &message) {
        odom_stamp_ = stamp_seconds(message.header.stamp);
        have_odom_ = true;
      });
  pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/localization/pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped &message) {
        pose_stamp_ = stamp_seconds(message.header.stamp);
        have_pose_ = true;
      });
  obstacles_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/perception/obstacles", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::OccupancyGrid &message) {
        obstacles_stamp_ = stamp_seconds(message.header.stamp);
        have_obstacles_ = true;
      });
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid &) { have_map_ = true; });

  ready_pub_ = create_publisher<std_msgs::msg::Bool>("/system/ready", rclcpp::QoS(1).reliable());
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10).reliable());
  started_ = std::chrono::steady_clock::now();
  timer_ = create_wall_timer(100ms, [this]() { tick(); });
  RCLCPP_INFO(get_logger(), "readiness gate: stale %.2f s, timeout %.1f s", stale_s_, timeout_s_);
}

double ReadinessNode::stamp_seconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

void ReadinessNode::tick() {
  if (finished_) {
    return;
  }
  std::set<std::string> services;
  for (const auto &entry : get_service_names_and_types()) {
    services.insert(entry.first);
  }
  const bool planning = services.count("/planning/compute_path/_action/send_goal") > 0;
  const bool control = services.count("/control/follow_path/_action/send_goal") > 0;

  const double now_sim = last_clock_;
  ReadinessInputs inputs;
  inputs.clock_advancing = have_clock_ && (last_clock_ - first_clock_) > kClockAdvance;
  inputs.odom = {have_odom_, have_odom_ ? std::max(0.0, now_sim - odom_stamp_) : 0.0};
  inputs.pose = {have_pose_, have_pose_ ? std::max(0.0, now_sim - pose_stamp_) : 0.0};
  inputs.obstacles = {have_obstacles_,
                      have_obstacles_ ? std::max(0.0, now_sim - obstacles_stamp_) : 0.0};
  if (!require_obstacles_) {
    inputs.obstacles = {true, 0.0};
  }
  inputs.map_present = have_map_;
  inputs.planning_action = planning;
  inputs.control_action = control;

  const ReadinessResult result = evaluate_readiness(inputs, stale_s_);
  ++tick_count_;
  if (tick_count_ % 10 == 0 || !ready_) {
    publish_diagnostics(result);
  }
  if (result.ready) {
    ready_ = true;
    result_ = 0;
    std_msgs::msg::Bool ready;
    ready.data = true;
    ready_pub_->publish(ready);  // repeated for late subscribers; the gate stays alive
    if (!ready_logged_) {
      ready_logged_ = true;
      RCLCPP_INFO(get_logger(), "SYSTEM READY: %s", result.summary.c_str());
    }
    return;
  }

  if (ready_) {
    return;  // once ready, keep the gate open; the launch owns shutdown
  }

  const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
  if (elapsed > timeout_s_) {
    std_msgs::msg::Bool ready;
    ready.data = false;
    ready_pub_->publish(ready);
    RCLCPP_ERROR(get_logger(), "SYSTEM NOT READY after %.1f s: %s", timeout_s_,
                 result.summary.c_str());
    finished_ = true;
    result_ = 2;
  }
}

void ReadinessNode::publish_diagnostics(const ReadinessResult &result) {
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "capstone_bringup/readiness";
  status.hardware_id = "capstone_bringup";
  status.level = result.ready ? diagnostic_msgs::msg::DiagnosticStatus::OK
                              : diagnostic_msgs::msg::DiagnosticStatus::WARN;
  status.message = result.summary;
  array.status.push_back(status);
  diagnostics_pub_->publish(array);
}

}  // namespace capstone_bringup
