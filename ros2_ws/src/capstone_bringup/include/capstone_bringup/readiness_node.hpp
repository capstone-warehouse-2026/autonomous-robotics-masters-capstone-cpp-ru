#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>

#include "capstone_bringup/readiness.hpp"

namespace capstone_bringup {

// G6 readiness gate: the mission may start only after the clock advances and every required input
// is fresh. Publishes /system/ready (Bool) once, then exits with 0 (ready) or 2 (timeout).
class ReadinessNode : public rclcpp::Node {
 public:
  ReadinessNode();

  bool finished() const { return finished_; }
  int result() const { return result_; }

 private:
  void tick();
  void publish_diagnostics(const ReadinessResult &result);
  static double stamp_seconds(const builtin_interfaces::msg::Time &stamp);

  double stale_s_{0.5};
  double timeout_s_{60.0};
  bool require_obstacles_{true};
  bool finished_{false};
  int result_{2};
  bool ready_{false};
  bool ready_logged_{false};
  int tick_count_{0};

  bool have_clock_{false};
  double first_clock_{0.0};
  double last_clock_{0.0};

  double odom_stamp_{-1.0};
  double pose_stamp_{-1.0};
  double obstacles_stamp_{-1.0};
  bool have_odom_{false};
  bool have_pose_{false};
  bool have_obstacles_{false};
  bool have_map_{false};

  std::chrono::steady_clock::time_point started_{};

  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr obstacles_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace capstone_bringup
