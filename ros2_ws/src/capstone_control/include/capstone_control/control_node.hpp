#pragma once

#include <chrono>
#include <cstdint>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "capstone_control/checkers.hpp"
#include "capstone_control/command_limiter.hpp"
#include "capstone_control/controller.hpp"
#include "capstone_control/path_tracker.hpp"
#include "capstone_control/ppo_recovery.hpp"

namespace capstone_control {

// MPC (classical) and PPO (learned) are the G4 comparison defaults. The CBS fleet
// explicitly selects classical_controller=pure_pursuit and tighter goal/pursuit
// tolerances; see docs/adr/0005-g4-fleet-execution.md.
class ControlNode : public rclcpp::Node {
 public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandleFollowPath = rclcpp_action::ServerGoalHandle<FollowPath>;

  explicit ControlNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  const std::string &method() const { return method_; }

 private:
  using GoalResponse = rclcpp_action::GoalResponse;
  using CancelResponse = rclcpp_action::CancelResponse;

  GoalResponse handle_goal(const rclcpp_action::GoalUUID &uuid,
                           std::shared_ptr<const FollowPath::Goal> goal);
  CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFollowPath> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleFollowPath> goal_handle);

  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void on_obstacles(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void control_tick();
  void publish_diagnostics();

  bool get_robot_pose(Pose2D &pose, std::string &error);
  bool get_obstacles(std::vector<Point2D> &points, std::string &error);
  bool inputs_fresh(std::string &reason) const;
  void publish_command(const Command &command);
  void publish_hard_stop();
  void finish_goal(uint16_t error_code, const std::string &message, bool success = false,
                  bool canceled = false);

  std::string method_;
  std::string model_path_;
  std::string base_frame_;
  std::string global_frame_;
  std::string odom_topic_;
  std::string obstacles_topic_;
  std::string command_topic_;
  double control_rate_hz_{20.0};
  double max_path_gap_{1.0};
  double sensor_timeout_sec_{0.30};
  double tf_failure_timeout_sec_{2.0};
  double obstacle_threshold_{50.0};
  double obstacle_max_range_{3.0};
  int obstacle_stride_{1};
  int invalid_control_limit_{3};
  int invalid_control_count_{0};
  int onnx_threads_{1};

  std::unique_ptr<Controller> controller_;
  CommandLimiter limiter_;
  GoalChecker goal_checker_;
  ProgressChecker progress_checker_;
  Command last_command_{};
  PpoRecovery ppo_recovery_;
  bool ppo_recovery_enabled_{false};
  std::ofstream performance_output_;
  std::ofstream cycle_output_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr obstacles_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  nav_msgs::msg::Odometry::ConstSharedPtr latest_odom_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_obstacles_;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time obstacles_stamp_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point odom_received_{};
  std::chrono::steady_clock::time_point obstacles_received_{};
  std::chrono::steady_clock::time_point last_tick_{};
  std::chrono::steady_clock::time_point last_clock_advance_{};
  double last_ros_time_sec_{0.0};
  bool have_odom_{false};
  bool have_obstacles_{false};
  bool use_sim_time_{true};
  bool clock_stalled_{false};

  std::shared_ptr<GoalHandleFollowPath> active_goal_;
  std::unique_ptr<PathTracker> path_tracker_;
  Path active_path_;
  Pose2D goal_pose_{};
  std::chrono::steady_clock::time_point tf_missing_since_{};
  bool tf_missing_active_{false};
  bool progress_initialized_{false};
  std::string diagnostic_reason_{"STARTING"};
  uint64_t control_ticks_{0};
  uint64_t invalid_control_total_{0};
};

}  // namespace capstone_control
