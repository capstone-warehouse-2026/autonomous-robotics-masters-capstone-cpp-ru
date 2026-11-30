#pragma once

#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "capstone_control/follow_path_session.hpp"
#include "capstone_control/obstacle_grid.hpp"

namespace capstone_control {

/// G4: the `/control/follow_path` action server (docs/adr/0004, docs/INTERFACES.md).
///
/// Parameters:
///  - `method`: "classical" (method A) or "learned" (method B, PPO; not in this package yet, so
///    goals are rejected for it).
///  - `classical_controller`: "mpc" (default) or "pure_pursuit" (no obstacle avoidance).
///  - `control_rate` (20 Hz), `max_data_age` (0.3 s), `tf_error_timeout` (2 s),
///    `obstacle_range` (3.5 m), `max_obstacles` (200).
///  - `goal_xy_tolerance`, `goal_yaw_tolerance`: optional tighter completion checks.
///  - `pursuit.*`: lookahead, max_speed, rotate_in_place_angle,
///    final_position_tolerance and final_yaw_tolerance. Defaults are unchanged;
///    fleet values are documented in docs/adr/0005-g4-fleet-execution.md.
///
/// All the behaviour lives in FollowPathSession; the node feeds it odometry, TF and the
/// obstacle grid every cycle and publishes the command to /control/cmd_vel_raw.
/// Single-threaded executor: callbacks never run concurrently.
class ControlNode : public rclcpp::Node {
 public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;

  explicit ControlNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  const std::string &method() const { return method_; }
  /// False for method "learned" until the PPO controller is added.
  bool has_controller() const { return session_ != nullptr; }

 private:
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &uuid,
                                          std::shared_ptr<const FollowPath::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle> goal_handle);
  void handle_accepted(std::shared_ptr<GoalHandle> goal_handle);

  void on_odometry(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void on_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void on_timer();

  /// Robot pose in `map` (TF) and velocity (odometry); empty if either is older than max_data_age.
  std::optional<Measurement> measure(const rclcpp::Time &now);
  bool perception_fresh(const rclcpp::Time &now) const;
  void publish_command(const Command &command, const rclcpp::Time &now);
  void end_goal(const std::shared_ptr<FollowPath::Result> &result, FollowState state);

  std::string method_;
  std::string classical_controller_;
  double period_{0.05};
  double max_data_age_{0.3};
  ObstacleFilter obstacle_filter_;
  std::unique_ptr<FollowPathSession> session_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Latest data. The grid is converted once, when it arrives.
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  rclcpp::Time odom_stamp_;
  OccupancyGrid2D grid_;
  std::string grid_frame_;
  rclcpp::Time grid_stamp_;
  bool have_grid_{false};

  std::shared_ptr<GoalHandle> goal_;  // the running task, if any

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace capstone_control
