#include "capstone_control/control_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "capstone_control/mpc_controller.hpp"
#include "capstone_control/pure_pursuit_controller.hpp"

namespace capstone_control {

namespace {

constexpr const char *kPathFrame = "map";
constexpr const char *kBaseFrame = "base_link";

double yaw_of(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

Pose2D pose_of(const geometry_msgs::msg::Pose &p) {
  return Pose2D{p.position.x, p.position.y, yaw_of(p.orientation)};
}

uint16_t error_code(FollowError error) {
  using Result = nav2_msgs::action::FollowPath::Result;
  switch (error) {
    case FollowError::NONE: return Result::NONE;
    case FollowError::INVALID_PATH: return Result::INVALID_PATH;
    case FollowError::TF_ERROR: return Result::TF_ERROR;
    case FollowError::NO_VALID_CONTROL: return Result::NO_VALID_CONTROL;
    case FollowError::FAILED_TO_MAKE_PROGRESS: return Result::FAILED_TO_MAKE_PROGRESS;
  }
  return Result::UNKNOWN;
}

}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("control", options),
      method_(declare_parameter<std::string>("method", "classical")),
      classical_controller_(declare_parameter<std::string>("classical_controller", "mpc")) {
  if (method_ != "classical" && method_ != "learned") {
    throw std::invalid_argument("method must be 'classical' or 'learned', got '" + method_ + "'");
  }
  if (classical_controller_ != "mpc" && classical_controller_ != "pure_pursuit") {
    throw std::invalid_argument("classical_controller must be 'mpc' or 'pure_pursuit', got '" +
                                classical_controller_ + "'");
  }

  const double rate = declare_parameter<double>("control_rate", 20.0);
  max_data_age_ = declare_parameter<double>("max_data_age", 0.3);
  SessionParams params;
  params.tf_error_timeout = declare_parameter<double>("tf_error_timeout", 2.0);
  obstacle_filter_.max_range = declare_parameter<double>("obstacle_range", 3.5);
  obstacle_filter_.max_points =
      static_cast<std::size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("max_obstacles", 200)));
  if (!(rate > 0.0) || !(max_data_age_ > 0.0) || !(params.tf_error_timeout > 0.0) ||
      !(obstacle_filter_.max_range > 0.0)) {
    throw std::invalid_argument("control_rate, max_data_age, tf_error_timeout and obstacle_range must be > 0");
  }
  period_ = 1.0 / rate;

  // A fleet may require tighter stops than the single-robot contract. Keep the
  // existing defaults and configure both the tracker and the completion checker.
  GoalTolerance tolerance;
  tolerance.xy = declare_parameter<double>("goal_xy_tolerance", tolerance.xy);
  tolerance.yaw = declare_parameter<double>("goal_yaw_tolerance", tolerance.yaw);
  PurePursuitParams pursuit;
  pursuit.final_position_tolerance = declare_parameter<double>(
      "pursuit.final_position_tolerance", pursuit.final_position_tolerance);
  pursuit.final_yaw_tolerance = declare_parameter<double>(
      "pursuit.final_yaw_tolerance", pursuit.final_yaw_tolerance);
  pursuit.rotate_in_place_angle = declare_parameter<double>(
      "pursuit.rotate_in_place_angle", pursuit.rotate_in_place_angle);
  pursuit.lookahead = declare_parameter<double>("pursuit.lookahead", pursuit.lookahead);
  pursuit.max_speed = declare_parameter<double>("pursuit.max_speed", pursuit.max_speed);
  for (double value : {tolerance.xy, tolerance.yaw, pursuit.final_position_tolerance,
                       pursuit.final_yaw_tolerance, pursuit.rotate_in_place_angle,
                       pursuit.lookahead, pursuit.max_speed}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("goal and pursuit parameters must be finite and positive");
    }
  }
  if (classical_controller_ == "pure_pursuit" &&
      (pursuit.final_position_tolerance > tolerance.xy ||
       pursuit.final_yaw_tolerance > tolerance.yaw)) {
    throw std::invalid_argument("pursuit must stop inside the goal checker tolerances");
  }

  if (method_ == "classical") {
    std::unique_ptr<Controller> controller;
    if (classical_controller_ == "mpc") {
      controller = std::make_unique<MpcController>();
      params.require_perception = true;  // the MPC avoids obstacles: no driving on an old map
    } else {
      controller = std::make_unique<PurePursuitController>(pursuit);
    }
    session_ = std::make_unique<FollowPathSession>(std::move(controller), CommandLimits{},
                                                   tolerance, ProgressParams{}, params);
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/state/odom", rclcpp::QoS(5).reliable().durability_volatile(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odometry(std::move(msg)); });
  grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/perception/obstacles", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { on_grid(std::move(msg)); });
  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/control/cmd_vel_raw", rclcpp::QoS(1).reliable().durability_volatile());

  action_server_ = rclcpp_action::create_server<FollowPath>(
      this, "/control/follow_path",
      [this](const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const FollowPath::Goal> goal) {
        return handle_goal(uuid, std::move(goal));
      },
      [this](std::shared_ptr<GoalHandle> gh) { return handle_cancel(std::move(gh)); },
      [this](std::shared_ptr<GoalHandle> gh) { handle_accepted(std::move(gh)); });

  timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::duration<double>(period_)),
                             [this] { on_timer(); });

  RCLCPP_INFO(get_logger(), "FollowPath server started: method=%s%s", method_.c_str(),
              session_ ? (", controller=" + classical_controller_).c_str()
                       : " (no controller yet, goals are rejected)");
}

void ControlNode::on_odometry(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  odom_stamp_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
  odom_ = std::move(msg);
}

void ControlNode::on_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
  grid_.width = msg->info.width;
  grid_.height = msg->info.height;
  grid_.resolution = msg->info.resolution;
  grid_.origin = pose_of(msg->info.origin);
  grid_.data = msg->data;
  grid_frame_ = msg->header.frame_id;
  grid_stamp_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
  have_grid_ = true;
}

bool ControlNode::perception_fresh(const rclcpp::Time &now) const {
  return have_grid_ && is_valid(grid_) && odom_ && grid_frame_ == odom_->header.frame_id &&
         (now - grid_stamp_).seconds() <= max_data_age_;
}

std::optional<Measurement> ControlNode::measure(const rclcpp::Time &now) {
  if (!odom_ || (now - odom_stamp_).seconds() > max_data_age_) {
    return std::nullopt;
  }
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(kPathFrame, kBaseFrame, tf2::TimePointZero);
  } catch (const tf2::TransformException &e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no TF %s -> %s: %s", kPathFrame,
                         kBaseFrame, e.what());
    return std::nullopt;
  }
  const rclcpp::Time tf_stamp(tf.header.stamp, get_clock()->get_clock_type());
  if ((now - tf_stamp).seconds() > max_data_age_) {
    return std::nullopt;
  }
  Measurement m;
  m.pose = Pose2D{tf.transform.translation.x, tf.transform.translation.y,
                  yaw_of(tf.transform.rotation)};
  m.velocity = Command{odom_->twist.twist.linear.x, odom_->twist.twist.angular.z};
  return m;
}

rclcpp_action::GoalResponse ControlNode::handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal>) {
  if (!session_) {
    RCLCPP_ERROR(get_logger(), "goal rejected: method '%s' has no controller yet", method_.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  // The path is checked in handle_accepted so that the client gets INVALID_PATH in a result.
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ControlNode::handle_cancel(std::shared_ptr<GoalHandle>) {
  return rclcpp_action::CancelResponse::ACCEPT;  // the timer ends the task
}

void ControlNode::handle_accepted(std::shared_ptr<GoalHandle> goal_handle) {
  const auto goal = goal_handle->get_goal();
  const auto abort_with = [&](FollowError error, const std::string &message) {
    auto result = std::make_shared<FollowPath::Result>();
    result->error_code = error_code(error);
    result->error_msg = message;
    RCLCPP_WARN(get_logger(), "goal aborted: %s: %s", to_string(error), message.c_str());
    goal_handle->abort(result);
  };

  if (goal->path.header.frame_id != kPathFrame) {
    abort_with(FollowError::INVALID_PATH, "path frame must be '" + std::string(kPathFrame) +
                                              "', got '" + goal->path.header.frame_id + "'");
    return;  // a running task is not touched
  }
  Path path;
  path.reserve(goal->path.poses.size());
  for (const auto &stamped : goal->path.poses) {
    path.push_back(pose_of(stamped.pose));
  }
  if (const auto message = session_->start(std::move(path))) {
    abort_with(FollowError::INVALID_PATH, *message);
    return;
  }

  // The new task replaces the running one without a stop.
  if (goal_) {
    auto old_result = std::make_shared<FollowPath::Result>();
    old_result->error_msg = "replaced by a new goal";
    if (goal_->is_canceling()) {
      goal_->canceled(old_result);
    } else {
      goal_->abort(old_result);
    }
  }
  goal_ = std::move(goal_handle);
  RCLCPP_INFO(get_logger(), "new goal: %zu poses", goal->path.poses.size());
}

void ControlNode::publish_command(const Command &command, const rclcpp::Time &now) {
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = kBaseFrame;
  msg.twist.linear.x = command.v;
  msg.twist.angular.z = command.w;
  cmd_pub_->publish(msg);
}

void ControlNode::end_goal(const std::shared_ptr<FollowPath::Result> &result, FollowState state) {
  if (state == FollowState::SUCCEEDED) {
    goal_->succeed(result);
  } else {
    goal_->abort(result);
  }
  goal_.reset();
}

void ControlNode::on_timer() {
  if (!goal_) {
    return;  // no task: nothing is published, the monitor stops the robot on its own
  }
  const rclcpp::Time now = get_clock()->now();

  if (goal_->is_canceling()) {
    session_->cancel();
    publish_command(Command{}, now);  // the one zero command at the end of a task
    goal_->canceled(std::make_shared<FollowPath::Result>());
    goal_.reset();
    return;
  }

  CycleInput in;
  in.now = now.seconds();
  in.dt = period_;
  in.measurement = measure(now);
  in.perception_fresh = perception_fresh(now);
  if (in.measurement && in.perception_fresh && session_->params().require_perception) {
    // The grid and the odometry pose are both in `odom`; the obstacles go to base_link.
    in.obstacles = occupied_cells_near(grid_, pose_of(odom_->pose.pose), obstacle_filter_);
  }

  const CycleResult r = session_->step(in);
  publish_command(r.command, now);  // zero on the last cycle of a task as well

  if (r.state == FollowState::RUNNING) {
    auto feedback = std::make_shared<FollowPath::Feedback>();
    feedback->distance_to_goal = static_cast<float>(r.distance_to_goal);
    feedback->speed = static_cast<float>(r.speed);
    goal_->publish_feedback(feedback);
    return;
  }

  auto result = std::make_shared<FollowPath::Result>();
  result->error_code = error_code(r.error);
  if (r.state == FollowState::FAILED) {
    result->error_msg = to_string(r.error);
    RCLCPP_WARN(get_logger(), "goal failed: %s", to_string(r.error));
  } else {
    RCLCPP_INFO(get_logger(), "goal reached");
  }
  end_goal(result, r.state);
}

}  // namespace capstone_control
