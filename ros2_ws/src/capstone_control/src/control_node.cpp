#include "capstone_control/control_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "capstone_control/mpc_controller.hpp"
#include "capstone_control/ppo_controller.hpp"
#include "capstone_control/pure_pursuit_controller.hpp"

using namespace std::chrono_literals;

namespace capstone_control {
namespace {

std::string default_model_path() {
  return ament_index_cpp::get_package_share_directory("capstone_control") + "/models/ppo_policy.onnx";
}

rclcpp::QoS reliable_qos(std::size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().durability_volatile();
}

}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("control", options),
      method_(declare_parameter<std::string>("method", "classical")),
      model_path_(declare_parameter<std::string>("model_path", default_model_path())),
      base_frame_(declare_parameter<std::string>("base_frame", "base_link")),
      global_frame_(declare_parameter<std::string>("global_frame", "map")),
      odom_topic_(declare_parameter<std::string>("odom_topic", "/state/odom")),
      obstacles_topic_(declare_parameter<std::string>("obstacles_topic", "/perception/obstacles")),
      command_topic_(declare_parameter<std::string>("command_topic", "/control/cmd_vel_raw")),
      control_rate_hz_(declare_parameter<double>("control_rate_hz", 20.0)),
      max_path_gap_(declare_parameter<double>("max_path_gap", 1.0)),
      sensor_timeout_sec_(declare_parameter<double>("sensor_timeout_sec", 0.30)),
      tf_failure_timeout_sec_(declare_parameter<double>("tf_failure_timeout_sec", 2.0)),
      obstacle_threshold_(declare_parameter<double>("obstacle_threshold", 50.0)),
      obstacle_max_range_(declare_parameter<double>("obstacle_max_range", 3.0)),
      obstacle_stride_(declare_parameter<int>("obstacle_stride", 1)),
      invalid_control_limit_(declare_parameter<int>("invalid_control_limit", 3)),
      onnx_threads_(declare_parameter<int>("onnx_threads", 1)),
      limiter_(CommandLimits{}),
      goal_checker_(GoalTolerance{}),
      progress_checker_(ProgressParams{}) {
  if (method_ != "classical" && method_ != "learned") {
    throw std::invalid_argument("method must be 'classical' or 'learned', got '" + method_ + "'");
  }
  if (!(control_rate_hz_ > 0.0) || !(max_path_gap_ > 0.0) || !(sensor_timeout_sec_ > 0.0) ||
      !(tf_failure_timeout_sec_ > 0.0) || !(obstacle_max_range_ > 0.0) || obstacle_stride_ < 1 ||
      invalid_control_limit_ < 1 || onnx_threads_ < 1) {
    throw std::invalid_argument("invalid capstone_control parameter");
  }

  ppo_recovery_enabled_ = declare_parameter<bool>("ppo_recovery_enabled", false);

  const auto performance_path = declare_parameter<std::string>("performance_output", "");
  if (!performance_path.empty()) {
    performance_output_.open(performance_path);
    if (!performance_output_) {
      throw std::runtime_error("Cannot open controller performance output: " + performance_path);
    }
    cycle_output_.open(performance_path + ".cycle.csv");
    if (!cycle_output_) {
      throw std::runtime_error("Cannot open controller cycle log: " + performance_path);
    }
    cycle_output_ << "tick,sim_time,cycle_ms,start_gap_ms,period_ms,v,w\n";
    performance_output_ << "sim_time,compute_ms,valid,requested_v,requested_w\n";
  }

  const auto classical_controller = declare_parameter<std::string>("classical_controller", "mpc");
  if (classical_controller != "mpc" && classical_controller != "pure_pursuit") {
    throw std::invalid_argument("classical_controller must be 'mpc' or 'pure_pursuit'");
  }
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
  if (classical_controller == "pure_pursuit" &&
      (pursuit.final_position_tolerance > tolerance.xy ||
       pursuit.final_yaw_tolerance > tolerance.yaw)) {
    throw std::invalid_argument("pursuit must stop inside the goal checker tolerances");
  }

  goal_checker_ = GoalChecker(tolerance);

  if (method_ == "learned") {
    auto policy = std::make_shared<PpoPolicy>(model_path_, onnx_threads_);
    controller_ = std::make_unique<PpoController>(std::move(policy));
  } else {
    // MPC remains method A for the G4 comparison. The CBS fleet explicitly selects
    // Pure Pursuit to execute short, conflict-checked edges with tight stops.
    if (classical_controller == "pure_pursuit") {
      controller_ = std::make_unique<PurePursuitController>(pursuit);
    } else {
      MpcParams mpc;
      mpc.goal_position_tolerance = tolerance.xy;
      controller_ = std::make_unique<MpcController>(mpc);
    }
  }

  use_sim_time_ = get_parameter("use_sim_time").as_bool();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(command_topic_, reliable_qos(1));
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", reliable_qos(10));

  // SensorDataQoS accepts the simulator's BEST_EFFORT wheel odometry as well as a
  // RELIABLE G1 state estimator publisher. The public topic remains /state/odom.
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ControlNode::on_odom, this, std::placeholders::_1));
  obstacles_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      obstacles_topic_, reliable_qos(1),
      std::bind(&ControlNode::on_obstacles, this, std::placeholders::_1));

  action_server_ = rclcpp_action::create_server<FollowPath>(
      this, "/control/follow_path",
      std::bind(&ControlNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ControlNode::handle_cancel, this, std::placeholders::_1),
      std::bind(&ControlNode::handle_accepted, this, std::placeholders::_1));

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ControlNode::control_tick, this));
  diagnostics_timer_ = create_wall_timer(1s, std::bind(&ControlNode::publish_diagnostics, this));
  last_tick_ = std::chrono::steady_clock::now();
  last_clock_advance_ = last_tick_;
  last_ros_time_sec_ = now().seconds();

  RCLCPP_INFO(get_logger(), "control ready: method=%s, action=/control/follow_path, output=%s, model=%s",
              method_.c_str(), command_topic_.c_str(), method_ == "learned" ? model_path_.c_str() : "n/a");
}

ControlNode::GoalResponse ControlNode::handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal> goal) {
  if (!goal || goal->path.header.frame_id != global_frame_ || goal->path.poses.empty()) {
    RCLCPP_WARN(get_logger(), "Rejecting FollowPath goal: empty goal or path frame is not '%s'",
                global_frame_.c_str());
    return GoalResponse::REJECT;
  }

  Path candidate;
  candidate.reserve(goal->path.poses.size());
  for (const auto &pose_msg : goal->path.poses) {
    const auto &p = pose_msg.pose;
    const auto &q = p.orientation;
    const double q_norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
        !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
        !std::isfinite(q.w) || !std::isfinite(q_norm_sq) || q_norm_sq < 1e-12) {
      RCLCPP_WARN(get_logger(), "Rejecting FollowPath goal: pose contains invalid position or quaternion");
      return GoalResponse::REJECT;
    }
    const double inv_norm = 1.0 / std::sqrt(q_norm_sq);
    const double qx = q.x * inv_norm;
    const double qy = q.y * inv_norm;
    const double qz = q.z * inv_norm;
    const double qw = q.w * inv_norm;
    const double yaw = std::atan2(2.0 * (qw * qz + qx * qy),
                                  1.0 - 2.0 * (qy * qy + qz * qz));
    candidate.push_back(Pose2D{p.position.x, p.position.y, yaw});
  }
  if (const auto error = validate_path(candidate, max_path_gap_)) {
    RCLCPP_WARN(get_logger(), "Rejecting FollowPath goal: %s", error->c_str());
    return GoalResponse::REJECT;
  }
  return GoalResponse::ACCEPT_AND_EXECUTE;
}

ControlNode::CancelResponse ControlNode::handle_cancel(
    const std::shared_ptr<GoalHandleFollowPath> goal_handle) {
  if (goal_handle == active_goal_) {
    RCLCPP_INFO(get_logger(), "FollowPath cancellation requested");
    return CancelResponse::ACCEPT;
  }
  return CancelResponse::REJECT;
}

void ControlNode::handle_accepted(const std::shared_ptr<GoalHandleFollowPath> goal_handle) {
  if (active_goal_ && active_goal_ != goal_handle && active_goal_->is_active()) {
    auto previous = std::make_shared<FollowPath::Result>();
    previous->error_code = FollowPath::Result::UNKNOWN;
    previous->error_msg = "preempted by a newer FollowPath goal";
    active_goal_->abort(previous);
  }

  active_goal_ = goal_handle;
  active_path_.clear();
  path_tracker_.reset();
  invalid_control_count_ = 0;
  tf_missing_active_ = false;
  progress_initialized_ = false;
  ppo_recovery_.reset();
  // Preserve the limiter's previous output across preemption. The previous goal is
  // not stopped by the FollowPath contract, so resetting this state would create
  // an artificial acceleration discontinuity.
  controller_->reset();

  const auto &path_msg = goal_handle->get_goal()->path;
  active_path_.reserve(path_msg.poses.size());
  for (const auto &pose_msg : path_msg.poses) {
    const auto &p = pose_msg.pose;
    const double yaw = tf2::getYaw(p.orientation);
    active_path_.push_back(Pose2D{p.position.x, p.position.y, yaw});
  }
  goal_pose_ = active_path_.back();
  path_tracker_ = std::make_unique<PathTracker>(active_path_, 1.5);
  diagnostic_reason_ = "GOAL_ACCEPTED";
}

void ControlNode::on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  latest_odom_ = std::move(msg);
  odom_stamp_ = rclcpp::Time(latest_odom_->header.stamp, get_clock()->get_clock_type());
  odom_received_ = std::chrono::steady_clock::now();
  have_odom_ = true;
}

void ControlNode::on_obstacles(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
  latest_obstacles_ = std::move(msg);
  obstacles_stamp_ = rclcpp::Time(latest_obstacles_->header.stamp, get_clock()->get_clock_type());
  obstacles_received_ = std::chrono::steady_clock::now();
  have_obstacles_ = true;
}

bool ControlNode::inputs_fresh(std::string &reason) const {
  const auto steady_now = std::chrono::steady_clock::now();
  const double ros_now = now().seconds();
  if (!have_odom_ || !latest_odom_) {
    reason = "WAIT_ODOM";
    return false;
  }
  if (!have_obstacles_ || !latest_obstacles_) {
    reason = "WAIT_PERCEPTION";
    return false;
  }
  const double odom_age = ros_now - odom_stamp_.seconds();
  const double obstacle_age = ros_now - obstacles_stamp_.seconds();
  const double odom_steady_age = std::chrono::duration<double>(steady_now - odom_received_).count();
  const double obstacle_steady_age = std::chrono::duration<double>(steady_now - obstacles_received_).count();
  if (odom_age < -0.05 || odom_age > sensor_timeout_sec_ || odom_steady_age > sensor_timeout_sec_ * 2.0) {
    reason = "STALE_ODOM";
    return false;
  }
  if (obstacle_age < -0.05 || obstacle_age > sensor_timeout_sec_ ||
      obstacle_steady_age > sensor_timeout_sec_ * 2.0) {
    reason = "STALE_PERCEPTION";
    return false;
  }
  reason.clear();
  return true;
}

bool ControlNode::get_robot_pose(Pose2D &pose, std::string &error) {
  try {
    const auto transform = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
    const double stamp = rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type()).seconds();
    const double age = now().seconds() - stamp;
    if (stamp > 0.0 && (age < -0.05 || age > sensor_timeout_sec_)) {
      error = "TF_STALE";
      return false;
    }
    pose.x = transform.transform.translation.x;
    pose.y = transform.transform.translation.y;
    pose.yaw = tf2::getYaw(transform.transform.rotation);
    if (!is_finite(pose)) {
      error = "TF_NONFINITE";
      return false;
    }
    error.clear();
    return true;
  } catch (const tf2::TransformException &ex) {
    error = ex.what();
    return false;
  }
}

bool ControlNode::get_obstacles(std::vector<Point2D> &points, std::string &error) {
  points.clear();
  const auto &grid = *latest_obstacles_;
  if (grid.header.frame_id.empty() || grid.info.width == 0 || grid.info.height == 0 ||
      !(grid.info.resolution > 0.0) ||
      grid.data.size() != static_cast<std::size_t>(grid.info.width) * grid.info.height) {
    error = "INVALID_OBSTACLE_GRID";
    return false;
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    const rclcpp::Time grid_stamp(grid.header.stamp, get_clock()->get_clock_type());
    if (grid_stamp.nanoseconds() == 0) {
      error = "ZERO_OBSTACLE_STAMP";
      return false;
    }
    tf = tf_buffer_->lookupTransform(base_frame_, grid.header.frame_id, grid_stamp,
                                     rclcpp::Duration::from_seconds(0.05));
  } catch (const tf2::TransformException &ex) {
    error = ex.what();
    return false;
  }

  const double grid_yaw = tf2::getYaw(grid.info.origin.orientation);
  const double grid_c = std::cos(grid_yaw);
  const double grid_s = std::sin(grid_yaw);
  const double tf_stamp = rclcpp::Time(tf.header.stamp, get_clock()->get_clock_type()).seconds();
  const double tf_age = now().seconds() - tf_stamp;
  if (tf_stamp > 0.0 && (tf_age < -0.05 || tf_age > sensor_timeout_sec_)) {
    error = "STALE_OBSTACLE_TF";
    return false;
  }
  const double tf_yaw = tf2::getYaw(tf.transform.rotation);
  const double tf_c = std::cos(tf_yaw);
  const double tf_s = std::sin(tf_yaw);
  const double tf_x = tf.transform.translation.x;
  const double tf_y = tf.transform.translation.y;
  const double resolution = grid.info.resolution;
  const auto width = static_cast<std::size_t>(grid.info.width);
  const auto height = static_cast<std::size_t>(grid.info.height);
  const std::size_t stride = static_cast<std::size_t>(obstacle_stride_);

  for (std::size_t y = 0; y < height; y += stride) {
    for (std::size_t x = 0; x < width; x += stride) {
      const auto index = y * width + x;
      const int8_t occupancy = grid.data[index];
      if (occupancy < 0 || static_cast<double>(occupancy) < obstacle_threshold_) {
        continue;
      }
      const double local_x = (static_cast<double>(x) + 0.5) * resolution;
      const double local_y = (static_cast<double>(y) + 0.5) * resolution;
      // OccupancyGrid origin is a pose: rotate the cell offset, then translate by origin.
      const double wx = grid.info.origin.position.x + grid_c * local_x - grid_s * local_y;
      const double wy = grid.info.origin.position.y + grid_s * local_x + grid_c * local_y;
      const double bx = tf_c * wx - tf_s * wy + tf_x;
      const double by = tf_s * wx + tf_c * wy + tf_y;
      if (std::hypot(bx, by) <= obstacle_max_range_) {
        points.push_back(Point2D{bx, by});
      }
    }
  }
  error.clear();
  return true;
}

void ControlNode::publish_command(const Command &command) {
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now();
  msg.header.frame_id = base_frame_;
  msg.twist.linear.x = command.v;
  msg.twist.angular.z = command.w;
  command_pub_->publish(msg);
  last_command_ = command;
}

void ControlNode::publish_hard_stop() {
  publish_command(Command{});
  last_command_ = Command{};
}

void ControlNode::finish_goal(uint16_t error_code, const std::string &message, bool success, bool canceled) {
  if (!active_goal_) {
    return;
  }
  publish_hard_stop();
  auto result = std::make_shared<FollowPath::Result>();
  result->error_code = error_code;
  result->error_msg = message;
  auto handle = active_goal_;
  active_goal_.reset();
  path_tracker_.reset();
  active_path_.clear();
  controller_->reset();
  invalid_control_count_ = 0;
  progress_initialized_ = false;
  ppo_recovery_.reset();
  if (canceled) {
    handle->canceled(result);
  } else if (success) {
    handle->succeed(result);
  } else {
    handle->abort(result);
  }
  diagnostic_reason_ = success ? "SUCCEEDED" : (canceled ? "CANCELED" : message);
}


void ControlNode::control_tick() {
  ++control_ticks_;
  const auto steady_now = std::chrono::steady_clock::now();
  const double ros_now = now().seconds();
  double dt = std::chrono::duration<double>(steady_now - last_tick_).count();
  const double start_gap_ms = dt * 1000.0;
  last_tick_ = steady_now;
  dt = std::clamp(dt, 0.001, 0.10);

  if (use_sim_time_) {
    if (ros_now + 0.05 < last_ros_time_sec_) {
      // A simulator reset invalidates all cached measurements and the active path.
      if (active_goal_) {
        finish_goal(FollowPath::Result::TF_ERROR, "simulation clock moved backwards; action reset");
      }
      have_odom_ = false;
      have_obstacles_ = false;
      latest_odom_.reset();
      latest_obstacles_.reset();
      last_ros_time_sec_ = ros_now;
      last_clock_advance_ = steady_now;
      clock_stalled_ = false;
      invalid_control_count_ = 0;
      tf_missing_active_ = false;
      diagnostic_reason_ = "TIME_RESET";
      return;
    }
    if (ros_now > last_ros_time_sec_ + 1e-6) {
      last_ros_time_sec_ = ros_now;
      last_clock_advance_ = steady_now;
      clock_stalled_ = false;
    } else if (std::chrono::duration<double>(steady_now - last_clock_advance_).count() > sensor_timeout_sec_) {
      clock_stalled_ = true;
    }
  }

  if (!active_goal_) {
    diagnostic_reason_ = clock_stalled_ ? "CLOCK_STALLED" : "IDLE";
    return;
  }

  if (active_goal_->is_canceling()) {
    finish_goal(FollowPath::Result::NONE, "goal canceled", false, true);
    return;
  }

  if (active_path_.empty() || !path_tracker_) {
    finish_goal(FollowPath::Result::INVALID_PATH, "path must be non-empty, finite, and in map frame");
    return;
  }
  if (clock_stalled_) {
    invalid_control_count_ = 0;
    publish_hard_stop();
    diagnostic_reason_ = "CLOCK_STALLED";
    return;
  }

  std::string reason;
  if (!inputs_fresh(reason)) {
    invalid_control_count_ = 0;
    if (reason != "WAIT_ODOM" && reason != "STALE_ODOM") {
      tf_missing_active_ = false;
    }
    publish_hard_stop();
    diagnostic_reason_ = reason;
    if (reason == "WAIT_ODOM" || reason == "STALE_ODOM") {
      if (!tf_missing_active_) {
        tf_missing_since_ = steady_now;
        tf_missing_active_ = true;
      } else if (std::chrono::duration<double>(steady_now - tf_missing_since_).count() >=
                 tf_failure_timeout_sec_) {
        finish_goal(FollowPath::Result::TF_ERROR, "odometry unavailable or stale for 2 seconds");
      }
    }
    return;
  }

  Pose2D robot_pose;
  std::string tf_error;
  if (!get_robot_pose(robot_pose, tf_error)) {
    invalid_control_count_ = 0;
    publish_hard_stop();
    if (!tf_missing_active_) {
      tf_missing_since_ = steady_now;
      tf_missing_active_ = true;
    }
    diagnostic_reason_ = "TF_ERROR";
    if (std::chrono::duration<double>(steady_now - tf_missing_since_).count() >= tf_failure_timeout_sec_) {
      finish_goal(FollowPath::Result::TF_ERROR, "TF unavailable or stale for 2 seconds: " + tf_error);
    }
    return;
  }
  std::vector<Point2D> obstacles;
  if (!get_obstacles(obstacles, reason)) {
    invalid_control_count_ = 0;
    publish_hard_stop();
    diagnostic_reason_ = reason == "INVALID_OBSTACLE_GRID" ? reason : "PERCEPTION_TF_ERROR";
    if (reason != "INVALID_OBSTACLE_GRID") {
      if (!tf_missing_active_) {
        tf_missing_since_ = steady_now;
        tf_missing_active_ = true;
      } else if (std::chrono::duration<double>(steady_now - tf_missing_since_).count() >=
                 tf_failure_timeout_sec_) {
        finish_goal(FollowPath::Result::TF_ERROR, "obstacle-grid TF unavailable or stale for 2 seconds: " + reason);
      }
    }
    return;
  }
  tf_missing_active_ = false;

  path_tracker_->update(robot_pose);
  const Command measured{latest_odom_->twist.twist.linear.x, latest_odom_->twist.twist.angular.z};
  if (!is_finite(measured)) {
    invalid_control_count_ = 0;
    publish_hard_stop();
    diagnostic_reason_ = "ODOM_NONFINITE";
    return;
  }

  if (goal_checker_.reached(robot_pose, goal_pose_, measured)) {
    finish_goal(FollowPath::Result::NONE, "", true, false);
    return;
  }
  if (!progress_initialized_) {
    progress_checker_.reset(robot_pose, ros_now);
    progress_initialized_ = true;
  }
  if (!ppo_recovery_.active() && !progress_checker_.check(robot_pose, ros_now)) {
    RCLCPP_WARN(get_logger(),
                "FollowPath stalled: pose=(%.3f, %.3f, %.3f), goal=(%.3f, %.3f, %.3f), speed=%.3f",
                robot_pose.x, robot_pose.y, robot_pose.yaw, goal_pose_.x, goal_pose_.y,
                goal_pose_.yaw, measured.v);
    finish_goal(FollowPath::Result::FAILED_TO_MAKE_PROGRESS, "FAILED_TO_MAKE_PROGRESS");
    return;
  }

  ControlInput input;
  input.pose = robot_pose;
  input.velocity = measured;
  input.path = path_tracker_.get();
  input.dt = dt;
  input.obstacles = std::move(obstacles);

  std::optional<Command> desired;
  const auto compute_started = std::chrono::steady_clock::now();
  try {
    desired = controller_->compute(input);
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(get_logger(), "Controller threw an exception: %s", ex.what());
    diagnostic_reason_ = "CONTROLLER_EXCEPTION";
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "Controller threw an unknown exception");
    diagnostic_reason_ = "CONTROLLER_EXCEPTION";
  }
  const bool valid_control = desired && is_finite(*desired);
  if (performance_output_.is_open()) {
    const double compute_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - compute_started).count();
    performance_output_ << ros_now << ',' << compute_ms << ',' << valid_control << ',';
    if (valid_control) {
      performance_output_ << desired->v << ',' << desired->w;
    } else {
      performance_output_ << ',';
    }
    performance_output_ << '\n';
  }
  if (!valid_control) {
    publish_hard_stop();
    ++invalid_control_count_;
    ++invalid_control_total_;
    diagnostic_reason_ = "NO_VALID_CONTROL";
    if (invalid_control_count_ >= invalid_control_limit_) {
      finish_goal(FollowPath::Result::NO_VALID_CONTROL,
                  "controller returned no finite command for three consecutive cycles");
    }
    return;
  }
  invalid_control_count_ = 0;
  bool recovering = false;
  if (method_ == "learned" && ppo_recovery_enabled_) {
    const auto target = path_tracker_->point_ahead(0.5);
    const double heading = distance(robot_pose, goal_pose_) <= goal_checker_.tolerance().xy
        ? goal_pose_.yaw : std::atan2(target.y - robot_pose.y, target.x - robot_pose.x);
    const bool was_active = ppo_recovery_.active();
    const auto recovery = ppo_recovery_.step(robot_pose, measured, *desired, heading,
        input.obstacles, latest_obstacles_->info.resolution * std::sqrt(0.5) * obstacle_stride_, ros_now,
        path_tracker_->progress());
    if (recovery.state == PpoRecovery::State::FAILED) {
      RCLCPP_WARN(get_logger(), "PPO recovery exhausted or timed out");
      finish_goal(FollowPath::Result::FAILED_TO_MAKE_PROGRESS, "PPO_RECOVERY_FAILED");
      return;
    }
    if (!was_active && ppo_recovery_.active()) {
      RCLCPP_WARN(get_logger(), "PPO recovery started: attempt %d", ppo_recovery_.attempts());
    } else if (was_active && !ppo_recovery_.active()) {
      RCLCPP_INFO(get_logger(), "PPO recovery completed; resuming policy");
    }
    recovering = recovery.state != PpoRecovery::State::NORMAL;
    if (recovering) {
      progress_checker_.reset(robot_pose, ros_now);
      if (recovery.state == PpoRecovery::State::STOP) {
        publish_hard_stop();
        diagnostic_reason_ = "PPO_RECOVERY_STOP";
        return;
      }
      desired = recovery.command;
    } else {
      desired = ppo_recovery_.policy_target(*desired, heading - robot_pose.yaw);
    }
  }
  const Command limited = limiter_.limit(*desired, last_command_, dt);
  if (!is_finite(limited)) {
    publish_hard_stop();
    diagnostic_reason_ = "NONFINITE_LIMITED_COMMAND";
    finish_goal(FollowPath::Result::NO_VALID_CONTROL, diagnostic_reason_);
    return;
  }
  publish_command(limited);
  if (cycle_output_.is_open()) {
    const double cycle_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - steady_now).count();
    cycle_output_ << control_ticks_ << ',' << ros_now << ',' << cycle_ms << ','
                  << start_gap_ms << ',' << 1000.0 / control_rate_hz_ << ','
                  << limited.v << ',' << limited.w << '\n';
  }
  diagnostic_reason_ = recovering ? "PPO_RECOVERY_TURN" : "OK";

  auto feedback = std::make_shared<FollowPath::Feedback>();
  feedback->distance_to_goal = static_cast<float>(path_tracker_->remaining_length());
  feedback->speed = static_cast<float>(std::abs(measured.v));
  active_goal_->publish_feedback(feedback);
}

void ControlNode::publish_diagnostics() {
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "capstone_control/control_node";
  status.hardware_id = "G4";
  status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  if (diagnostic_reason_ != "OK" && diagnostic_reason_ != "IDLE" && diagnostic_reason_ != "SUCCEEDED") {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  }
  status.message = diagnostic_reason_;
  auto add = [&status](const std::string &key, const std::string &value) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = value;
    status.values.push_back(item);
  };
  add("method", method_);
  add("active_goal", active_goal_ ? "true" : "false");
  add("reason", diagnostic_reason_);
  add("ticks", std::to_string(control_ticks_));
  add("invalid_control_total", std::to_string(invalid_control_total_));
  add("in_v", have_odom_ && latest_odom_ ? std::to_string(latest_odom_->twist.twist.linear.x) : "nan");
  add("in_w", have_odom_ && latest_odom_ ? std::to_string(latest_odom_->twist.twist.angular.z) : "nan");
  add("out_v", std::to_string(last_command_.v));
  add("out_w", std::to_string(last_command_.w));
  array.status.push_back(status);
  diagnostics_pub_->publish(array);
}

}  // namespace capstone_control
