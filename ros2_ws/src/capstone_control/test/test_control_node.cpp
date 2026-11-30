#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <chrono>
#include <future>
#include <memory>
#include <thread>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "capstone_control/control_node.hpp"

namespace {

class ControlNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  capstone_control::ControlNode make_node(
      const std::vector<rclcpp::Parameter> &overrides = {}) {
    rclcpp::NodeOptions options;
    auto all_overrides = overrides;
    // These tests validate node construction, not simulator clock behavior.
    all_overrides.emplace_back("use_sim_time", false);
    options.parameter_overrides(all_overrides);
    return capstone_control::ControlNode(options);
  }
};

TEST_F(ControlNodeTest, DefaultsToClassicalMethod) {
  auto node = make_node();
  EXPECT_EQ(node.method(), "classical");
}

TEST_F(ControlNodeTest, AcceptsLearnedMethod) {
  auto node = make_node({rclcpp::Parameter("method", "learned")});
  EXPECT_EQ(node.method(), "learned");
}

TEST_F(ControlNodeTest, RejectsUnknownMethod) {
  EXPECT_THROW(
      (void)make_node({rclcpp::Parameter("method", "heuristic")}),
      std::invalid_argument);
}

TEST_F(ControlNodeTest, AcceptsPositiveNonDefaultRuntimeParameters) {
  auto node = make_node({
      rclcpp::Parameter("control_rate_hz", 25.0),
      rclcpp::Parameter("max_path_gap", 0.75),
      rclcpp::Parameter("sensor_timeout_sec", 0.25),
      rclcpp::Parameter("tf_failure_timeout_sec", 1.5),
      rclcpp::Parameter("obstacle_max_range", 2.5),
      rclcpp::Parameter("obstacle_stride", 2),
      rclcpp::Parameter("invalid_control_limit", 4),
      rclcpp::Parameter("onnx_threads", 2),
  });
  EXPECT_EQ(node.method(), "classical");
}

class InvalidParameterTest : public ControlNodeTest,
                              public ::testing::WithParamInterface<
                                  std::pair<std::string, double>> {};

TEST_P(InvalidParameterTest, RejectsNonPositiveFloatingPointParameter) {
  const auto &[name, value] = GetParam();
  EXPECT_THROW(
      (void)make_node({rclcpp::Parameter(name, value)}),
      std::invalid_argument)
      << "parameter: " << name;
}

INSTANTIATE_TEST_SUITE_P(
    InvalidRuntimeParameters, InvalidParameterTest,
    ::testing::Values(
        std::make_pair(std::string("control_rate_hz"), 0.0),
        std::make_pair(std::string("max_path_gap"), -1.0),
        std::make_pair(std::string("sensor_timeout_sec"), 0.0),
        std::make_pair(std::string("tf_failure_timeout_sec"), -0.1),
        std::make_pair(std::string("obstacle_max_range"), 0.0)));

class InvalidIntegerParameterTest
    : public ControlNodeTest,
      public ::testing::WithParamInterface<std::pair<std::string, int>> {};

TEST_P(InvalidIntegerParameterTest, RejectsIntegerValuesBelowMinimum) {
  const auto &[name, value] = GetParam();
  EXPECT_THROW(
      (void)make_node({rclcpp::Parameter(name, value)}),
      std::invalid_argument)
      << "parameter: " << name;
}

INSTANTIATE_TEST_SUITE_P(
    InvalidIntegerParameters, InvalidIntegerParameterTest,
    ::testing::Values(
        std::make_pair(std::string("obstacle_stride"), 0),
        std::make_pair(std::string("invalid_control_limit"), 0),
        std::make_pair(std::string("onnx_threads"), 0)));

using namespace std::chrono_literals;

class ControlNodeActionTest : public ::testing::Test {
 protected:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowPath>;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", false)});
    control_node_ = std::make_shared<capstone_control::ControlNode>(options);
    client_node_ = std::make_shared<rclcpp::Node>("control_action_test_client");
    client_ = rclcpp_action::create_client<FollowPath>(client_node_, "/control/follow_path");
    executor_.add_node(control_node_);
    executor_.add_node(client_node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });
    ASSERT_TRUE(client_->wait_for_action_server(3s))
        << "FollowPath action server did not become available";
  }

  void TearDown() override {
    executor_.cancel();
    if (spin_thread_.joinable()) spin_thread_.join();
    executor_.remove_node(client_node_);
    executor_.remove_node(control_node_);
    client_.reset();
    client_node_.reset();
    control_node_.reset();
  }

  FollowPath::Goal valid_goal() const {
    FollowPath::Goal goal;
    goal.path.header.frame_id = "map";
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = 1.0;
    pose.pose.orientation.w = 1.0;
    goal.path.poses.push_back(pose);
    return goal;
  }

  GoalHandle::SharedPtr send_goal(const FollowPath::Goal &goal) {
    auto future = client_->async_send_goal(goal);
    if (future.wait_for(3s) != std::future_status::ready) return nullptr;
    return future.get();
  }

  std::shared_ptr<capstone_control::ControlNode> control_node_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<FollowPath>::SharedPtr client_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spin_thread_;
};

TEST_F(ControlNodeActionTest, AcceptsAValidSinglePosePath) {
  const auto handle = send_goal(valid_goal());
  ASSERT_NE(handle, nullptr) << "A valid one-pose path should be accepted";
}

TEST_F(ControlNodeActionTest, RejectsAnEmptyPath) {
  FollowPath::Goal goal;
  goal.path.header.frame_id = "map";
  EXPECT_EQ(send_goal(goal), nullptr)
      << "An empty path must be rejected before it can replace an active goal";
}

TEST_F(ControlNodeActionTest, RejectsAPathInTheWrongFrame) {
  auto goal = valid_goal();
  goal.path.header.frame_id = "odom";
  EXPECT_EQ(send_goal(goal), nullptr)
      << "FollowPath contract requires paths in the map frame";
}

TEST_F(ControlNodeActionTest, AcceptsCancellationOfAnActiveGoal) {
  const auto handle = send_goal(valid_goal());
  ASSERT_NE(handle, nullptr);

  auto cancel_future = client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel_future.wait_for(3s), std::future_status::ready)
      << "Cancellation response timed out";
  const auto response = cancel_future.get();
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->goals_canceling.empty());
  auto result_future = client_->async_get_result(handle);
  ASSERT_EQ(result_future.wait_for(3s), std::future_status::ready)
      << "Canceled goal did not reach a terminal state";
  (void)result_future.get();
}

TEST_F(ControlNodeActionTest, NewValidGoalCanReplaceAnActiveGoal) {
  const auto first = send_goal(valid_goal());
  ASSERT_NE(first, nullptr);
  auto first_result = client_->async_get_result(first);
  const auto second = send_goal(valid_goal());
  ASSERT_NE(second, nullptr) << "The replacement goal should be accepted";
  ASSERT_EQ(first_result.wait_for(3s), std::future_status::ready)
      << "The previous goal should finish when it is preempted";
  (void)first_result.get();
}


TEST_F(ControlNodeTest, RejectsTrackerStoppingOutsideFleetGoalTolerance) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"classical_controller", "pure_pursuit"},
                              {"goal_xy_tolerance", 0.04}});
  EXPECT_THROW(capstone_control::ControlNode node(options), std::invalid_argument);
}

TEST_F(ControlNodeTest, AcceptsConsistentTightFleetTolerances) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"classical_controller", "pure_pursuit"},
                              {"goal_xy_tolerance", 0.04},
                              {"pursuit.final_position_tolerance", 0.03}});
  capstone_control::ControlNode node(options);
  EXPECT_EQ(node.method(), "classical");
}

TEST_F(ControlNodeTest, RejectsUnknownClassicalController) {
  EXPECT_THROW((void)make_node({rclcpp::Parameter("classical_controller", "lqr")}),
               std::invalid_argument);
}

}  // namespace
