#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "capstone_faults/fault_injector_node.hpp"

namespace {

using namespace std::chrono_literals;
using capstone_faults::FaultInjectorNode;

class FaultInjectorNodeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    int argc = 0;
    char **argv = nullptr;
    rclcpp::init(argc, argv);
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    injector_ = std::make_shared<FaultInjectorNode>();
    test_node_ = std::make_shared<rclcpp::Node>("fault_injector_test");

    scan_pub_ = test_node_->create_publisher<sensor_msgs::msg::LaserScan>(
        "/sensors/scan", rclcpp::SensorDataQoS());

    cmd_pub_ = test_node_->create_publisher<
        geometry_msgs::msg::TwistStamped>(
        "/control/cmd_vel_raw", rclcpp::QoS(1).reliable());

    scan_sub_ = test_node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "/fault/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan &msg) {
          scans_.push_back(msg);
        });

    cmd_sub_ = test_node_->create_subscription<
        geometry_msgs::msg::TwistStamped>(
        "/fault/cmd_vel_raw", rclcpp::QoS(1).reliable(),
        [this](const geometry_msgs::msg::TwistStamped &msg) {
          commands_.push_back(msg);
        });

    executor_.add_node(injector_);
    executor_.add_node(test_node_);

    ASSERT_TRUE(wait_for(
        [this]() {
          return scan_pub_->get_subscription_count() > 0 &&
                 cmd_pub_->get_subscription_count() > 0 &&
                 scan_sub_->get_publisher_count() > 0 &&
                 cmd_sub_->get_publisher_count() > 0;
        },
        2s));
  }

  void TearDown() override {
    executor_.remove_node(test_node_);
    executor_.remove_node(injector_);
    test_node_.reset();
    injector_.reset();
  }

  bool wait_for(const std::function<bool()> &predicate,
                std::chrono::milliseconds timeout = 1s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;

    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }

    executor_.spin_some();
    return predicate();
  }

  void clear_messages() {
    scans_.clear();
    commands_.clear();
  }

  sensor_msgs::msg::LaserScan make_scan(float range) {
    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp.sec = 123;
    msg.header.stamp.nanosec = 456;
    msg.header.frame_id = "base_scan";
    msg.angle_min = 0.0F;
    msg.angle_max = 1.0F;
    msg.angle_increment = 1.0F;
    msg.range_min = 0.1F;
    msg.range_max = 10.0F;
    msg.ranges = {range};
    return msg;
  }

  geometry_msgs::msg::TwistStamped make_cmd(
      int32_t sec, uint32_t nanosec, double linear_x) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp.sec = sec;
    msg.header.stamp.nanosec = nanosec;
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = linear_x;
    return msg;
  }

  std::shared_ptr<FaultInjectorNode> injector_;
  std::shared_ptr<rclcpp::Node> test_node_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;

  std::vector<sensor_msgs::msg::LaserScan> scans_;
  std::vector<geometry_msgs::msg::TwistStamped> commands_;

  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(FaultInjectorNodeTest, ForwardsScanAndCommandInForwardMode) {
  clear_messages();

  scan_pub_->publish(make_scan(3.0F));
  cmd_pub_->publish(make_cmd(10, 20, 0.7));

  ASSERT_TRUE(wait_for(
      [this]() {
        return scans_.size() == 1 && commands_.size() == 1;
      }));

  EXPECT_FLOAT_EQ(scans_.front().ranges.front(), 3.0F);
  EXPECT_EQ(commands_.front().header.stamp.sec, 10);
  EXPECT_EQ(commands_.front().header.stamp.nanosec, 20u);
  EXPECT_DOUBLE_EQ(commands_.front().twist.linear.x, 0.7);
}

TEST_F(FaultInjectorNodeTest, ScanDropoutStopsOnlyScans) {
  clear_messages();

  scan_pub_->publish(make_scan(1.0F));
  ASSERT_TRUE(wait_for([this]() { return scans_.size() == 1; }));

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("scan_dropout", true)).successful);

  clear_messages();

  scan_pub_->publish(make_scan(2.0F));
  cmd_pub_->publish(make_cmd(20, 30, 0.8));

  ASSERT_TRUE(wait_for(
      [this]() {
        return commands_.size() == 1;
      }));

  std::this_thread::sleep_for(100ms);
  executor_.spin_some();

  EXPECT_TRUE(scans_.empty());
  ASSERT_EQ(commands_.size(), 1u);
  EXPECT_DOUBLE_EQ(commands_.front().twist.linear.x, 0.8);

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("scan_dropout", false)).successful);
}

TEST_F(FaultInjectorNodeTest, DropModeStopsCommands) {
  clear_messages();

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("cmd_mode", "drop")).successful);

  cmd_pub_->publish(make_cmd(30, 40, 0.9));

  std::this_thread::sleep_for(100ms);
  executor_.spin_some();

  EXPECT_TRUE(commands_.empty());

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("cmd_mode", "forward")).successful);
}

TEST_F(FaultInjectorNodeTest, ReplayPublishesLastForwardedCommandWithOriginalStamp) {
  clear_messages();

  const auto original = make_cmd(40, 50, 1.25);
  cmd_pub_->publish(original);

  ASSERT_TRUE(wait_for(
      [this]() {
        return commands_.size() == 1;
      }));

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("cmd_mode", "replay")).successful);

  clear_messages();

  ASSERT_TRUE(wait_for(
      [this]() {
        return commands_.size() >= 2;
      },
      500ms));

  for (const auto &msg : commands_) {
    EXPECT_EQ(msg.header.stamp.sec, original.header.stamp.sec);
    EXPECT_EQ(msg.header.stamp.nanosec, original.header.stamp.nanosec);
    EXPECT_EQ(msg.header.frame_id, original.header.frame_id);
    EXPECT_DOUBLE_EQ(msg.twist.linear.x, original.twist.linear.x);
  }

  ASSERT_TRUE(
      injector_->set_parameter(
          rclcpp::Parameter("cmd_mode", "forward")).successful);
}

}  // namespace
