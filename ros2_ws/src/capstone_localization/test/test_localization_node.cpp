#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>
#include <thread>
#include <vector>

#include "capstone_localization/localization_node.hpp"

namespace {

class LocalizationNodeTest : public ::testing::Test {
   protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }

    void expect_initial_covariance(const std::string &method, double scale) {
        rclcpp::NodeOptions options;
        options.parameter_overrides({{"method", method}, {"covariance_scale", scale}});
        auto node = std::make_shared<capstone_localization::LocalizationNode>(options);
        auto io = std::make_shared<rclcpp::Node>("g1_covariance_test_io");
        auto wheels = io->create_publisher<nav_msgs::msg::Odometry>(
            "/sensors/wheel_odom", rclcpp::SensorDataQoS());
        nav_msgs::msg::Odometry result;
        bool received = false;
        // Global covariance is initialized from the same fixed noise used by
        // classical scan corrections and the learned method's fallback.
        auto sub = io->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/localization/pose", 10,
            [&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
                result.pose = message->pose;
                received = true;
            });
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.add_node(io);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while ((wheels->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
               std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        ASSERT_GT(wheels->get_subscription_count(), 0u);
        ASSERT_GT(sub->get_publisher_count(), 0u);
        nav_msgs::msg::Odometry wheel;
        wheel.child_frame_id = "base_link";
        wheel.header.stamp = rclcpp::Time(1000000000LL);
        wheels->publish(wheel);
        while (!received && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        ASSERT_TRUE(received);
        EXPECT_NEAR(result.pose.covariance[0], 0.04 * 0.04 * scale, 1e-12);
        EXPECT_NEAR(result.pose.covariance[7], 0.04 * 0.04 * scale, 1e-12);
        EXPECT_NEAR(result.pose.covariance[35], 0.025 * 0.025 * scale, 1e-12);
    }
};

TEST_F(LocalizationNodeTest, DefaultsToClassicalMethod) {
    capstone_localization::LocalizationNode node;
    EXPECT_EQ(node.method(), "classical");
    EXPECT_DOUBLE_EQ(node.get_parameter("covariance_scale").as_double(), 1.0);
}

TEST_F(LocalizationNodeTest, AppliesFrozenCovarianceScaleToBothMethods) {
    for (const auto &method : {"classical", "learned"}) {
        SCOPED_TRACE(method);
        expect_initial_covariance(method, 0.5);
    }
}

TEST_F(LocalizationNodeTest, RejectsInvalidCovarianceScale) {
    for (const double scale : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
        SCOPED_TRACE(scale);
        rclcpp::NodeOptions options;
        options.parameter_overrides({{"covariance_scale", scale}});
        EXPECT_THROW(capstone_localization::LocalizationNode node(options), std::invalid_argument);
    }
}

TEST_F(LocalizationNodeTest, AcceptsLearnedMethod) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"method", "learned"}});
    capstone_localization::LocalizationNode node(options);
    EXPECT_EQ(node.method(), "learned");
}

TEST_F(LocalizationNodeTest, RejectsUnknownMethod) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"method", "heuristic"}});
    EXPECT_THROW(capstone_localization::LocalizationNode node(options), std::invalid_argument);
}

TEST_F(LocalizationNodeTest, PublishesPoseAtTenHertzAndImmediatelyAfterTimeReset) {
    auto node = std::make_shared<capstone_localization::LocalizationNode>();
    auto io = std::make_shared<rclcpp::Node>("g1_pose_rate_test_io");
    auto wheels = io->create_publisher<nav_msgs::msg::Odometry>(
        "/sensors/wheel_odom", rclcpp::SensorDataQoS());
    std::vector<std::int64_t> odom_stamps, pose_stamps;
    auto odom = io->create_subscription<nav_msgs::msg::Odometry>(
        "/state/odom", 5, [&](nav_msgs::msg::Odometry::ConstSharedPtr message) {
            odom_stamps.push_back(rclcpp::Time(message->header.stamp).nanoseconds());
        });
    auto pose = io->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/localization/pose", 5,
        [&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
            pose_stamps.push_back(rclcpp::Time(message->header.stamp).nanoseconds());
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(io);
    const auto wait_for = [&](const auto &ready) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!ready() && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return ready();
    };
    ASSERT_TRUE(wait_for([&]() {
        return wheels->get_subscription_count() > 0 && odom->get_publisher_count() > 0 &&
               pose->get_publisher_count() > 0;
    }));
    nav_msgs::msg::Odometry wheel;
    wheel.child_frame_id = "base_link";
    // Fifty wheel samples spanning one simulation second at 20 ms intervals.
    for (std::int64_t tick = 0; tick < 50; ++tick) {
        wheel.header.stamp = rclcpp::Time(1000000000LL + tick * 20000000LL);
        wheels->publish(wheel);
        ASSERT_TRUE(wait_for([&]() { return odom_stamps.size() == static_cast<size_t>(tick + 1); }));
    }
    ASSERT_TRUE(wait_for([&]() { return pose_stamps.size() >= 10; }));
    ASSERT_EQ(odom_stamps.size(), 50u);
    ASSERT_EQ(pose_stamps.size(), 10u);
    for (size_t i = 0; i < odom_stamps.size(); ++i)
        EXPECT_EQ(odom_stamps[i], 1000000000LL + static_cast<std::int64_t>(i) * 20000000LL);
    for (size_t i = 0; i < pose_stamps.size(); ++i)
        EXPECT_EQ(pose_stamps[i], 1000000000LL + static_cast<std::int64_t>(i) * 100000000LL);

    wheel.header.stamp = rclcpp::Time(0LL);
    wheels->publish(wheel);
    ASSERT_TRUE(wait_for([&]() { return odom_stamps.size() == 51 && pose_stamps.size() == 11; }));
    EXPECT_EQ(odom_stamps.back(), 0);
    EXPECT_EQ(pose_stamps.back(), 0);
}

TEST_F(LocalizationNodeTest, PublishesAndRejectsStaleImuThenResetsClock) {
    auto node = std::make_shared<capstone_localization::LocalizationNode>();
    auto io = std::make_shared<rclcpp::Node>("g1_test_io");
    auto wheels = io->create_publisher<nav_msgs::msg::Odometry>("/sensors/wheel_odom",
                                                                rclcpp::SensorDataQoS());
    auto imus =
        io->create_publisher<sensor_msgs::msg::Imu>("/sensors/imu", rclcpp::SensorDataQoS());
    nav_msgs::msg::Odometry result;
    size_t received = 0;
    auto sub = io->create_subscription<nav_msgs::msg::Odometry>(
        "/state/odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            result = *m;
            ++received;
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(io);
    auto spin = [&]() {
        for (int i = 0; i < 30; ++i) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };
    spin();
    nav_msgs::msg::Odometry w;
    w.header.frame_id = "odom";
    w.child_frame_id = "base_link";
    w.header.stamp = rclcpp::Time(1000000000LL);
    wheels->publish(w);
    spin();
    ASSERT_GT(received, 0u);
    EXPECT_EQ(result.header.frame_id, "odom");
    sensor_msgs::msg::Imu imu;
    imu.header.frame_id = "imu_link";
    imu.header.stamp = rclcpp::Time(1020000000LL);
    imu.angular_velocity.z = 1;
    imus->publish(imu);
    spin();
    w.header.stamp = rclcpp::Time(1020000000LL);
    wheels->publish(w);
    spin();
    EXPECT_NEAR(2 * std::atan2(result.pose.pose.orientation.z, result.pose.pose.orientation.w), .02,
                1e-8);
    w.header.stamp = rclcpp::Time(1200000000LL);
    wheels->publish(w);
    spin();
    EXPECT_NEAR(result.twist.twist.angular.z, 0, 1e-12);
    EXPECT_NEAR(2 * std::atan2(result.pose.pose.orientation.z, result.pose.pose.orientation.w), .02,
                1e-8);
    w.header.stamp = rclcpp::Time(0LL);
    wheels->publish(w);
    spin();
    EXPECT_NEAR(result.pose.pose.orientation.z, 0, 1e-12);
}
}  // namespace
