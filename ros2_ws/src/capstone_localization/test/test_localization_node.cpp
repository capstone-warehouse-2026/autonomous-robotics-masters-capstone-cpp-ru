#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>
#include <thread>
#include <vector>

#include "capstone_localization/localization_node.hpp"
#include "capstone_localization/localization.hpp"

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
        // Начальная глобальная ковариация задаётся тем же фиксированным шумом, который используется
        // при классической коррекции по скану и в резервном режиме обучаемого метода.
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

TEST_F(LocalizationNodeTest, LoadsPackagedModelForDefaultAndEmptyPaths) {
    for (const bool explicit_empty : {false, true}) {
        SCOPED_TRACE(explicit_empty);
        rclcpp::NodeOptions options;
        std::vector<rclcpp::Parameter> parameters{{"method", "learned"}};
        if (explicit_empty) parameters.emplace_back("model_path", "");
        options.parameter_overrides(parameters);
        capstone_localization::LocalizationNode node(options);
        EXPECT_EQ(node.method(), "learned");
        const auto path = node.get_parameter("model_path").as_string();
        ASSERT_FALSE(path.empty());

        // Проверяем настоящий инференс поставляемых весов на геометрической фикстуре.
        capstone_localization::LocalizationConfig config;
        config.initial = capstone_localization::Pose(1.54, 1.03, .02);
        capstone_localization::Localization filter(config, true, path);
        ASSERT_TRUE(filter.model_error().empty()) << filter.model_error();
        std::vector<std::int8_t> map(600, 0);
        for (int y = 0; y < 20; ++y)
            for (int x = 0; x < 30; ++x)
                if (x == 0 || x == 29 || y == 0 || y == 19) map[y * 30 + x] = 100;
        filter.set_map(30, 20, .1, capstone_localization::Pose::Zero(), map);
        capstone_localization::Points points;
        for (int i = 0; i < 360; ++i) {
            const double a = i * 6.283185307179586 / 360, c = std::cos(a), s = std::sin(a);
            const double distance = std::min(std::abs(c) > 1e-8 ? 1.4 / std::abs(c) : 1e9,
                                             std::abs(s) > 1e-8 ? .9 / std::abs(s) : 1e9);
            points.emplace_back(distance * c, distance * s);
        }
        ASSERT_TRUE(filter.wheel(0, 0, 0, {}));
        const auto update = filter.scan(0, points);
        EXPECT_TRUE(update.accepted) << update.reason;
        EXPECT_FALSE(update.fallback);
        EXPECT_TRUE(update.inference_us.has_value());
        EXPECT_TRUE(update.measurement_variance.allFinite());
        EXPECT_TRUE((update.measurement_variance.array() > 0).all());
    }
}

TEST_F(LocalizationNodeTest, PreservesExplicitModelOverrideAndMissingModelFallback) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"method", "learned"}, {"model_path", "/nonexistent/g1.model"}});
    capstone_localization::LocalizationNode node(options);
    const auto path = node.get_parameter("model_path").as_string();
    EXPECT_EQ(path, "/nonexistent/g1.model");
    capstone_localization::Localization filter({}, true, path);
    EXPECT_FALSE(filter.model_error().empty());
    ASSERT_TRUE(filter.wheel(0, 0, 0, {}));
    EXPECT_TRUE(filter.scan(0, {}).fallback);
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
    // Пятьдесят колёсных измерений за секунду симуляции с шагом 20 мс.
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

TEST_F(LocalizationNodeTest, DiagnosticsContinueWhenAllSensorsAreMissing) {
    auto node = std::make_shared<capstone_localization::LocalizationNode>();
    auto io = std::make_shared<rclcpp::Node>("g1_missing_sensors_test_io");
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> statuses;
    auto sub = io->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10, [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
            for (const auto &s : m->status)
                if (s.name == "g1_localization") statuses.push_back(s);
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(io);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2700);
    while (statuses.size() < 2 && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_GE(statuses.size(), 2u) << "A missing scan must not silence diagnostics";
    EXPECT_EQ(statuses.back().level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(statuses.back().message, "waiting_for_wheel");
    bool initialized = true;
    for (const auto &v : statuses.back().values)
        if (v.key == "initialized") initialized = v.value == "true";
    EXPECT_FALSE(initialized);
}

TEST_F(LocalizationNodeTest, SmallClockRewindResetsBeforeAnotherWheelMessage) {
    for (const bool intra_process : {false, true}) {
    for (const auto &method : {"classical", "learned"}) {
        SCOPED_TRACE(method);
        SCOPED_TRACE(intra_process);
        rclcpp::NodeOptions options;
        options.use_intra_process_comms(intra_process);
        options.parameter_overrides({{"use_sim_time", true}, {"method", method}});
        auto node = std::make_shared<capstone_localization::LocalizationNode>(options);
        auto io = std::make_shared<rclcpp::Node>("g1_small_clock_reset_test_io",
            rclcpp::NodeOptions().use_intra_process_comms(intra_process));
        auto clocks = io->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
        auto wheels = io->create_publisher<nav_msgs::msg::Odometry>(
            "/sensors/wheel_odom", rclcpp::SensorDataQoS());
        auto imus = io->create_publisher<sensor_msgs::msg::Imu>(
            "/sensors/imu", rclcpp::SensorDataQoS());
        std::vector<nav_msgs::msg::Odometry> odometry;
        std::vector<std::int64_t> poses;
        bool reset_without_wheel = false;
        auto odom = io->create_subscription<nav_msgs::msg::Odometry>(
            "/state/odom", 10, [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                odometry.push_back(*m);
            });
        auto pose = io->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/localization/pose", 10,
            [&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
                poses.push_back(rclcpp::Time(m->header.stamp).nanoseconds());
            });
        auto diagnostics = io->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
            "/diagnostics", 10, [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
                if (rclcpp::Time(m->header.stamp).nanoseconds() != 9900000000LL) return;
                for (const auto &s : m->status) {
                    bool empty = false, reset = false;
                    for (const auto &v : s.values) {
                        if (v.key == "initialized") empty = v.value == "false";
                        if (v.key == "last_update") reset = v.value == "clock_reset";
                    }
                    reset_without_wheel = reset_without_wheel || (empty && reset);
                }
            });
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.add_node(io);
        auto wait_for = [&](const auto &ready) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!ready() && std::chrono::steady_clock::now() < deadline) {
                executor.spin_some();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            return ready();
        };
        ASSERT_TRUE(wait_for([&]() {
            return clocks->get_subscription_count() > 0 && wheels->get_subscription_count() > 0 &&
                   imus->get_subscription_count() > 0 && odom->get_publisher_count() > 0 &&
                   pose->get_publisher_count() > 0;
        }));
        auto set_clock = [&](std::int64_t time) {
            rosgraph_msgs::msg::Clock clock;
            clock.clock = rclcpp::Time(time);
            clocks->publish(clock);
            return wait_for([&]() { return node->now().nanoseconds() == time; });
        };
        ASSERT_TRUE(set_clock(10000000000LL));
        nav_msgs::msg::Odometry wheel;
        wheel.child_frame_id = "base_link";
        wheel.twist.twist.linear.x = 1;
        wheel.twist.twist.angular.z = 1;
        wheel.header.stamp = rclcpp::Time(10000000000LL);
        wheels->publish(wheel);
        ASSERT_TRUE(wait_for([&]() { return odometry.size() == 1; }));
        ASSERT_TRUE(set_clock(10100000000LL));
        wheel.header.stamp = rclcpp::Time(10100000000LL);
        wheels->publish(wheel);
        ASSERT_TRUE(wait_for([&]() { return odometry.size() == 2 && poses.size() == 2; }));
        EXPECT_GT(odometry.back().pose.pose.position.x, 0.09);

        // Скачок назад на 200 мс меньше прежнего порога 500 мс, основанного только на колёсных метках.
        // Колёсное измерение прошлого эпизода уже может стоять в очереди DDS, когда
        // поток TimeSource замечает скачок назад. Это измерение не должно инициализировать
        // новый фильтр. Здесь ждём ROS-времени, не запуская исполнитель датчиков.
        wheel.header.stamp = rclcpp::Time(10120000000LL);
        wheels->publish(wheel);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        rosgraph_msgs::msg::Clock rewind;
        rewind.clock = rclcpp::Time(9900000000LL);
        clocks->publish(rewind);
        const auto clock_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (node->now().nanoseconds() != 9900000000LL &&
               std::chrono::steady_clock::now() < clock_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        ASSERT_EQ(node->now().nanoseconds(), 9900000000LL);
        ASSERT_TRUE(wait_for([&]() { return reset_without_wheel; }));
        EXPECT_EQ(odometry.size(), 2u) << "Clock reset must not invent an odometry sample";
        wheel.header.stamp = rclcpp::Time(9900000000LL);
        wheel.twist.twist.linear.x = wheel.twist.twist.angular.z = 0;
        wheels->publish(wheel);
        ASSERT_TRUE(wait_for([&]() { return odometry.size() == 3 && poses.size() == 3; }));
        EXPECT_EQ(poses.back(), 9900000000LL);
        EXPECT_NEAR(odometry.back().pose.pose.position.x, 0, 1e-12);
        EXPECT_NEAR(odometry.back().pose.pose.orientation.z, 0, 1e-12);
    }
    }
}
}  // пространство имён
