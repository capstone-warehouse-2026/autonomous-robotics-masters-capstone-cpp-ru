#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "capstone_localization/localization_node.hpp"

namespace {
struct TemporaryCsv {
  std::filesystem::path path = std::filesystem::temp_directory_path() /
      ("g1-runtime-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".csv");
  ~TemporaryCsv() { std::error_code error; std::filesystem::remove(path, error); }
};

class RuntimeTelemetryTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(RuntimeTelemetryTest, RecordsAcceptedAndRejectedCallbacksWithoutInventingOutputs) {
  TemporaryCsv csv;
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"performance_output", csv.path.string()}, {"publish_map_tf", false}});
    auto node = std::make_shared<capstone_localization::LocalizationNode>(options);
    auto io = std::make_shared<rclcpp::Node>("g1_runtime_telemetry_test_io");
    auto wheels = io->create_publisher<nav_msgs::msg::Odometry>("/sensors/wheel_odom", rclcpp::SensorDataQoS());
    auto scans = io->create_publisher<sensor_msgs::msg::LaserScan>("/sensors/scan", rclcpp::SensorDataQoS());
    std::size_t outputs = 0;
    auto subscription = io->create_subscription<nav_msgs::msg::Odometry>(
        "/state/odom", 5, [&](nav_msgs::msg::Odometry::ConstSharedPtr) { ++outputs; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node); executor.add_node(io);
    const auto spin_until = [&](const auto &ready) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (!ready() && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      return ready();
    };
    ASSERT_TRUE(spin_until([&] {
      return wheels->get_subscription_count() > 0 && scans->get_subscription_count() > 0 &&
             subscription->get_publisher_count() > 0;
    }));
    nav_msgs::msg::Odometry wheel;
    wheel.header.stamp = rclcpp::Time(1000000000LL);
    wheel.child_frame_id = "wrong_frame";
    wheels->publish(wheel);
    wheel.child_frame_id = "base_link";
    wheels->publish(wheel);
    ASSERT_TRUE(spin_until([&] { return outputs == 1; }));
    wheels->publish(wheel);  // Повторная метка должна попасть в журнал как отклонённая.
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = wheel.header.stamp;
    scan.angle_increment = 0.;
    scans->publish(scan);
    // Обрабатываем ожидающие вызовы до удаления узла, которое закроет буферизованный CSV.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_EQ(outputs, 1u);
  }
  std::ifstream input(csv.path);
  ASSERT_TRUE(input.good());
  std::string line;
  ASSERT_TRUE(static_cast<bool>(std::getline(input, line)));
  EXPECT_EQ(line, "event,source_stamp_ns,received_sim_ns,steady_ns,duration_us,budget_us,outcome,accepted,fallback");
  std::map<std::string, std::size_t> events, outcomes;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::vector<std::string> fields;
    std::string value;
    while (std::getline(row, value, ',')) fields.push_back(value);
    ASSERT_EQ(fields.size(), 9u);
    EXPECT_EQ(std::stoll(fields[1]), 1000000000LL);
    EXPECT_GT(std::stoll(fields[3]), 0);
    EXPECT_GE(std::stod(fields[4]), 0.);
    if (fields[0] == "scan_callback") EXPECT_EQ(std::stod(fields[5]), 100000.);
    if (fields[0] == "wheel_callback") EXPECT_EQ(std::stod(fields[5]), 20000.);
    if (fields[6] == "invalid_child_frame" || fields[6] == "invalid_or_duplicate_wheel" ||
        fields[6] == "invalid_scan") EXPECT_EQ(fields[7], "0");
    if (fields[6] == "published") EXPECT_EQ(fields[7], "1");
    ++events[fields[0]]; ++outcomes[fields[6]];
  }
  EXPECT_EQ(events["wheel_callback"], 3u);
  EXPECT_EQ(events["scan_callback"], 1u);
  EXPECT_EQ(events["odom_publish"], 1u);
  EXPECT_EQ(events["pose_publish"], 1u);
  EXPECT_EQ(outcomes["invalid_child_frame"], 1u);
  EXPECT_EQ(outcomes["invalid_or_duplicate_wheel"], 1u);
  EXPECT_EQ(outcomes["invalid_scan"], 1u);
}
}  // пространство имён
