#include <chrono>
#include <cmath>
#include <memory>
#include <map>
#include <optional>
#include <stdexcept>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "capstone_localization/runtime_telemetry.hpp"

// Наблюдатель только принимает выходы G1. В заголовках сообщений указано время симуляции,
// поэтому возраст источника измеряется по нему, а не выдаётся за задержку передачи по настенным часам.
class RuntimeObserver : public rclcpp::Node {
 public:
  RuntimeObserver()
      : Node("g1_runtime_observer"),
        telemetry_(declare_parameter<std::string>("performance_output", "")) {
    if (!telemetry_.enabled()) throw std::invalid_argument("performance_output is required");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/localization/pose");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/state/odom");
    pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic, rclcpp::QoS(5).reliable(),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
          receive("pose_receive", "wheel_to_pose_observed", message->header.stamp, 100000.);
        });
    odom_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::QoS(5).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          receive("odom_receive", "wheel_to_odom_observed", message->header.stamp, 20000.);
        });
    wheel_ = create_subscription<nav_msgs::msg::Odometry>(
        "/sensors/wheel_odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
          if (last_wheel_stamp_ && stamp < *last_wheel_stamp_) wheels_.clear();
          last_wheel_stamp_ = stamp;
          wheels_[stamp] = telemetry_.steady_ns();
          while (wheels_.size() > 1000) wheels_.erase(wheels_.begin());
        });
  }
 private:
  void receive(const char *event, const char *interval, const builtin_interfaces::msg::Time &source,
               double budget_us) {
    const auto stamp = rclcpp::Time(source).nanoseconds();
    const auto steady = telemetry_.steady_ns();
    const auto received = now().nanoseconds();
    telemetry_.record(event, stamp, received, steady, 0., budget_us, "received", true);
    const auto wheel = wheels_.find(stamp);
    if (wheel == wheels_.end()) {
      telemetry_.record(interval, stamp, received, steady, 0., budget_us,
                        "sensor_not_received_before_output", false);
    } else {
      telemetry_.record(interval, stamp, received, steady, (steady - wheel->second) / 1000.,
                        budget_us, "matched_source_stamp", true);
    }
  }
  capstone_localization::RuntimeTelemetry telemetry_;
  std::map<std::int64_t, std::int64_t> wheels_;
  std::optional<std::int64_t> last_wheel_stamp_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RuntimeObserver>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
