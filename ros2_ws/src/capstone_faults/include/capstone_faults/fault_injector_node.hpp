#pragma once

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "capstone_faults/fault_gate.hpp"

namespace capstone_faults {

class FaultInjectorNode : public rclcpp::Node {
 public:
  explicit FaultInjectorNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  const FaultGate &gate() const { return gate_; }

 private:
  rcl_interfaces::msg::SetParametersResult on_parameters(
      const std::vector<rclcpp::Parameter> &parameters);

  void on_scan(const sensor_msgs::msg::LaserScan &msg);
  void on_cmd(const geometry_msgs::msg::TwistStamped &msg);
  void on_tick();

  FaultGate gate_;
  geometry_msgs::msg::TwistStamped last_relayed_;

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;

  rclcpp::TimerBase::SharedPtr tick_timer_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_handle_;
};

}  // namespace capstone_faults
