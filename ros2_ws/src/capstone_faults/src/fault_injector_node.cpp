#include "capstone_faults/fault_injector_node.hpp"

#include <chrono>
#include <exception>
#include <stdexcept>
#include <utility>

namespace capstone_faults {

FaultInjectorNode::FaultInjectorNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("fault_injector", options) {
  declare_parameter<bool>("scan_dropout", false);
  declare_parameter<std::string>("cmd_mode", "forward");

  // Apply parameter overrides supplied at node startup.
  gate_.set_scan_dropout(get_parameter("scan_dropout").as_bool());
  gate_.set_cmd_mode(
      parse_cmd_mode(get_parameter("cmd_mode").as_string()));

  parameter_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &parameters) {
        return on_parameters(parameters);
      });

  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      "/fault/scan", rclcpp::SensorDataQoS());

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/sensors/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan &msg) {
        on_scan(msg);
      });

  const auto cmd_qos = rclcpp::QoS(1).reliable();

  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/fault/cmd_vel_raw", cmd_qos);

  cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/control/cmd_vel_raw", cmd_qos,
      [this](const geometry_msgs::msg::TwistStamped &msg) {
        on_cmd(msg);
      });

  // Wall timer is independent of ROS simulation time.
  tick_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { on_tick(); });

  RCLCPP_INFO(
      get_logger(),
      "fault injector ready: scan_dropout=%s, cmd_mode=%s",
      gate_.scan_dropout() ? "true" : "false",
      to_string(gate_.cmd_mode()).c_str());
}

rcl_interfaces::msg::SetParametersResult
FaultInjectorNode::on_parameters(
    const std::vector<rclcpp::Parameter> &parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;

  // Validate all requested changes before modifying the gate.
  bool new_scan_dropout = gate_.scan_dropout();
  CmdMode new_cmd_mode = gate_.cmd_mode();

  bool scan_changed = false;
  bool cmd_changed = false;

  try {
    for (const auto &parameter : parameters) {
      if (parameter.get_name() == "scan_dropout") {
        if (parameter.get_type() !=
            rclcpp::ParameterType::PARAMETER_BOOL) {
          throw std::invalid_argument(
              "scan_dropout must be a boolean");
        }

        new_scan_dropout = parameter.as_bool();
        scan_changed = true;
      } else if (parameter.get_name() == "cmd_mode") {
        if (parameter.get_type() !=
            rclcpp::ParameterType::PARAMETER_STRING) {
          throw std::invalid_argument(
              "cmd_mode must be a string");
        }

        new_cmd_mode = parse_cmd_mode(parameter.as_string());
        cmd_changed = true;
      }
    }
  } catch (const std::exception &e) {
    result.reason = e.what();
    return result;
  }

  if (scan_changed) {
    gate_.set_scan_dropout(new_scan_dropout);

    RCLCPP_WARN(
        get_logger(),
        "steady=%.3f scan_dropout=%s dropped_scans=%lu dropped_cmds=%lu replayed_cmds=%lu",
        steady_clock_.now().seconds(),
        new_scan_dropout ? "true" : "false",
        static_cast<unsigned long>(gate_.dropped_scans()),
        static_cast<unsigned long>(gate_.dropped_cmds()),
        static_cast<unsigned long>(gate_.replayed_cmds()));
  }

  if (cmd_changed) {
    gate_.set_cmd_mode(new_cmd_mode);

    RCLCPP_WARN(
        get_logger(),
        "steady=%.3f cmd_mode=%s dropped_scans=%lu dropped_cmds=%lu replayed_cmds=%lu",
        steady_clock_.now().seconds(),
        to_string(new_cmd_mode).c_str(),
        static_cast<unsigned long>(gate_.dropped_scans()),
        static_cast<unsigned long>(gate_.dropped_cmds()),
        static_cast<unsigned long>(gate_.replayed_cmds()));
  }

  result.successful = true;
  return result;
}

void FaultInjectorNode::on_scan(
    const sensor_msgs::msg::LaserScan &msg) {
  if (gate_.on_scan()) {
    scan_pub_->publish(msg);
  }
}

void FaultInjectorNode::on_cmd(
    const geometry_msgs::msg::TwistStamped &msg) {
  if (gate_.on_cmd() == CmdAction::FORWARD_INCOMING) {
    last_relayed_ = msg;
    cmd_pub_->publish(msg);
  }
}

void FaultInjectorNode::on_tick() {
  if (gate_.on_tick() == CmdAction::REPLAY_FROZEN) {
    // Publish the exact same message, including its original header stamp.
    cmd_pub_->publish(last_relayed_);
  }
}

}  // namespace capstone_faults
