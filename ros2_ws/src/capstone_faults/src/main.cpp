#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "capstone_faults/fault_injector_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<capstone_faults::FaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
