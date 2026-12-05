#pragma once

#include <string>
#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace capstone_localization {

// Локализация G1: см. projects/01_localization.md и docs/INTERFACES.md.
// Параметр `method` выбирает реализацию: "classical" или "learned".
class LocalizationNode : public rclcpp::Node {
 public:
  explicit LocalizationNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  ~LocalizationNode();

  const std::string &method() const { return method_; }

 private:
  struct Impl;
  std::string method_;
  std::unique_ptr<Impl> impl_;
};

}  // пространство имён capstone_localization
