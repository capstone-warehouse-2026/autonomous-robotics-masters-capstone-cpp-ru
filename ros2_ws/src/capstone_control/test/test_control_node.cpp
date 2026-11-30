#include <stdexcept>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include "capstone_control/control_node.hpp"

namespace {

class ControlNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ControlNodeTest, DefaultsToClassicalMethod) {
  capstone_control::ControlNode node;
  EXPECT_EQ(node.method(), "classical");
}

TEST_F(ControlNodeTest, AcceptsLearnedMethod) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"method", "learned"}});
  capstone_control::ControlNode node(options);
  EXPECT_EQ(node.method(), "learned");
}

TEST_F(ControlNodeTest, ClassicalMethodHasAController) {
  capstone_control::ControlNode node;
  EXPECT_TRUE(node.has_controller());
}

TEST_F(ControlNodeTest, LearnedMethodHasNoControllerYet) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"method", "learned"}});
  capstone_control::ControlNode node(options);
  EXPECT_FALSE(node.has_controller());
}

TEST_F(ControlNodeTest, AcceptsPurePursuit) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"classical_controller", "pure_pursuit"}});
  capstone_control::ControlNode node(options);
  EXPECT_TRUE(node.has_controller());
}

TEST_F(ControlNodeTest, RejectsUnknownClassicalController) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"classical_controller", "lqr"}});
  EXPECT_THROW(capstone_control::ControlNode node(options), std::invalid_argument);
}

TEST_F(ControlNodeTest, RejectsNonPositiveRate) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"control_rate", 0.0}});
  EXPECT_THROW(capstone_control::ControlNode node(options), std::invalid_argument);
}

TEST_F(ControlNodeTest, RejectsUnknownMethod) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"method", "heuristic"}});
  EXPECT_THROW(capstone_control::ControlNode node(options), std::invalid_argument);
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
  EXPECT_TRUE(node.has_controller());
}

}  // namespace
