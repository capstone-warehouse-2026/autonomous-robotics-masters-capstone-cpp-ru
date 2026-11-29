#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "capstone_bringup/readiness.hpp"

namespace {

using capstone_bringup::evaluate_readiness;
using capstone_bringup::InputFreshness;
using capstone_bringup::ReadinessInputs;

ReadinessInputs make_ready() {
  ReadinessInputs inputs;
  inputs.clock_advancing = true;
  inputs.odom = {true, 0.1};
  inputs.pose = {true, 0.1};
  inputs.obstacles = {true, 0.1};
  inputs.map_present = true;
  inputs.planning_action = true;
  inputs.control_action = true;
  return inputs;
}

TEST(Readiness, AllInputsFreshIsReady) {
  const auto result = evaluate_readiness(make_ready(), 0.5);
  EXPECT_TRUE(result.ready);
  EXPECT_NE(result.summary.find("clock=advancing"), std::string::npos);
}

TEST(Readiness, FrozenClockBlocks) {
  auto inputs = make_ready();
  inputs.clock_advancing = false;
  EXPECT_FALSE(evaluate_readiness(inputs, 0.5).ready);
}

TEST(Readiness, StaleOdomBlocks) {
  auto inputs = make_ready();
  inputs.odom = {true, 0.8};
  const auto result = evaluate_readiness(inputs, 0.5);
  EXPECT_FALSE(result.ready);
  EXPECT_NE(result.summary.find("odom=stale"), std::string::npos);
}

TEST(Readiness, MissingPoseBlocks) {
  auto inputs = make_ready();
  inputs.pose = {false, 0.0};
  EXPECT_FALSE(evaluate_readiness(inputs, 0.5).ready);
}

TEST(Readiness, MissingMapOrActionsBlocks) {
  auto inputs = make_ready();
  inputs.map_present = false;
  EXPECT_FALSE(evaluate_readiness(inputs, 0.5).ready);

  inputs = make_ready();
  inputs.planning_action = false;
  EXPECT_FALSE(evaluate_readiness(inputs, 0.5).ready);

  inputs = make_ready();
  inputs.control_action = false;
  EXPECT_FALSE(evaluate_readiness(inputs, 0.5).ready);
}

TEST(Readiness, RejectsInvalidStaleLimit) {
  EXPECT_THROW(evaluate_readiness(make_ready(), 0.0), std::invalid_argument);
}

}  // namespace
