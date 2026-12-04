#include <gtest/gtest.h>

#include <stdexcept>

#include "capstone_sim/motion_disturbance.hpp"

namespace {

using capstone_sim::MotionDisturbance;
using capstone_sim::parse_motion_disturbance;
using capstone_sim::WheelSpeeds;

TEST(MotionDisturbance, EmptyEnvironmentMeansNoDisturbance) {
  EXPECT_FALSE(parse_motion_disturbance(nullptr));
  EXPECT_FALSE(parse_motion_disturbance(""));
}

TEST(MotionDisturbance, ParsesWindowAndRatios) {
  const auto d = parse_motion_disturbance("8 300 0.85 0.88");
  ASSERT_TRUE(d);
  EXPECT_DOUBLE_EQ(d->start_s, 8.0);
  EXPECT_DOUBLE_EQ(d->end_s, 300.0);
  EXPECT_DOUBLE_EQ(d->left_ratio, 0.85);
  EXPECT_DOUBLE_EQ(d->right_ratio, 0.88);
}

TEST(MotionDisturbance, RejectsMalformedOrUnsafeValues) {
  EXPECT_THROW(parse_motion_disturbance("8 300 0.85"), std::invalid_argument);
  EXPECT_THROW(parse_motion_disturbance("8 300 0.85 0.9 1"), std::invalid_argument);
  EXPECT_THROW(parse_motion_disturbance("30 8 0.85 0.9"), std::invalid_argument);
  EXPECT_THROW(parse_motion_disturbance("8 300 0.2 0.9"), std::invalid_argument);
  EXPECT_THROW(parse_motion_disturbance("8 300 nan 0.9"), std::invalid_argument);
}

TEST(MotionDisturbance, InactiveOutsideWindow) {
  const MotionDisturbance d{10.0, 20.0, 0.8, 1.2};
  const WheelSpeeds cmd{2.0, -3.0};
  const auto before = d.actuate(cmd, 9.99, 10.0);
  EXPECT_DOUBLE_EQ(before.left, 2.0);
  EXPECT_DOUBLE_EQ(before.right, -3.0);
  EXPECT_DOUBLE_EQ(d.reported_left(1.0, 20.0), 1.0);
}

TEST(MotionDisturbance, EncodersReportCommandedRotationWhileWheelsSlip) {
  const MotionDisturbance d{0.0, 100.0, 0.85, 1.15};
  const WheelSpeeds cmd{4.0, 4.0};
  const auto applied = d.actuate(cmd, 5.0, 10.0);
  EXPECT_DOUBLE_EQ(applied.left, 4.0 * 0.85);
  EXPECT_DOUBLE_EQ(applied.right, 4.0 * 1.15);
  // One second of rotation as measured by Webots maps back to the commanded rotation.
  EXPECT_NEAR(d.reported_left(applied.left, 5.0), 4.0, 1e-12);
  EXPECT_NEAR(d.reported_right(applied.right, 5.0), 4.0, 1e-12);
}

TEST(MotionDisturbance, AppliedSpeedsKeepMotorLimit) {
  const MotionDisturbance d{0.0, 100.0, 1.2, 1.2};
  const auto applied = d.actuate({10.0, 5.0}, 1.0, 10.0);
  EXPECT_DOUBLE_EQ(applied.left, 10.0);
  EXPECT_DOUBLE_EQ(applied.right, 5.0);
}

}  // namespace
