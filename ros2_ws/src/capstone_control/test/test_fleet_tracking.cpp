// Synthetic controller contract; physical Webots evidence is stored separately.
#include <algorithm>
#include <cmath>
#include <memory>
#include <gtest/gtest.h>
#include "capstone_control/follow_path_session.hpp"
#include "capstone_control/pure_pursuit_controller.hpp"

TEST(FleetTracking, TightStopsAndTurnsStayInsideReservedEdges) {
  using namespace capstone_control;
  PurePursuitParams params;
  params.lookahead = 0.4;
  params.max_speed = 0.35;
  params.rotate_in_place_angle = 0.15;
  params.final_position_tolerance = 0.03;
  params.final_yaw_tolerance = 0.08;
  GoalTolerance tolerance;
  tolerance.xy = 0.04;
  tolerance.yaw = 0.10;
  FollowPathSession session(std::make_unique<PurePursuitController>(params),
                            CommandLimits{}, tolerance);
  Pose2D pose{0, 0, 3.141592653589793};
  Command measured;
  double time = 0;
  const Path corners{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {2, 1, 0}};
  for (std::size_t edge = 1; edge < corners.size(); ++edge) {
    const auto start = corners[edge - 1];
    auto goal = corners[edge];
    goal.yaw = std::atan2(goal.y - start.y, goal.x - start.x);
    Path path;
    for (int i = 0; i <= 20; ++i) {
      const double t = i / 20.0;
      path.push_back({pose.x + t * (goal.x - pose.x),
                      pose.y + t * (goal.y - pose.y), goal.yaw});
    }
    ASSERT_FALSE(session.start(path));
    bool success = false;
    for (int step = 0; step < 1000; ++step) {
      CycleInput input;
      input.now = time;
      input.dt = 0.05;
      input.measurement = Measurement{pose, measured};
      const auto result = session.step(input);
      ASSERT_NE(result.state, FollowState::FAILED);
      if (result.state == FollowState::SUCCEEDED) {
        EXPECT_LE(distance(pose, goal), tolerance.xy);
        EXPECT_LE(std::abs(measured.v), tolerance.stopped_speed);
        EXPECT_LE(std::abs(measured.w), tolerance.stopped_yaw_rate);
        success = true;
        break;
      }
      measured = result.command;
      pose.x += measured.v * std::cos(pose.yaw) * input.dt;
      pose.y += measured.v * std::sin(pose.yaw) * input.dt;
      pose.yaw = normalize_angle(pose.yaw + measured.w * input.dt);
      time += input.dt;
      const double dx = goal.x - start.x, dy = goal.y - start.y;
      const double t = std::clamp((pose.x - start.x) * dx + (pose.y - start.y) * dy, 0.0, 1.0);
      ASSERT_LE(std::hypot(pose.x - start.x - t * dx, pose.y - start.y - t * dy), 0.12);
    }
    ASSERT_TRUE(success) << "edge " << edge;
    measured = Command{};
  }
}
