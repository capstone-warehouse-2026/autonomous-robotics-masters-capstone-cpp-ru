#include <cmath>
#include <deque>
#include <memory>

#include <gtest/gtest.h>
#include "capstone_control/follow_path_session.hpp"
#include "capstone_control/ppo_recovery.hpp"
#include "capstone_control/mpc_controller.hpp"
#include "capstone_control/pure_pursuit_controller.hpp"

namespace {

using namespace capstone_control;

/// Returns scripted answers, then `fallback` forever.
class ScriptedController : public Controller {
 public:
  explicit ScriptedController(std::optional<Command> fallback) : fallback_(fallback) {}
  void reset() override { ++resets; }
  std::optional<Command> compute(const ControlInput &input) override {
    ++calls;
    last_obstacles = input.obstacles.size();
    if (!script.empty()) {
      const auto answer = script.front();
      script.pop_front();
      return answer;
    }
    return fallback_;
  }
  std::deque<std::optional<Command>> script;
  std::optional<Command> fallback_;
  int resets{0};
  int calls{0};
  std::size_t last_obstacles{0};
};

struct Fixture {
  ScriptedController *controller{nullptr};  // owned by the session
  std::unique_ptr<FollowPathSession> session;
  double now{0.0};

  explicit Fixture(std::optional<Command> fallback = Command{0.3, 0.0}, SessionParams params = {}) {
    auto c = std::make_unique<ScriptedController>(fallback);
    controller = c.get();
    session = std::make_unique<FollowPathSession>(std::move(c), CommandLimits{}, GoalTolerance{},
                                                  ProgressParams{}, params);
  }

  CycleResult step(const Pose2D &pose, const Command &velocity = {}, bool fresh = true) {
    CycleInput in;
    if (fresh) {
      in.measurement = Measurement{pose, velocity};
    }
    in.now = now;
    in.dt = 0.05;
    now += 0.05;
    return session->step(in);
  }
};

Path straight(double length = 2.0, double yaw = 0.0) {
  Path p;
  for (double s = 0.0; s <= length + 1e-9; s += 0.5) {
    p.push_back(Pose2D{s, 0.0, yaw});
  }
  return p;
}

TEST(FollowPathSession, NullControllerIsRejected) {
  EXPECT_THROW(FollowPathSession(nullptr), std::invalid_argument);
}

TEST(FollowPathSession, StepWithoutATaskThrows) {
  Fixture f;
  EXPECT_THROW(f.step(Pose2D{}), std::logic_error);
}

TEST(FollowPathSession, InvalidPathsAreRefusedAndLeaveARunningTaskAlone) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  EXPECT_TRUE(f.session->start(Path{}));
  EXPECT_TRUE(f.session->start(Path{{0, 0, 0}, {2.0, 0, 0}}));  // gap 2 m > 1 m
  EXPECT_TRUE(f.session->start(Path{{0, 0, 0}, {std::nan(""), 0, 0}}));
  EXPECT_TRUE(f.session->active());
  EXPECT_EQ(f.controller->resets, 1);  // only the first start reset the controller
}

TEST(FollowPathSession, SinglePosePathIsAccepted) {
  Fixture f;
  EXPECT_FALSE(f.session->start(Path{{1.0, 0.0, 0.0}}));
}

TEST(FollowPathSession, PublishesTheLimitedCommand) {
  Fixture f(Command{0.5, 0.0});
  ASSERT_FALSE(f.session->start(straight()));
  const auto r = f.step(Pose2D{});
  EXPECT_EQ(r.state, FollowState::RUNNING);
  EXPECT_NEAR(r.command.v, 0.5 * 0.05, 1e-9);  // 0.5 m/s^2 for one 50 ms cycle
  EXPECT_NEAR(r.distance_to_goal, 2.0, 1e-9);
}

TEST(FollowPathSession, ReplacingATaskKeepsTheRateLimiterState) {
  Fixture f(Command{0.5, 0.0});
  ASSERT_FALSE(f.session->start(straight()));
  CycleResult r;
  for (int i = 0; i < 4; ++i) {
    r = f.step(Pose2D{});
  }
  EXPECT_NEAR(r.command.v, 0.1, 1e-9);
  ASSERT_FALSE(f.session->start(straight()));
  EXPECT_EQ(f.controller->resets, 2);
  r = f.step(Pose2D{});
  EXPECT_NEAR(r.command.v, 0.125, 1e-9);  // continues from 0.1, not from zero
}

TEST(FollowPathSession, CancelForgetsTheLastCommand) {
  Fixture f(Command{0.5, 0.0});
  ASSERT_FALSE(f.session->start(straight()));
  for (int i = 0; i < 4; ++i) {
    f.step(Pose2D{});
  }
  f.session->cancel();
  EXPECT_FALSE(f.session->active());
  ASSERT_FALSE(f.session->start(straight()));
  EXPECT_NEAR(f.step(Pose2D{}).command.v, 0.025, 1e-9);
}

TEST(FollowPathSession, SucceedsAtTheGoalWhenStopped) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  const auto r = f.step(Pose2D{2.0, 0.0, 0.0}, Command{0.0, 0.0});
  EXPECT_EQ(r.state, FollowState::SUCCEEDED);
  EXPECT_EQ(r.error, FollowError::NONE);
  EXPECT_EQ(r.command.v, 0.0);
  EXPECT_EQ(r.command.w, 0.0);
  EXPECT_FALSE(f.session->active());
  EXPECT_EQ(f.controller->calls, 0);
}

TEST(FollowPathSession, DoesNotSucceedWhileStillMoving) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  const auto r = f.step(Pose2D{2.0, 0.0, 0.0}, Command{0.3, 0.0});
  EXPECT_EQ(r.state, FollowState::RUNNING);
}

TEST(FollowPathSession, MissingMeasurementsStopTheRobotThenFailWithTfError) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  f.step(Pose2D{}, {}, true);
  CycleResult r;
  for (int i = 0; i < 40; ++i) {  // data lost for 1.95 s
    r = f.step(Pose2D{}, {}, false);
    ASSERT_EQ(r.state, FollowState::RUNNING);
    ASSERT_EQ(r.command.v, 0.0);
  }
  r = f.step(Pose2D{}, {}, false);  // 2.0 s
  EXPECT_EQ(r.state, FollowState::FAILED);
  EXPECT_EQ(r.error, FollowError::TF_ERROR);
  EXPECT_FALSE(f.session->active());
}

TEST(FollowPathSession, DataComingBackRestartsTheTfTimer) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  for (int i = 0; i < 30; ++i) {  // 1.5 s lost
    f.step(Pose2D{}, {}, false);
  }
  EXPECT_EQ(f.step(Pose2D{}, {}, true).state, FollowState::RUNNING);
  for (int i = 0; i < 30; ++i) {  // another 1.5 s: only 1.5 s in a row
    EXPECT_EQ(f.step(Pose2D{}, {}, false).state, FollowState::RUNNING);
  }
}

TEST(FollowPathSession, ThreeControllerFailuresInARowEndTheTask) {
  Fixture f(std::nullopt);
  ASSERT_FALSE(f.session->start(straight()));
  auto r = f.step(Pose2D{});
  EXPECT_EQ(r.state, FollowState::RUNNING);
  EXPECT_EQ(r.command.v, 0.0);
  EXPECT_EQ(f.step(Pose2D{}).state, FollowState::RUNNING);
  r = f.step(Pose2D{});
  EXPECT_EQ(r.state, FollowState::FAILED);
  EXPECT_EQ(r.error, FollowError::NO_VALID_CONTROL);
}

TEST(FollowPathSession, ASuccessfulCycleResetsTheFailureCounter) {
  Fixture f;
  f.controller->script = {std::nullopt, std::nullopt, Command{0.2, 0.0}, std::nullopt, std::nullopt,
                          Command{0.2, 0.0}};
  ASSERT_FALSE(f.session->start(straight()));
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(f.step(Pose2D{}).state, FollowState::RUNNING) << i;
  }
}

TEST(FollowPathSession, NonFiniteCommandCountsAsAFailure) {
  Fixture f(Command{std::nan(""), 0.0});
  ASSERT_FALSE(f.session->start(straight()));
  f.step(Pose2D{});
  f.step(Pose2D{});
  const auto r = f.step(Pose2D{});
  EXPECT_EQ(r.error, FollowError::NO_VALID_CONTROL);
}

TEST(FollowPathSession, ARobotThatDoesNotMoveFailsToMakeProgress) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  CycleResult r;
  int cycles = 0;
  do {
    r = f.step(Pose2D{});
    ++cycles;
  } while (r.state == FollowState::RUNNING && cycles < 400);
  EXPECT_EQ(r.error, FollowError::FAILED_TO_MAKE_PROGRESS);
  EXPECT_GE(cycles * 0.05, 9.9);
  EXPECT_LE(cycles * 0.05, 10.2);
}

TEST(FollowPathSession, TimeWithoutDataIsNotCountedAsNoProgress) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  f.step(Pose2D{});
  for (int i = 0; i < 30; ++i) {
    f.step(Pose2D{}, {}, false);  // 1.5 s lost
  }
  // The window restarts when data comes back; 9 s later the robot is still not "stuck".
  f.step(Pose2D{});
  CycleResult r;
  for (int i = 0; i < 170; ++i) {
    r = f.step(Pose2D{});
    ASSERT_EQ(r.state, FollowState::RUNNING) << i;
  }
}

TEST(FollowPathSession, StalePerceptionStopsAControllerThatNeedsObstacles) {
  SessionParams params;
  params.require_perception = true;
  Fixture f(Command{0.3, 0.0}, params);
  ASSERT_FALSE(f.session->start(straight()));
  CycleInput in;
  in.measurement = Measurement{Pose2D{}, Command{}};
  in.perception_fresh = false;
  for (int i = 0; i < 10; ++i) {
    in.now = i * 0.05;
    const auto r = f.session->step(in);
    EXPECT_EQ(r.state, FollowState::RUNNING);
    EXPECT_EQ(r.command.v, 0.0);
  }
  EXPECT_EQ(f.controller->calls, 0);  // not a controller failure, and it is not asked
  in.perception_fresh = true;
  in.now = 0.5;
  EXPECT_GT(f.session->step(in).command.v, 0.0);
}

TEST(FollowPathSession, StalePerceptionIsIgnoredWhenNotRequired) {
  Fixture f;  // require_perception = false
  ASSERT_FALSE(f.session->start(straight()));
  CycleInput in;
  in.measurement = Measurement{Pose2D{}, Command{}};
  in.perception_fresh = false;
  EXPECT_GT(f.session->step(in).command.v, 0.0);
}

TEST(FollowPathSession, ObstaclesReachTheController) {
  Fixture f;
  ASSERT_FALSE(f.session->start(straight()));
  CycleInput in;
  in.measurement = Measurement{Pose2D{}, Command{}};
  in.obstacles = {Point2D{1.0, 0.0}, Point2D{1.0, 0.1}};
  f.session->step(in);
  EXPECT_EQ(f.controller->last_obstacles, 2u);
}

// --- closed loop: the real controllers inside the session, a simulated unicycle ---------------

struct Robot {
  Pose2D pose;
  Command velocity;
  void advance(const Command &c, double dt) {
    velocity = c;
    pose.x += c.v * std::cos(pose.yaw) * dt;
    pose.y += c.v * std::sin(pose.yaw) * dt;
    pose.yaw = normalize_angle(pose.yaw + c.w * dt);
  }
};

CycleResult drive(FollowPathSession &session, Robot &robot, double seconds, double *time_used = nullptr) {
  CycleResult r;
  double t = 0.0;
  while (t < seconds) {
    CycleInput in;
    in.measurement = Measurement{robot.pose, robot.velocity};
    in.now = t;
    r = session.step(in);
    robot.advance(r.command, 0.05);
    t += 0.05;
    if (r.state != FollowState::RUNNING) {
      break;
    }
  }
  if (time_used) {
    *time_used = t;
  }
  return r;
}

Path curved() {
  Path p;
  for (int i = 0; i <= 30; ++i) {
    const double x = 0.1 * i;
    p.push_back(Pose2D{x, 0.5 * std::sin(x), 0.0});
  }
  // The goal heading is the direction of arrival. A goal yaw far from it (for example +90 deg)
  // is a known weak spot of the MPC: it can stop about 0.5 m short of the goal.
  p.back().yaw = std::atan2(0.5 * std::cos(3.0), 1.0);
  return p;
}

TEST(FollowPathSessionClosedLoop, PurePursuitReachesTheGoal) {
  FollowPathSession session(std::make_unique<PurePursuitController>());
  ASSERT_FALSE(session.start(curved()));
  Robot robot;
  const auto r = drive(session, robot, 40.0);
  EXPECT_EQ(r.state, FollowState::SUCCEEDED);
}

TEST(FollowPathSessionClosedLoop, MpcReachesTheGoal) {
  SessionParams params;
  params.require_perception = true;
  FollowPathSession session(std::make_unique<MpcController>(), CommandLimits{}, GoalTolerance{},
                            ProgressParams{}, params);
  ASSERT_FALSE(session.start(curved()));
  Robot robot;
  const auto r = drive(session, robot, 40.0);
  EXPECT_EQ(r.state, FollowState::SUCCEEDED) << to_string(r.error);
  EXPECT_NEAR(robot.pose.x, curved().back().x, 0.25);
}

TEST(PpoRecovery, TurnsOppositePolicyThenResumes) {
  PpoRecovery r;
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(r.step({}, {}, {0.2, 0.5}, 2.0, {}, 0.04, i * 0.1, 0.0).state,
              PpoRecovery::State::NORMAL);
  }
  EXPECT_EQ(r.step({}, {}, {0.2, 0.5}, 2.0, {}, 0.04, 2.0, 0.0).state, PpoRecovery::State::STOP);
  const auto turn = r.step({}, {}, {0.2, 0.5}, 2.0, {}, 0.04, 2.1, 0.0);
  EXPECT_EQ(turn.state, PpoRecovery::State::TURN);
  EXPECT_EQ(turn.command.v, 0.0);
  EXPECT_LT(turn.command.w, 0.0);
  EXPECT_EQ(r.step({0, 0, -kPi / 3.0 - 0.01}, {}, {}, 2.0, {}, 0.04, 4.5, 0.0).state, PpoRecovery::State::TURN);
  EXPECT_TRUE(r.active());
  EXPECT_EQ(r.step({0, 0, 2.0 + kPi / 18.0 + 0.01}, {}, {}, 2.0, {}, 0.04, 10.0, 0.0).state, PpoRecovery::State::TURN);
  EXPECT_EQ(r.step({0, 0, 2.0 + kPi / 18.0 - 0.01}, {}, {}, 2.0, {}, 0.04, 10.1, 0.0).state, PpoRecovery::State::STOP);
  EXPECT_FALSE(r.active());
  EXPECT_EQ(r.step({0, 0, 2.0 + kPi / 18.0 - 0.01}, {}, {}, 2.0, {}, 0.04, 10.2, 0.0).state, PpoRecovery::State::NORMAL);
}

TEST(PpoRecovery, BlockedFootprintStopsAndTimesOut) {
  PpoRecovery r;
  for (int i = 0; i <= 20; ++i) r.step({}, {}, {0, 0.5}, 2.0, {}, 0.04, i * 0.1, 0.0);
  ASSERT_TRUE(r.active());
  const auto stop = r.step({}, {}, {}, 2.0, {{0.30, 0}}, 0.04, 2.1, 0.0);
  EXPECT_EQ(stop.state, PpoRecovery::State::STOP);
  EXPECT_EQ(stop.command.v, 0.0);
  EXPECT_EQ(stop.command.w, 0.0);
  EXPECT_EQ(r.step({}, {}, {}, 2.0, {}, 0.04, 17.0, 0.0).state, PpoRecovery::State::FAILED);
}

TEST(PpoRecovery, MovingRobotDoesNotTriggerAndResetClearsAttempts) {
  PpoRecovery r;
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(r.step({i * 0.01, 0, 0}, {0.1, 0}, {0.2, 0.5}, 2.0, {}, 0.04, i * 0.1, i * 0.01).state,
              PpoRecovery::State::NORMAL);
  }
  for (int i = 0; i <= 21; ++i) r.step({0.99, 0, 0}, {}, {0, 0.5}, 2.0, {}, 0.04, 10.0 + i * 0.1, 0.99);
  ASSERT_TRUE(r.active());
  EXPECT_EQ(r.attempts(), 1);
  r.reset();
  EXPECT_FALSE(r.active());
  EXPECT_EQ(r.attempts(), 0);
}

TEST(PpoRecovery, HeadingLimitPreservesAngularTarget) {
  EXPECT_DOUBLE_EQ(PpoRecovery::limit_heading({0.4, -0.5}, 0.0).v, 0.4);
  EXPECT_NEAR(PpoRecovery::limit_heading({0.4, -0.5}, kPi / 9.0).v, 0.2, 1e-9);
  EXPECT_NEAR(PpoRecovery::limit_heading({0.4, -0.5}, 25.0 * kPi / 180.0).v, 0.08, 1e-9);
  const auto turn = PpoRecovery::limit_heading({0.4, -0.5}, -kPi / 3.0);
  EXPECT_DOUBLE_EQ(turn.v, 0.0);
  EXPECT_DOUBLE_EQ(turn.w, -0.5);
}

TEST(PpoRecovery, SmallHeadingErrorAndNoProgressTriggerShortestTurn) {
  PpoRecovery r;
  for (int i = 0; i <= 20; ++i) {
    r.step({}, {0.03, 0.06}, {0.2, 0.5}, 0.4, {}, 0.04, i * 0.1, 0.0);
  }
  ASSERT_TRUE(r.active());
  const auto turn = r.step({}, {}, {}, 0.4, {}, 0.04, 2.1, 0.0);
  EXPECT_EQ(turn.state, PpoRecovery::State::TURN);
  EXPECT_GT(turn.command.w, 0.0);
  EXPECT_EQ(r.step({0, 0, 0.3}, {}, {}, 0.4, {}, 0.04, 3.0, 0.0).state,
            PpoRecovery::State::STOP);
  EXPECT_FALSE(r.active());
}

TEST(PpoRecovery, BudgetRenewsOnlyAfterForwardDisplacement) {
  PpoRecovery r;
  for (int i = 0; i <= 20; ++i) r.step({}, {}, {0, 0.5}, 2.0, {}, 0.04, i * 0.1, 0.0);
  ASSERT_TRUE(r.active());
  r.step({0, 0, 2.0}, {}, {}, 2.0, {}, 0.04, 10.0, 0.0);
  ASSERT_FALSE(r.active());
  EXPECT_EQ(r.attempts(), 1);
  r.step({0, 0, 2.0}, {}, {}, 2.0, {}, 0.04, 10.1, 0.4);
  EXPECT_EQ(r.attempts(), 1);  // projection alone is not enough
  r.step({0.31, 0, 2.0}, {}, {}, 2.0, {}, 0.04, 10.2, 0.4);
  EXPECT_EQ(r.attempts(), 0);
}

TEST(PpoRecovery, NormalCornerPreservesPolicyTarget) {
  PpoRecovery r;
  const Command policy{0.4, 0.5};
  for (int i = 0; i < 40; ++i) {
    EXPECT_EQ(r.step({i * 0.01, 0, 0}, {}, policy, 1.0, {}, 0.04,
                     i * 0.1, i * 0.01).state, PpoRecovery::State::NORMAL);
    EXPECT_FALSE(r.resuming());
    const auto target = r.policy_target(policy, 1.0);
    EXPECT_DOUBLE_EQ(target.v, policy.v);
    EXPECT_DOUBLE_EQ(target.w, policy.w);
  }
}

TEST(PpoRecovery, HeadingLimitOnlyDuringResume) {
  PpoRecovery r;
  const Command policy{0.4, 0.5};
  for (int i = 0; i <= 20; ++i) r.step({}, {}, policy, 2.0, {}, 0.04, i * 0.1, 0.0);
  ASSERT_TRUE(r.active());
  EXPECT_EQ(r.step({0, 0, 2.0}, {}, policy, 2.0, {}, 0.04, 10.0, 0.0).state,
            PpoRecovery::State::STOP);
  ASSERT_TRUE(r.resuming());
  EXPECT_DOUBLE_EQ(r.policy_target(policy, 1.0).v, 0.0);
  EXPECT_DOUBLE_EQ(r.policy_target(policy, 1.0).w, policy.w);
  r.step({0, 0, 2.0}, {}, policy, 2.0, {}, 0.04, 10.1, 0.4);
  EXPECT_TRUE(r.resuming());  // projection alone is insufficient
  r.step({0.2, 0, 2.0}, {}, policy, 2.0, {}, 0.04, 10.2, 0.4);
  EXPECT_TRUE(r.resuming());
  r.step({0.31, 0, 2.0}, {}, policy, 2.0, {}, 0.04, 10.3, 0.4);
  EXPECT_FALSE(r.resuming());
  EXPECT_DOUBLE_EQ(r.policy_target(policy, 1.0).v, policy.v);
  r.reset();
  EXPECT_FALSE(r.resuming());
}

}  // namespace
