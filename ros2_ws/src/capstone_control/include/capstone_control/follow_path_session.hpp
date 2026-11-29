#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "capstone_control/checkers.hpp"
#include "capstone_control/command_limiter.hpp"
#include "capstone_control/controller.hpp"
#include "capstone_control/path_tracker.hpp"

namespace capstone_control {

/// Failure reasons of FollowPath (docs/adr/0004). The node maps them to nav2_msgs error codes.
enum class FollowError { NONE, INVALID_PATH, TF_ERROR, NO_VALID_CONTROL, FAILED_TO_MAKE_PROGRESS };

const char *to_string(FollowError error);

enum class FollowState { RUNNING, SUCCEEDED, FAILED };

struct SessionParams {
  double max_path_gap{1.0};         // m between neighbouring path poses
  double search_window{1.5};        // m ahead of the projection that PathTracker searches
  double tf_error_timeout{2.0};     // s without fresh odometry/TF -> TF_ERROR
  int max_controller_failures{3};   // cycles in a row without a valid command -> NO_VALID_CONTROL
  bool require_perception{false};   // true for controllers that use obstacles (MPC)
};

/// Fresh robot state for one cycle. The node fills it only when odometry and TF are
/// younger than 300 ms; otherwise CycleInput::measurement stays empty.
struct Measurement {
  Pose2D pose;       // robot in the path frame (`map`)
  Command velocity;  // measured, from odometry
};

struct CycleInput {
  std::optional<Measurement> measurement;
  bool perception_fresh{true};      // /perception/obstacles is not older than 300 ms
  std::vector<Point2D> obstacles;   // base_link frame, see ControlInput
  double now{0.0};                  // simulation time, s
  double dt{0.05};                  // control period, s
};

struct CycleResult {
  FollowState state{FollowState::RUNNING};
  FollowError error{FollowError::NONE};  // set when state == FAILED
  Command command;                       // to publish; already limited, zero when nothing valid
  double distance_to_goal{0.0};          // remaining length of the path, m
  double speed{0.0};                     // measured |v|, m/s
};

/// One FollowPath task without ROS: path validation, tracker, controller, limiter, goal and
/// progress checks, and the failure counters of ADR 0004. The node only feeds it measurements
/// every cycle and publishes what it returns, so the whole behaviour is unit-tested.
class FollowPathSession {
 public:
  /// Throws std::invalid_argument for a null controller.
  FollowPathSession(std::unique_ptr<Controller> controller, CommandLimits limits = {},
                    GoalTolerance tolerance = {}, ProgressParams progress = {},
                    SessionParams params = {});

  /// Starts a task. Returns an error message if the path is invalid; the session is then
  /// unchanged (a running task keeps running). A running task is replaced without a stop:
  /// the rate limiter continues from the last command.
  std::optional<std::string> start(Path path);

  /// One control cycle of a running task. Throws std::logic_error if no task is running.
  CycleResult step(const CycleInput &input);

  /// Cancellation: the task ends, the last command is forgotten.
  void cancel();

  bool active() const { return active_; }
  const SessionParams &params() const { return params_; }

 private:
  CycleResult running(const CycleInput &input, Command command) const;
  CycleResult finish(FollowState state, FollowError error);

  std::unique_ptr<Controller> controller_;
  CommandLimiter limiter_;
  GoalChecker goal_checker_;
  ProgressChecker progress_;
  SessionParams params_;

  PathTracker tracker_;
  bool active_{false};
  Command previous_;                 // last command published
  int failures_{0};                  // controller failures in a row
  std::optional<double> stale_since_;  // time when measurements were lost
  bool progress_needs_reset_{true};
  double last_speed_{0.0};
};

}  // namespace capstone_control
