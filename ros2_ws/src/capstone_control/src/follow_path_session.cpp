#include "capstone_control/follow_path_session.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace capstone_control {

const char *to_string(FollowError error) {
  switch (error) {
    case FollowError::NONE: return "NONE";
    case FollowError::INVALID_PATH: return "INVALID_PATH";
    case FollowError::TF_ERROR: return "TF_ERROR";
    case FollowError::NO_VALID_CONTROL: return "NO_VALID_CONTROL";
    case FollowError::FAILED_TO_MAKE_PROGRESS: return "FAILED_TO_MAKE_PROGRESS";
  }
  return "UNKNOWN";
}

FollowPathSession::FollowPathSession(std::unique_ptr<Controller> controller, CommandLimits limits,
                                     GoalTolerance tolerance, ProgressParams progress,
                                     SessionParams params)
    : controller_(std::move(controller)),
      limiter_(limits),
      goal_checker_(tolerance),
      progress_(progress),
      params_(params) {
  if (!controller_) {
    throw std::invalid_argument("FollowPathSession: controller is null");
  }
}

std::optional<std::string> FollowPathSession::start(Path path) {
  if (auto error = validate_path(path, params_.max_path_gap)) {
    return error;
  }
  tracker_ = PathTracker(std::move(path), params_.search_window);
  controller_->reset();
  active_ = true;
  failures_ = 0;
  stale_since_.reset();
  progress_needs_reset_ = true;
  last_speed_ = 0.0;
  return std::nullopt;  // previous_ is kept: a replaced task does not stop the robot
}

void FollowPathSession::cancel() {
  active_ = false;
  previous_ = Command{};
}

CycleResult FollowPathSession::running(const CycleInput &, Command command) const {
  CycleResult out;
  out.state = FollowState::RUNNING;
  out.command = command;
  out.distance_to_goal = tracker_.remaining_length();
  out.speed = last_speed_;
  return out;
}

CycleResult FollowPathSession::finish(FollowState state, FollowError error) {
  active_ = false;
  previous_ = Command{};
  CycleResult out;
  out.state = state;
  out.error = error;
  out.distance_to_goal = tracker_.remaining_length();
  out.speed = last_speed_;
  return out;  // the command stays zero
}

CycleResult FollowPathSession::step(const CycleInput &input) {
  if (!active_) {
    throw std::logic_error("FollowPathSession::step without a running task");
  }

  // 1. No fresh odometry/TF: stop and wait; give up after tf_error_timeout.
  const bool fresh = input.measurement && is_finite(input.measurement->pose) &&
                     is_finite(input.measurement->velocity);
  if (!fresh) {
    if (!stale_since_) {
      stale_since_ = input.now;
    }
    previous_ = Command{};
    if (input.now - *stale_since_ >= params_.tf_error_timeout) {
      return finish(FollowState::FAILED, FollowError::TF_ERROR);
    }
    return running(input, Command{});
  }
  if (stale_since_) {
    stale_since_.reset();
    progress_needs_reset_ = true;  // the pause is not time spent without progress
  }

  const Measurement &m = *input.measurement;
  tracker_.update(m.pose);
  last_speed_ = std::fabs(m.velocity.v);

  // 2. Success.
  if (goal_checker_.reached(m.pose, tracker_.goal(), m.velocity)) {
    return finish(FollowState::SUCCEEDED, FollowError::NONE);
  }

  // 3. Stuck robot.
  if (progress_needs_reset_) {
    progress_.reset(m.pose, input.now);
    progress_needs_reset_ = false;
  } else if (!progress_.check(m.pose, input.now)) {
    return finish(FollowState::FAILED, FollowError::FAILED_TO_MAKE_PROGRESS);
  }

  // 4. A controller that uses obstacles must not drive on an old map: stop and wait. This is
  //    not a controller failure; a robot that stays put ends with FAILED_TO_MAKE_PROGRESS.
  if (params_.require_perception && !input.perception_fresh) {
    previous_ = Command{};
    return running(input, Command{});
  }

  // 5. The controller.
  ControlInput in;
  in.pose = m.pose;
  in.velocity = m.velocity;
  in.path = &tracker_;
  in.dt = input.dt;
  in.obstacles = input.obstacles;
  const std::optional<Command> desired = controller_->compute(in);
  if (!desired || !is_finite(*desired)) {
    previous_ = Command{};
    if (++failures_ >= params_.max_controller_failures) {
      return finish(FollowState::FAILED, FollowError::NO_VALID_CONTROL);
    }
    return running(input, Command{});
  }
  failures_ = 0;
  previous_ = limiter_.limit(*desired, previous_, input.dt);
  return running(input, previous_);
}

}  // namespace capstone_control
