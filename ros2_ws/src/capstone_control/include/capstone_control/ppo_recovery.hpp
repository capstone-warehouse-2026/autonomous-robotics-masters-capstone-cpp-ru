#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "capstone_control/geometry.hpp"

namespace capstone_control {

// A bounded, rotate-only recovery for a stalled learned controller. The caller must
// still require fresh inputs, valid PPO inference and route commands through safety.
class PpoRecovery {
 public:
  enum class State { NORMAL, TURN, STOP, FAILED };
  struct Result {
    State state{State::NORMAL};
    Command command{};
  };

  void reset() { *this = PpoRecovery{}; }
  bool active() const { return active_; }
  int attempts() const { return attempts_; }
  bool resuming() const { return resuming_; }

  Command policy_target(Command policy, double error) const {
    return resuming_ ? limit_heading(policy, error) : policy;
  }

  // Scale the target, not the published command: the common limiter still
  // enforces acceleration/deceleration. The angular target is unchanged.
  static Command limit_heading(Command policy, double error) {
    const double degrees = std::abs(normalize_angle(error)) * 180.0 / kPi;
    if (!std::isfinite(degrees)) return {};
    double scale = 1.0;
    if (degrees >= 30.0) scale = 0.0;
    else if (degrees > 25.0) scale = 0.2 * (30.0 - degrees) / 5.0;
    else if (degrees > 20.0) scale = 0.5 - 0.3 * (degrees - 20.0) / 5.0;
    else if (degrees > 10.0) scale = 1.0 - 0.5 * (degrees - 10.0) / 10.0;
    policy.v *= scale;
    return policy;
  }

  Result step(const Pose2D &pose, const Command &measured, const Command &policy,
              double target_yaw, const std::vector<Point2D> &obstacles,
              double cell_padding, double now, double path_progress) {
    constexpr double aligned = kPi / 18.0;
    if (!active_) {
      const double error = normalize_angle(target_yaw - pose.yaw);
      // Restrict heading only after a successful recovery, not at normal corners.
      if (resuming_ && distance(resume_pose_, pose) >= 0.30 &&
          path_progress - resume_progress_ >= 0.30) {
        resuming_ = false;
      }
      // Renew the budget only after both physical displacement and forward
      // path progress since the last recovery episode, never just rotation.
      if (attempts_ > 0 && distance(attempt_pose_, pose) >= 0.30 &&
          path_progress - attempt_progress_ >= 0.30) {
        attempts_ = 0;
      }
      if (std::abs(error) <= aligned) {
        anchor_.reset();
        last_policy_direction_ = 0.0;
        return {};
      }
      // Small oscillations or velocity estimates alone are not progress.
      if (!anchor_ || now < last_sample_ || now - last_sample_ > 0.35 ||
          (distance(*anchor_, pose) >= 0.02 && path_progress - anchor_progress_ >= 0.02) ||
          anchor_error_ - std::abs(error) >= 5.0 * kPi / 180.0) {
        anchor_ = pose;
        anchor_time_ = now;
        anchor_progress_ = path_progress;
        anchor_error_ = std::abs(error);
      }
      last_sample_ = now;
      if (std::abs(policy.w) > 0.05) last_policy_direction_ = std::copysign(1.0, policy.w);
      if (now - anchor_time_ < 2.0) return {};
      if (attempts_ >= 2) return {State::FAILED, {}};
      if (attempts_ == 0) {
        attempt_pose_ = pose;
        attempt_progress_ = path_progress;
      }
      ++attempts_;
      target_ = target_yaw;
      // A modest misalignment needs only the shortest corrective rotation,
      // not an almost complete revolution. Retain the proven alternative
      // turn for large heading errors.
      direction_ = std::abs(error) >= 0.65 && last_policy_direction_ != 0.0
          ? -last_policy_direction_ : std::copysign(1.0, error);
      started_ = now;
      resuming_ = false;
      active_ = true;
      return {State::STOP, {}};  // stop translation before starting the rotation
    }

    if (now < started_ || now - started_ >= 15.0) {
      active_ = false;
      return {State::FAILED, {}};
    }
    if (std::abs(normalize_angle(target_ - pose.yaw)) <= aligned) {
      active_ = false;
      resuming_ = true;
      resume_pose_ = pose;
      resume_progress_ = path_progress;
      anchor_.reset();
      last_policy_direction_ = 0.0;
      return {State::STOP, {}};
    }
    // The TIAGo bumper is circular: left and right turns sweep the same disk.
    // Do not rotate if the occupied-cell geometry intersects that disk.
    // Unknown space and the raw scan remain the responsibility of Safety Monitor.
    if (!std::isfinite(cell_padding) || cell_padding < 0.0 ||
        std::abs(measured.v) >= 0.02) return {State::STOP, {}};
    for (const auto &p : obstacles) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
          std::hypot(p.x, p.y) <= 0.272 + cell_padding) return {State::STOP, {}};
    }
    return {State::TURN, {0.0, direction_ * 0.45}};
  }

 private:
  std::optional<Pose2D> anchor_;
  double anchor_time_{0.0};
  double anchor_progress_{0.0};
  double anchor_error_{0.0};
  Pose2D attempt_pose_{};
  double attempt_progress_{0.0};
  double last_sample_{0.0};
  double last_policy_direction_{0.0};
  double target_{0.0};
  double direction_{0.0};
  double started_{0.0};
  int attempts_{0};
  bool active_{false};
  bool resuming_{false};
  Pose2D resume_pose_{};
  double resume_progress_{0.0};
};

}  // namespace capstone_control
