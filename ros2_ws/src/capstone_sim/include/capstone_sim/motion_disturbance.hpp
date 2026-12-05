#pragma once

#include <cmath>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

#include "capstone_sim/diff_drive_kinematics.hpp"

namespace capstone_sim {

// S4 motion disturbance (README, scenario family S4): wheel slip / motion-model deviation inside the
// simulator only. During [start_s, end_s) of simulation time each wheel turns `ratio` times the
// commanded speed, while its encoder reports the commanded rotation. The body therefore moves
// `ratio` times what the drive model and the wheel odometry expect: ratio < 1 is slip, ratio > 1 an
// effective wheel radius larger than the model. The algorithms see only the consequences
// (wrong odometry, wrong response to /cmd_vel), never the parameters.
struct MotionDisturbance {
  double start_s = 0.0;
  double end_s = 0.0;
  double left_ratio = 1.0;
  double right_ratio = 1.0;

  bool active(double sim_time_s) const { return sim_time_s >= start_s && sim_time_s < end_s; }

  // Wheel speeds actually applied to the motors, clamped to the motor limit.
  WheelSpeeds actuate(const WheelSpeeds &commanded, double sim_time_s, double max_wheel_speed) const {
    if (!active(sim_time_s)) return commanded;
    return limit_wheel_speeds({commanded.left * left_ratio, commanded.right * right_ratio}, max_wheel_speed);
  }

  // Encoder increment (rad) reported to wheel odometry for a measured wheel increment.
  double reported_left(double measured, double sim_time_s) const {
    return active(sim_time_s) ? measured / left_ratio : measured;
  }
  double reported_right(double measured, double sim_time_s) const {
    return active(sim_time_s) ? measured / right_ratio : measured;
  }
};

// Parses "start_s end_s left_ratio right_ratio" (environment variable CAPSTONE_S4_MOTION).
// An empty or missing value means no disturbance. Ratios are limited to [0.5, 1.5].
inline std::optional<MotionDisturbance> parse_motion_disturbance(const char *text) {
  if (text == nullptr || *text == '\0') return std::nullopt;
  std::istringstream stream(text);
  MotionDisturbance d;
  std::string extra;
  if (!(stream >> d.start_s >> d.end_s >> d.left_ratio >> d.right_ratio) || (stream >> extra)) {
    throw std::invalid_argument("CAPSTONE_S4_MOTION: expected 'start_s end_s left_ratio right_ratio'");
  }
  for (double v : {d.start_s, d.end_s, d.left_ratio, d.right_ratio}) {
    if (!std::isfinite(v)) throw std::invalid_argument("CAPSTONE_S4_MOTION: values must be finite");
  }
  if (d.start_s < 0.0 || d.end_s <= d.start_s) {
    throw std::invalid_argument("CAPSTONE_S4_MOTION: need 0 <= start_s < end_s");
  }
  for (double r : {d.left_ratio, d.right_ratio}) {
    if (r < 0.5 || r > 1.5) throw std::invalid_argument("CAPSTONE_S4_MOTION: ratios must lie in [0.5, 1.5]");
  }
  return d;
}

}  // namespace capstone_sim
