#pragma once

#include <string>

namespace capstone_bringup {

// Freshness of one input required before the mission may start.
struct InputFreshness {
  bool present{false};
  double age_s{0.0};
};

struct ReadinessInputs {
  bool clock_advancing{false};
  InputFreshness odom;
  InputFreshness pose;
  InputFreshness obstacles;
  bool map_present{false};
  bool planning_action{false};
  bool control_action{false};
};

struct ReadinessResult {
  bool ready{false};
  std::string summary;
};

// Ready only when the clock advances, every required input is fresh and both actions exist.
ReadinessResult evaluate_readiness(const ReadinessInputs &inputs, double stale_s);

}  // namespace capstone_bringup
