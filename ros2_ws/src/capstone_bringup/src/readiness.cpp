#include "capstone_bringup/readiness.hpp"

#include <sstream>
#include <stdexcept>

namespace capstone_bringup {

namespace {

std::string describe(const char *name, const InputFreshness &input, double stale_s) {
  std::ostringstream out;
  out << name << "=";
  if (!input.present) {
    out << "missing";
  } else if (input.age_s > stale_s) {
    out << "stale(" << input.age_s << "s)";
  } else {
    out << "ok";
  }
  return out.str();
}

}  // namespace

ReadinessResult evaluate_readiness(const ReadinessInputs &inputs, double stale_s) {
  if (!(stale_s > 0.0)) {
    throw std::invalid_argument("evaluate_readiness: stale_s must be positive");
  }
  std::ostringstream summary;
  summary << "clock=" << (inputs.clock_advancing ? "advancing" : "frozen") << " "
          << describe("odom", inputs.odom, stale_s) << " "
          << describe("pose", inputs.pose, stale_s) << " "
          << describe("obstacles", inputs.obstacles, stale_s)
          << " map=" << (inputs.map_present ? "present" : "missing")
          << " actions=" << (inputs.planning_action ? "planning" : "-") << "/"
          << (inputs.control_action ? "control" : "-");

  const bool ready = inputs.clock_advancing && inputs.odom.present &&
                     inputs.odom.age_s <= stale_s && inputs.pose.present &&
                     inputs.pose.age_s <= stale_s && inputs.obstacles.present &&
                     inputs.obstacles.age_s <= stale_s && inputs.map_present &&
                     inputs.planning_action && inputs.control_action;
  return ReadinessResult{ready, summary.str()};
}

}  // namespace capstone_bringup
