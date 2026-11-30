#pragma once

#include "capstone_fleet/planner.hpp"
#include "capstone_mission/dispatch.hpp"

namespace capstone_fleet_runtime {
// Shared network, one observation per idle robot. Matching enforces joint masks.
constexpr const char *kFleetFeatures = "g5-fleet-v1";
using CostMatrix = std::vector<std::vector<int>>;
struct FleetDecision {
  capstone_fleet::AssignmentResult assignment;
  CostMatrix costs;
  std::vector<capstone_mission::Observation> observations;
  std::vector<std::array<float, 5>> q_values;
  bool fallback{false};
  std::string reason;
};
std::vector<capstone_mission::Observation> fleet_observations(
    const std::vector<const capstone_mission::Job *> &jobs, const CostMatrix &pickup,
    const std::vector<int> &delivery, const std::vector<std::pair<double, double>> &positions,
    double now);
CostMatrix fleet_q_costs(const CostMatrix &mask, const std::vector<std::array<float, 5>> &q);
FleetDecision dispatch_fleet(const CostMatrix &pickup,
    const std::vector<capstone_mission::Observation> &observations,
    const capstone_mission::DqnModel *model, bool learned, const std::string &model_error = "");
}  // namespace capstone_fleet_runtime
