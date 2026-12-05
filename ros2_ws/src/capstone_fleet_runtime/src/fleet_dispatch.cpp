#include "capstone_fleet_runtime/fleet_dispatch.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace capstone_fleet_runtime {
std::vector<capstone_mission::Observation> fleet_observations(
    const std::vector<const capstone_mission::Job *> &jobs, const CostMatrix &pickup,
    const std::vector<int> &delivery, const std::vector<std::pair<double, double>> &positions,
    double now) {
  if (jobs.size() > 4 || pickup.empty() || pickup.size() > 3 ||
      delivery.size() != jobs.size() || positions.size() != pickup.size() ||
      !std::isfinite(now) || now < 0) throw std::invalid_argument("unsupported fleet observation dimensions/time");
  for (const auto &row : pickup)
    if (row.size() != jobs.size()) throw std::invalid_argument("ragged pickup matrix");
  std::vector<capstone_mission::Observation> result(pickup.size());
  for (std::size_t r = 0; r < pickup.size(); ++r) {
    auto &x = result[r];
    for (std::size_t j = 0; j < jobs.size(); ++j) {
      if (!jobs[j] || jobs[j]->release_time > now || delivery[j] < 0)
        throw std::invalid_argument("future/null/unreachable candidate");
      const auto &job = *jobs[j];
      const double approach = std::max(0, pickup[r][j]) * 8.0, trip = delivery[j] * 8.0;
      double other = 0;
      bool found = false;
      for (std::size_t k = 0; k < pickup.size(); ++k) {
        if (k == r || pickup[k][j] < 0) continue;
        if (!found || pickup[k][j] * 8.0 < other) other = pickup[k][j] * 8.0;
        found = true;
      }
      x[j * 7] = approach / 120.0;
      x[j * 7 + 1] = trip / 120.0;
      x[j * 7 + 2] = (job.due_time - now - approach - trip -
                       job.pickup_service - job.dropoff_service) / 300.0;
      x[j * 7 + 3] = (now - job.release_time) / 300.0;
      x[j * 7 + 4] = other / 120.0;
      x[j * 7 + 5] = pickup[r][j] >= 0 ? 1.0F : 0.0F;
      x[j * 7 + 6] = 1;
    }
    x[28] = positions[r].first / 20.0;
    x[29] = positions[r].second / 20.0;
    x[30] = pickup.size() / 3.0;
    x[31] = now / 300.0;
    for (float value : x)
      if (!std::isfinite(value)) throw std::invalid_argument("nonfinite fleet observation");
  }
  return result;
}

CostMatrix fleet_q_costs(const CostMatrix &mask, const std::vector<std::array<float, 5>> &q) {
  if (mask.empty() || mask.size() > 3 || q.size() != mask.size() || mask.front().size() > 4)
    throw std::invalid_argument("unsupported fleet Q dimensions");
  double maximum = -1e100;
  for (std::size_t r = 0; r < mask.size(); ++r) {
    if (mask[r].size() != mask.front().size()) throw std::invalid_argument("ragged Q mask");
    for (float value : q[r])
      if (!std::isfinite(value)) throw std::invalid_argument("nonfinite fleet Q");
    for (std::size_t j = 0; j < mask[r].size(); ++j)
      if (mask[r][j] >= 0) maximum = std::max(maximum, double(q[r][j]) - q[r][4]);
  }
  auto costs = mask;
  for (std::size_t r = 0; r < mask.size(); ++r) {
    for (std::size_t j = 0; j < mask[r].size(); ++j) {
      if (mask[r][j] < 0) { costs[r][j] = -1; continue; }
      const double scaled = (maximum - (double(q[r][j]) - q[r][4])) * 1000.0;
      if (!std::isfinite(scaled) || scaled < 0 || scaled > 100000000)
        throw std::runtime_error("fleet Q cost out of range");
      costs[r][j] = static_cast<int>(std::llround(scaled));
    }
  }
  return costs;
}

FleetDecision dispatch_fleet(const CostMatrix &pickup,
    const std::vector<capstone_mission::Observation> &observations,
    const capstone_mission::DqnModel *model, bool learned, const std::string &model_error) {
  FleetDecision result;
  result.costs = pickup;
  result.reason = "hungarian";
  if (learned) {
    try {
      if (!model) throw std::runtime_error(model_error.empty() ? "model unavailable" : model_error);
      if (observations.size() != pickup.size()) throw std::invalid_argument("missing fleet observations");
      result.observations = observations;
      for (const auto &x : observations) result.q_values.push_back(model->predict(x));
      result.costs = fleet_q_costs(pickup, result.q_values);
      result.reason = "dqn";
    } catch (const std::exception &error) {
      result.fallback = true;
      result.reason = error.what();
      result.costs = pickup;
      result.q_values.clear();
    }
  }
  result.assignment = capstone_fleet::minimum_cost_assignment(result.costs);
  return result;
}
}  // namespace capstone_fleet_runtime
