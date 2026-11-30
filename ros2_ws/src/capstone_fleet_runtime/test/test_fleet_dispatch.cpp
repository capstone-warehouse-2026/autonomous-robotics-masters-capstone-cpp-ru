#include <gtest/gtest.h>
#include <limits>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include "capstone_fleet_runtime/fleet_dispatch.hpp"

using namespace capstone_fleet_runtime;
namespace {
const std::string models = std::string(FLEET_RUNTIME_SOURCE_DIR) + "/models/";
TEST(FleetDispatch, PythonCppTrainedModelParityAndJointAssignments) {
  if (!std::filesystem::exists(models + "fleet_dqn.json"))
    GTEST_SKIP() << "Generate local weights with make fleet-dqn-train; weights are not committed";
  capstone_mission::DqnModel model(models + "fleet_dqn.json", kFleetFeatures);
  const auto root = YAML::LoadFile(models + "fleet_golden.json");
  for (const auto &item : root["cases"]) {
    std::vector<capstone_mission::Observation> x;
    for (const auto &row : item["observations"]) {
      const auto values = row.as<std::vector<float>>();
      ASSERT_EQ(values.size(), 32U);
      capstone_mission::Observation observation;
      std::copy(values.begin(), values.end(), observation.begin());
      x.push_back(observation);
    }
    auto result = dispatch_fleet(item["pickup"].as<CostMatrix>(), x, &model, true);
    ASSERT_FALSE(result.fallback);
    std::vector<int> actions(x.size(), 4);
    for (const auto &pair : result.assignment.assignments) actions[pair.robot] = pair.job;
    EXPECT_EQ(actions, item["actions"].as<std::vector<int>>());
    for (std::size_t r = 0; r < x.size(); ++r)
      for (std::size_t a = 0; a < 5; ++a)
        EXPECT_NEAR(result.q_values[r][a], item["q_values"][r][a].as<float>(), 0.0001);
  }
}
TEST(FleetDispatch, ExplicitFallbackAndOldSingleRobotModelCannotMasqueradeAsFleet) {
  auto result = dispatch_fleet({{0, 5}, {7, 0}}, {}, nullptr, true, "missing model");
  EXPECT_TRUE(result.fallback);
  EXPECT_EQ(result.reason, "missing model");
  EXPECT_EQ(result.assignment.total_cost, 0);
  EXPECT_EQ(result.assignment.assignments.size(), 2U);
  const auto path = std::filesystem::temp_directory_path() /
      ("fleet-schema-" + std::to_string(getpid()) + ".yaml");
  std::ofstream(path) << "schema_version: 1\ninput_size: 32\noutput_size: 5\nfeature_version: g5-dispatch-v1\n";
  EXPECT_THROW(capstone_mission::DqnModel(path.string(), kFleetFeatures), std::invalid_argument);
  std::filesystem::remove(path);
}
TEST(FleetDispatch, WaitAdvantageMasksAndNonfiniteValues) {
  const CostMatrix pickup{{0, -1}, {0, 0}, {-1, -1}};
  std::vector<std::array<float, 5>> q{{{2, 100, 0, 0, 1}}, {{3, 2, 0, 0, 0}}, {{0, 0, 0, 0, 4}}};
  auto costs = fleet_q_costs(pickup, q);
  auto result = capstone_fleet::minimum_cost_assignment(costs);
  ASSERT_EQ(result.assignments.size(), 2U);
  EXPECT_EQ(result.assignments[0].robot, 0U); EXPECT_EQ(result.assignments[0].job, 0U);
  EXPECT_EQ(result.assignments[1].robot, 1U); EXPECT_EQ(result.assignments[1].job, 1U);
  q[1][0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(fleet_q_costs(pickup, q), std::invalid_argument);
}
TEST(FleetDispatch, FeaturesUseOnlyReleasedJobsAndPreserveEligibility) {
  capstone_mission::Job job;
  job.release_time = 10; job.due_time = 100; job.pickup_service = job.dropoff_service = 1;
  auto x = fleet_observations({&job}, {{2}, {3}, {-1}}, {4}, {{1, 2}, {3, 4}, {5, 6}}, 20);
  EXPECT_NEAR(x[0][0], 16.0 / 120, 1e-7);
  EXPECT_NEAR(x[0][2], 30.0 / 300, 1e-7);
  EXPECT_NEAR(x[0][4], 24.0 / 120, 1e-7);
  EXPECT_EQ(x[2][5], 0);
  EXPECT_EQ(x[0][7], 0);
  EXPECT_THROW(fleet_observations({&job}, {{2}}, {4}, {{1, 2}}, 9), std::invalid_argument);
}
}  // namespace
