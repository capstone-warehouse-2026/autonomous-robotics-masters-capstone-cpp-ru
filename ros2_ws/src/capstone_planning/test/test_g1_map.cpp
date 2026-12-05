// Method A and the shared hard mask on the real G1 map of the train_0 trial run
// (ml/localization/g3_train0_map, see its .md). No ROS context: the map is read from the PGM/YAML
// pair the same way map_server does (trinary mode, negate 0), so the test checks the G1 -> G3
// contract on real bytes, not only on synthetic grids.

#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "capstone_planning/cost_map.hpp"
#include "capstone_planning/grid_search.hpp"
#include "capstone_planning/planner.hpp"

namespace {

using namespace capstone_planning;

const std::string kMapDir = std::string(CAPSTONE_PLANNING_SOURCE_DIR) + "/../../../ml/localization/g3_train0_map";

// map_server trinary: occ = (255 - p) / 255; occ > occupied_thresh -> 100, occ < free_thresh -> 0,
// else -1. PGM rows go top to bottom, OccupancyGrid rows bottom to top.
bool load_train0_map(Grid &grid) {
  std::ifstream pgm(kMapDir + "/train_0-map.pgm", std::ios::binary);
  if (!pgm) return false;
  std::string magic;
  int width = 0, height = 0, maxval = 0;
  pgm >> magic >> width >> height >> maxval;
  pgm.get();
  if (magic != "P5" || maxval != 255) return false;
  std::vector<unsigned char> pixels(static_cast<std::size_t>(width) * height);
  pgm.read(reinterpret_cast<char *>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
  if (!pgm) return false;

  grid.width = width;
  grid.height = height;
  grid.resolution = 0.05;              // train_0-map.yaml
  grid.origin = {-2.099, -9.790, 0.0};  // train_0-map.yaml
  grid.data.assign(pixels.size(), kUnknown);
  for (int row = 0; row < height; ++row) {
    for (int x = 0; x < width; ++x) {
      const double occ = (255.0 - pixels[static_cast<std::size_t>(row) * width + x]) / 255.0;
      const int y = height - 1 - row;
      grid.data[grid.index(x, y)] = occ > 0.65 ? kOccupied : (occ < 0.196 ? kFree : kUnknown);
    }
  }
  return grid.valid();
}

class G1Map : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!load_train0_map(grid_)) GTEST_SKIP() << "G1 map not found in " << kMapDir;
  }
  Grid grid_;
};

TEST_F(G1Map, MatchesTheRecordedContract) {
  // Recorded ml/localization/g3_train0_map/train_0-map.pgm: 249 x 396, 40 543 free, 907 occupied, 57 154 unknown.
  EXPECT_EQ(grid_.width, 249);
  EXPECT_EQ(grid_.height, 396);
  std::size_t free = 0, occupied = 0, unknown = 0;
  for (const auto v : grid_.data) {
    free += is_free_value(v);
    occupied += is_occupied_value(v);
    unknown += is_unknown_value(v);
  }
  EXPECT_EQ(free, 40543u);
  EXPECT_EQ(occupied, 907u);
  EXPECT_EQ(unknown, 57154u);
  // The smoke points of the .md land in the documented cells (map frame, y up).
  EXPECT_EQ(grid_.cell_at({-0.024, -0.015}), (Cell{41, 195}));
  EXPECT_EQ(grid_.cell_at({0.376, 0.335}), (Cell{49, 202}));
  EXPECT_EQ(grid_.at(66, 196), kUnknown);
}

TEST_F(G1Map, SmokeGoalIsPlannedAndMatchesDijkstra) {
  const CostMap map(grid_, CostParams{});
  const Pose2D start{-0.024, -0.015, 0.0};
  const Pose2D goal{0.376, 0.335, 0.0};
  const auto path = plan_path(map, start, goal);
  ASSERT_EQ(path.status, PlanStatus::kSuccess) << to_string(path.status);
  EXPECT_GT(path.poses.size(), 2u);
  EXPECT_FALSE(path_blocked(map, path.poses));
  EXPECT_GE(path.min_clearance, CostParams{}.inflation_radius() - 1e-9);

  SearchOptions dijkstra;
  dijkstra.use_heuristic = false;
  const auto reference = plan_path(map, start, goal, dijkstra);
  ASSERT_EQ(reference.status, PlanStatus::kSuccess);
  EXPECT_NEAR(path.cost, reference.cost, 1e-9);
  EXPECT_LE(path.expanded, reference.expanded);
}

TEST_F(G1Map, UnknownGoalIsRejected) {
  // Unknown cells are obstacles (INTERFACES.md): an explicit failure, never an empty success.
  const CostMap map(grid_, CostParams{});
  const auto path = plan_path(map, {-0.024, -0.015, 0.0}, {1.226, 0.035, 0.0});
  EXPECT_EQ(path.status, PlanStatus::kGoalBlocked) << to_string(path.status);
  EXPECT_TRUE(path.poses.empty());
}

TEST_F(G1Map, AStarMatchesDijkstraAcrossTheMap) {
  // Every traversable cell on a coarse lattice as a goal from the smoke start: the same status and
  // cost for A* and Dijkstra on the real map, and the octile heuristic never overestimates.
  const CostMap map(grid_, CostParams{});
  const Cell start = grid_.cell_at({-0.024, -0.015});
  ASSERT_TRUE(map.traversable(start));
  int reached = 0, unreachable = 0;
  for (int y = 5; y < grid_.height; y += 20) {
    for (int x = 5; x < grid_.width; x += 20) {
      const Cell goal{x, y};
      if (!map.traversable(goal)) continue;
      SearchOptions dijkstra;
      dijkstra.use_heuristic = false;
      const auto a = plan_on_grid(map, start, goal);
      const auto d = plan_on_grid(map, start, goal, dijkstra);
      ASSERT_EQ(a.status, d.status) << x << "," << y;
      if (d.status != PlanStatus::kSuccess) {
        ++unreachable;
        continue;
      }
      ++reached;
      EXPECT_NEAR(a.cost, d.cost, 1e-9) << x << "," << y;
      EXPECT_LE(octile_heuristic(map, start, goal), d.cost + 1e-12);
    }
  }
  EXPECT_GT(reached, 0);
  RecordProperty("reached", reached);
  RecordProperty("unreachable", unreachable);
}

}  // namespace
