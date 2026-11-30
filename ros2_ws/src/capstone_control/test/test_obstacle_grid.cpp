#include <cmath>

#include <gtest/gtest.h>
#include "capstone_control/obstacle_grid.hpp"

namespace {

using capstone_control::kPi;
using capstone_control::ObstacleFilter;
using capstone_control::OccupancyGrid2D;
using capstone_control::Pose2D;
using capstone_control::occupied_cells_near;

OccupancyGrid2D make_grid(std::size_t width, std::size_t height, double resolution = 0.1) {
  OccupancyGrid2D g;
  g.width = width;
  g.height = height;
  g.resolution = resolution;
  g.data.assign(width * height, 0);
  return g;
}

TEST(ObstacleGrid, ValidityChecks) {
  EXPECT_FALSE(capstone_control::is_valid(OccupancyGrid2D{}));
  auto g = make_grid(10, 10);
  EXPECT_TRUE(capstone_control::is_valid(g));
  g.data.pop_back();
  EXPECT_FALSE(capstone_control::is_valid(g));
  g = make_grid(10, 10, 0.0);
  EXPECT_FALSE(capstone_control::is_valid(g));
  g = make_grid(10, 10);
  g.origin.x = std::nan("");
  EXPECT_FALSE(capstone_control::is_valid(g));
}

TEST(ObstacleGrid, CellCentreIsExpressedInTheRobotFrame) {
  auto g = make_grid(40, 40);
  g.data[10 * 40 + 15] = 100;  // cell (15, 10): centre (1.55, 1.05)
  const auto pts = occupied_cells_near(g, Pose2D{1.0, 1.0, kPi / 2});
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 0.05, 1e-9);   // 0.5 m to the robot's right and 0.05 ahead
  EXPECT_NEAR(pts[0].y, -0.55, 1e-9);
}

TEST(ObstacleGrid, RotatedOriginIsApplied) {
  auto g = make_grid(10, 10);
  g.origin = Pose2D{2.0, 0.0, kPi / 2};
  g.data[0] = 100;  // cell (0, 0): centre (0.05, 0.05) in the grid axes -> (1.95, 0.05) in the frame
  const auto pts = occupied_cells_near(g, Pose2D{1.95, 0.05, 0.0});
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 0.0, 1e-9);
  EXPECT_NEAR(pts[0].y, 0.0, 1e-9);
}

TEST(ObstacleGrid, FreeAndUnknownCellsAreIgnored) {
  auto g = make_grid(10, 10);
  g.data[5] = -1;
  g.data[6] = 0;
  g.data[7] = 49;
  g.data[8] = 50;
  EXPECT_EQ(occupied_cells_near(g, Pose2D{0.5, 0.5, 0.0}).size(), 1u);
}

TEST(ObstacleGrid, CellsBeyondTheRangeAreDropped) {
  auto g = make_grid(100, 100);
  g.data[5 * 100 + 5] = 100;    // 0.55 m from (0.5, 0.5)... close to the robot
  g.data[5 * 100 + 90] = 100;   // about 8.5 m away
  ObstacleFilter f;
  f.max_range = 2.0;
  const auto pts = occupied_cells_near(g, Pose2D{0.5, 0.5, 0.0}, f);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 0.05, 1e-9);
}

TEST(ObstacleGrid, KeepsTheNearestPointsWhenThereAreTooMany) {
  auto g = make_grid(50, 1);
  for (std::size_t i = 0; i < 50; ++i) {
    g.data[i] = 100;
  }
  ObstacleFilter f;
  f.max_points = 5;
  f.max_range = 10.0;
  const auto pts = occupied_cells_near(g, Pose2D{0.0, 0.05, 0.0}, f);
  ASSERT_EQ(pts.size(), 5u);
  for (const auto &p : pts) {
    EXPECT_LT(p.x, 0.5);  // cells 0..4 have centres 0.05 .. 0.45
  }
}

TEST(ObstacleGrid, RobotFarOutsideTheGridGivesNothing) {
  auto g = make_grid(10, 10);
  std::fill(g.data.begin(), g.data.end(), 100);
  EXPECT_TRUE(occupied_cells_near(g, Pose2D{100.0, 100.0, 0.0}).empty());
  EXPECT_TRUE(occupied_cells_near(g, Pose2D{-100.0, 0.5, 0.0}).empty());
}

TEST(ObstacleGrid, InvalidInputGivesNothing) {
  auto g = make_grid(10, 10);
  g.data[0] = 100;
  EXPECT_TRUE(occupied_cells_near(g, Pose2D{std::nan(""), 0.0, 0.0}).empty());
  g.data.pop_back();
  EXPECT_TRUE(occupied_cells_near(g, Pose2D{0.5, 0.5, 0.0}).empty());
}

}  // namespace
