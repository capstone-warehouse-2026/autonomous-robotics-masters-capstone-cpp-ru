#include "capstone_control/obstacle_grid.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace capstone_control {

bool is_valid(const OccupancyGrid2D &grid) {
  return grid.width > 0 && grid.height > 0 && std::isfinite(grid.resolution) &&
         grid.resolution > 0.0 && is_finite(grid.origin) &&
         grid.data.size() == grid.width * grid.height;
}

std::vector<Point2D> occupied_cells_near(const OccupancyGrid2D &grid, const Pose2D &robot,
                                         const ObstacleFilter &filter) {
  std::vector<Point2D> result;
  if (!is_valid(grid) || !is_finite(robot) || !(filter.max_range > 0.0) ||
      filter.max_points == 0) {
    return result;
  }

  const double c = std::cos(grid.origin.yaw);
  const double s = std::sin(grid.origin.yaw);
  // Robot position in the grid's own axes (origin at the corner of cell (0, 0)).
  const double dx = robot.x - grid.origin.x;
  const double dy = robot.y - grid.origin.y;
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;

  // Only the cells inside the square around the robot are visited.
  const double r = filter.max_range;
  const auto first = [&](double v) { return std::max(0.0, std::floor((v - r) / grid.resolution)); };
  const auto last = [&](double v, std::size_t n) {
    return std::min(static_cast<double>(n) - 1.0, std::floor((v + r) / grid.resolution));
  };
  const double i0 = first(local_x);
  const double i1 = last(local_x, grid.width);
  const double j0 = first(local_y);
  const double j1 = last(local_y, grid.height);
  if (i0 > i1 || j0 > j1) {
    return result;  // the robot is far outside the grid
  }

  std::vector<std::pair<double, Point2D>> found;  // squared distance, point in the robot frame
  const double r2 = r * r;
  for (auto j = static_cast<std::size_t>(j0); j <= static_cast<std::size_t>(j1); ++j) {
    for (auto i = static_cast<std::size_t>(i0); i <= static_cast<std::size_t>(i1); ++i) {
      if (grid.data[j * grid.width + i] < filter.occupied_threshold) {
        continue;
      }
      const double lx = (static_cast<double>(i) + 0.5) * grid.resolution;
      const double ly = (static_cast<double>(j) + 0.5) * grid.resolution;
      const double wx = grid.origin.x + c * lx - s * ly;
      const double wy = grid.origin.y + s * lx + c * ly;
      const Point2D p = to_robot_frame(robot, wx, wy);
      const double d2 = p.x * p.x + p.y * p.y;
      if (d2 <= r2) {
        found.emplace_back(d2, p);
      }
    }
  }

  if (found.size() > filter.max_points) {
    std::nth_element(found.begin(), found.begin() + static_cast<std::ptrdiff_t>(filter.max_points),
                     found.end(),
                     [](const auto &a, const auto &b) { return a.first < b.first; });
    found.resize(filter.max_points);
  }
  result.reserve(found.size());
  for (const auto &entry : found) {
    result.push_back(entry.second);
  }
  return result;
}

}  // namespace capstone_control
