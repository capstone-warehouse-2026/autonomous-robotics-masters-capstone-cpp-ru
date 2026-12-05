#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "capstone_control/geometry.hpp"

namespace capstone_control {

/// ROS-free copy of the fields of nav_msgs/OccupancyGrid that the controllers need.
/// Row-major: cell (i, j) is data[j * width + i]; 0 = free, 100 = occupied, -1 = unknown
/// (docs/INTERFACES.md). `origin` is the pose of the corner of cell (0, 0) in the grid frame.
struct OccupancyGrid2D {
  std::size_t width{0};
  std::size_t height{0};
  double resolution{0.0};  // m per cell
  Pose2D origin;
  std::vector<std::int8_t> data;
};

/// False for an empty grid, a non-positive or non-finite resolution, a non-finite origin,
/// or a data size that does not match width * height.
bool is_valid(const OccupancyGrid2D &grid);

struct ObstacleFilter {
  double max_range{3.5};           // m from the robot; the MPC looks about 3 m ahead
  int occupied_threshold{50};      // cells with data >= threshold are obstacles (unknown is -1)
  std::size_t max_points{200};     // keep the nearest ones: the MPC cost grows with their number
};

/// Centres of the occupied cells within `max_range` of the robot, expressed in the robot frame
/// (x forward, y left). `robot` is the robot pose in the grid frame. At most `max_points`
/// points, the nearest ones. Empty for an invalid grid or a non-finite robot pose.
std::vector<Point2D> occupied_cells_near(const OccupancyGrid2D &grid, const Pose2D &robot,
                                         const ObstacleFilter &filter = {});

}  // namespace capstone_control
