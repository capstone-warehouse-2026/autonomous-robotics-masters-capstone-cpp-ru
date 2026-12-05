#pragma once

#include <algorithm>
#include <cmath>

namespace capstone_sim {

struct WheelSpeeds {
  double left = 0.0;   // рад/с
  double right = 0.0;  // рад/с
};

// Угловые скорости колёс дифференциального привода для скорости корпуса в соглашениях ROS:
// v направлена вперёд (м/с), w — против часовой стрелки при взгляде сверху (рад/с).
inline WheelSpeeds diff_drive_wheel_speeds(double v, double w, double wheel_radius, double wheel_separation) {
  return {(v - w * wheel_separation / 2.0) / wheel_radius, (v + w * wheel_separation / 2.0) / wheel_radius};
}

// Одинаково масштабирует скорости колёс до max_speed, сохраняя кривизну траектории.
inline WheelSpeeds limit_wheel_speeds(const WheelSpeeds &speeds, double max_speed) {
  const double largest = std::max(std::abs(speeds.left), std::abs(speeds.right));
  if (largest <= max_speed || largest == 0.0) {
    return speeds;
  }
  const double scale = max_speed / largest;
  return {speeds.left * scale, speeds.right * scale};
}

}  // пространство имён capstone_sim
