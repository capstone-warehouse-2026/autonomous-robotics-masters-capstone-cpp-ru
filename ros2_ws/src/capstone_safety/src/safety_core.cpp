#include "capstone_safety/safety_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace capstone_safety {

std::string to_string(Reason r) {
  // No default: -Wswitch then reports a Reason added to the enum but missing here.
  switch (r) {
    case Reason::OK:              return "OK";
    case Reason::TIME_JUMP:       return "TIME_JUMP";
    case Reason::NOT_READY:       return "NOT_READY";
    case Reason::STALE_SCAN:      return "STALE_SCAN";
    case Reason::STALE_ODOM:      return "STALE_ODOM";
    case Reason::STALE_CMD:       return "STALE_CMD";
    case Reason::NONFINITE:       return "NONFINITE";
    case Reason::LIMIT:           return "LIMIT";
    case Reason::COLLISION_RISK:  return "COLLISION_RISK";
  }
  return "UNKNOWN";
}

SafetyCore::SafetyCore(const Params &params) : params_(params) {
  for (double x : {params.v_max,
                   params.w_max,
                   params.limit_tol,
                   params.a_brake,
                   params.t_latency,
                   params.robot_radius,
                   params.margin,
                   params.path_step,
                   params.v_eps,
                   params.cmd_timeout_sim,
                   params.cmd_timeout_steady,
                   params.sensor_timeout_sim,
                   params.time_jump_tol}) {
    if (!std::isfinite(x)) throw std::invalid_argument("parameter is not finite");
  }

  if (params.a_brake <= 0.0) throw std::invalid_argument("a_brake must be > 0");
  if (params.path_step <= 0.0) throw std::invalid_argument("path_step must be > 0");
  if (params.robot_radius <= 0.0) throw std::invalid_argument("robot_radius must be > 0");
  if (params.v_max <= 0.0) throw std::invalid_argument("v_max must be > 0");
  if (params.w_max <= 0.0) throw std::invalid_argument("w_max must be > 0");
  if (params.t_latency < 0.0) throw std::invalid_argument("t_latency must be >= 0");
  if (params.margin < 0.0) throw std::invalid_argument("margin must be >= 0");
  if (params.cmd_timeout_sim <= 0.0) throw std::invalid_argument("cmd_timeout_sim must be > 0");
  if (params.cmd_timeout_steady <= 0.0) throw std::invalid_argument("cmd_timeout_steady must be > 0");
  if (params.sensor_timeout_sim <= 0.0) throw std::invalid_argument("sensor_timeout_sim must be > 0");

  if (params.limit_tol < 0.0 || params.v_eps < 0.0 || params.time_jump_tol < 0.0)
    throw std::invalid_argument("tolerances must be >= 0");
  if (!std::isfinite(params.blind_memory_sim) || params.blind_memory_sim < 0.0 ||
      !std::isfinite(params.blind_memory_radius) || params.blind_memory_radius < 0.0)
    throw std::invalid_argument("blind memory parameters must be finite and >= 0");
}

bool SensorView::sees(const Point &p) const {
  const double dx = p.x - x;
  const double dy = p.y - y;
  if (std::hypot(dx, dy) < range_min) return false;
  const double bearing = std::remainder(std::atan2(dy, dx) - yaw, 2.0 * M_PI);
  return bearing >= angle_min && bearing <= angle_max;
}

void SafetyCore::reset() {
  cmd_.reset();
  odom_.reset();
  scan_.reset();
  memory_.clear();
  latched_ = false;
}

void SafetyCore::on_cmd(const Cmd &cmd) {
  // Repeated messages with an unchanged ROS stamp cannot refresh the wall-clock
  // watchdog. G4 may publish hard-stop zeros while /clock is frozen; honor those
  // values but retain the first reception time of this stamp.
  const double received = cmd_ && cmd.t_sim == cmd_->t_sim ? cmd_->t_steady : cmd.t_steady;
  cmd_ = cmd;
  cmd_->t_steady = received;
  // Only a command newer than the one that went stale releases the latch; fresh odom or scan
  // say nothing about the controller.
  if (latched_ && cmd.t_sim > latched_stamp_) latched_ = false;
}

void SafetyCore::on_odom(const Odom &odom) {
  odom_ = odom;
}

void SafetyCore::on_scan(const Scan &scan) {
  scan_ = scan;
  remember(scan);
}

Point SafetyCore::to_base(const Remembered &r) const {
  const double dx = r.x - odom_->x;
  const double dy = r.y - odom_->y;
  const double c = std::cos(odom_->yaw);
  const double s = std::sin(odom_->yaw);
  return Point{c * dx + s * dy, -s * dx + c * dy};
}

void SafetyCore::remember(const Scan &scan) {
  const Params &p = params_;
  if (!(p.blind_memory_sim > 0.0) || !scan.view.known || !odom_ || !odom_->has_pose) {
    memory_.clear();
    return;
  }
  // Keep what this scan cannot see: anything it can see is answered by the scan itself.
  std::vector<Remembered> kept;
  for (const Remembered &r : memory_) {
    const Point b = to_base(r);
    if (scan.t_sim - r.t_sim > p.blind_memory_sim || r.t_sim > scan.t_sim) continue;
    if (std::hypot(b.x, b.y) > p.blind_memory_radius || scan.view.sees(b)) continue;
    kept.push_back(r);
  }
  const double c = std::cos(odom_->yaw);
  const double s = std::sin(odom_->yaw);
  for (const Point &pt : scan.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
        std::hypot(pt.x, pt.y) > p.blind_memory_radius) continue;
    kept.push_back({odom_->x + c * pt.x - s * pt.y, odom_->y + s * pt.x + c * pt.y, scan.t_sim});
  }
  memory_ = std::move(kept);
}

std::vector<Point> SafetyCore::remembered_points() const {
  std::vector<Point> points;
  if (!odom_ || !odom_->has_pose || !scan_) return points;
  for (const Remembered &r : memory_) {
    const Point b = to_base(r);
    // Points of the latest scan are already in it; only the blind ones are added.
    if (!scan_->view.sees(b)) points.push_back(b);
  }
  return points;
}

double SafetyCore::stopping_distance(double v, const Params &p) {
  if (v <= 0.0) return 0.0;
  return v * p.t_latency + v * v / (2 * p.a_brake);
}

bool SafetyCore::collision_risk(double v, double w, const std::vector<Point> &points,
                                const Params &p) {
  const double R = p.robot_radius;             // robot disc
  const double C = p.robot_radius + p.margin;  // clearance that must stay free along the path

  // A point inside the robot disc is a contact whatever the command.
  for (const Point &pt : points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
    if (std::hypot(pt.x, pt.y) < R) return true;
  }

  // Standing or turning in place: a disc does not move towards any point.
  if (v <= p.v_eps) return false;

  // Sample the unicycle arc (curvature w / v) up to the stopping distance.
  const double L = stopping_distance(v, p);
  const double k = w / v;

  for (double s = p.path_step;; s += p.path_step) {
    if (s > L) s = L;  // the last sample is exactly the stopping point

    // Robot centre after driving s along the arc from (0, 0) with heading 0.
    double x, y;
    if (std::fabs(k) < 1e-9) {
      x = s;
      y = 0.0;
    } else {
      x = std::sin(k * s) / k;
      y = (1.0 - std::cos(k * s)) / k;
    }

    for (const Point &pt : points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
      const double d = std::hypot(pt.x - x, pt.y - y);  // distance at path position s
      const double d0 = std::hypot(pt.x, pt.y);         // distance now
      // Risk only if the point enters the clearance while the robot approaches it: points behind or
      // beside the robot that it drives away from must not block motion.
      if (d < C && d < d0 - 1e-6) return true;
    }
    if (s >= L) break;
  }

  return false;
}

Decision SafetyCore::step(double now_sim, double now_steady) {
  const Params &p = params_;
  Decision d;  // v = w = 0: every early return below stops the robot

  auto from_future = [&](double t_sim) { return t_sim > now_sim + p.time_jump_tol; };
  if ((cmd_ && from_future(cmd_->t_sim)) || (odom_ && from_future(odom_->t_sim)) ||
      (scan_ && from_future(scan_->t_sim))) {
    reset();
    d.reason = Reason::TIME_JUMP;
    return d;
  }
  if (!cmd_ || !odom_ || !scan_) {
    d.reason = Reason::NOT_READY;
    return d;
  }
  if (now_sim - scan_->t_sim > p.sensor_timeout_sim) {
    d.reason = Reason::STALE_SCAN;
    return d;
  }
  if (now_sim - odom_->t_sim > p.sensor_timeout_sim) {
    d.reason = Reason::STALE_ODOM;
    return d;
  }
  if (latched_) {
    d.reason = Reason::STALE_CMD;
    return d;
  }
  const bool stale_by_sim = now_sim - cmd_->t_sim > p.cmd_timeout_sim;
  const bool stale_by_steady = now_steady - cmd_->t_steady > p.cmd_timeout_steady;
  if (stale_by_sim || stale_by_steady) {
    latched_ = true;
    latched_stamp_ = cmd_->t_sim;  // only a newer command releases the latch, see on_cmd()
    d.reason = Reason::STALE_CMD;
    return d;
  }

  const Cmd &c = *cmd_;

  if (!std::isfinite(c.v) || !std::isfinite(c.w)) {
    d.reason = Reason::NONFINITE;
    return d;
  }
  if (c.v < -p.limit_tol || c.v > p.v_max + p.limit_tol || std::fabs(c.w) > p.w_max + p.limit_tol) {
    d.reason = Reason::LIMIT;
    return d;
  }
  // The robot may still move faster than commanded, so the envelope uses the larger speed.
  const double v_eff = std::max({c.v, odom_->v, 0.0});
  std::vector<Point> points = scan_->points;
  const std::vector<Point> blind = remembered_points();
  points.insert(points.end(), blind.begin(), blind.end());
  if (collision_risk(v_eff, c.w, points, p)) {
    d.reason = Reason::COLLISION_RISK;
    return d;
  }

  d.v = c.v;
  d.w = c.w;
  d.reason = Reason::OK;
  return d;
}

}  // namespace capstone_safety
