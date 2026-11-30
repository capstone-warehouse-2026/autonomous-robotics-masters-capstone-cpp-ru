#include "capstone_fleet_runtime/fleet_node.hpp"

namespace capstone_fleet_runtime {

void FleetNode::publish_fleet_state(bool force) {
  const auto current = Clock::now();
  if (!force && std::chrono::duration<double>(current - state_published_).count() < 0.2) return;
  state_published_ = current;
  capstone_fleet_interfaces::msg::FleetState message;
  message.header.stamp = now();
  message.header.frame_id = "map";
  message.episode_id = scene_.mission.episode_id;
  message.interactive = interactive_;
  message.mission_state = status_name();
  message.planner = method_;
  message.dispatcher = dispatcher_;
  message.dispatch_fallbacks = dispatch_fallbacks_;
  message.plan_id = plan_id_;
  message.step = step_;
  message.reason = terminal_reason_;
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    const auto &robot = robots_[i];
    capstone_fleet_interfaces::msg::FleetRobotState entry;
    entry.robot_id = robot.spec.id;
    entry.job_id = robot.job;
    entry.phase = "waiting";
    if (robot.phase == TaskPhase::Idle) {
      if ((state_ == State::Planning || state_ == State::Executing) &&
          plan_goals_.size() == robots_.size() && plan_goals_[i] != robot.cell) entry.phase = "parking";
    } else {
      const auto &job = jobs_.find(robot.job);
      switch (robot.phase) {
        case TaskPhase::ToPickup:
          entry.phase = jobs_.options(job.id).navigate ? "navigating" : "to_pickup";
          entry.target_station = job.pickup;
          break;
        case TaskPhase::PickupService:
          entry.phase = "loading";
          entry.target_station = job.pickup;
          break;
        case TaskPhase::ToDropoff:
          entry.phase = "to_dropoff";
          entry.target_station = job.dropoff;
          break;
        case TaskPhase::DropoffService:
          entry.phase = "unloading";
          entry.target_station = job.dropoff;
          break;
        default: break;
      }
    }
    message.robots.push_back(entry);
  }
  for (const auto &station : scene_.display_stations) {
    capstone_fleet_interfaces::msg::FleetStation entry;
    entry.id = station.id;
    entry.display_name = station.name;
    entry.kind = station.kind;
    entry.x = station.x;
    entry.y = station.y;
    message.stations.push_back(entry);
  }
  fleet_state_pub_->publish(message);
}

void FleetNode::publish_fleet_plan(const capstone_fleet::PlanResult *result) {
  capstone_fleet_interfaces::msg::FleetPlan message;
  message.header.stamp = now();
  message.header.frame_id = "map";
  message.plan_id = plan_id_;
  message.planner = method_;
  message.valid = result != nullptr;
  message.initial_conflicts = result ? static_cast<int>(result->initial_conflicts.size()) : -1;
  message.final_conflicts = result ? result->final_conflicts : -1;
  if (result) {
    const auto convert = [this, &message](const capstone_fleet::Path &path) {
      nav_msgs::msg::Path output;
      output.header = message.header;
      for (const auto &cell : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = message.header;
        const auto [x, y] = grid_.world(cell);
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.orientation.w = 1;
        output.poses.push_back(pose);
      }
      return output;
    };
    for (std::size_t i = 0; i < robots_.size(); ++i) {
      capstone_fleet_interfaces::msg::FleetRobotPlan entry;
      entry.robot_id = robots_[i].spec.id;
      entry.independent = convert(result->independent_paths.at(i));
      entry.resolved = convert(result->paths.at(i));
      message.robots.push_back(entry);
    }
  }
  fleet_plan_pub_->publish(message);
}
}  // namespace capstone_fleet_runtime
