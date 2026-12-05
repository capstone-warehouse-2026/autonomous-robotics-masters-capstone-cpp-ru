#include "capstone_fleet_runtime/fleet_node.hpp"

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace capstone_fleet_runtime {

void FleetNode::save_jobs(const FleetJobQueue &queue) {
  YAML::Node root, entries(YAML::NodeType::Sequence);
  for (const auto &job : queue.jobs()) {
    YAML::Node item;
    item["id"] = job.id;
    item["pickup"] = job.pickup;
    item["dropoff"] = job.dropoff;
    item["release_time"] = job.release_time;
    item["due_time"] = job.due_time;
    item["pickup_service"] = job.pickup_service;
    item["dropoff_service"] = job.dropoff_service;
    const auto option = queue.options(job.id);
    item["kind"] = option.navigate ? "navigate" : "delivery";
    item["requested_robot"] = option.requested_robot;
    entries.push_back(item);
  }
  root["jobs"] = entries;
  const auto destination = std::filesystem::path(output_directory_) / "accepted_jobs.yaml";
  const auto temporary = destination.string() + ".tmp";
  std::ofstream stream(temporary);
  stream << root << '\n';
  stream.close();
  if (!stream) throw std::runtime_error("cannot persist accepted jobs");
  std::filesystem::rename(temporary, destination);
}

void FleetNode::submit_jobs(const SubmitJobs::Request &request, SubmitJobs::Response &response) {
  try {
    static const std::regex id_pattern("[A-Za-z0-9_-]{1,64}");
    if (!std::regex_match(request.request_id, id_pattern) || request.jobs.empty() ||
        request.jobs.size() > 50) throw std::invalid_argument("invalid request id or batch size (1..50)");
    std::ostringstream signature;
    signature << std::setprecision(17);
    for (const auto &input : request.jobs) {
      signature << std::quoted(input.id) << std::quoted(input.pickup) << std::quoted(input.dropoff)
                << input.due_in << std::quoted(input.kind) << std::quoted(input.requested_robot) << ';';
    }
    const auto previous = submissions_.find(request.request_id);
    if (previous != submissions_.end()) {
      if (previous->second.first != signature.str())
        throw std::invalid_argument("request_id was already used with different content");
      response.accepted = true;
      response.message = "already accepted";
      response.job_ids = previous->second.second;
      return;
    }
    if (!interactive_ || !started_ || !map_ready_ || intake_closed_ || finished_ ||
        state_ == State::Stopping || state_ == State::WaitingInputs)
      throw std::invalid_argument("fleet is not accepting jobs");
    if (jobs_.jobs().size() + request.jobs.size() > 200)
      throw std::invalid_argument("session job limit is 200");
    std::vector<capstone_mission::Job> additions;
    std::map<std::string, TaskOptions> options;
    std::vector<std::string> ids;
    for (const auto &input : request.jobs) {
      const bool navigate = input.kind == "navigate";
      if ((!navigate && !input.kind.empty() && input.kind != "delivery") ||
          (navigate && !input.pickup.empty())) throw std::invalid_argument("invalid task kind or navigation pickup");
      if (!input.requested_robot.empty() && std::none_of(robots_.begin(), robots_.end(),
          [&](const auto &robot) { return robot.spec.id == input.requested_robot; }))
        throw std::invalid_argument("unknown requested robot");
      if (!std::regex_match(input.id, id_pattern) || (!navigate && input.pickup == input.dropoff) ||
          !std::isfinite(input.due_in) || input.due_in <= 0 ||
          input.due_in > scene_.mission.horizon - elapsed())
        throw std::invalid_argument("invalid job id, stations or due_in");
      const auto pickup = station_cell(scene_, navigate ? input.dropoff : input.pickup);
      const auto dropoff = station_cell(scene_, input.dropoff);
      if (!grid_.free(pickup) || !grid_.free(dropoff) ||
          capstone_fleet::shortest_distance(grid_, pickup, dropoff) < 0)
        throw std::invalid_argument("unreachable delivery stations");
      bool reachable = false;
      for (const auto &robot : robots_)
        if (input.requested_robot.empty() || input.requested_robot == robot.spec.id)
          reachable |= capstone_fleet::shortest_distance(grid_, robot.cell, pickup) >= 0;
      if (!reachable) throw std::invalid_argument("pickup cannot be reached by the fleet");
      capstone_mission::Job job;
      job.id = input.id;
      job.pickup = navigate ? input.dropoff : input.pickup;
      job.dropoff = input.dropoff;
      job.release_time = elapsed();
      job.due_time = job.release_time + input.due_in;
      if (navigate) job.pickup_service = job.dropoff_service = 0.0;
      options.emplace(job.id, TaskOptions{navigate, input.requested_robot});
      additions.push_back(job);
      ids.push_back(job.id);
    }
    auto next = jobs_;
    next.append(additions, options);  // Atomic validation; preserve active ownership.
    save_jobs(next);
    jobs_ = std::move(next);
    submissions_.emplace(request.request_id, std::make_pair(signature.str(), ids));
    for (const auto &job : additions) event("accepted", job.id, "", "request=" + request.request_id);
    response.accepted = true;
    response.message = "accepted; assignment occurs at the next safe planning boundary";
    response.job_ids = ids;
    publish_jobs(true);
  } catch (const std::invalid_argument &error) {
    response.accepted = false;
    response.message = error.what();
  } catch (const std::exception &error) {
    response.accepted = false;
    response.message = "submission failed; fleet stopping";
    begin_stop(State::Fault, std::string("submission_error:") + error.what());
  }
}

void FleetNode::publish_jobs(bool force) {
  if (!jobs_pub_) return;
  const auto current = Clock::now();
  if (!force && std::chrono::duration<double>(current - jobs_published_).count() < 0.2) return;
  jobs_published_ = current;
  capstone_fleet_interfaces::msg::FleetJobs message;
  message.header.stamp = now();
  message.header.frame_id = "map";
  message.accepting_jobs = interactive_ && started_ && !intake_closed_ && !finished_ &&
      state_ != State::Stopping && state_ != State::Completed && state_ != State::Cancelled &&
      state_ != State::Fault && state_ != State::WaitingInputs;
  message.mission_state = status_name();
  for (const auto &job : jobs_.jobs()) {
    capstone_fleet_interfaces::msg::JobStatus item;
    item.id = job.id;
    item.pickup = job.pickup;
    item.dropoff = job.dropoff;
    item.robot_id = jobs_.owner(job.id);
    item.state = capstone_mission::to_string(job.state);
    const auto option = jobs_.options(job.id);
    item.kind = option.navigate ? "navigate" : "delivery";
    item.requested_robot = option.requested_robot;
    if (option.navigate) {
      item.pickup.clear();
      if (job.state == capstone_mission::JobState::Delivered) item.state = "arrived";
    }
    message.jobs.push_back(item);
  }
  jobs_pub_->publish(message);
}
}  // namespace capstone_fleet_runtime
