#include "capstone_fleet_runtime/fleet_jobs.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <set>
#include <tuple>

namespace capstone_fleet_runtime {
namespace {
using capstone_mission::JobState;
void require(bool condition, const std::string &reason) {
  if (!condition) throw std::invalid_argument(reason);
}
bool active(JobState state) { return state == JobState::Active || state == JobState::Picked; }
}  // namespace

FleetJobQueue::FleetJobQueue(std::vector<capstone_mission::Job> jobs) {
  // Общая валидация формата Job, но дальнейшие переходы принадлежат очереди флота.
  const capstone_mission::JobQueue validated(std::move(jobs));
  jobs_ = validated.jobs();
}

void FleetJobQueue::release(double now) {
  require(std::isfinite(now) && now >= 0, "invalid simulation time");
  for (auto &job : jobs_) {
    if (job.state == JobState::Unreleased && job.release_time <= now) job.state = JobState::Released;
  }
}

void FleetJobQueue::append(const std::vector<capstone_mission::Job> &jobs,
                           const std::map<std::string, TaskOptions> &options) {
  // Validate only the additions: reconstructing JobQueue over existing jobs would
  // reset their active/delivered states and lose physical ownership.
  const FleetJobQueue additions(jobs);
  std::set<std::string> ids;
  for (const auto &job : jobs_) ids.insert(job.id);
  for (const auto &job : additions.jobs())
    require(ids.insert(job.id).second, "duplicate job id: " + job.id);
  for (const auto &[id, option] : options) {
    const auto &job = additions.find(id);
    require(!option.navigate || (job.pickup == job.dropoff && job.pickup_service == 0 &&
                                 job.dropoff_service == 0), "invalid navigation task");
  }
  jobs_.insert(jobs_.end(), additions.jobs().begin(), additions.jobs().end());
  options_.insert(options.begin(), options.end());
}

TaskOptions FleetJobQueue::options(const std::string &id) const {
  find(id);
  const auto it = options_.find(id);
  return it == options_.end() ? TaskOptions{} : it->second;
}

const capstone_mission::Job &FleetJobQueue::find(const std::string &id) const {
  for (const auto &job : jobs_) if (job.id == id) return job;
  throw std::invalid_argument("unknown job id: " + id);
}

std::vector<const capstone_mission::Job *> FleetJobQueue::available_jobs() const {
  std::vector<const capstone_mission::Job *> result;
  for (const auto &job : jobs_)
    if (job.state == JobState::Released) result.push_back(&job);
  std::sort(result.begin(), result.end(), [](const auto *left, const auto *right) {
    return left->id < right->id;
  });
  return result;
}

capstone_mission::Job &FleetJobQueue::mutable_job(const std::string &id) {
  for (auto &job : jobs_) if (job.id == id) return job;
  throw std::invalid_argument("unknown job id: " + id);
}

std::vector<const capstone_mission::Job *> FleetJobQueue::station_batch() const {
  auto candidates = available_jobs();
  std::sort(candidates.begin(), candidates.end(), [](const auto *a, const auto *b) {
    return std::tie(a->release_time, a->id) < std::tie(b->release_time, b->id);
  });
  std::set<std::string> pickups, dropoffs;
  std::set<std::string> requested_robots;
  std::vector<const capstone_mission::Job *> result;
  for (const auto *job : candidates) {
    const auto robot = options(job->id).requested_robot;
    if (!robot.empty() && requested_robots.count(robot)) continue;
    if (pickups.count(job->pickup) || dropoffs.count(job->dropoff)) continue;
    pickups.insert(job->pickup);
    dropoffs.insert(job->dropoff);
    if (!robot.empty()) requested_robots.insert(robot);
    result.push_back(job);
  }
  return result;
}

std::string FleetJobQueue::owner(const std::string &id) const {
  find(id);
  const auto owner = owners_.find(id);
  return owner == owners_.end() ? "" : owner->second;
}

void FleetJobQueue::require_owner(const std::string &id, const std::string &robot) const {
  require(!robot.empty() && owner(id) == robot, "job belongs to another robot: " + id);
}

void FleetJobQueue::assign(const std::string &id, const std::string &robot) {
  auto &job = mutable_job(id);
  require(!robot.empty(), "empty robot id");
  require(job.state == JobState::Released && owners_.count(id) == 0, "job is not available: " + id);
  const auto requested = options(id).requested_robot;
  require(requested.empty() || requested == robot, "task requires another robot");
  for (const auto &other : jobs_) {
    require(!active(other.state) || owner(other.id) != robot, "robot already owns a delivery: " + robot);
  }
  owners_[id] = robot;
  job.state = JobState::Active;
}

void FleetJobQueue::mark_picked(const std::string &id, const std::string &robot, double now) {
  require_owner(id, robot);
  auto &job = mutable_job(id);
  require(job.state == JobState::Active && std::isfinite(now) && now >= job.release_time,
          "invalid pickup transition: " + id);
  job.state = JobState::Picked;
  job.picked_time = now;
}

void FleetJobQueue::mark_delivered(const std::string &id, const std::string &robot, double now) {
  require_owner(id, robot);
  auto &job = mutable_job(id);
  require(job.state == JobState::Picked && std::isfinite(now) && now >= job.picked_time,
          "invalid delivery transition: " + id);
  job.state = JobState::Delivered;
  job.delivered_time = now;
}

void FleetJobQueue::mark_arrived(const std::string &id, const std::string &robot, double now) {
  require_owner(id, robot);
  auto &job = mutable_job(id);
  require(options(id).navigate && job.state == JobState::Active && std::isfinite(now) &&
          now >= job.release_time, "invalid navigation completion");
  job.state = JobState::Delivered;
  job.delivered_time = now;
}

void FleetJobQueue::mark_failed(const std::string &id, const std::string &robot,
                                const std::string &reason) {
  require_owner(id, robot);
  auto &job = mutable_job(id);
  require(active(job.state) && !reason.empty(), "invalid failure transition: " + id);
  job.state = JobState::Failed;
  job.failure_reason = reason;
}

bool FleetJobQueue::all_terminal() const {
  return std::all_of(jobs_.begin(), jobs_.end(), [](const auto &job) {
    return job.state == JobState::Delivered || job.state == JobState::Failed;
  });
}
}  // namespace capstone_fleet_runtime
