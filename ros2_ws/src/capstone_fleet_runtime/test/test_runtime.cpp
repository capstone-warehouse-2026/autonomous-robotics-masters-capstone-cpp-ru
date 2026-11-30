#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <filesystem>
#include <fstream>
#include <thread>
#include <yaml-cpp/yaml.h>
#include <gtest/gtest.h>
#include "capstone_fleet_runtime/robot_navigator.hpp"
#include "capstone_fleet_runtime/scene.hpp"
#include "capstone_fleet_runtime/timed_input.hpp"
#include "capstone_fleet_runtime/fleet_jobs.hpp"

namespace {
using namespace std::chrono_literals;
using capstone_fleet_runtime::TimedInput;
using capstone_fleet_runtime::RobotNavigator;
using capstone_fleet_runtime::FleetJobQueue;
using capstone_mission::JobState;

std::vector<capstone_mission::Job> jobs(double second_release = 0.0) {
  capstone_mission::Job first, second;
  first.id = "first";
  first.pickup = "left";
  first.dropoff = "right";
  first.due_time = 20;
  second = first;
  second.id = "second";
  second.release_time = second_release;
  return {first, second};
}

TEST(FleetQueue, DifferentRobotsCanOwnAndCarryDeliveriesConcurrently) {
  FleetJobQueue queue(jobs());
  queue.release(0);
  queue.assign("first", "robot_1");
  queue.assign("second", "robot_2");
  EXPECT_EQ(queue.find("first").state, JobState::Active);
  EXPECT_EQ(queue.find("second").state, JobState::Active);
  queue.mark_picked("first", "robot_1", 1);
  queue.mark_picked("second", "robot_2", 1);
  EXPECT_EQ(queue.find("first").state, JobState::Picked);
  EXPECT_EQ(queue.find("second").state, JobState::Picked);
  EXPECT_FALSE(queue.all_terminal());
  queue.mark_delivered("first", "robot_1", 2);
  queue.mark_delivered("second", "robot_2", 2);
  EXPECT_TRUE(queue.all_terminal());
}

TEST(FleetQueue, AJobCannotBeAssignedTwiceAndEachRobotHasCapacityOne) {
  FleetJobQueue queue(jobs());
  queue.release(0);
  queue.assign("first", "robot_1");
  EXPECT_THROW(queue.assign("first", "robot_2"), std::invalid_argument);
  EXPECT_THROW(queue.assign("second", "robot_1"), std::invalid_argument);
  EXPECT_EQ(queue.owner("first"), "robot_1");
  EXPECT_TRUE(queue.owner("second").empty());
  EXPECT_EQ(queue.find("second").state, JobState::Released);
  queue.mark_picked("first", "robot_1", 1);
  EXPECT_THROW(queue.assign("second", "robot_1"), std::invalid_argument);
}

TEST(FleetQueue, OnlyOwnerCanPickDeliverOrFailItsJob) {
  FleetJobQueue queue(jobs());
  queue.release(0);
  queue.assign("first", "robot_1");
  EXPECT_THROW(queue.mark_picked("first", "robot_2", 1), std::invalid_argument);
  EXPECT_THROW(queue.mark_failed("first", "robot_2", "cancel"), std::invalid_argument);
  EXPECT_EQ(queue.find("first").state, JobState::Active);
  queue.mark_picked("first", "robot_1", 1);
  EXPECT_THROW(queue.mark_delivered("first", "robot_2", 2), std::invalid_argument);
  EXPECT_THROW(queue.mark_delivered("first", "robot_1", 0.5), std::invalid_argument);
  EXPECT_EQ(queue.find("first").state, JobState::Picked);
  queue.mark_delivered("first", "robot_1", 2);
  EXPECT_EQ(queue.owner("first"), "robot_1");
}

TEST(FleetQueue, ReleasedSecondWaveWaitsUntilRobotHasDeliveredFirstJob) {
  FleetJobQueue queue(jobs(5));
  queue.release(0);
  queue.assign("first", "robot_1");
  EXPECT_THROW(queue.assign("second", "robot_2"), std::invalid_argument);
  queue.mark_picked("first", "robot_1", 1);
  queue.release(5);
  EXPECT_EQ(queue.find("second").state, JobState::Released);
  EXPECT_THROW(queue.assign("second", "robot_1"), std::invalid_argument);
  queue.mark_delivered("first", "robot_1", 6);
  queue.assign("second", "robot_1");
  queue.mark_picked("second", "robot_1", 7);
  queue.mark_delivered("second", "robot_1", 8);
  EXPECT_TRUE(queue.all_terminal());
  EXPECT_EQ(queue.owner("first"), "robot_1");
  EXPECT_EQ(queue.owner("second"), "robot_1");
}

TEST(FleetQueue, InvalidTimesAndUnknownJobsCannotChangeTheQueue) {
  FleetJobQueue queue(jobs());
  EXPECT_THROW(queue.release(-1), std::invalid_argument);
  EXPECT_THROW(queue.assign("absent", "robot_1"), std::invalid_argument);
  EXPECT_THROW(queue.owner("absent"), std::invalid_argument);
  queue.release(0);
  EXPECT_THROW(queue.assign("first", ""), std::invalid_argument);
  EXPECT_EQ(queue.find("first").state, JobState::Released);
}

TEST(FleetQueue, SingleRobotG5RetainsItsOriginalGlobalCapacityInvariant) {
  capstone_mission::JobQueue single(jobs());
  single.release(0);
  single.mark_active("first");
  EXPECT_THROW(single.mark_active("second"), std::invalid_argument);
}

TEST(FleetQueue, HungarianCanChooseLaterDeadlineFromTheWholeReleasedQueue) {
  auto requests = jobs();
  auto third = requests.front();
  third.id = "third";
  third.due_time = 200;
  requests.push_back(third);
  FleetJobQueue queue(requests);
  queue.release(0);
  const auto candidates = queue.available_jobs();
  ASSERT_EQ(candidates.size(), 3U);
  ASSERT_EQ(candidates[2]->id, "third");
  // Два свободных робота и три заявки: близкая третья не отсекается по сроку.
  const auto result = capstone_fleet::minimum_cost_assignment({{90, 80, 1}, {80, 90, 2}});
  ASSERT_EQ(result.assignments.size(), 2U);
  EXPECT_EQ(candidates[result.assignments[0].job]->id, "third");
  for (const auto &pair : result.assignments)
    queue.assign(candidates[pair.job]->id, "robot_" + std::to_string(pair.robot));
  ASSERT_EQ(queue.available_jobs().size(), 1U);
  EXPECT_EQ(queue.available_jobs().front()->id, "second");
}

TEST(FleetQueue, AssignmentCandidatesExcludeFutureOwnedAndCompletedJobs) {
  FleetJobQueue queue(jobs(5));
  EXPECT_TRUE(queue.available_jobs().empty());
  queue.release(0);
  ASSERT_EQ(queue.available_jobs().size(), 1U);
  queue.assign("first", "robot_1");
  queue.mark_picked("first", "robot_1", 1);
  EXPECT_TRUE(queue.available_jobs().empty());
  queue.release(5);
  ASSERT_EQ(queue.available_jobs().size(), 1U);
  EXPECT_EQ(queue.available_jobs().front()->id, "second");
  queue.mark_delivered("first", "robot_1", 6);
  EXPECT_EQ(queue.available_jobs().size(), 1U);
}

TEST(TimedInput, FutureMessageWaitsForClockAndKeepsOriginalStampAndArrival) {
  TimedInput<int> input;
  const auto wall = TimedInput<int>::Clock::now();
  input.receive(1, 10.0, 10.0, wall);
  input.receive(2, 10.02, 10.0, wall + 10ms);
  ASSERT_TRUE(input.sample());
  EXPECT_EQ(input.sample()->message, 1);
  input.advance(10.02, wall + 30ms);
  EXPECT_EQ(input.sample()->message, 2);
  EXPECT_DOUBLE_EQ(input.sample()->stamp, 10.02);
  EXPECT_EQ(input.sample()->received, wall + 10ms);
}

TEST(TimedInput, RepeatedFuturePacketsCannotExtendOriginalDeadline) {
  TimedInput<int> input;
  const auto wall = TimedInput<int>::Clock::now();
  input.receive(1, 10, 10, wall);
  input.receive(2, 10.02, 10, wall + 10ms);
  input.receive(2, 10.02, 10, wall + 200ms);
  input.advance(10.02, wall + 320ms);
  EXPECT_EQ(input.sample()->message, 1);
  EXPECT_FALSE(input.fresh(10.02, wall + 320ms));
}

TEST(TimedInput, BackwardClockInvalidatesPreviousEpochAndPendingPacket) {
  TimedInput<int> input;
  const auto wall = TimedInput<int>::Clock::now();
  input.receive(1, 10, 10, wall);
  input.receive(2, 10.02, 10, wall);
  input.advance(9.98, wall + 10ms);
  EXPECT_FALSE(input.sample());
  input.receive(3, 9.98, 9.98, wall + 20ms);
  input.advance(10.02, wall + 30ms);
  EXPECT_EQ(input.sample()->message, 3);
}

nav_msgs::msg::OccupancyGrid map() {
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = "map";
  result.info.width = result.info.height = 60;
  result.info.resolution = 0.1F;
  result.info.origin.position.x = result.info.origin.position.y = -2.0;
  result.info.origin.orientation.w = 1;
  result.data.assign(3600, 0);
  return result;
}

TEST(StaticMap, CapsuleRejectsEdgeThatCrossesObstacleBetweenFreeEndpoints) {
  auto occupancy = map();
  occupancy.data[20 * 60 + 24] = 100;
  capstone_fleet::Grid lattice{2, 1, 1.0, 0.0, 0.0, {0, 0}, {}};
  const auto grid = capstone_fleet_runtime::grid_from_map(lattice, occupancy, 0.2);
  EXPECT_TRUE(grid.free({0, 0}));
  EXPECT_TRUE(grid.free({1, 0}));
  EXPECT_FALSE(grid.traversable({0, 0}, {1, 0}));
}

TEST(StaticMap, UnknownCellsBlockFootprintAndRotatedOrNonfiniteMapsAreRejected) {
  auto occupancy = map();
  occupancy.data[20 * 60 + 20] = -1;
  capstone_fleet::Grid lattice{1, 1, 1.0, 0.0, 0.0, {0}, {}};
  EXPECT_FALSE(capstone_fleet_runtime::grid_from_map(lattice, occupancy, 0.2).free({0, 0}));
  occupancy.info.origin.orientation.z = 0.7;
  EXPECT_THROW(capstone_fleet_runtime::grid_from_map(lattice, occupancy, 0.2), std::invalid_argument);
  occupancy.info.origin.orientation.z = 0;
  occupancy.info.origin.orientation.w = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(capstone_fleet_runtime::grid_from_map(lattice, occupancy, 0.2), std::invalid_argument);
}

TEST(Scene, SwapScenarioHasDistinctRobotsAndOppositeDeliveryTargets) {
  const auto scene = capstone_fleet_runtime::load_scene(
      std::string(FLEET_RUNTIME_SOURCE_DIR) + "/scenarios/swap.yaml");
  ASSERT_EQ(scene.robots.size(), 2U);
  EXPECT_NE(scene.robots[0].id, scene.robots[1].id);
  EXPECT_EQ(scene.mission.jobs.size(), 2U);
  EXPECT_EQ(capstone_fleet_runtime::station_cell(scene, "left"), (capstone_fleet::Cell{2, 1}));
  EXPECT_EQ(capstone_fleet_runtime::station_cell(scene, "right"), (capstone_fleet::Cell{8, 1}));
}

TEST(Scene, QueuedScenarioReleasesSecondWaveDuringFirstDeliveries) {
  const auto scene = capstone_fleet_runtime::load_scene(
      std::string(FLEET_RUNTIME_SOURCE_DIR) + "/scenarios/queued.yaml");
  ASSERT_EQ(scene.mission.jobs.size(), 4U);
  EXPECT_DOUBLE_EQ(scene.mission.jobs[0].release_time, 0);
  EXPECT_DOUBLE_EQ(scene.mission.jobs[1].release_time, 0);
  EXPECT_DOUBLE_EQ(scene.mission.jobs[2].release_time, 5);
  EXPECT_DOUBLE_EQ(scene.mission.jobs[3].release_time, 5);
  EXPECT_DOUBLE_EQ(scene.mission.horizon, 480);
}

TEST(Scene, AllTenWarehouseTargetsAreReachableWithRealMapAndRobotClearance) {
  const std::filesystem::path source(FLEET_RUNTIME_SOURCE_DIR);
  const auto scene = capstone_fleet_runtime::load_scene((source / "scenarios/warehouse_three.yaml").string());
  ASSERT_EQ(scene.mission.stations.size(), 10U);
  const auto folder = source.parent_path() / "capstone_localization/maps";
  const auto metadata = YAML::LoadFile((folder / "warehouse-map.yaml").string());
  std::ifstream image(folder / metadata["image"].as<std::string>(), std::ios::binary);
  ASSERT_TRUE(image.good());
  std::string magic;
  unsigned width, height, maximum;
  image >> magic >> width >> height >> maximum;
  ASSERT_EQ(magic, "P5"); ASSERT_EQ(maximum, 255U);
  image.get();
  std::vector<unsigned char> pixels(width * height);
  image.read(reinterpret_cast<char *>(pixels.data()), pixels.size());
  ASSERT_EQ(static_cast<std::size_t>(image.gcount()), pixels.size());
  nav_msgs::msg::OccupancyGrid occupancy;
  occupancy.header.frame_id = "map";
  occupancy.info.width = width; occupancy.info.height = height;
  occupancy.info.resolution = metadata["resolution"].as<float>();
  occupancy.info.origin.position.x = metadata["origin"][0].as<double>() - 8.0;
  occupancy.info.origin.position.y = metadata["origin"][1].as<double>();
  occupancy.info.origin.orientation.w = 1;
  occupancy.data.resize(pixels.size());
  for (unsigned y = 0; y < height; ++y) for (unsigned x = 0; x < width; ++x)
    // Conservative independent check: even unknown grey pixels remain blocked.
    occupancy.data[y * width + x] = pixels[(height - y - 1) * width + x] >= 250 ? 0 : -1;
  const auto grid = capstone_fleet_runtime::grid_from_map(scene.grid, occupancy, .4);
  for (const auto &from : scene.mission.stations) {
    const auto start = capstone_fleet_runtime::station_cell(scene, from.id);
    EXPECT_TRUE(grid.free(start)) << from.id;
    for (const auto &to : scene.mission.stations) {
      const auto goal = capstone_fleet_runtime::station_cell(scene, to.id);
      const auto distance = capstone_fleet::shortest_distance(grid, start, goal);
      EXPECT_GE(distance, 0) << from.id << " -> " << to.id;
      EXPECT_LT(distance, 64) << from.id << " -> " << to.id;
    }
  }
}

class RobotActionTest : public ::testing::Test {
 protected:
  using Follow = nav2_msgs::action::FollowPath;
  using Handle = rclcpp_action::ServerGoalHandle<Follow>;
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    client_node_ = std::make_shared<rclcpp::Node>("fleet_action_test_client");
    server_node_ = std::make_shared<rclcpp::Node>("fleet_action_test_server");
    odom_pub_ = server_node_->create_publisher<nav_msgs::msg::Odometry>("/robot_test/state/odom", 5);
    pose_pub_ = server_node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/robot_test/localization/pose", 5);
    server_ = rclcpp_action::create_server<Follow>(server_node_, "/robot_test/control/follow_path",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Follow::Goal>) {
          return reject_ ? rclcpp_action::GoalResponse::REJECT :
                           rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }, [this](std::shared_ptr<Handle>) {
          ++cancel_count_;
          return rclcpp_action::CancelResponse::ACCEPT;
        }, [this](std::shared_ptr<Handle> handle) { handle_ = std::move(handle); });
    timer_ = server_node_->create_wall_timer(10ms, [this] { publish_and_finish(); });
    navigator_ = std::make_unique<RobotNavigator>(*client_node_, "robot_test");
    executor_.add_node(client_node_);
    executor_.add_node(server_node_);
    ASSERT_TRUE(until([this] { return navigator_->ready() && navigator_->settled_at(0, 0); }));
  }
  void TearDown() override {
    executor_.remove_node(client_node_);
    executor_.remove_node(server_node_);
    navigator_.reset();
    timer_.reset();
    server_.reset();
    server_node_.reset();
    client_node_.reset();
  }
  void publish_and_finish() {
    if (handle_ && handle_->is_active()) {
      auto result = std::make_shared<Follow::Result>();
      if (handle_->is_canceling()) {
        handle_->canceled(result);
        handle_.reset();
      } else if (complete_) {
        x_ = handle_->get_goal()->path.poses.back().pose.position.x;
        handle_->succeed(result);
        handle_.reset();
      }
    }
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = server_node_->now();
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.twist.twist.linear.x = moving_ ? 0.3 : 0;
    odom_pub_->publish(odom);
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = odom.header.stamp;
    pose.header.frame_id = "map";
    pose.pose.pose.position.x = x_;
    pose.pose.pose.position.y = y_;
    pose.pose.pose.orientation.w = 1;
    if (publish_pose_) pose_pub_->publish(pose);
  }
  template<class Predicate>
  bool until(Predicate predicate, std::chrono::milliseconds timeout = 2000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      navigator_->update();
      if (predicate()) return true;
      std::this_thread::sleep_for(2ms);
    }
    return predicate();
  }
  rclcpp::Node::SharedPtr client_node_, server_node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<RobotNavigator> navigator_;
  rclcpp_action::Server<Follow>::SharedPtr server_;
  std::shared_ptr<Handle> handle_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool moving_{false}, complete_{true}, reject_{false}, publish_pose_{true};
  int cancel_count_{0};
  double x_{0}, y_{0};
};

TEST_F(RobotActionTest, SucceededResultDoesNotOpenBarrierUntilFreshPhysicalStop) {
  moving_ = true;
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return navigator_->state() == RobotNavigator::ActionState::Succeeded; }));
  EXPECT_FALSE(navigator_->edge_complete());
  EXPECT_FALSE(until([this] { return navigator_->edge_complete(); }, 100ms));
  moving_ = false;
  EXPECT_TRUE(until([this] { return navigator_->edge_complete(); }));
}

TEST_F(RobotActionTest, FreshStationaryOdometryDoesNotMakeStaleLocalizationNavigable) {
  publish_pose_ = false;
  ASSERT_TRUE(until([this] { return !navigator_->inputs_fresh(); }));
  EXPECT_TRUE(navigator_->stationary_odometry());
  EXPECT_FALSE(navigator_->ready());
  EXPECT_THROW(navigator_->follow_edge(0, 0, 1, 0), std::runtime_error);
  EXPECT_FALSE(navigator_->settled_at(0, 0));
  EXPECT_FALSE(navigator_->stop_complete());
  moving_ = true;
  ASSERT_TRUE(until([this] { return !navigator_->stationary_odometry(); }));
  moving_ = false;
  publish_pose_ = true;
  EXPECT_TRUE(until([this] { return navigator_->settled_at(0, 0); }));
}

TEST_F(RobotActionTest, StaticMapPathPosesUseLatestTransformAfterLocalizationCorrections) {
  complete_ = false;
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return handle_ != nullptr; }));
  const auto &path = handle_->get_goal()->path;
  EXPECT_EQ(path.header.frame_id, "map");
  EXPECT_GT(rclcpp::Time(path.header.stamp).nanoseconds(), 0);
  ASSERT_GE(path.poses.size(), 2U);
  for (const auto &pose : path.poses) {
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(rclcpp::Time(pose.header.stamp).nanoseconds(), 0);
  }
  EXPECT_DOUBLE_EQ(path.poses.front().pose.position.x, 0);
  EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, 1);
  navigator_->cancel();
  ASSERT_TRUE(until([this] { return navigator_->stop_complete(); }));
}

TEST_F(RobotActionTest, RejectedGoalIsTerminalFailure) {
  reject_ = true;
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return navigator_->terminal(); }));
  EXPECT_EQ(navigator_->state(), RobotNavigator::ActionState::Failed);
  EXPECT_EQ(navigator_->reason(), "goal_rejected");
  EXPECT_FALSE(navigator_->edge_complete());
}

TEST_F(RobotActionTest, CancellationBeforeGoalResponseCancelsLateOwnedGoal) {
  complete_ = false;
  navigator_->follow_edge(0, 0, 1, 0);
  navigator_->cancel();
  ASSERT_TRUE(until([this] { return navigator_->terminal(); }));
  EXPECT_EQ(cancel_count_, 1);
  EXPECT_EQ(navigator_->state(), RobotNavigator::ActionState::Cancelled);
  EXPECT_TRUE(navigator_->stopped());
  EXPECT_FALSE(navigator_->stop_complete());
  EXPECT_FALSE(until([this] { return navigator_->stop_complete(); }, 100ms));
  EXPECT_TRUE(until([this] { return navigator_->stop_complete(); }));
  EXPECT_FALSE(navigator_->edge_complete());
}

TEST_F(RobotActionTest, CancellationNeedsQuietSamplesAfterResultAndAnyLateMotion) {
  complete_ = false;
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return navigator_->state() == RobotNavigator::ActionState::Active; }));
  ASSERT_TRUE(navigator_->stopped());
  navigator_->cancel();
  ASSERT_TRUE(until([this] { return navigator_->terminal(); }));
  EXPECT_FALSE(navigator_->stop_complete());
  EXPECT_FALSE(until([this] { return navigator_->stop_complete(); }, 100ms));
  // Запоздалая команда после result прерывает даже уже начатое тихое окно.
  moving_ = true;
  ASSERT_TRUE(until([this] { return !navigator_->stopped(); }));
  moving_ = false;
  EXPECT_FALSE(until([this] { return navigator_->stop_complete(); }, 100ms));
  EXPECT_TRUE(until([this] { return navigator_->stop_complete(); }));
}

TEST_F(RobotActionTest, CancellingIdleRobotRequiresFreshQuietWindowAfterRequest) {
  ASSERT_TRUE(navigator_->stop_complete());
  navigator_->cancel();
  EXPECT_FALSE(navigator_->stop_complete());
  EXPECT_FALSE(until([this] { return navigator_->stop_complete(); }, 100ms));
  EXPECT_TRUE(until([this] { return navigator_->stop_complete(); }));
}

TEST_F(RobotActionTest, LeavingReservedEdgeCancelsGoalAndCannotOpenBarrier) {
  complete_ = false;
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return navigator_->state() == RobotNavigator::ActionState::Active; }));
  x_ = 0.3;
  y_ = 0.2;
  ASSERT_TRUE(until([this] { return navigator_->terminal() && cancel_count_ == 1; }));
  EXPECT_EQ(navigator_->reason(), "left_reserved_corridor");
  EXPECT_FALSE(navigator_->edge_complete());
}

TEST_F(RobotActionTest, MotionAndZeroWithinOneExecutorBatchResetQuietWindow) {
  navigator_->follow_edge(0, 0, 1, 0);
  ASSERT_TRUE(until([this] { return navigator_->state() == RobotNavigator::ActionState::Succeeded; }));
  until([] { return false; }, 100ms);
  timer_->cancel();
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";
  odom.header.stamp = server_node_->now();
  odom.twist.twist.linear.x = 0.3;
  odom_pub_->publish(odom);
  odom.header.stamp = server_node_->now();
  odom.twist.twist.linear.x = 0;
  odom_pub_->publish(odom);
  // Здесь намеренно обрабатываются callbacks без navigator.update между сообщениями.
  const auto deadline = std::chrono::steady_clock::now() + 30ms;
  while (std::chrono::steady_clock::now() < deadline) {
    executor_.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  timer_->reset();
  EXPECT_FALSE(until([this] { return navigator_->edge_complete(); }, 110ms));
  EXPECT_TRUE(until([this] { return navigator_->edge_complete(); }));
}
}  // namespace

TEST(FleetOnlineQueue, AppendPreservesLoadedJobAndRejectsDuplicatesAtomically) {
  auto initial = jobs();
  initial.resize(1);
  FleetJobQueue queue(initial);
  queue.release(0);
  queue.assign("first", "robot_1");
  queue.mark_picked("first", "robot_1", 1);
  auto added = initial.front();
  added.id = "new";
  added.release_time = 2;
  queue.append({added});
  EXPECT_EQ(queue.find("first").state, JobState::Picked);
  EXPECT_EQ(queue.owner("first"), "robot_1");
  EXPECT_DOUBLE_EQ(queue.find("first").picked_time, 1);
  auto another = added;
  another.id = "another";
  EXPECT_THROW(queue.append({another, added}), std::invalid_argument);
  EXPECT_EQ(queue.jobs().size(), 2U);
  queue.release(2);
  EXPECT_EQ(queue.available_jobs().size(), 1U);
}

TEST(FleetOnlineQueue, SharedStationsAreQueuedButOpposingDeliveriesShareABatch) {
  auto input = jobs();
  auto opposite = input.front();
  opposite.id = "opposite";
  std::swap(opposite.pickup, opposite.dropoff);
  input.push_back(opposite);
  FleetJobQueue queue(input);
  queue.release(0);
  auto batch = queue.station_batch();
  ASSERT_EQ(batch.size(), 2U);
  EXPECT_EQ(batch[0]->id, "first");
  EXPECT_EQ(batch[1]->id, "opposite");
  queue.assign("first", "robot_1");
  queue.mark_picked("first", "robot_1", 1);
  queue.mark_delivered("first", "robot_1", 2);
  batch = queue.station_batch();
  ASSERT_EQ(batch.size(), 2U);
  EXPECT_EQ(batch[0]->id, "opposite");
  EXPECT_EQ(batch[1]->id, "second");
}

TEST(FleetOnlineQueue, NavigationRequiresRequestedRobotAndCompletesWithoutCargo) {
  auto job = jobs().front();
  job.pickup = job.dropoff;
  job.pickup_service = job.dropoff_service = 0;
  FleetJobQueue queue;
  queue.append({job}, {{job.id, {true, "robot_1"}}});
  queue.release(0);
  EXPECT_THROW(queue.assign(job.id, "robot_2"), std::invalid_argument);
  queue.assign(job.id, "robot_1");
  EXPECT_THROW(queue.mark_arrived(job.id, "robot_2", 1), std::invalid_argument);
  EXPECT_THROW(queue.mark_arrived(job.id, "robot_1", -1), std::invalid_argument);
  queue.mark_arrived(job.id, "robot_1", 1);
  EXPECT_TRUE(queue.all_terminal());
  EXPECT_DOUBLE_EQ(queue.find(job.id).delivered_time, 1);
  EXPECT_THROW(queue.mark_arrived(job.id, "robot_1", 2), std::invalid_argument);
  FleetJobQueue delivery(jobs());
  delivery.release(0);
  delivery.assign("first", "robot_1");
  EXPECT_THROW(delivery.mark_arrived("first", "robot_1", 1), std::invalid_argument);
}

TEST(FleetOnlineQueue, SameRequestedRobotTasksAreSerialized) {
  auto a = jobs().front();
  a.pickup = a.dropoff;
  a.pickup_service = a.dropoff_service = 0;
  auto b = a;
  b.id = "second";
  b.pickup = b.dropoff = "another_station";
  FleetJobQueue queue;
  queue.append({a, b}, {{a.id, {true, "robot_1"}}, {b.id, {true, "robot_1"}}});
  queue.release(0);
  ASSERT_EQ(queue.station_batch().size(), 1U);
  queue.assign(a.id, "robot_1");
  queue.mark_arrived(a.id, "robot_1", 1);
  ASSERT_EQ(queue.station_batch().size(), 1U);
  EXPECT_EQ(queue.station_batch().front()->id, b.id);
}
