#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <dds/dds.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
template <typename Gid>
std::string gid_string(const Gid &gid) {
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  for (std::size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i)
    result << std::setw(2) << (i < std::size(gid) ? static_cast<unsigned int>(gid[i]) : 0U);
  return result.str();
}
void quoted(std::ostream &out, const std::string &value) {
  out << '"';
  for (const unsigned char c : value) {
    if (c == '\\' || c == '"') out << '\\' << c;
    else if (c < 32) out << "\\u00" << std::hex << std::setw(2) << std::setfill('0') << int(c) << std::dec;
    else out << c;
  }
  out << '"';
}
std::string node_name(const rclcpp::TopicEndpointInfo &info) {
  const auto ns = info.node_namespace();
  return (ns == "/" ? ns : ns + "/") + info.node_name();
}
struct Endpoint {
  std::string node, type, gid;
  int reliability, durability;
};
struct EdgeSamples {
  std::size_t transforms = 0;
  std::int64_t first_stamp = 0, last_stamp = 0;
};
using EndpointMap = std::map<std::string, Endpoint>;
void discover(rclcpp::Node &node, const std::string &topic, bool subscriptions, EndpointMap &result) {
  const auto infos = subscriptions ? node.get_subscriptions_info_by_topic(topic) :
                                     node.get_publishers_info_by_topic(topic);
  for (const auto &info : infos) {
    const auto qos = info.qos_profile().get_rmw_qos_profile();
    const auto gid = gid_string(info.endpoint_gid());
    result[gid] = {node_name(info), info.topic_type(), gid,
                   static_cast<int>(qos.reliability), static_cast<int>(qos.durability)};
  }
}
void endpoints_json(std::ostream &out, const EndpointMap &endpoints) {
  out << '[';
  bool first = true;
  for (const auto &[gid, endpoint] : endpoints) {
    if (!first) out << ',';
    first = false;
    out << "{\"node\":"; quoted(out, endpoint.node);
    out << ",\"gid\":"; quoted(out, gid);
    out << ",\"topic_type\":"; quoted(out, endpoint.type);
    out << ",\"rmw_reliability_enum\":" << endpoint.reliability
        << ",\"rmw_durability_enum\":" << endpoint.durability << '}';
  }
  out << ']';
}
}  // пространство имён

int main(int argc, char **argv) {
  try {
    if (argc != 2) throw std::invalid_argument("Usage: tf_gid_audit OUTPUT.json");
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"use_sim_time", true}});
    auto node = std::make_shared<rclcpp::Node>("g1_tf_gid_auditor", options);
    // Cyclone RMW 2.2.4 сохраняет дескриптор экземпляра публикации в MessageInfo,
    // а endpoint_gid графа содержит DDS GUID. Сопоставляем их через публичный встроенный
    // считыватель DCPSPublication, не обращаясь к внутренним структурам RMW.
    const auto domain = std::getenv("ROS_DOMAIN_ID") ? std::stoi(std::getenv("ROS_DOMAIN_ID")) : 0;
    const auto participant = dds_create_participant(domain, nullptr, nullptr);
    if (participant < 0) throw std::runtime_error("cannot create DDS audit participant");
    const auto builtin = dds_create_reader(participant, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr);
    if (builtin < 0) throw std::runtime_error("cannot create builtin publication reader");
    std::map<std::string, std::string> handle_to_guid;
    const auto discover_native = [&] {
      dds_builtintopic_endpoint_t *samples[64] = {};
      dds_sample_info_t infos[64];
      const int count = dds_take(builtin, reinterpret_cast<void **>(samples), infos, 64, 64);
      for (int index = 0; index < count; ++index) {
        if (!infos[index].valid_data) continue;
        rmw_gid_t encoded_handle{};
        std::memcpy(encoded_handle.data, &infos[index].instance_handle, sizeof(infos[index].instance_handle));
        handle_to_guid[gid_string(encoded_handle.data)] = gid_string(samples[index]->key.v);
      }
      if (count > 0) dds_return_loan(builtin, reinterpret_cast<void **>(samples), count);
    };
    const auto resolved_gid = [&](const std::string &raw) {
      const auto found = handle_to_guid.find(raw);
      return found == handle_to_guid.end() ? raw : found->second;
    };
    std::map<std::string, std::map<std::string, EdgeSamples>> edges;
    std::map<std::string, std::size_t> message_gids;
    bool capture = false;
    auto subscription = node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100).best_effort(),
        [&](tf2_msgs::msg::TFMessage::ConstSharedPtr message, const rclcpp::MessageInfo &info) {
          if (!capture) return;
          const auto gid = gid_string(info.get_rmw_message_info().publisher_gid.data);
          ++message_gids[gid];
          for (const auto &transform : message->transforms) {
            const auto edge = transform.header.frame_id + "->" + transform.child_frame_id;
            auto &samples = edges[edge][gid];
            const auto stamp = rclcpp::Time(transform.header.stamp).nanoseconds();
            if (samples.transforms++ == 0) samples.first_stamp = stamp;
            samples.last_stamp = stamp;
          }
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto spin_for = [&](std::chrono::milliseconds duration) {
      const auto until = std::chrono::steady_clock::now() + duration;
      while (rclcpp::ok() && std::chrono::steady_clock::now() < until) {
        discover_native();
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    };
    spin_for(std::chrono::milliseconds(1000));
    EndpointMap tf_publishers, clock_publishers, cmd_publishers, gt_subscribers;
    const auto discovery = [&] {
      discover(*node, "/tf", false, tf_publishers);
      discover(*node, "/clock", false, clock_publishers);
      discover(*node, "/cmd_vel", false, cmd_publishers);
      discover(*node, "/evaluation/ground_truth", true, gt_subscribers);
    };
    discovery();
    discover_native();
    const auto start = std::chrono::steady_clock::now();
    capture = true;
    spin_for(std::chrono::milliseconds(5000));
    capture = false;
    const auto stop = std::chrono::steady_clock::now();
    discovery();

    std::ofstream output(argv[1]);
    if (!output) throw std::runtime_error("cannot open output JSON");
    output << std::setprecision(17)
      << "{\"schema\":1,\"audit\":\"C++ rclcpp MessageInfo publisher_gid matched to discovery endpoint_gid\","
      << "\"cyclone_gid_translation\":\"RMW 2.2.4 MessageInfo carries a publication instance handle. Public Cyclone DCPSPublication sample instance_handle maps it to key DDS GUID; that GUID is matched to graph endpoint_gid. No private RMW memory layout is used.\","
      << "\"limits\":\"Observed ownership applies to this five-second live window. Registered endpoints without observed messages do not prove competing TF publication. This observer publishes no TF, motion commands or ground truth.\","
      << "\"domain_id\":";
    quoted(output, std::getenv("ROS_DOMAIN_ID") ? std::getenv("ROS_DOMAIN_ID") : "default");
    output << ",\"capture_start_steady_ns\":" << std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count()
           << ",\"capture_stop_steady_ns\":" << std::chrono::duration_cast<std::chrono::nanoseconds>(stop.time_since_epoch()).count()
           << ",\"capture_wall_seconds\":" << std::chrono::duration<double>(stop-start).count()
           << ",\"registered_tf_publishers\":";
    endpoints_json(output, tf_publishers);
    output << ",\"clock_publishers\":"; endpoints_json(output, clock_publishers);
    output << ",\"cmd_vel_publishers\":"; endpoints_json(output, cmd_publishers);
    output << ",\"ground_truth_subscribers\":"; endpoints_json(output, gt_subscribers);
    output << ",\"observed_tf_publisher_messages\":[";
    bool first = true;
    for (const auto &[gid, count] : message_gids) {
      if (!first) output << ',';
      first = false;
      output << "{\"gid\":"; quoted(output, gid);
      output << ",\"discovery_endpoint_gid\":"; quoted(output, resolved_gid(gid));
      output << ",\"messages\":" << count << ",\"discovered_node\":";
      quoted(output, tf_publishers.count(resolved_gid(gid)) ? tf_publishers.at(resolved_gid(gid)).node : "UNRESOLVED_GID");
      output << '}';
    }
    output << "],\"edges\":{";
    first = true;
    bool correct = true;
    for (const auto &[edge, owners] : edges) {
      if (!first) output << ',';
      first = false;
      quoted(output, edge);
      output << ":{\"observed_publisher_count\":" << owners.size() << ",\"publishers\":[";
      bool first_owner = true;
      for (const auto &[gid, samples] : owners) {
        if (!first_owner) output << ',';
        first_owner = false;
        output << "{\"gid\":"; quoted(output, gid);
        output << ",\"discovery_endpoint_gid\":"; quoted(output, resolved_gid(gid));
        output << ",\"discovered_node\":";
        quoted(output, tf_publishers.count(resolved_gid(gid)) ? tf_publishers.at(resolved_gid(gid)).node : "UNRESOLVED_GID");
        output << ",\"transforms\":" << samples.transforms
               << ",\"first_source_stamp_ns\":" << samples.first_stamp
               << ",\"last_source_stamp_ns\":" << samples.last_stamp << '}';
      }
      output << "]}";
    }
    for (const auto &required : {"map->odom", "odom->base_link"}) {
      const auto found = edges.find(required);
      correct &= found != edges.end() && found->second.size() == 1 &&
                 tf_publishers.count(resolved_gid(found->second.begin()->first)) == 1;
    }
    output << "},\"one_observed_owner_per_required_edge\":" << (correct ? "true" : "false") << "}\n";
    output.close();
    dds_delete(participant);
    executor.remove_node(node);
    subscription.reset(); node.reset(); rclcpp::shutdown();
    return correct ? 0 : 2;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
