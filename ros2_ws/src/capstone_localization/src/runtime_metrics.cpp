#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
std::vector<std::string> split(const std::string &line) {
  std::vector<std::string> fields;
  std::istringstream input(line);
  std::string value;
  while (std::getline(input, value, ',')) fields.push_back(value);
  return fields;
}
double number(const std::string &value) {
  std::size_t used = 0;
  const double result = std::stod(value, &used);
  if (used != value.size() || !std::isfinite(result)) throw std::runtime_error("invalid numeric field");
  return result;
}
std::int64_t integer(const std::string &value) {
  std::size_t used = 0;
  const auto result = std::stoll(value, &used);
  if (used != value.size()) throw std::runtime_error("invalid timestamp");
  return result;
}
struct Series {
  std::vector<double> duration, age, source_gap, wall_gap;
  std::size_t over_budget = 0, source_gaps_over_period = 0, wall_gaps_over_period = 0;
  std::size_t accepted = 0, fallback = 0, negative_ages = 0, resets = 0;
  std::size_t missing_source_ticks = 0;
  double budget = 0;
  std::int64_t previous_stamp = 0, previous_steady = 0;
  bool seen = false;
  std::map<std::string, std::size_t> outcomes;
};
struct TimingRow {
  std::string event;
  std::int64_t stamp, steady;
};
using Sources = std::map<std::string, std::map<std::int64_t, std::vector<std::int64_t>>>;
struct Path {
  const char *name, *source, *target;
  double budget_us;
};
constexpr Path paths[] = {
    {"wheel_to_callback", "wheel_source_publish", "wheel_callback", 20000.},
    {"scan_to_callback", "scan_source_publish", "scan_callback", 100000.},
    {"wheel_to_odom_receive", "wheel_source_publish", "odom_receive", 20000.},
    {"wheel_to_pose_receive", "wheel_source_publish", "pose_receive", 100000.}};
void distribution(std::vector<double> values) {
  if (values.empty()) { std::cout << "null"; return; }
  std::sort(values.begin(), values.end());
  auto p = [&](double percentile) {
    const double position = percentile * (values.size() - 1);
    const auto low = static_cast<std::size_t>(position);
    const auto high = std::min(low + 1, values.size() - 1);
    return values[low] + (position - low) * (values[high] - values[low]);
  };
  std::cout << "{\"p50\":" << p(.5) << ",\"p95\":" << p(.95)
            << ",\"p99\":" << p(.99) << ",\"max\":" << values.back() << '}';
}
void quoted(const std::string &value) {
  std::cout << '"';
  for (const char c : value) {
    if (c == '"' || c == '\\') std::cout << '\\';
    if (static_cast<unsigned char>(c) < 32) throw std::runtime_error("invalid event label");
    std::cout << c;
  }
  std::cout << '"';
}
}  // пространство имён

int main(int argc, char **argv) {
  try {
    if (argc < 2) throw std::runtime_error("Usage: localization_runtime_metrics TELEMETRY.csv [TELEMETRY.csv ...]");
    std::map<std::string, Series> series;
    Sources sources;
    std::vector<TimingRow> targets;
    std::set<int> source_files, callback_files, observer_files;
    const std::string header = "event,source_stamp_ns,received_sim_ns,steady_ns,duration_us,budget_us,outcome,accepted,fallback";
    for (int file = 1; file < argc; ++file) {
      std::ifstream input(argv[file]);
      if (!input) throw std::runtime_error(std::string("cannot open ") + argv[file]);
      std::string line;
      if (!std::getline(input, line)) throw std::runtime_error("empty telemetry file");
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line != header) throw std::runtime_error("unsupported telemetry header");
      // Границы файлов разделяют процессы или прогоны, а не обозначают временной пропуск.
      for (auto &[name, value] : series) value.seen = false;
      while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        auto fields = split(line);
        if (fields.size() != 9 || fields[0].empty()) throw std::runtime_error("invalid telemetry row");
        const auto stamp = integer(fields[1]), received = integer(fields[2]), steady = integer(fields[3]);
        const auto duration = number(fields[4]), budget = number(fields[5]);
        if (duration < 0 || budget <= 0 || steady < 0) throw std::runtime_error("invalid duration/budget");
        if ((fields[7] != "0" && fields[7] != "1") || (fields[8] != "0" && fields[8] != "1"))
          throw std::runtime_error("invalid boolean telemetry flag");
        const auto &event = fields[0];
        if (event == "wheel_source_publish" || event == "scan_source_publish") {
          sources[event][stamp].push_back(steady);
          source_files.insert(file);
        } else if (event == "wheel_callback" || event == "scan_callback" ||
                   event == "odom_receive" || event == "pose_receive") {
          targets.push_back({event, stamp, steady});
          if (event == "wheel_callback" || event == "scan_callback") callback_files.insert(file);
          else observer_files.insert(file);
        }
        auto &s = series[fields[0]];
        if (s.budget && s.budget != budget) throw std::runtime_error("mixed event budgets");
        s.budget = budget;
        const bool interval_missing = fields[6] == "sensor_not_received_before_output";
        if (!interval_missing) s.duration.push_back(duration);
        s.age.push_back((received - stamp) / 1e6);
        s.negative_ages += received < stamp;
        s.over_budget += duration > budget;
        s.accepted += fields[7] == "1";
        s.fallback += fields[8] == "1";
        ++s.outcomes[fields[6]];
        if (s.seen) {
          if (steady < s.previous_steady) throw std::runtime_error("steady timestamps regressed");
          const double wall_gap = (steady - s.previous_steady) / 1e6;
          s.wall_gap.push_back(wall_gap);
          s.wall_gaps_over_period += wall_gap > budget / 1000. + 1e-6;
          if (stamp > s.previous_stamp) {
            const double source_gap = (stamp - s.previous_stamp) / 1e6;
            s.source_gap.push_back(source_gap);
            s.source_gaps_over_period += source_gap > budget / 1000. + 1e-6;
            if (source_gap >= budget / 1000. * 1.5)
              s.missing_source_ticks += static_cast<std::size_t>(std::llround(source_gap / (budget / 1000.))) - 1;
          } else if (stamp < s.previous_stamp) {
            ++s.resets;
          }
        }
        s.previous_stamp = stamp; s.previous_steady = steady; s.seen = true;
      }
    }
    if (series.empty()) throw std::runtime_error("no telemetry samples");
    // Потоки узла и наблюдателя A/B нужно сопоставлять по отдельности с одной и той же
    // записью источника; их смешивание даёт бессмысленные значения задержки.
    if (!sources.empty() && (source_files.size() != 1 || callback_files.size() > 1 ||
                             observer_files.size() > 1))
      throw std::runtime_error("one-host paths require one source file, one method callback file and one observer file");
    for (auto &[event, stamps] : sources)
      for (auto &[stamp, times] : stamps) std::sort(times.begin(), times.end());
    std::cout << std::setprecision(17)
      << "{\"schema\":1,\"timing_basis\":\"steady callback duration; ROS simulation source age; optional one-host monotonic source joins\","
      << "\"limits\":\"Simulation ages are not one-way wall transport latency. Matched observed intervals measure sensor-receipt to output-receipt at one observer, excluding transport before sensor reception. Samples without prior sensor receipt are excluded from duration percentiles. Wall gaps depend on simulator speed. Missing source ticks describe observed timestamp gaps, not proof of transport loss. Callback timing excludes telemetry CSV I/O.\",\"events\":{";
    bool first = true;
    for (const auto &[name, s] : series) {
      if (!first) std::cout << ',';
      first = false;
      quoted(name);
      std::cout << ":{\"samples\":" << s.age.size() << ",\"duration_samples\":" << s.duration.size()
                << ",\"budget_ms\":" << s.budget / 1000.
                << ",\"duration_us\":";
      distribution(s.duration);
      std::cout << ",\"callback_us\":";
      if (name.find("_callback") != std::string::npos) distribution(s.duration);
      else std::cout << "null";
      std::cout << ",\"source_age_sim_ms\":"; distribution(s.age);
      std::cout << ",\"source_gap_sim_ms\":"; distribution(s.source_gap);
      std::cout << ",\"arrival_gap_steady_ms\":"; distribution(s.wall_gap);
      std::cout << ",\"callback_budget_overruns\":" << s.over_budget
                << ",\"source_gaps_over_nominal_period\":" << s.source_gaps_over_period
                << ",\"observed_missing_source_ticks\":" << s.missing_source_ticks
                << ",\"wall_gaps_over_nominal_period\":" << s.wall_gaps_over_period
                << ",\"negative_source_age_samples\":" << s.negative_ages
                << ",\"clock_rewinds\":" << s.resets
                << ",\"accepted\":" << s.accepted << ",\"fallback\":" << s.fallback
                << ",\"outcomes\":{";
      bool first_outcome = true;
      for (const auto &[outcome, count] : s.outcomes) {
        if (!first_outcome) std::cout << ',';
        first_outcome = false;
        quoted(outcome); std::cout << ':' << count;
      }
      std::cout << "}}";
    }
    std::cout << "},\"one_host_paths\":{\"available\":" << (sources.empty() ? "false" : "true")
              << ",\"clock_requirement\":\"Source, node and observer must share the same Linux kernel CLOCK_MONOTONIC epoch; no cross-host claim. Use one source capture with one method node and its observer.\","
              << "\"join_rule\":\"Equal source header stamp and latest causal source steady timestamp <= target steady timestamp; repeated simulation stamps after clock reset remain separate.\","
              << "\"measurement\":\"Source timestamp is captured immediately before ROS publish. Callback target is callback entry, including DDS/executor queueing. Receive target is observer callback entry, including computation and output delivery. Unmatched targets are counted and excluded from percentiles; source samples without target are not proof of transport loss (pose intentionally runs slower than wheels).\",\"paths\":{";
    bool first_path = true;
    for (const auto &path : paths) {
      if (!first_path) std::cout << ',';
      first_path = false;
      quoted(path.name);
      std::vector<double> delays;
      std::set<std::pair<std::int64_t, std::int64_t>> matched_sources;
      std::size_t missing_stamp = 0, noncausal = 0, over_budget = 0, source_samples = 0;
      const auto source = sources.find(path.source);
      if (source != sources.end())
        for (const auto &[stamp, times] : source->second) source_samples += times.size();
      for (const auto &target : targets) {
        if (target.event != path.target) continue;
        if (source == sources.end()) { ++missing_stamp; continue; }
        const auto stamp = source->second.find(target.stamp);
        if (stamp == source->second.end()) { ++missing_stamp; continue; }
        auto causal = std::upper_bound(stamp->second.begin(), stamp->second.end(), target.steady);
        if (causal == stamp->second.begin()) { ++noncausal; continue; }
        --causal;
        const auto delay = (target.steady - *causal) / 1000.;
        delays.push_back(delay);
        matched_sources.insert({target.stamp, *causal});
        over_budget += delay > path.budget_us;
      }
      std::cout << ":{\"source_samples\":" << source_samples
                << ",\"target_samples\":" << delays.size() + missing_stamp + noncausal
                << ",\"matched\":" << delays.size()
                << ",\"unmatched_missing_source_stamp\":" << missing_stamp
                << ",\"unmatched_no_causal_source\":" << noncausal
                << ",\"source_samples_without_target\":" << source_samples - matched_sources.size()
                << ",\"budget_ms\":" << path.budget_us / 1000.
                << ",\"budget_overruns\":" << over_budget << ",\"latency_us\":";
      distribution(delays);
      std::cout << '}';
    }
    std::cout << "}}}\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
