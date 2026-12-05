// Offline benchmark of G3 methods A (classical) and B (learned CNN + A*) on the synthetic G3
// scenarios (no ROS graph needed):
//   ros2 run capstone_planning planning_benchmark [repetitions] [--model <path.onnx>] [--threads 1] [--csv <out.csv>]
// Prints a Markdown table: status, latency p50/p95/p99 (cost map + inference + search), deadline
// misses (> 200 ms), fallbacks, expanded nodes, path length, min / 5th percentile clearance, and
// the A* vs Dijkstra cost check on the same cost.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "capstone_planning/cost_map.hpp"
#include "capstone_planning/learned_cost.hpp"
#include "capstone_planning/map_fusion.hpp"
#include "capstone_planning/planner.hpp"
#include "capstone_planning/scenarios.hpp"

namespace {

using namespace capstone_planning;

constexpr double kDeadlineMs = 200.0;

double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const double pos = q * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(pos));
  const auto hi = std::min(v.size() - 1, lo + 1);
  return v[lo] + (pos - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

struct Row {
  std::string scenario;
  std::string method;
  std::string status;
  bool expected_path = true;
  int repetitions = 0;
  int deadline_misses = 0;
  int fallbacks = 0;
  double total_p50 = 0.0;
  double total_p95 = 0.0;
  double total_p99 = 0.0;
  double map_p50 = 0.0;
  double infer_p50 = 0.0;
  std::size_t astar_expanded = 0;
  std::size_t dijkstra_expanded = 0;
  bool same_cost = true;
  bool success = false;
  double length = 0.0;
  double min_clearance = 0.0;
  double p5_clearance = 0.0;
};

std::string csv_escape(const std::string &s) {
  if (s.find_first_of(",\"\n") == std::string::npos) return s;
  std::string out = "\"";
  for (char c : s) out += (c == '"') ? "\"\"" : std::string(1, c);
  out += "\"";
  return out;
}

Row run_one(const scenarios::Scenario &s, int repetitions, const CostParams &base_params,
            CostModel *model, int &failures) {
  Row row;
  row.scenario = s.name;
  row.method = model ? "learned" : "classical";
  row.expected_path = s.expect_path;
  row.repetitions = repetitions;

  std::vector<double> total_ms, map_ms, infer_ms;
  total_ms.reserve(repetitions);
  map_ms.reserve(repetitions);
  infer_ms.reserve(repetitions);

  PlannedPath astar, dijkstra;
  const double now = 100.0;

  for (int r = 0; r < repetitions; ++r) {
    const auto t0 = std::chrono::steady_clock::now();
    const FusedMap fused = fuse_maps(s.static_map, s.local.width > 0 ? &s.local : nullptr, s.map_from_local);

    CostParams params = base_params;
    std::vector<double> extra;
    const std::vector<double> *extra_ptr = nullptr;
    double inf_ms = 0.0;

    if (model != nullptr) {
      try {
        ObservationHistory history(model->info().history_period);
        for (int k = LearnedLayout::kHistory - 1; k >= 0; --k) {
          history.push(now - static_cast<double>(k) * model->info().history_period, fused);
        }
        LearnedLayout layout;
        layout.block = model->info().block;
        layout.history_period = model->info().history_period;
        const auto ti0 = std::chrono::steady_clock::now();
        int h = 0, w = 0;
        const auto input = build_input(fused, now, history, model->info().history, layout, h, w);
        const auto out = model->run(input, h, w);
        extra = extra_cost_from_output(out, w, h, fused.grid, fused.observed_area, layout.block,
                                       model->info().unobserved_prior, model->info().max_extra_cost);
        const auto ti1 = std::chrono::steady_clock::now();
        inf_ms = std::chrono::duration<double, std::milli>(ti1 - ti0).count();
        params.observed_weight = 0.0;
        extra_ptr = &extra;
      } catch (...) {
        ++row.fallbacks;
        extra_ptr = nullptr;
      }
    }

    const CostMap map(fused, params, extra_ptr);
    const auto t1 = std::chrono::steady_clock::now();
    astar = plan_path(map, s.start, s.goal);
    const auto t2 = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double, std::milli>(t2 - t0).count();
    if (elapsed > kDeadlineMs) ++row.deadline_misses;
    map_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    infer_ms.push_back(inf_ms);
    total_ms.push_back(elapsed);

    if (r == 0) {
      SearchOptions reference;
      reference.use_heuristic = false;
      dijkstra = plan_path(map, s.start, s.goal, reference);
    }
  }

  const bool ok = (astar.status == PlanStatus::kSuccess) == s.expect_path;
  const bool same_cost = astar.status == dijkstra.status &&
                         (astar.status != PlanStatus::kSuccess || std::abs(astar.cost - dijkstra.cost) < 1e-9);
  failures += (ok && same_cost) ? 0 : 1;

  row.status = to_string(astar.status);
  row.total_p50 = percentile(total_ms, 0.50);
  row.total_p95 = percentile(total_ms, 0.95);
  row.total_p99 = percentile(total_ms, 0.99);
  row.map_p50 = percentile(map_ms, 0.50);
  row.infer_p50 = percentile(infer_ms, 0.50);
  row.astar_expanded = astar.expanded;
  row.dijkstra_expanded = dijkstra.expanded;
  row.same_cost = same_cost;
  row.success = astar.status == PlanStatus::kSuccess;
  row.length = astar.length;
  row.min_clearance = astar.min_clearance;
  row.p5_clearance = astar.p5_clearance;
  return row;
}

void print_table(const std::vector<Row> &rows, bool show_infer) {
  if (show_infer) {
    std::printf("| scenario | method | status | total ms p50 / p95 / p99 | infer ms p50 | deadline misses | "
                "A* / Dijkstra expanded | A*=D | length, m | min / p5 clearance, m |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|\n");
  } else {
    std::printf("| scenario | status | expected path | total ms p50 / p95 / p99 | cost map ms p50 | A* expanded | "
                "Dijkstra expanded | A* = Dijkstra cost | length, m | min / p5 clearance, m |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|\n");
  }
  for (const auto &r : rows) {
    char len_buf[32] = "-";
    char clr_buf[64] = "-";
    if (r.success) {
      std::snprintf(len_buf, sizeof(len_buf), "%.2f", r.length);
      std::snprintf(clr_buf, sizeof(clr_buf), "%.3f / %.3f", r.min_clearance, r.p5_clearance);
    }
    if (show_infer) {
      std::printf("| %s | %s | %s | %.2f / %.2f / %.2f | %.2f | %d | %zu / %zu | %s | %s | %s |\n",
                  r.scenario.c_str(), r.method.c_str(), r.status.c_str(),
                  r.total_p50, r.total_p95, r.total_p99, r.infer_p50, r.deadline_misses,
                  r.astar_expanded, r.dijkstra_expanded, r.same_cost ? "yes" : "NO", len_buf, clr_buf);
    } else {
      std::printf("| %s | %s | %s | %.2f / %.2f / %.2f | %.2f | %zu | %zu | %s | %s | %s |\n",
                  r.scenario.c_str(), r.status.c_str(), r.expected_path ? "yes" : "no",
                  r.total_p50, r.total_p95, r.total_p99, r.map_p50,
                  r.astar_expanded, r.dijkstra_expanded, r.same_cost ? "yes" : "NO", len_buf, clr_buf);
    }
  }
}

void write_csv(const std::string &path, const std::vector<Row> &rows) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open CSV output: " + path);
  out << "scenario,method,status,expected_path,repetitions,deadline_misses,fallback_count,"
         "total_ms_p50,total_ms_p95,total_ms_p99,cost_map_ms_p50,infer_ms_p50,"
         "astar_expanded,dijkstra_expanded,astar_eq_dijkstra,length_m,min_clearance_m,p5_clearance_m\n";
  for (const auto &r : rows) {
    out << csv_escape(r.scenario) << ',' << r.method << ',' << r.status << ','
        << (r.expected_path ? 1 : 0) << ',' << r.repetitions << ',' << r.deadline_misses << ','
        << r.fallbacks << ',' << r.total_p50 << ',' << r.total_p95 << ',' << r.total_p99 << ','
        << r.map_p50 << ',' << r.infer_p50 << ',' << r.astar_expanded << ',' << r.dijkstra_expanded << ','
        << (r.same_cost ? 1 : 0) << ',';
    if (r.success) {
      out << r.length << ',' << r.min_clearance << ',' << r.p5_clearance;
    } else {
      out << ",,";
    }
    out << '\n';
  }
}

}  // namespace

int main(int argc, char **argv) {
  int repetitions = 50;
  int threads = 1;
  std::string model_path;
  std::string csv_path;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--reps" && i + 1 < argc) {
      repetitions = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--model" && i + 1 < argc) {
      model_path = argv[++i];
    } else if (arg == "--threads" && i + 1 < argc) {
      threads = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg[0] != '-') {
      repetitions = std::max(1, std::atoi(argv[i]));
    } else {
      std::fprintf(stderr, "Usage: planning_benchmark [repetitions] [--model <path.onnx>] [--threads 1] [--csv <out.csv>]\n");
      return 2;
    }
  }

  std::unique_ptr<CostModel> model;
  if (!model_path.empty()) {
    try {
      model = std::make_unique<CostModel>(model_path, threads);
    } catch (const std::exception &e) {
      std::fprintf(stderr, "Failed to load model %s: %s\n", model_path.c_str(), e.what());
      return 1;
    }
  }

  const CostParams params;
  std::printf("G3 offline benchmark: %s, %d repetitions, robot_radius %.3f m + margin %.3f m, threads=%d\n\n",
              model ? "Method A (classical) vs Method B (learned)" : "Method A (classical)",
              repetitions, params.robot_radius, params.inflation_margin, threads);

  int failures = 0;
  std::vector<Row> rows;
  const auto all_scenarios = scenarios::all();
  for (const auto &s : all_scenarios) {
    rows.push_back(run_one(s, repetitions, params, nullptr, failures));
    if (model) {
      rows.push_back(run_one(s, repetitions, params, model.get(), failures));
    }
  }

  print_table(rows, model != nullptr);
  if (!csv_path.empty()) {
    write_csv(csv_path, rows);
    std::printf("\nCSV written to %s\n", csv_path.c_str());
  }
  return failures == 0 ? 0 : 1;
}
