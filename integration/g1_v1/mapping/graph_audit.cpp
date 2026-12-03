#include <karto_sdk/Mapper.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

int main(int argc, char ** argv)
{
  if (argc != 3) { std::cerr << "graph_audit INPUT.posegraph OUTPUT.json\n"; return 2; }
  karto::Mapper mapper;
  mapper.LoadFromFile(argv[1]);
  const auto graph = mapper.GetGraph();
  if (!graph) return 3;
  std::size_t vertices = 0;
  for (const auto & group : graph->GetVertices()) vertices += group.second.size();
  std::size_t nonconsecutive = 0, temporal = 0;
  int max_span = 0;
  double max_seconds = 0.;
  std::ofstream output(argv[2]);
  output << std::setprecision(12);
  output << "{\n  \"schema\":1,\n  \"evidence_kind\":\"serialized_graph_inspection\",\n"
    "  \"actual_TryCloseLoop_events_proven\":false,\n"
    "  \"caveat\":\"Nonconsecutive constraints may also come from LinkNearChains; use fresh FireEndLoopClosure logs for actual loop-closing events.\",\n"
    "  \"vertices\":" << vertices << ",\n  \"edges\":" << graph->GetEdges().size()
    << ",\n  \"nonconsecutive_constraints\":[";
  bool comma = false;
  for (const auto edge : graph->GetEdges()) {
    const auto a = edge->GetSource()->GetObject();
    const auto b = edge->GetTarget()->GetObject();
    const int span = std::abs(a->GetStateId() - b->GetStateId());
    const double seconds = std::abs(a->GetTime() - b->GetTime());
    max_span = std::max(max_span, span);
    max_seconds = std::max(max_seconds, seconds);
    if (span <= 1) continue;
    ++nonconsecutive;
    if (seconds >= 30.) ++temporal;
    const auto p = a->GetCorrectedPose();
    const auto q = b->GetCorrectedPose();
    if (comma) output << ',';
    comma = true;
    output << "\n    {\"source\":" << a->GetStateId() << ",\"target\":" << b->GetStateId()
      << ",\"scan_time_span_s\":" << seconds
      << ",\"corrected_source_xy\":[" << p.GetX() << ',' << p.GetY()
      << "],\"corrected_target_xy\":[" << q.GetX() << ',' << q.GetY() << "]}";
  }
  output << "\n  ],\n  \"nonconsecutive_constraint_count\":" << nonconsecutive
    << ",\n  \"nonconsecutive_with_30s_span\":" << temporal
    << ",\n  \"maximum_state_id_span\":" << max_span
    << ",\n  \"maximum_scan_time_span_s\":" << max_seconds << "\n}\n";
  std::cout << "vertices=" << vertices << " edges=" << graph->GetEdges().size()
    << " nonconsecutive=" << nonconsecutive << " span30s=" << temporal << '\n';
}
