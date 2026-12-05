#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

namespace capstone_sim_rgbd {

// S4 depth degradation (README, scenario family S4), applied inside the simulator to the registered
// 32FC1 depth image before it is published. During [start_s, end_s) of simulation time:
//  - every valid pixel gets Gaussian noise with sigma = sigma0_m + sigma_rel * depth;
//  - `holes` rectangles of hole_size * width by hole_size * height pixels, at random positions in
//    every frame, become NaN (no measurement, docs/INTERFACES.md);
//  - each remaining pixel is lost with probability pixel_dropout.
// The random stream depends only on `seed` and the frame index, so a run is reproducible.
// A whole frame is never dropped: a sensor outage belongs to the separate fault trials.
struct DepthDegradation {
  double start_s = 0.0;
  double end_s = 0.0;
  double sigma0_m = 0.0;
  double sigma_rel = 0.0;
  double pixel_dropout = 0.0;
  int holes = 0;
  double hole_size = 0.0;
  std::uint32_t seed = 0;

  bool active(double sim_time_s) const { return sim_time_s >= start_s && sim_time_s < end_s; }

  void apply(float *depth, int width, int height, std::uint64_t frame) const {
    if (width <= 0 || height <= 0) return;
    std::seed_seq sequence{seed, static_cast<std::uint32_t>(frame), static_cast<std::uint32_t>(frame >> 32)};
    std::mt19937 rng(sequence);
    std::normal_distribution<float> gauss(0.0F, 1.0F);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::size_t count = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    for (std::size_t i = 0; i < count; ++i) {
      const float d = depth[i];
      if (!std::isfinite(d) || d <= 0.0F) continue;
      if (pixel_dropout > 0.0 && unit(rng) < pixel_dropout) {
        depth[i] = nan;
        continue;
      }
      const float noisy = d + static_cast<float>(sigma0_m + sigma_rel * d) * gauss(rng);
      depth[i] = noisy > 0.0F ? noisy : nan;
    }
    const int hw = std::max(1, static_cast<int>(std::lround(hole_size * width)));
    const int hh = std::max(1, static_cast<int>(std::lround(hole_size * height)));
    for (int k = 0; k < holes; ++k) {
      const int x0 = static_cast<int>(unit(rng) * std::max(1, width - hw + 1));
      const int y0 = static_cast<int>(unit(rng) * std::max(1, height - hh + 1));
      for (int y = y0; y < std::min(height, y0 + hh); ++y) {
        std::fill(depth + static_cast<std::size_t>(y) * width + x0,
                  depth + static_cast<std::size_t>(y) * width + std::min(width, x0 + hw), nan);
      }
    }
  }
};

// Parses "start_s end_s sigma0_m sigma_rel pixel_dropout holes hole_size seed"
// (environment variable CAPSTONE_S4_DEPTH). An empty or missing value means no degradation.
inline std::optional<DepthDegradation> parse_depth_degradation(const char *text) {
  if (text == nullptr || *text == '\0') return std::nullopt;
  std::istringstream stream(text);
  DepthDegradation d;
  long long seed = 0;
  std::string extra;
  if (!(stream >> d.start_s >> d.end_s >> d.sigma0_m >> d.sigma_rel >> d.pixel_dropout >> d.holes >> d.hole_size >>
        seed) ||
      (stream >> extra)) {
    throw std::invalid_argument(
        "CAPSTONE_S4_DEPTH: expected 'start_s end_s sigma0_m sigma_rel pixel_dropout holes hole_size seed'");
  }
  for (double v : {d.start_s, d.end_s, d.sigma0_m, d.sigma_rel, d.pixel_dropout, d.hole_size}) {
    if (!std::isfinite(v)) throw std::invalid_argument("CAPSTONE_S4_DEPTH: values must be finite");
  }
  if (d.start_s < 0.0 || d.end_s <= d.start_s || d.sigma0_m < 0.0 || d.sigma_rel < 0.0 || d.pixel_dropout < 0.0 ||
      d.pixel_dropout > 0.9 || d.holes < 0 || d.holes > 50 || d.hole_size < 0.0 || d.hole_size > 0.5 || seed < 0 ||
      seed > 0xFFFFFFFFLL) {
    throw std::invalid_argument("CAPSTONE_S4_DEPTH: value out of range");
  }
  d.seed = static_cast<std::uint32_t>(seed);
  return d;
}

}  // namespace capstone_sim_rgbd
