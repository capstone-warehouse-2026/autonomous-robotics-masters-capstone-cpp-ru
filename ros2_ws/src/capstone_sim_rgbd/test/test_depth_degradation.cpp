#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "capstone_sim_rgbd/depth_degradation.hpp"

namespace {

using capstone_sim_rgbd::DepthDegradation;
using capstone_sim_rgbd::parse_depth_degradation;

std::size_t invalid(const std::vector<float> &image) {
  std::size_t n = 0;
  for (float v : image) n += !std::isfinite(v);
  return n;
}

TEST(DepthDegradation, EmptyEnvironmentMeansNoDegradation) {
  EXPECT_FALSE(parse_depth_degradation(nullptr));
  EXPECT_FALSE(parse_depth_degradation(""));
}

TEST(DepthDegradation, ParsesAllFields) {
  const auto d = parse_depth_degradation("8 300 0.01 0.02 0.05 6 0.18 2034");
  ASSERT_TRUE(d);
  EXPECT_DOUBLE_EQ(d->sigma_rel, 0.02);
  EXPECT_EQ(d->holes, 6);
  EXPECT_EQ(d->seed, 2034U);
}

TEST(DepthDegradation, RejectsOutOfRangeValues) {
  EXPECT_THROW(parse_depth_degradation("8 300 0.01 0.02 0.95 6 0.18 1"), std::invalid_argument);
  EXPECT_THROW(parse_depth_degradation("8 300 0.01 0.02 0.05 6 0.8 1"), std::invalid_argument);
  EXPECT_THROW(parse_depth_degradation("8 300 0.01 0.02 0.05 6 0.18"), std::invalid_argument);
  EXPECT_THROW(parse_depth_degradation("300 8 0.01 0.02 0.05 6 0.18 1"), std::invalid_argument);
}

TEST(DepthDegradation, SameSeedAndFrameGiveSameImage) {
  const DepthDegradation d{0.0, 10.0, 0.01, 0.02, 0.05, 4, 0.1, 7};
  std::vector<float> a(64 * 48, 2.0F), b(64 * 48, 2.0F), c(64 * 48, 2.0F);
  d.apply(a.data(), 64, 48, 3);
  d.apply(b.data(), 64, 48, 3);
  d.apply(c.data(), 64, 48, 4);
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_TRUE((std::isnan(a[i]) && std::isnan(b[i])) || a[i] == b[i]);
  }
  bool differs = false;
  for (std::size_t i = 0; i < a.size(); ++i) differs = differs || !(a[i] == c[i]);
  EXPECT_TRUE(differs);
}

TEST(DepthDegradation, DropsPixelsButNeverTheWholeFrame) {
  const DepthDegradation d{0.0, 10.0, 0.0, 0.0, 0.05, 6, 0.18, 11};
  std::vector<float> image(160 * 120, 3.0F);
  d.apply(image.data(), 160, 120, 1);
  const double lost = static_cast<double>(invalid(image)) / image.size();
  EXPECT_GT(lost, 0.05);
  EXPECT_LT(lost, 0.40);
}

TEST(DepthDegradation, NoiseGrowsWithDistanceAndKeepsMissingPixels) {
  const DepthDegradation d{0.0, 10.0, 0.0, 0.05, 0.0, 0, 0.0, 5};
  std::vector<float> near(20000, 1.0F), far(20000, 4.0F);
  near[0] = std::nanf("");
  d.apply(near.data(), 200, 100, 1);
  d.apply(far.data(), 200, 100, 1);
  EXPECT_TRUE(std::isnan(near[0]));
  auto spread = [](const std::vector<float> &v, float mean) {
    double s = 0.0;
    std::size_t n = 0;
    for (float x : v) {
      if (std::isfinite(x)) {
        s += (x - mean) * (x - mean);
        ++n;
      }
    }
    return std::sqrt(s / n);
  };
  EXPECT_NEAR(spread(near, 1.0F), 0.05, 0.005);
  EXPECT_NEAR(spread(far, 4.0F), 0.20, 0.02);
}

}  // namespace
