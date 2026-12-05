#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <thread>

#include "capstone_sim/simulation_pacer.hpp"

TEST(SimulationPacer, RejectsInvalidFactorsAndAllowsDisabledDefault) {
  EXPECT_DOUBLE_EQ(capstone_sim::SimulationPacer().factor(), 0.);
  for (const double invalid : {-1., std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()})
    EXPECT_THROW(capstone_sim::SimulationPacer pacer(invalid), std::invalid_argument);
  capstone_sim::SimulationPacer disabled;
  disabled.pace(0);
  disabled.pace(1000000000000LL);
  disabled.pace(0);
}

TEST(SimulationPacer, ASlowStepDoesNotCauseFollowingStepsToCatchUp) {
  capstone_sim::SimulationPacer pacer(2.);
  pacer.pace(0);
  // Пауза визуализации или межпроцессного обмена на 100 мс не должна позволять следующим 200 мс симуляции
  // пройти мгновенно относительно прежней точки отсчёта настенных часов.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pacer.pace(20000000LL);
  const auto recovered = std::chrono::steady_clock::now();
  for (std::int64_t step = 2; step <= 11; ++step) pacer.pace(step * 20000000LL);
  EXPECT_GE(std::chrono::steady_clock::now() - recovered, std::chrono::milliseconds(99));
}

TEST(SimulationPacer, LimitsActualProgressAndReanchorsAfterClockRewind) {
  capstone_sim::SimulationPacer pacer(2.);
  const auto start = std::chrono::steady_clock::now();
  // При коэффициенте 2 для 400 мс симуляции нужно не менее 200 мс настенного времени.
  for (std::int64_t step = 0; step <= 20; ++step) pacer.pace(step * 20000000LL);
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, std::chrono::milliseconds(199));
  const auto reset = std::chrono::steady_clock::now();
  pacer.pace(0);
  pacer.pace(40000000LL);
  EXPECT_GE(std::chrono::steady_clock::now() - reset, std::chrono::milliseconds(19));
}
