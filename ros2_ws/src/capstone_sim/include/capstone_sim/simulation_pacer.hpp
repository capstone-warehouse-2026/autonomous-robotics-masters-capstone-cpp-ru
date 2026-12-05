#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <thread>

namespace capstone_sim {

// Ограничение темпа по настенным часам для разработчика в быстром режиме Webots. Периоды
// датчиков в симуляции не меняются. Нулевой коэффициент отключает ограничитель; алгоритмы робота
// не используют его настенные часы. Каждый завершённый шаг задаёт следующий срок ожидания,
// поэтому медленный шаг не вызывает последующего рывка. Обратный скачок заново задаёт отсчёт темпа.
class SimulationPacer {
 public:
  explicit SimulationPacer(double factor = 0.) : factor_(factor) {
    if (!std::isfinite(factor_) || factor_ < 0.)
      throw std::invalid_argument("G1_SIM_MAX_REALTIME_FACTOR must be finite and nonnegative");
  }

  double factor() const { return factor_; }

  void pace(std::int64_t simulation_ns) {
    if (factor_ == 0.) return;
    if (!started_ || simulation_ns < last_simulation_ns_) {
      last_simulation_ns_ = simulation_ns;
      last_wall_ = Clock::now();
      started_ = true;
      return;
    }
    const auto elapsed = std::chrono::duration<double>(
        static_cast<double>(simulation_ns - last_simulation_ns_) * 1e-9 / factor_);
    std::this_thread::sleep_until(last_wall_ +
        std::chrono::duration_cast<Clock::duration>(elapsed));
    last_simulation_ns_ = simulation_ns;
    last_wall_ = Clock::now();
  }

 private:
  using Clock = std::chrono::steady_clock;
  double factor_;
  bool started_ = false;
  std::int64_t last_simulation_ns_ = 0;
  Clock::time_point last_wall_;
};

}  // пространство имён capstone_sim
