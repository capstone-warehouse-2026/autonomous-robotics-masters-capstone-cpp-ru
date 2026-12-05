#pragma once

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace capstone_localization {

// Метки заголовков и received_sim_ns используют время симуляции ROS. Поля steady_ns и
// duration_us используют монотонные часы steady_clock; их нельзя вычитать из меток ROS.
class RuntimeTelemetry {
 public:
  explicit RuntimeTelemetry(const std::string &path) {
    if (path.empty()) return;
    stream_.open(path);
    if (!stream_) throw std::invalid_argument("Cannot open performance_output: " + path);
    stream_ << "event,source_stamp_ns,received_sim_ns,steady_ns,duration_us,budget_us,outcome,accepted,fallback\n";
    stream_ << std::setprecision(17);
    pending_.reserve(4);
  }

  bool enabled() const { return stream_.is_open(); }

  static std::int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void record(const char *event, std::int64_t stamp, std::int64_t received,
              std::int64_t steady, double duration_us, double budget_us,
              std::string outcome, bool accepted = false, bool fallback = false) {
    if (!enabled()) return;
    for (char &c : outcome) if (c == ',' || c == '\n' || c == '\r') c = '_';
    Row row{event, stamp, received, steady, duration_us, budget_us,
            std::move(outcome), accepted, fallback};
    // Публикации выходных данных происходят внутри обработчика колёс. Форматирование
    // CSV и запись на диск откладываются до конца измеряемого интервала обработчика.
    if (in_callback_) pending_.push_back(std::move(row));
    else write(row);
  }

  class Callback {
   public:
    Callback(RuntimeTelemetry &owner, const char *event, std::int64_t stamp,
             std::int64_t received, double budget_us)
        : owner_(owner), event_(event), stamp_(stamp), received_(received),
          started_(owner.enabled() ? steady_ns() : 0), budget_us_(budget_us) {
      if (owner_.enabled()) owner_.in_callback_ = true;
    }
    ~Callback() {
      if (owner_.enabled()) {
        const auto ended = steady_ns();
        owner_.record(event_, stamp_, received_, started_, (ended - started_) / 1000.,
                      budget_us_, outcome_, accepted_, fallback_);
        owner_.in_callback_ = false;
        for (const auto &row : owner_.pending_) owner_.write(row);
        owner_.pending_.clear();
      }
    }
    void result(std::string outcome, bool accepted = false, bool fallback = false) {
      outcome_ = std::move(outcome); accepted_ = accepted; fallback_ = fallback;
    }
   private:
    RuntimeTelemetry &owner_;
    const char *event_;
    std::int64_t stamp_, received_, started_;
    double budget_us_;
    std::string outcome_ = "rejected";
    bool accepted_ = false, fallback_ = false;
  };

 private:
  struct Row {
    const char *event;
    std::int64_t stamp, received, steady;
    double duration_us, budget_us;
    std::string outcome;
    bool accepted, fallback;
  };
  void write(const Row &row) {
    stream_ << row.event << ',' << row.stamp << ',' << row.received << ',' << row.steady << ','
            << row.duration_us << ',' << row.budget_us << ',' << row.outcome << ','
            << row.accepted << ',' << row.fallback << '\n';
    if (++rows_ % 100 == 0) stream_.flush();
  }
  std::ofstream stream_;
  std::vector<Row> pending_;
  bool in_callback_ = false;
  std::size_t rows_ = 0;
};

}  // пространство имён capstone_localization
