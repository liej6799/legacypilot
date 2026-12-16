#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

#include "service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock common/realtime.py::Ratekeeper
// ---------------------------------------------------------------------------
class Ratekeeper {
 public:
  explicit Ratekeeper(double rate_hz, double print_delay_threshold_s = 0.0) noexcept
      : interval_s_(1.0 / rate_hz),
        print_delay_threshold_s_(print_delay_threshold_s) {
    reset();
  }

  void reset() noexcept {
    const double now = now_s();
    next_frame_time_s_ = now + interval_s_;
    last_monitor_time_s_ = now;
    remaining_s_ = 0.0;
    lagging_ = false;
    frame_ = 0;
  }

  uint64_t frame() const noexcept { return frame_; }
  double remaining() const noexcept { return remaining_s_; }
  bool lagging() const noexcept { return lagging_; }

  bool monitor_time() noexcept {
    const double now = now_s();
    remaining_s_ = next_frame_time_s_ - now;
    lagging_ = (remaining_s_ < -print_delay_threshold_s_);
    if (remaining_s_ < -interval_s_) {
      // Fell behind by >1 period; resync to avoid catch-up bursts (exact stock behavior)
      next_frame_time_s_ = now + interval_s_;
    } else {
      next_frame_time_s_ += interval_s_;
    }
    last_monitor_time_s_ = now;
    ++frame_;
    return lagging_;
  }

  bool keep_time() noexcept {
    const bool lag = monitor_time();
    if (remaining_s_ > 0.0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(remaining_s_));
    }
    return lag;
  }

 private:
  static double now_s() noexcept {
    return static_cast<double>(monotonic_time_ns()) * 1e-9;
  }

  double interval_s_ = 0.01;
  double print_delay_threshold_s_ = 0.0;
  double next_frame_time_s_ = 0.0;
  double last_monitor_time_s_ = 0.0;
  double remaining_s_ = 0.0;
  bool lagging_ = false;
  uint64_t frame_ = 0;
};

}  // namespace lp
