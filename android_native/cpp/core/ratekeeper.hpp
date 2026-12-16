#pragma once

#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>

#if defined(__linux__) || defined(__ANDROID__)
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#endif

#include "service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock common/realtime.py:
//   DT_CTRL, DT_MDL, set_core_affinity, set_realtime_priority,
//   config_realtime_process, Ratekeeper
// ---------------------------------------------------------------------------
inline constexpr double kDtCtrlS = 0.01;
inline constexpr double kDtMdlS = 0.05;

inline bool set_core_affinity(const std::vector<int>& cores) noexcept {
#if defined(__linux__) || defined(__ANDROID__)
  if (cores.empty()) return false;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cores) {
    if (c >= 0 && c < CPU_SETSIZE) CPU_SET(c, &set);
  }
  return ::sched_setaffinity(0, sizeof(set), &set) == 0;
#else
  (void)cores;
  return false;
#endif
}

inline bool set_realtime_priority(int level) noexcept {
#if defined(__linux__) || defined(__ANDROID__)
  struct sched_param sp{};
  sp.sched_priority = level;
  if (::sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
    return true;
  }
  // Non-root Android fallback: highest allowed nice priority
  return ::setpriority(PRIO_PROCESS, 0, -8) == 0;
#else
  (void)level;
  return false;
#endif
}

inline void config_realtime_process(const std::vector<int>& cores, int priority) noexcept {
  (void)set_core_affinity(cores);
  (void)set_realtime_priority(priority);
}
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
