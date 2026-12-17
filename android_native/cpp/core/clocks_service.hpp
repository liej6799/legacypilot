#pragma once

#include <cstdint>
#include <ctime>

#include "service_bus.hpp"

namespace lp {

// ============================================================================
// Exact port of system/clocksd/clocksd.cc (1 Hz monotonic/wall/boottime sync)
// ============================================================================
class ClocksService {
 public:
  static uint64_t read_clock_ns(clockid_t clk) noexcept {
    struct timespec ts{};
    if (clock_gettime(clk, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
  }

  static uint64_t read_arm_cntpct_ms() noexcept {
    // Note: Android ARM64 kernels trap direct EL0 `mrs cntpct_el0` with SIGILL (CNTKCTL_EL1.EL0PCTEN=0);
    // CLOCK_BOOTTIME reads the ARM generic timer safely via kernel vDSO in nanoseconds.
    return read_clock_ns(CLOCK_BOOTTIME) / 1000000ULL;
  }

  static ClocksMsg sample() noexcept {
    ClocksMsg msg{};
    msg.boot_time_nanos = read_clock_ns(CLOCK_BOOTTIME);
    msg.monotonic_nanos = read_clock_ns(CLOCK_MONOTONIC);
    msg.monotonic_raw_nanos = read_clock_ns(CLOCK_MONOTONIC_RAW);
    msg.wall_time_nanos = read_clock_ns(CLOCK_REALTIME);
    msg.modem_uptime_millis = read_arm_cntpct_ms();
    msg.valid = (msg.monotonic_nanos > 0);
    return msg;
  }
};

}  // namespace lp
