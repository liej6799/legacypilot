#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace lp {

// ---------------------------------------------------------------------------
// Pure C++23 port of stock openpilot panda/board/safety.h generic safety model.
// Enforces fail-closed actuation limits, rate limits, heartbeat timeout, and
// controls_allowed invariants. Vehicle-specific CAN hooks are intentionally left
// blank (SafetyMode::NoOutput / Silent) until vehicle support is added.
// ---------------------------------------------------------------------------

enum class SafetyMode : uint16_t {
  Silent = 0,
  NoOutput = 19,
  // Vehicle-specific safety modes intentionally left blank for now
};

enum class TorqueLimitType : uint8_t {
  TorqueMotorLimited = 0,
  TorqueDriverLimited = 1,
};

struct SampleT {
  int values[6]{};
  int min = 0;
  int max = 0;
};

struct SteeringLimits {
  int max_steer = 0;
  int max_rate_up = 0;
  int max_rate_down = 0;
  int max_rt_delta = 0;
  uint32_t max_rt_interval_us = 250000;
  int driver_torque_allowance = 0;
  int driver_torque_factor = 0;
  int max_torque_error = 0;
  TorqueLimitType type = TorqueLimitType::TorqueDriverLimited;
  bool has_steer_req_tolerance = false;
  int min_valid_request_frames = 0;
  int max_invalid_request_frames = 0;
  uint32_t min_valid_request_rt_interval_us = 0;
};

struct LongitudinalLimits {
  int max_accel = 0;
  int min_accel = 0;
  int inactive_accel = 0;
  int max_gas = 0;
  int min_gas = 0;
  int inactive_gas = 0;
  int max_brake = 0;
};

// Pluggable vehicle safety hook interface (blank NoOutput implementation by default)
struct VehicleSafetyHooks {
  virtual ~VehicleSafetyHooks() = default;
  virtual const char* name() const noexcept { return "NO_OUTPUT (Blank Vehicle)"; }
  virtual bool rx_hook(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) noexcept { return false; }
  virtual bool tx_hook(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) noexcept { return false; }
  virtual int fwd_hook(int /*bus*/, int /*addr*/) noexcept { return -1; }
};

class BlankNoOutputHooks final : public VehicleSafetyHooks {
 public:
  const char* name() const noexcept override { return "NO_OUTPUT (Blank Vehicle)"; }
  bool rx_hook(int, int, const uint8_t*, int) noexcept override { return true; }
  bool tx_hook(int, int, const uint8_t*, int) noexcept override { return false; }  // Fail-closed: blocks all TX
  int fwd_hook(int, int) noexcept override { return -1; }
};

class SafetyModel {
 public:
  static constexpr uint32_t kHeartbeatMaxLostSec = 2;  // Stock Panda heartbeat timeout

  SafetyModel() : hooks_(&blank_hooks_) { reset(); }

  void reset() noexcept {
    mode_ = SafetyMode::NoOutput;
    hooks_ = &blank_hooks_;
    controls_allowed_ = false;
    relay_malfunction_ = false;
    gas_pressed_ = false;
    gas_pressed_prev_ = false;
    brake_pressed_ = false;
    brake_pressed_prev_ = false;
    cruise_engaged_prev_ = false;
    heartbeat_lost_ticks_ = 0;
    desired_torque_last_ = 0;
    rt_torque_last_ = 0;
    ts_torque_check_last_us_ = 0;
    ts_steer_req_mismatch_last_us_ = 0;
    valid_steer_req_count_ = 0;
    invalid_steer_req_count_ = 0;
    torque_driver_ = {};
    torque_meas_ = {};
  }

  void set_vehicle_hooks(SafetyMode mode, VehicleSafetyHooks* hooks) noexcept {
    mode_ = mode;
    hooks_ = hooks ? hooks : &blank_hooks_;
    controls_allowed_ = false;  // Fail-closed on every safety mode change
  }

  // Exact stock panda/board/safety.h limit helpers
  static constexpr bool max_limit_check(int val, int max_val, int min_val) noexcept {
    return (val > max_val) || (val < min_val);
  }

  static constexpr bool rt_rate_limit_check(int val, int val_last, int max_rt_delta) noexcept {
    const int highest_val = std::max(val_last, 0) + max_rt_delta;
    const int lowest_val = std::min(val_last, 0) - max_rt_delta;
    return max_limit_check(val, highest_val, lowest_val);
  }

  static constexpr bool dist_to_meas_check(int val, int val_last, const SampleT& val_meas,
                                           int max_rate_up, int max_rate_down, int max_error) noexcept {
    const int highest_allowed_rl = std::max(val_last, 0) + max_rate_up;
    const int lowest_allowed_rl = std::min(val_last, 0) - max_rate_up;
    const int highest_allowed = std::min(highest_allowed_rl, std::max(val_last - max_rate_down, std::max(val_meas.max, 0) + max_error));
    const int lowest_allowed = std::max(lowest_allowed_rl, std::min(val_last + max_rate_down, std::min(val_meas.min, 0) - max_error));
    return max_limit_check(val, highest_allowed, lowest_allowed);
  }

  static constexpr bool driver_limit_check(int val, int val_last, const SampleT& torque_driver,
                                           int max_torque, int max_rate_up, int max_rate_down,
                                           int allowance, int factor) noexcept {
    const int torque_driver_min = std::min(torque_driver.min, 0);
    const int torque_driver_max = std::max(torque_driver.max, 0);
    const int highest_allowed_rl = std::max(val_last, 0) + max_rate_up;
    const int lowest_allowed_rl = std::min(val_last, 0) - max_rate_up;
    const int driver_max = std::max(0, max_torque + (torque_driver_max + allowance) * factor);
    const int driver_min = std::min(0, -max_torque + (torque_driver_min - allowance) * factor);
    const int highest_allowed = std::min(highest_allowed_rl, std::max(val_last - max_rate_down, driver_max));
    const int lowest_allowed = std::max(lowest_allowed_rl, std::min(val_last + max_rate_down, driver_min));
    return max_limit_check(val, highest_allowed, lowest_allowed);
  }

  // Exact stock panda/board/safety.h::get_longitudinal_allowed
  bool get_longitudinal_allowed() const noexcept {
    return controls_allowed_ && !gas_pressed_prev_;
  }

  // Exact stock panda/board/safety.h::longitudinal_accel_checks
  bool longitudinal_accel_checks(int desired_accel, const LongitudinalLimits& limits) const noexcept {
    const bool accel_valid = get_longitudinal_allowed() && !max_limit_check(desired_accel, limits.max_accel, limits.min_accel);
    const bool accel_inactive = (desired_accel == limits.inactive_accel);
    return !(accel_valid || accel_inactive);
  }

  bool longitudinal_gas_checks(int desired_gas, const LongitudinalLimits& limits) const noexcept {
    const bool gas_valid = get_longitudinal_allowed() && !max_limit_check(desired_gas, limits.max_gas, limits.min_gas);
    const bool gas_inactive = (desired_gas == limits.inactive_gas);
    return !(gas_valid || gas_inactive);
  }

  bool longitudinal_brake_checks(int desired_brake, const LongitudinalLimits& limits) const noexcept {
    bool violation = false;
    violation |= (!get_longitudinal_allowed() && (desired_brake != 0));
    violation |= (desired_brake > limits.max_brake);
    return violation;
  }

  // Exact stock panda/board/safety.h::steer_torque_cmd_checks
  bool steer_torque_cmd_checks(int desired_torque, int steer_req, const SteeringLimits& limits, uint32_t ts_us) noexcept {
    bool violation = false;
    if (controls_allowed_) {
      violation |= max_limit_check(desired_torque, limits.max_steer, -limits.max_steer);
      if (limits.type == TorqueLimitType::TorqueDriverLimited) {
        violation |= driver_limit_check(desired_torque, desired_torque_last_, torque_driver_,
                                        limits.max_steer, limits.max_rate_up, limits.max_rate_down,
                                        limits.driver_torque_allowance, limits.driver_torque_factor);
      } else {
        violation |= dist_to_meas_check(desired_torque, desired_torque_last_, torque_meas_,
                                        limits.max_rate_up, limits.max_rate_down, limits.max_torque_error);
      }
      desired_torque_last_ = desired_torque;

      violation |= rt_rate_limit_check(desired_torque, rt_torque_last_, limits.max_rt_delta);
      const uint32_t ts_elapsed = ts_us - ts_torque_check_last_us_;
      if (ts_elapsed > limits.max_rt_interval_us) {
        rt_torque_last_ = desired_torque;
        ts_torque_check_last_us_ = ts_us;
      }
    }

    if (!controls_allowed_ && desired_torque != 0) {
      violation = true;
    }

    const bool steer_req_mismatch = (steer_req == 0) && (desired_torque != 0);
    if (!limits.has_steer_req_tolerance) {
      if (steer_req_mismatch) violation = true;
    } else {
      if (steer_req_mismatch) {
        if (invalid_steer_req_count_ == 0) {
          if (valid_steer_req_count_ < limits.min_valid_request_frames) violation = true;
          if ((ts_us - ts_steer_req_mismatch_last_us_) < limits.min_valid_request_rt_interval_us) violation = true;
        } else if (invalid_steer_req_count_ >= limits.max_invalid_request_frames) {
          violation = true;
        }
        valid_steer_req_count_ = 0;
        ts_steer_req_mismatch_last_us_ = ts_us;
        invalid_steer_req_count_ = std::min(invalid_steer_req_count_ + 1, limits.max_invalid_request_frames);
      } else {
        valid_steer_req_count_ = std::min(valid_steer_req_count_ + 1, limits.min_valid_request_frames);
        invalid_steer_req_count_ = 0;
      }
    }

    if (violation || !controls_allowed_) {
      valid_steer_req_count_ = 0;
      invalid_steer_req_count_ = 0;
      desired_torque_last_ = 0;
      rt_torque_last_ = 0;
      ts_torque_check_last_us_ = ts_us;
      ts_steer_req_mismatch_last_us_ = ts_us;
    }
    return violation;
  }

  // Exact stock panda/board/safety.h::generic_rx_checks (pedal/cruise/fault state updates)
  void update_vehicle_state(bool cruise_engaged, bool gas_pressed, bool brake_pressed, bool vehicle_moving) noexcept {
    // Rising edge of cruise engages controls_allowed (only if non-silent & no relay fault)
    if (cruise_engaged && !cruise_engaged_prev_ && !relay_malfunction_ &&
        mode_ != SafetyMode::Silent && mode_ != SafetyMode::NoOutput) {
      controls_allowed_ = true;
    }
    if (!cruise_engaged) {
      controls_allowed_ = false;
    }
    // Exit controls on rising edge of brake (or brake while moving)
    if (brake_pressed && (!brake_pressed_prev_ || vehicle_moving)) {
      controls_allowed_ = false;
    }
    gas_pressed_prev_ = gas_pressed_;
    gas_pressed_ = gas_pressed;
    brake_pressed_prev_ = brake_pressed_;
    brake_pressed_ = brake_pressed;
    cruise_engaged_prev_ = cruise_engaged;
  }

  // Called by controlsd at 1 Hz; if missed for >= 2s, fail-closed immediately!
  void feed_heartbeat() noexcept { heartbeat_lost_ticks_ = 0; }

  void heartbeat_1hz_tick() noexcept {
    ++heartbeat_lost_ticks_;
    if (heartbeat_lost_ticks_ >= kHeartbeatMaxLostSec) {
      controls_allowed_ = false;
    }
  }

  // Fail-closed gate called whenever any core service breaks or controlsd disengages
  void force_disallow(bool relay_fault = false) noexcept {
    controls_allowed_ = false;
    if (relay_fault) relay_malfunction_ = true;
  }

  bool tx_allowed(int bus, int addr, const uint8_t* data, int len) noexcept {
    if (relay_malfunction_ || !controls_allowed_) return false;
    if (mode_ == SafetyMode::Silent || mode_ == SafetyMode::NoOutput) return false;
    return hooks_->tx_hook(bus, addr, data, len);
  }

  bool controls_allowed() const noexcept { return controls_allowed_; }
  bool relay_malfunction() const noexcept { return relay_malfunction_; }
  SafetyMode mode() const noexcept { return mode_; }
  const char* vehicle_hook_name() const noexcept { return hooks_->name(); }

  void set_torque_samples(const SampleT& driver, const SampleT& meas) noexcept {
    torque_driver_ = driver;
    torque_meas_ = meas;
  }

  // Test helper to arm controls_allowed in unit tests when testing non-blank torque/accel limits
  void set_controls_allowed_for_test(bool v) noexcept { controls_allowed_ = v; }

 private:
  BlankNoOutputHooks blank_hooks_;
  VehicleSafetyHooks* hooks_ = &blank_hooks_;
  SafetyMode mode_ = SafetyMode::NoOutput;
  bool controls_allowed_ = false;
  bool relay_malfunction_ = false;
  bool gas_pressed_ = false;
  bool gas_pressed_prev_ = false;
  bool brake_pressed_ = false;
  bool brake_pressed_prev_ = false;
  bool cruise_engaged_prev_ = false;
  uint32_t heartbeat_lost_ticks_ = 0;

  int desired_torque_last_ = 0;
  int rt_torque_last_ = 0;
  uint32_t ts_torque_check_last_us_ = 0;
  uint32_t ts_steer_req_mismatch_last_us_ = 0;
  int valid_steer_req_count_ = 0;
  int invalid_steer_req_count_ = 0;
  SampleT torque_driver_{};
  SampleT torque_meas_{};
};

}  // namespace lp
