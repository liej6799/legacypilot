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
  Elm327 = 3,
  AllOutput = 17,
  NoOutput = 19,
  // Vehicle-specific safety modes intentionally left blank for now
};

enum class TorqueLimitType : uint8_t {
  TorqueMotorLimited = 0,
  TorqueDriverLimited = 1,
};

inline constexpr int kMaxSampleVals = 6;
inline constexpr double kVehicleSpeedFactor = 100.0;
inline constexpr int kMaxWrongCounters = 5;
inline constexpr uint32_t kMaxMissedMsgs = 10U;
inline constexpr uint32_t kRelayTrnsTimeout = 1U;
inline constexpr uint8_t kMaxAddrCheckMsgs = 4U;

// Exact stock panda/board/safety_declarations.h ALT_EXP_* flags
inline constexpr int kAltExpDisableDisengageOnGas = 1;
inline constexpr int kAltExpDisableStockAeb = 2;
inline constexpr int kAltExpRaiseLongitudinalLimitsToIsoMax = 8;
inline constexpr int kAltExpAllowAeb = 16;
inline constexpr int kAltExpAlka = 32;

// Exact stock GET_BIT / GET_BYTE / GET_BYTES / GET_FLAG helpers
inline constexpr uint8_t get_bit(const uint8_t* data, uint32_t b) noexcept {
  return static_cast<uint8_t>((data[b / 8U] >> (b % 8U)) & 0x1U);
}
inline constexpr uint8_t get_byte(const uint8_t* data, uint32_t b) noexcept {
  return data[b];
}
inline constexpr uint32_t get_bytes(const uint8_t* data, int start, int len) noexcept {
  uint32_t ret = 0U;
  for (int i = 0; i < len; ++i) {
    ret |= (static_cast<uint32_t>(data[start + i]) << (i * 8));
  }
  return ret;
}
template <typename T>
inline constexpr bool get_flag(T value, T mask) noexcept {
  return (value & mask) == mask;
}

struct CanMsg {
  int addr = 0;
  int bus = 0;
  int len = 0;
};

struct SampleT {
  int values[kMaxSampleVals]{};
  int min = 0;
  int max = 0;
};

struct LookupT {
  float x[3]{};
  float y[3]{};
};

struct RxCheck {
  int addr = 0;
  int bus = 0;
  int len = 8;
  bool check_checksum = false;
  uint8_t max_counter = 0;
  bool quality_flag = false;
  uint32_t frequency = 0;
  uint32_t expected_timestep_us = 0;
  uint32_t last_timestamp_us = 0;
  uint8_t wrong_counters = 0;
  uint8_t last_counter = 0;
  bool valid_checksum = true;
  bool valid_quality_flag = true;
  bool msg_seen = false;
  bool lagging = false;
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
  // Angle-based steering limits (exact panda/board/safety.h::steer_angle_cmd_checks)
  LookupT angle_rate_up_lookup{};
  LookupT angle_rate_down_lookup{};
  float angle_deg_to_can = 1.0f;
  bool enforce_angle_error = false;
  float angle_error_min_speed = 0.0f;
  int max_angle_error = 0;
  bool inactive_angle_is_zero = false;
};

struct LongitudinalLimits {
  int max_accel = 0;
  int min_accel = 0;
  int inactive_accel = 0;
  int max_gas = 0;
  int min_gas = 0;
  int inactive_gas = 0;
  int max_brake = 0;
  int max_transmission_rpm = 0;
  int min_transmission_rpm = 0;
  int inactive_transmission_rpm = 0;
  int inactive_speed = 0;
};

// Pluggable vehicle safety hook interface (blank NoOutput implementation by default)
struct VehicleSafetyHooks {
  virtual ~VehicleSafetyHooks() = default;
  virtual const char* name() const noexcept { return "NO_OUTPUT (Blank Vehicle)"; }
  virtual bool rx_hook(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) noexcept { return false; }
  virtual bool tx_hook(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) noexcept { return false; }
  virtual bool tx_lin_hook(int /*lin_num*/, const uint8_t* /*data*/, int /*len*/) noexcept { return false; }
  virtual int fwd_hook(int /*bus*/, int /*addr*/) noexcept { return -1; }
  virtual uint32_t get_checksum(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) const noexcept { return 0; }
  virtual uint32_t compute_checksum(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) const noexcept { return 0; }
  virtual uint8_t get_counter(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) const noexcept { return 0; }
  virtual bool get_quality_flag_valid(int /*bus*/, int /*addr*/, const uint8_t* /*data*/, int /*len*/) const noexcept { return true; }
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
    desired_angle_last_ = 0;
    safety_rx_checks_invalid_ = false;
    reset_sample(torque_driver_);
    reset_sample(torque_meas_);
    reset_sample(angle_meas_);
    reset_sample(vehicle_speed_);
  }

  // Exact stock panda/board/safety.h::to_signed / update_sample / reset_sample / interpolate / ROUND
  static constexpr int to_signed(int d, int bits) noexcept {
    if (d >= (1 << std::max(bits - 1, 0))) {
      return d - (1 << std::max(bits, 0));
    }
    return d;
  }

  static constexpr void update_sample(SampleT& sample, int sample_new) noexcept {
    for (int i = kMaxSampleVals - 1; i > 0; --i) {
      sample.values[i] = sample.values[i - 1];
    }
    sample.values[0] = sample_new;
    sample.min = sample.values[0];
    sample.max = sample.values[0];
    for (int i = 1; i < kMaxSampleVals; ++i) {
      if (sample.values[i] < sample.min) sample.min = sample.values[i];
      if (sample.values[i] > sample.max) sample.max = sample.values[i];
    }
  }

  static constexpr void reset_sample(SampleT& sample) noexcept {
    for (int i = 0; i < kMaxSampleVals; ++i) sample.values[i] = 0;
    update_sample(sample, 0);
  }

  static constexpr float interpolate(const LookupT& xy, float x) noexcept {
    constexpr int size = 3;
    float ret = xy.y[size - 1];
    if (x <= xy.x[0]) {
      ret = xy.y[0];
    } else {
      for (int i = 0; i < size - 1; ++i) {
        if (x < xy.x[i + 1]) {
          const float x0 = xy.x[i];
          const float y0 = xy.y[i];
          const float dx = std::max(xy.x[i + 1] - x0, 0.0001f);
          const float dy = xy.y[i + 1] - y0;
          ret = (dy * (x - x0) / dx) + y0;
          break;
        }
      }
    }
    return ret;
  }

  static constexpr int round_c(float val) noexcept {
    return static_cast<int>(val + ((val > 0.0f) ? 0.5f : -0.5f));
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

  // Exact stock panda/board/safety.h::steer_angle_cmd_checks
  bool steer_angle_cmd_checks(int desired_angle, bool steer_control_enabled, const SteeringLimits& limits) noexcept {
    bool violation = false;
    if (controls_allowed_ && steer_control_enabled) {
      const float spd_min = static_cast<float>(vehicle_speed_.min / kVehicleSpeedFactor) - 1.0f;
      const int delta_angle_up = static_cast<int>(interpolate(limits.angle_rate_up_lookup, spd_min) * limits.angle_deg_to_can + 1.0f);
      const int delta_angle_down = static_cast<int>(interpolate(limits.angle_rate_down_lookup, spd_min) * limits.angle_deg_to_can + 1.0f);

      int highest_desired_angle = desired_angle_last_ + ((desired_angle_last_ > 0) ? delta_angle_up : delta_angle_down);
      int lowest_desired_angle = desired_angle_last_ - ((desired_angle_last_ >= 0) ? delta_angle_down : delta_angle_up);

      if (limits.enforce_angle_error &&
          ((vehicle_speed_.values[0] / kVehicleSpeedFactor) > limits.angle_error_min_speed)) {
        const float spd_max = static_cast<float>(vehicle_speed_.max / kVehicleSpeedFactor) + 1.0f;
        const int delta_angle_up_lower = static_cast<int>(interpolate(limits.angle_rate_up_lookup, spd_max) * limits.angle_deg_to_can);
        const int delta_angle_down_lower = static_cast<int>(interpolate(limits.angle_rate_down_lookup, spd_max) * limits.angle_deg_to_can);

        const int highest_desired_angle_lower = desired_angle_last_ + ((desired_angle_last_ > 0) ? delta_angle_up_lower : delta_angle_down_lower);
        const int lowest_desired_angle_lower = desired_angle_last_ - ((desired_angle_last_ >= 0) ? delta_angle_down_lower : delta_angle_up_lower);

        lowest_desired_angle = std::min(std::max(lowest_desired_angle, angle_meas_.min - limits.max_angle_error - 1), highest_desired_angle_lower);
        highest_desired_angle = std::max(std::min(highest_desired_angle, angle_meas_.max + limits.max_angle_error + 1), lowest_desired_angle_lower);

        lowest_desired_angle = std::clamp(lowest_desired_angle, -limits.max_steer, limits.max_steer);
        highest_desired_angle = std::clamp(highest_desired_angle, -limits.max_steer, limits.max_steer);
      }
      violation |= max_limit_check(desired_angle, highest_desired_angle, lowest_desired_angle);
    }
    desired_angle_last_ = desired_angle;

    if (!steer_control_enabled) {
      violation |= (limits.inactive_angle_is_zero ? (desired_angle != 0)
                                                  : max_limit_check(desired_angle, angle_meas_.max + 1, angle_meas_.min - 1));
    }
    violation |= (!controls_allowed_) && steer_control_enabled;
    return violation;
  }

  // Exact stock panda/board/safety.h CRC-8 & CRC-16 lookup table generators
  static void gen_crc_lookup_table_8(uint8_t poly, uint8_t crc_lut[256]) noexcept {
    for (int i = 0; i < 256; ++i) {
      uint8_t crc = static_cast<uint8_t>(i);
      for (int j = 0; j < 8; ++j) {
        if ((crc & 0x80U) != 0U) {
          crc = static_cast<uint8_t>((crc << 1U) ^ poly);
        } else {
          crc = static_cast<uint8_t>(crc << 1U);
        }
      }
      crc_lut[i] = crc;
    }
  }

  static void gen_crc_lookup_table_16(uint16_t poly, uint16_t crc_lut[256]) noexcept {
    for (uint16_t i = 0; i < 256U; ++i) {
      uint16_t crc = static_cast<uint16_t>(i << 8U);
      for (int j = 0; j < 8; ++j) {
        if ((crc & 0x8000U) != 0U) {
          crc = static_cast<uint16_t>((crc << 1U) ^ poly);
        } else {
          crc = static_cast<uint16_t>(crc << 1U);
        }
      }
      crc_lut[i] = crc;
    }
  }

  // Exact stock panda/board/safety.h TX whitelist & RX check table helpers
  static bool msg_allowed(int bus, int addr, int len, const CanMsg* msg_list, int list_len) noexcept {
    for (int i = 0; i < list_len; ++i) {
      if (addr == msg_list[i].addr && bus == msg_list[i].bus && len == msg_list[i].len) {
        return true;
      }
    }
    return false;
  }

  static int get_addr_check_index(int bus, int addr, int len, RxCheck* addr_list, int list_len) noexcept {
    for (int i = 0; i < list_len; ++i) {
      if (addr == addr_list[i].addr && bus == addr_list[i].bus && len == addr_list[i].len) {
        addr_list[i].msg_seen = true;
        return i;
      }
    }
    return -1;
  }

  static void update_counter(RxCheck* addr_list, int index, uint8_t counter) noexcept {
    if (index < 0) return;
    const uint8_t max_c = addr_list[index].max_counter;
    const uint8_t expected = static_cast<uint8_t>((addr_list[index].last_counter + 1U) % (max_c + 1U));
    int wc = static_cast<int>(addr_list[index].wrong_counters) + ((expected == counter) ? -1 : 1);
    addr_list[index].wrong_counters = static_cast<uint8_t>(std::clamp(wc, 0, kMaxWrongCounters));
    addr_list[index].last_counter = counter;
  }

  static void update_addr_timestamp(RxCheck* addr_list, int index, uint32_t now_us) noexcept {
    if (index >= 0) {
      addr_list[index].last_timestamp_us = now_us;
    }
  }

  bool is_msg_valid(const RxCheck* addr_list, int index) noexcept {
    if (index < 0) return true;
    const auto& c = addr_list[index];
    if (!c.valid_checksum || !c.valid_quality_flag || c.wrong_counters >= kMaxWrongCounters) {
      controls_allowed_ = false;
      return false;
    }
    return true;
  }

  bool rx_msg_safety_check(int bus, int addr, const uint8_t* data, int len,
                           RxCheck* rx_checks, int rx_checks_len, uint32_t now_us) noexcept {
    const int idx = get_addr_check_index(bus, addr, len, rx_checks, rx_checks_len);
    update_addr_timestamp(rx_checks, idx, now_us);
    if (idx >= 0) {
      if (rx_checks[idx].check_checksum) {
        rx_checks[idx].valid_checksum =
            (hooks_->compute_checksum(bus, addr, data, len) == hooks_->get_checksum(bus, addr, data, len));
      } else {
        rx_checks[idx].valid_checksum = true;
      }
      if (rx_checks[idx].max_counter > 0U) {
        update_counter(rx_checks, idx, hooks_->get_counter(bus, addr, data, len));
      } else {
        rx_checks[idx].wrong_counters = 0U;
      }
      if (rx_checks[idx].quality_flag) {
        rx_checks[idx].valid_quality_flag = hooks_->get_quality_flag_valid(bus, addr, data, len);
      } else {
        rx_checks[idx].valid_quality_flag = true;
      }
    }
    return is_msg_valid(rx_checks, idx);
  }

  // Exact stock panda/board/safety.h remaining longitudinal checks
  bool longitudinal_speed_checks(int desired_speed, const LongitudinalLimits& limits) const noexcept {
    return !get_longitudinal_allowed() && (desired_speed != limits.inactive_speed);
  }

  bool longitudinal_transmission_rpm_checks(int desired_transmission_rpm,
                                            const LongitudinalLimits& limits) const noexcept {
    const bool valid = get_longitudinal_allowed() &&
                       !max_limit_check(desired_transmission_rpm, limits.max_transmission_rpm, limits.min_transmission_rpm);
    const bool inactive = (desired_transmission_rpm == limits.inactive_transmission_rpm);
    return !(valid || inactive);
  }

  bool longitudinal_interceptor_checks(const uint8_t* data, int len) const noexcept {
    if (len < 2) return true;
    return !get_longitudinal_allowed() && (get_byte(data, 0) != 0U || get_byte(data, 1) != 0U);
  }

  // Exact stock panda/board/safety.h::pcm_cruise_check & relay helpers
  void pcm_cruise_check(bool cruise_engaged) noexcept {
    if (!cruise_engaged) {
      controls_allowed_ = false;
    }
    if (cruise_engaged && !cruise_engaged_prev_ &&
        !relay_malfunction_ && mode_ != SafetyMode::Silent && mode_ != SafetyMode::NoOutput) {
      controls_allowed_ = true;
    }
    cruise_engaged_prev_ = cruise_engaged;
  }

  void relay_malfunction_set() noexcept {
    relay_malfunction_ = true;
    controls_allowed_ = false;
  }

  void relay_malfunction_reset() noexcept {
    relay_malfunction_ = false;
  }

  void set_alternative_experience(int alt_exp) noexcept { alternative_experience_ = alt_exp; }
  int alternative_experience() const noexcept { return alternative_experience_; }

  bool set_safety_hooks(SafetyMode mode, VehicleSafetyHooks* hooks = nullptr) noexcept {
    set_vehicle_hooks(mode, hooks);
    return true;
  }

  bool safety_rx_hook(int bus, int addr, const uint8_t* data, int len,
                      RxCheck* rx_checks = nullptr, int rx_checks_len = 0, uint32_t now_us = 0) noexcept {
    const bool valid = (rx_checks && rx_checks_len > 0)
                           ? rx_msg_safety_check(bus, addr, data, len, rx_checks, rx_checks_len, now_us)
                           : true;
    if (valid) {
      hooks_->rx_hook(bus, addr, data, len);
    }
    return valid;
  }

  bool safety_tx_hook(int bus, int addr, const uint8_t* data, int len,
                      const CanMsg* tx_msgs = nullptr, int tx_msgs_len = 0) noexcept {
    bool whitelisted = (tx_msgs && tx_msgs_len > 0) ? msg_allowed(bus, addr, len, tx_msgs, tx_msgs_len) : true;
    if (mode_ == SafetyMode::AllOutput || mode_ == SafetyMode::Elm327) {
      whitelisted = true;
    }
    if (mode_ == SafetyMode::Silent || mode_ == SafetyMode::NoOutput) {
      return false;
    }
    return !relay_malfunction_ && whitelisted && hooks_->tx_hook(bus, addr, data, len);
  }

  bool safety_tx_lin_hook(int lin_num, const uint8_t* data, int len) noexcept {
    return hooks_->tx_lin_hook(lin_num, data, len);
  }

  int safety_fwd_hook(int bus, int addr) noexcept {
    return relay_malfunction_ ? -1 : hooks_->fwd_hook(bus, addr);
  }

  // Exact stock panda/board/safety.h::safety_tick RX freshness & counter watchdog
  bool safety_tick(RxCheck* checks, int len, uint32_t now_us) noexcept {
    bool rx_checks_invalid = false;
    for (int i = 0; i < len; ++i) {
      auto& c = checks[i];
      const uint32_t elapsed = now_us - c.last_timestamp_us;
      c.lagging = !c.msg_seen || (c.expected_timestep_us > 0 && elapsed > c.expected_timestep_us * kMaxMissedMsgs);
      if (c.lagging || !c.valid_checksum || c.wrong_counters >= kMaxWrongCounters) {
        rx_checks_invalid = true;
      }
    }
    safety_rx_checks_invalid_ = rx_checks_invalid;
    if (rx_checks_invalid) {
      controls_allowed_ = false;
    }
    return !rx_checks_invalid;
  }

  bool rx_checks_invalid() const noexcept { return safety_rx_checks_invalid_; }

  void update_angle_and_speed_samples(int angle_can, double v_ego_ms) noexcept {
    update_sample(angle_meas_, angle_can);
    update_sample(vehicle_speed_, round_c(static_cast<float>(v_ego_ms * kVehicleSpeedFactor)));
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
  int desired_angle_last_ = 0;
  int alternative_experience_ = 0;
  bool safety_rx_checks_invalid_ = false;
  SampleT torque_driver_{};
  SampleT torque_meas_{};
  SampleT angle_meas_{};
  SampleT vehicle_speed_{};
};

}  // namespace lp
