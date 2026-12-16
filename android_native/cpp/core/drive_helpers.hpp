#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "model_output.hpp"
#include "radar_service.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/drive_helpers.py
// ---------------------------------------------------------------------------
inline constexpr double kVCruiseMin = 8.0;
inline constexpr double kVCruiseMax = 145.0;
inline constexpr double kVCruiseUnset = 255.0;
inline constexpr double kVCruiseInitial = 40.0;
inline constexpr double kVCruiseInitialExperimentalMode = 55.0;
inline constexpr double kImperialIncrement = 1.6;
inline constexpr double kMinSpeed = 1.0;
inline constexpr int kDriveControlN = 17;
inline constexpr double kCarRotationRadius = 0.0;
inline constexpr double kMaxLateralJerk = 5.0;
inline constexpr double kMaxVelErr = 5.0;
inline constexpr int kCruiseLongPress = 50;
inline constexpr double kDtCtrlDrive = 0.01;
inline constexpr double kDtMdlDrive = 0.05;
inline constexpr double kMsToKph = 3.6;

inline constexpr double apply_deadzone(double error, double deadzone) noexcept {
  if (error > deadzone) return error - deadzone;
  if (error < -deadzone) return error + deadzone;
  return 0.0;
}

inline constexpr double apply_center_deadzone(double error, double deadzone) noexcept {
  if (error > -deadzone && error < deadzone) return 0.0;
  return error;
}

inline constexpr double rate_limit(double new_value, double last_value,
                                   double dw_step, double up_step) noexcept {
  return std::clamp(new_value, last_value + dw_step, last_value + up_step);
}

inline std::pair<double, double> get_lag_adjusted_curvature(
    double steer_actuator_delay,
    double v_ego,
    const std::array<double, kDriveControlN>& psis,
    const std::array<double, kDriveControlN>& curvatures,
    const std::array<double, kDriveControlN>& curvature_rates) noexcept {
  v_ego = std::max(kMinSpeed, v_ego);
  const double delay = steer_actuator_delay + 0.2;

  static constexpr auto kTIdxsD = [] {
    std::array<double, kDriveControlN> a{};
    for (int i = 0; i < kDriveControlN; ++i) {
      const double frac = static_cast<double>(i) / 32.0;
      a[i] = 10.0 * frac * frac;
    }
    return a;
  }();

  const double current_curvature_desired = curvatures[0];
  const double psi = linear_interp(delay, kTIdxsD.data(), psis.data(), kDriveControlN);
  const double average_curvature_desired = psi / (v_ego * delay);
  const double desired_curvature = 2.0 * average_curvature_desired - current_curvature_desired;

  const double desired_curvature_rate = curvature_rates[0];
  const double max_curvature_rate = kMaxLateralJerk / (v_ego * v_ego);
  const double safe_desired_curvature_rate =
      std::clamp(desired_curvature_rate, -max_curvature_rate, max_curvature_rate);
  const double safe_desired_curvature =
      std::clamp(desired_curvature,
                 current_curvature_desired - max_curvature_rate * kDtMdlDrive,
                 current_curvature_desired + max_curvature_rate * kDtMdlDrive);
  return {safe_desired_curvature, safe_desired_curvature_rate};
}

inline double clip_curvature(double v_ego, double prev_curvature, double new_curvature) noexcept {
  v_ego = std::max(kMinSpeed, v_ego);
  const double max_curvature_rate = kMaxLateralJerk / (v_ego * v_ego);
  return std::clamp(new_curvature,
                    prev_curvature - max_curvature_rate * kDtCtrlDrive,
                    prev_curvature + max_curvature_rate * kDtCtrlDrive);
}

inline double get_friction(double lateral_accel_error,
                           double lateral_accel_deadzone,
                           double friction_threshold,
                           double torque_friction,
                           bool friction_compensation) noexcept {
  if (!friction_compensation) return 0.0;
  const double xp[2] = {-friction_threshold, friction_threshold};
  const double fp[2] = {-torque_friction, torque_friction};
  return linear_interp(apply_center_deadzone(lateral_accel_error, lateral_accel_deadzone), xp, fp, 2);
}

inline double get_speed_error_val(double temporal_pose_vx, double v_ego) noexcept {
  return std::clamp(temporal_pose_vx - v_ego, -kMaxVelErr, kMaxVelErr);
}

// Button event types matching cereal car.CarState.ButtonEvent.Type
enum class CruiseButtonType : int {
  Unknown = 0,
  AccelCruise = 1,
  DecelCruise = 2,
  Cancel = 3,
  SetCruise = 4,
  ResumeCruise = 5,
};

struct CruiseButtonEvent {
  CruiseButtonType type = CruiseButtonType::Unknown;
  bool pressed = false;
};

struct VCruiseCarState {
  bool cruise_available = false;
  bool cruise_standstill = false;
  double cruise_speed_ms = 0.0;
  double cruise_speed_cluster_ms = 0.0;
  bool gas_pressed = false;
  double v_ego = 0.0;
  std::vector<CruiseButtonEvent> button_events;
};

class VCruiseHelper {
 public:
  explicit VCruiseHelper(bool pcm_cruise = true) noexcept : pcm_cruise_(pcm_cruise) {}

  bool v_cruise_initialized() const noexcept { return v_cruise_kph_ != kVCruiseUnset; }
  double v_cruise_kph() const noexcept { return v_cruise_kph_; }
  double v_cruise_cluster_kph() const noexcept { return v_cruise_cluster_kph_; }

  void update_v_cruise(const VCruiseCarState& cs, bool enabled, bool is_metric) noexcept {
    v_cruise_kph_last_ = v_cruise_kph_;
    if (cs.cruise_available) {
      if (!pcm_cruise_) {
        update_v_cruise_non_pcm(cs, enabled, is_metric);
        v_cruise_cluster_kph_ = v_cruise_kph_;
        update_button_timers(cs, enabled);
      } else {
        v_cruise_kph_ = cs.cruise_speed_ms * kMsToKph;
        v_cruise_cluster_kph_ = cs.cruise_speed_cluster_ms * kMsToKph;
      }
    } else {
      v_cruise_kph_ = kVCruiseUnset;
      v_cruise_cluster_kph_ = kVCruiseUnset;
    }
  }

  void initialize_v_cruise(const VCruiseCarState& cs, bool experimental_mode) noexcept {
    if (pcm_cruise_) return;
    const double initial = experimental_mode ? kVCruiseInitialExperimentalMode : kVCruiseInitial;
    bool has_resume = false;
    for (const auto& b : cs.button_events) {
      if (b.type == CruiseButtonType::AccelCruise || b.type == CruiseButtonType::ResumeCruise) {
        has_resume = true;
        break;
      }
    }
    if (has_resume && v_cruise_kph_last_ < 250.0) {
      v_cruise_kph_ = v_cruise_kph_last_;
    } else {
      v_cruise_kph_ = std::round(std::clamp(cs.v_ego * kMsToKph, initial, kVCruiseMax));
    }
    v_cruise_cluster_kph_ = v_cruise_kph_;
  }

 private:
  static int btn_idx(CruiseButtonType t) noexcept {
    if (t == CruiseButtonType::DecelCruise) return 0;
    if (t == CruiseButtonType::AccelCruise) return 1;
    return -1;
  }

  void update_v_cruise_non_pcm(const VCruiseCarState& cs, bool enabled, bool is_metric) noexcept {
    if (!enabled) return;

    bool long_press = false;
    int selected = -1;
    double delta = is_metric ? 1.0 : kImperialIncrement;

    bool found_release = false;
    for (const auto& b : cs.button_events) {
      const int idx = btn_idx(b.type);
      if (idx >= 0 && !b.pressed) {
        if (button_timers_[idx] > kCruiseLongPress) return;  // end long press
        selected = idx;
        found_release = true;
        break;
      }
    }
    if (!found_release) {
      for (int idx = 0; idx < 2; ++idx) {
        if (button_timers_[idx] > 0 && (button_timers_[idx] % kCruiseLongPress) == 0) {
          selected = idx;
          long_press = true;
          break;
        }
      }
    }
    if (selected < 0) return;

    const bool is_accel = (selected == 1);
    const bool cruise_standstill = button_change_standstill_[selected] || cs.cruise_standstill;
    if (is_accel && cruise_standstill) return;
    if (!button_change_enabled_[selected]) return;

    delta *= (long_press ? 5.0 : 1.0);
    if (long_press && std::fmod(v_cruise_kph_, delta) != 0.0) {
      v_cruise_kph_ = (is_accel ? std::ceil(v_cruise_kph_ / delta) : std::floor(v_cruise_kph_ / delta)) * delta;
    } else {
      v_cruise_kph_ += delta * (is_accel ? 1.0 : -1.0);
    }

    if (cs.gas_pressed && !is_accel) {
      v_cruise_kph_ = std::max(v_cruise_kph_, cs.v_ego * kMsToKph);
    }

    v_cruise_kph_ = std::clamp(std::round(v_cruise_kph_ * 10.0) / 10.0, kVCruiseMin, kVCruiseMax);
  }

  void update_button_timers(const VCruiseCarState& cs, bool enabled) noexcept {
    for (int i = 0; i < 2; ++i) {
      if (button_timers_[i] > 0) ++button_timers_[i];
    }
    for (const auto& b : cs.button_events) {
      const int idx = btn_idx(b.type);
      if (idx >= 0) {
        button_timers_[idx] = b.pressed ? 1 : 0;
        button_change_standstill_[idx] = cs.cruise_standstill;
        button_change_enabled_[idx] = enabled;
      }
    }
  }

  bool pcm_cruise_ = true;
  double v_cruise_kph_ = kVCruiseUnset;
  double v_cruise_cluster_kph_ = kVCruiseUnset;
  double v_cruise_kph_last_ = 0.0;
  int button_timers_[2]{0, 0};            // [0]=decel, [1]=accel
  bool button_change_standstill_[2]{false, false};
  bool button_change_enabled_[2]{false, false};
};

}  // namespace lp
