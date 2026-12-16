#pragma once

#include <algorithm>
#include <array>
#include <vector>

#include "drive_helpers.hpp"
#include "pid_controller.hpp"
#include "radar_service.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/longcontrol.py
// ---------------------------------------------------------------------------
enum class LongCtrlState : int {
  Off = 0,
  Pid = 1,
  Stopping = 2,
  Starting = 3,
};

struct LongControlParams {
  bool enable_gas_interceptor = false;
  bool stopping_control = true;
  bool starting_state = false;
  double v_ego_stopping = 0.5;
  double v_ego_starting = 0.5;
  double stop_accel = -2.0;
  double stopping_decel_rate = 0.8;
  double start_accel = 1.2;
  double longitudinal_actuator_delay_lower_bound = 0.15;
  double longitudinal_actuator_delay_upper_bound = 0.15;
  GainTable kp{{0.0, 5.0, 35.0}, {1.2, 0.8, 0.5}};
  GainTable ki{{0.0, 35.0}, {0.18, 0.12}};
  double kf = 1.0;
  GainTable deadzone{{0.0}, {0.0}};
};

inline LongCtrlState long_control_state_trans(const LongControlParams& cp,
                                              bool active,
                                              LongCtrlState long_control_state,
                                              double v_ego,
                                              double v_target,
                                              double v_target_1sec,
                                              bool brake_pressed,
                                              bool cruise_standstill) noexcept {
  cruise_standstill = cruise_standstill && !cp.enable_gas_interceptor;
  const bool accelerating = v_target_1sec > v_target;
  const bool planned_stop =
      (v_target < cp.v_ego_stopping) && (v_target_1sec < cp.v_ego_stopping) && !accelerating;
  const bool stay_stopped =
      (v_ego < cp.v_ego_stopping) && (brake_pressed || cruise_standstill);
  const bool stopping_condition = planned_stop || stay_stopped;

  const bool starting_condition =
      (v_target_1sec > cp.v_ego_starting) && accelerating && !cruise_standstill && !brake_pressed;
  const bool started_condition = v_ego > cp.v_ego_starting;

  if (!active) {
    long_control_state = LongCtrlState::Off;
  } else {
    if (long_control_state == LongCtrlState::Off || long_control_state == LongCtrlState::Pid) {
      long_control_state = LongCtrlState::Pid;
      if (stopping_condition) {
        long_control_state = LongCtrlState::Stopping;
      }
    } else if (long_control_state == LongCtrlState::Stopping) {
      if (starting_condition && cp.starting_state) {
        long_control_state = LongCtrlState::Starting;
      } else if (starting_condition) {
        long_control_state = LongCtrlState::Pid;
      }
    } else if (long_control_state == LongCtrlState::Starting) {
      if (stopping_condition) {
        long_control_state = LongCtrlState::Stopping;
      } else if (started_condition) {
        long_control_state = LongCtrlState::Pid;
      }
    }
  }
  return long_control_state;
}

class LongControl {
 public:
  static constexpr double kDtCtrl = 0.01;

  explicit LongControl(const LongControlParams& cp = {})
      : cp_(cp),
        pid_(cp.kp, cp.ki, cp.kf, GainTable(0.0), 1e308, -1e308, 1.0 / kDtCtrl) {}

  void reset(double v_pid_in) noexcept {
    pid_.reset();
    v_pid = v_pid_in;
  }

  double update(bool active,
                double v_ego,
                bool brake_pressed,
                bool cruise_standstill,
                const std::array<double, kDriveControlN>& speeds,
                const std::array<double, kDriveControlN>& accels,
                bool plan_valid,
                std::array<double, 2> accel_limits,
                double t_since_plan) noexcept {
    static constexpr auto kTIdxsD = [] {
      std::array<double, kDriveControlN> a{};
      for (int i = 0; i < kDriveControlN; ++i) {
        const double frac = static_cast<double>(i) / 32.0;
        a[i] = 10.0 * frac * frac;
      }
      return a;
    }();

    double v_target = 0.0;
    double v_target_now = 0.0;
    double v_target_1sec = 0.0;
    double a_target = 0.0;

    if (plan_valid) {
      v_target_now = linear_interp(t_since_plan, kTIdxsD.data(), speeds.data(), kDriveControlN);
      const double a_target_now = linear_interp(t_since_plan, kTIdxsD.data(), accels.data(), kDriveControlN);

      const double v_target_lower = linear_interp(
          cp_.longitudinal_actuator_delay_lower_bound + t_since_plan, kTIdxsD.data(), speeds.data(), kDriveControlN);
      const double a_target_lower =
          2.0 * (v_target_lower - v_target_now) / cp_.longitudinal_actuator_delay_lower_bound - a_target_now;

      const double v_target_upper = linear_interp(
          cp_.longitudinal_actuator_delay_upper_bound + t_since_plan, kTIdxsD.data(), speeds.data(), kDriveControlN);
      const double a_target_upper =
          2.0 * (v_target_upper - v_target_now) / cp_.longitudinal_actuator_delay_upper_bound - a_target_now;

      v_target = std::min(v_target_lower, v_target_upper);
      a_target = std::min(a_target_lower, a_target_upper);

      v_target_1sec = linear_interp(
          cp_.longitudinal_actuator_delay_upper_bound + t_since_plan + 1.0, kTIdxsD.data(), speeds.data(), kDriveControlN);
    }

    pid_.neg_limit = accel_limits[0];
    pid_.pos_limit = accel_limits[1];

    double output_accel = last_output_accel;
    long_control_state = long_control_state_trans(
        cp_, active, long_control_state, v_ego, v_target, v_target_1sec, brake_pressed, cruise_standstill);

    if (long_control_state == LongCtrlState::Off) {
      reset(v_ego);
      output_accel = 0.0;
    } else if (long_control_state == LongCtrlState::Stopping) {
      if (output_accel > cp_.stop_accel) {
        output_accel = std::min(output_accel, 0.0);
        output_accel -= cp_.stopping_decel_rate * kDtCtrl;
      }
      reset(v_ego);
    } else if (long_control_state == LongCtrlState::Starting) {
      output_accel = cp_.start_accel;
      reset(v_ego);
    } else if (long_control_state == LongCtrlState::Pid) {
      v_pid = v_target_now;
      const bool prevent_overshoot =
          !cp_.stopping_control && v_ego < 1.5 && v_target_1sec < 0.7 && v_target_1sec < v_pid;
      const double deadzone = cp_.deadzone.eval(v_ego);
      const double error = v_pid - v_ego;
      const double error_deadzone = apply_deadzone(error, deadzone);
      output_accel = pid_.update(error_deadzone, 0.0, v_ego, false, a_target, prevent_overshoot);
    }

    last_output_accel = std::clamp(output_accel, accel_limits[0], accel_limits[1]);
    return last_output_accel;
  }

  LongCtrlState long_control_state = LongCtrlState::Off;
  double v_pid = 0.0;
  double last_output_accel = 0.0;
  const PIDController& pid() const noexcept { return pid_; }

 private:
  LongControlParams cp_;
  PIDController pid_;
};

}  // namespace lp
