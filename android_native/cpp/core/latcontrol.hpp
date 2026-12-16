#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>

#include "drive_helpers.hpp"
#include "pid_controller.hpp"
#include "radar_service.hpp"
#include "thermal_service.hpp"
#include "vehicle_model.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/:
//   latcontrol.py, latcontrol_pid.py, latcontrol_torque.py,
//   latcontrol_indi.py, latcontrol_lqr.py, latcontrol_angle.py
// ---------------------------------------------------------------------------
inline constexpr double kMinLateralControlSpeed = 0.3;          // m/s
inline constexpr double kSteerAngleSaturationThreshold = 2.5;   // deg
inline constexpr double kLowSpeedX[4] = {0.0, 10.0, 20.0, 30.0};
inline constexpr double kLowSpeedY[4] = {15.0, 13.0, 10.0, 5.0};

struct LatCarState {
  double v_ego = 0.0;
  double steering_angle_deg = 0.0;
  double steering_rate_deg = 0.0;
  double steering_torque_eps = 0.0;
  bool steering_pressed = false;
};

struct LiveLatParams {
  double angle_offset_deg = 0.0;
  double angle_offset_average_deg = 0.0;
  double roll = 0.0;
};

struct LatControlOutput {
  double output_steer = 0.0;
  double desired_angle_deg = 0.0;
  bool active = false;
  bool saturated = false;
  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
  double f = 0.0;
  double error = 0.0;
  double actual_lat_accel = 0.0;
  double desired_lat_accel = 0.0;
};

class LatControlBase {
 public:
  static constexpr double kDtCtrl = 0.01;
  double sat_count_rate = 1.0 * kDtCtrl;
  double sat_limit = 0.8;
  double sat_count = 0.0;
  double sat_check_min_speed = 10.0;
  double steer_max = 1.0;

  explicit LatControlBase(double steer_limit_timer = 0.8) noexcept : sat_limit(steer_limit_timer) {}
  virtual ~LatControlBase() = default;

  virtual void reset() noexcept { sat_count = 0.0; }

  bool check_saturation(bool saturated, const LatCarState& cs, bool steer_limited) noexcept {
    if (saturated && cs.v_ego > sat_check_min_speed && !steer_limited && !cs.steering_pressed) {
      sat_count += sat_count_rate;
    } else {
      sat_count -= sat_count_rate;
    }
    sat_count = std::clamp(sat_count, 0.0, sat_limit);
    return sat_count > (sat_limit - 1e-3);
  }
};

// --- 1) LatControlPID (latcontrol_pid.py) ---
struct LatPidParams {
  double steer_limit_timer = 0.8;
  GainTable kp{{0.0}, {0.2}};
  GainTable ki{{0.0}, {0.05}};
  double kf = 0.00006;
  std::function<double(double, double)> feedforward_fn = [](double angle_deg, double v_ego) {
    return angle_deg * v_ego * v_ego;
  };
};

class LatControlPID : public LatControlBase {
 public:
  explicit LatControlPID(const LatPidParams& p = {})
      : LatControlBase(p.steer_limit_timer),
        pid_(p.kp, p.ki, p.kf, GainTable(0.0), steer_max, -steer_max, 1.0 / kDtCtrl),
        ff_fn_(p.feedforward_fn) {}

  void reset() noexcept override {
    LatControlBase::reset();
    pid_.reset();
  }

  LatControlOutput update(bool active, const LatCarState& cs, const VehicleModel& vm,
                          const LiveLatParams& params, bool steer_limited,
                          double desired_curvature) noexcept {
    LatControlOutput out{};
    const double angle_no_off = vm.get_steer_from_curvature(-desired_curvature, cs.v_ego, params.roll) * (180.0 / std::numbers::pi);
    const double angle_des = angle_no_off + params.angle_offset_deg;
    const double err = angle_des - cs.steering_angle_deg;
    out.desired_angle_deg = angle_des;
    out.error = err;

    if (!active) {
      pid_.reset();
      return out;
    }
    const double ff = ff_fn_ ? ff_fn_(angle_no_off, cs.v_ego) : angle_no_off;
    out.output_steer = pid_.update(err, 0.0, cs.v_ego, cs.steering_pressed, ff, false);
    out.active = true;
    out.p = pid_.p;
    out.i = pid_.i;
    out.d = pid_.d;
    out.f = pid_.f;
    out.saturated = check_saturation(steer_max - std::abs(out.output_steer) < 1e-3, cs, steer_limited);
    return out;
  }

 private:
  PIDController pid_;
  std::function<double(double, double)> ff_fn_;
};

// --- 2) LatControlTorque (latcontrol_torque.py) ---
struct LatTorqueParams {
  double steer_limit_timer = 0.8;
  double kp = 1.0;
  double ki = 0.1;
  double kf = 1.0;
  double lat_accel_factor = 2.5;
  double lat_accel_offset = 0.0;
  double friction = 0.1;
  double friction_threshold = 0.2;
  bool use_steering_angle = true;
  double steering_angle_deadzone_deg = 0.0;
};

class LatControlTorque : public LatControlBase {
 public:
  explicit LatControlTorque(const LatTorqueParams& p = {})
      : LatControlBase(p.steer_limit_timer),
        tp_(p),
        pid_(GainTable(p.kp), GainTable(p.ki), p.kf, GainTable(0.0), steer_max, -steer_max, 1.0 / kDtCtrl) {}

  void update_live_torque_params(double lat_accel_factor, double lat_accel_offset, double friction) noexcept {
    tp_.lat_accel_factor = lat_accel_factor;
    tp_.lat_accel_offset = lat_accel_offset;
    tp_.friction = friction;
  }

  void reset() noexcept override {
    LatControlBase::reset();
    pid_.reset();
  }

  // Exact stock CarInterfaceBase.torque_from_lateral_accel_linear
  double torque_from_lateral_accel(double lateral_accel_value, double lateral_accel_error,
                                   double lateral_accel_deadzone, bool friction_compensation) const noexcept {
    const double friction = get_friction(lateral_accel_error, lateral_accel_deadzone,
                                         tp_.friction_threshold, tp_.friction, friction_compensation);
    return (lateral_accel_value - tp_.lat_accel_offset) / tp_.lat_accel_factor + friction;
  }

  LatControlOutput update(bool active, const LatCarState& cs, const VehicleModel& vm,
                          const LiveLatParams& params, bool steer_limited,
                          double desired_curvature, double llk_yaw_rate_rad_s = 0.0) noexcept {
    LatControlOutput out{};
    if (!active) {
      pid_.reset();
      return out;
    }

    constexpr double kDegToRad = std::numbers::pi / 180.0;
    double actual_curvature = 0.0;
    double curvature_deadzone = 0.0;
    if (tp_.use_steering_angle) {
      actual_curvature = -vm.calc_curvature((cs.steering_angle_deg - params.angle_offset_deg) * kDegToRad, cs.v_ego, params.roll);
      curvature_deadzone = std::abs(vm.calc_curvature(tp_.steering_angle_deadzone_deg * kDegToRad, cs.v_ego, 0.0));
    } else {
      const double curv_vm = -vm.calc_curvature((cs.steering_angle_deg - params.angle_offset_deg) * kDegToRad, cs.v_ego, params.roll);
      const double curv_llk = (std::abs(cs.v_ego) > 1e-6) ? (llk_yaw_rate_rad_s / cs.v_ego) : curv_vm;
      const double xp[2] = {2.0, 5.0};
      const double fp[2] = {curv_vm, curv_llk};
      actual_curvature = linear_interp(cs.v_ego, xp, fp, 2);
      curvature_deadzone = 0.0;
    }

    const double v2 = cs.v_ego * cs.v_ego;
    const double desired_lat_accel = desired_curvature * v2;
    const double actual_lat_accel = actual_curvature * v2;
    const double lat_accel_deadzone = curvature_deadzone * v2;

    const double lsf_raw = linear_interp(cs.v_ego, kLowSpeedX, kLowSpeedY, 4);
    const double low_speed_factor = lsf_raw * lsf_raw;
    const double setpoint = desired_lat_accel + low_speed_factor * desired_curvature;
    const double measurement = actual_lat_accel + low_speed_factor * actual_curvature;
    const double gravity_adjusted = desired_lat_accel - params.roll * kAccelerationDueToGravity;

    const double t_sp = torque_from_lateral_accel(setpoint, setpoint, lat_accel_deadzone, false);
    const double t_meas = torque_from_lateral_accel(measurement, measurement, lat_accel_deadzone, false);
    out.error = t_sp - t_meas;
    const double ff = torque_from_lateral_accel(gravity_adjusted, desired_lat_accel - actual_lat_accel,
                                                lat_accel_deadzone, true);

    const bool freeze_i = steer_limited || cs.steering_pressed || (cs.v_ego < 5.0);
    const double output_torque = pid_.update(out.error, 0.0, cs.v_ego, false, ff, freeze_i);

    out.active = true;
    out.p = pid_.p;
    out.i = pid_.i;
    out.d = pid_.d;
    out.f = pid_.f;
    out.output_steer = -output_torque;  // Exact stock sign convention: left is positive -> return -output_torque
    out.actual_lat_accel = actual_lat_accel;
    out.desired_lat_accel = desired_lat_accel;
    out.saturated = check_saturation(steer_max - std::abs(output_torque) < 1e-3, cs, steer_limited);
    return out;
  }

 private:
  LatTorqueParams tp_;
  PIDController pid_;
};

// --- 3) LatControlINDI (latcontrol_indi.py) ---
struct LatIndiParams {
  double steer_limit_timer = 0.8;
  GainTable rc{{0.0}, {0.1}};
  GainTable g{{0.0}, {1.0}};
  GainTable outer_loop_gain{{0.0}, {4.0}};
  GainTable inner_loop_gain{{0.0}, {6.0}};
};

class LatControlINDI : public LatControlBase {
 public:
  explicit LatControlINDI(const LatIndiParams& p = {})
      : LatControlBase(p.steer_limit_timer),
        rc_tab_(p.rc),
        g_tab_(p.g),
        outer_tab_(p.outer_loop_gain),
        inner_tab_(p.inner_loop_gain),
        steer_filter_(0.0, rc_tab_.eval(0.0), kDtCtrl, true) {
    // Exact stock A - K*C matrix from latcontrol_indi.py
    static constexpr double A[3][3] = {
        {1.0, kDtCtrl, 0.0},
        {0.0, 1.0, kDtCtrl},
        {0.0, 0.0, 1.0},
    };
    static constexpr double K_init[3][2] = {
        {7.30262179e-01, 2.07003658e-04},
        {7.29394177e+00, 1.39159419e-02},
        {1.71022442e+01, 3.38495381e-02},
    };
    for (int r = 0; r < 3; ++r) {
      K_[r][0] = K_init[r][0];
      K_[r][1] = K_init[r][1];
      A_K_[r][0] = A[r][0] - K_[r][0];
      A_K_[r][1] = A[r][1] - K_[r][1];
      A_K_[r][2] = A[r][2];
    }
    reset();
  }

  void reset() noexcept override {
    LatControlBase::reset();
    steer_filter_.set(0.0);
    speed_ = 0.0;
  }

  double RC() const noexcept { return rc_tab_.eval(speed_); }
  double G() const noexcept { return g_tab_.eval(speed_); }
  double outer_loop_gain() const noexcept { return outer_tab_.eval(speed_); }
  double inner_loop_gain() const noexcept { return inner_tab_.eval(speed_); }

  LatControlOutput update(bool active, const LatCarState& cs, const VehicleModel& vm,
                          const LiveLatParams& params, double last_steer_actuator,
                          bool steer_limited, double desired_curvature,
                          double desired_curvature_rate) noexcept {
    constexpr double kDegToRad = std::numbers::pi / 180.0;
    speed_ = cs.v_ego;
    const double y0 = cs.steering_angle_deg * kDegToRad;
    const double y1 = cs.steering_rate_deg * kDegToRad;
    std::array<double, 3> x_next{};
    for (int r = 0; r < 3; ++r) {
      x_next[r] = A_K_[r][0] * x_[0] + A_K_[r][1] * x_[1] + A_K_[r][2] * x_[2] +
                  K_[r][0] * y0 + K_[r][1] * y1;
    }
    x_ = x_next;

    const double steers_des =
        vm.get_steer_from_curvature(-desired_curvature, cs.v_ego, params.roll) + params.angle_offset_deg * kDegToRad;
    const double rate_des = vm.get_steer_from_curvature(-desired_curvature_rate, cs.v_ego, 0.0);

    LatControlOutput out{};
    out.desired_angle_deg = steers_des;  // Exact stock return value is steers_des in rad
    if (!active) {
      steer_filter_.set(0.0);
      return out;
    }

    steer_filter_.update_alpha(RC());
    steer_filter_.update(last_steer_actuator);

    const double rate_sp = outer_loop_gain() * (steers_des - x_[0]) + rate_des;
    const double accel_sp = inner_loop_gain() * (rate_sp - x_[1]);
    const double accel_err = accel_sp - x_[2];
    double delta_u = (1.0 / G()) * accel_err;
    if (cs.steering_pressed && (delta_u * last_steer_actuator > 0.0)) {
      delta_u = 0.0;
    }

    out.output_steer = std::clamp(steer_filter_.value() + delta_u, -steer_max, steer_max);
    out.active = true;
    out.error = accel_err;
    out.saturated = check_saturation(steer_max - std::abs(out.output_steer) < 1e-3, cs, steer_limited);
    return out;
  }

 private:
  double K_[3][2]{};
  double A_K_[3][3]{};
  std::array<double, 3> x_{0.0, 0.0, 0.0};
  double speed_ = 0.0;
  GainTable rc_tab_;
  GainTable g_tab_;
  GainTable outer_tab_;
  GainTable inner_tab_;
  FirstOrderFilter steer_filter_;
};

// --- 4) LatControlLQR (latcontrol_lqr.py) ---
struct LatLqrParams {
  double steer_limit_timer = 0.8;
  double scale = 1500.0;
  double ki = 0.05;
  double a[4]{0.0, 1.0, -0.22619643, 1.21822268};
  double b[2]{-1.92006585e-04, 3.95603032e-05};
  double c[2]{1.0, 0.0};
  double k[2]{-110.0, 451.0};
  double l[2]{0.33, 0.318};
  double dc_gain = 0.002237852961363602;
};

class LatControlLQR : public LatControlBase {
 public:
  explicit LatControlLQR(const LatLqrParams& p = {})
      : LatControlBase(p.steer_limit_timer), p_(p) {
    reset();
  }

  void reset() noexcept override {
    LatControlBase::reset();
    i_lqr_ = 0.0;
  }

  LatControlOutput update(bool active, const LatCarState& cs, const VehicleModel& vm,
                          const LiveLatParams& params, bool steer_limited,
                          double desired_curvature) noexcept {
    LatControlOutput out{};
    const double t_scale_base = 0.45 + cs.v_ego / 60.0;
    const double torque_scale = t_scale_base * t_scale_base;

    const double steering_angle_no_offset = cs.steering_angle_deg - params.angle_offset_average_deg;
    double desired_angle = vm.get_steer_from_curvature(-desired_curvature, cs.v_ego, params.roll) * (180.0 / std::numbers::pi);
    desired_angle += (params.angle_offset_deg - params.angle_offset_average_deg);
    out.desired_angle_deg = desired_angle;

    // Kalman state update
    const double angle_steers_k = p_.c[0] * x_hat_[0] + p_.c[1] * x_hat_[1];
    const double e = steering_angle_no_offset - angle_steers_k;
    const double u_eps = cs.steering_torque_eps / torque_scale;
    const double x0 = p_.a[0] * x_hat_[0] + p_.a[1] * x_hat_[1] + p_.b[0] * u_eps + p_.l[0] * e;
    const double x1 = p_.a[2] * x_hat_[0] + p_.a[3] * x_hat_[1] + p_.b[1] * u_eps + p_.l[1] * e;
    x_hat_[0] = x0;
    x_hat_[1] = x1;

    double lqr_output = 0.0;
    if (!active) {
      reset();
    } else {
      out.active = true;
      const double u_lqr = desired_angle / p_.dc_gain - (p_.k[0] * x_hat_[0] + p_.k[1] * x_hat_[1]);
      lqr_output = torque_scale * u_lqr / p_.scale;

      if (cs.steering_pressed) {
        const double sgn = (i_lqr_ > 0.0) ? 1.0 : ((i_lqr_ < 0.0) ? -1.0 : 0.0);
        i_lqr_ -= (0.3 * kDtCtrl) * sgn;
      } else {
        const double error = desired_angle - angle_steers_k;
        const double i_next = i_lqr_ + p_.ki * kDtCtrl * error;
        const double ctrl = lqr_output + i_next;
        if ((error >= 0.0 && (ctrl <= steer_max || i_next < 0.0)) ||
            (error <= 0.0 && (ctrl >= -steer_max || i_next > 0.0))) {
          i_lqr_ = i_next;
        }
      }
      out.output_steer = std::clamp(lqr_output + i_lqr_, -steer_max, steer_max);
    }

    out.i = i_lqr_;
    out.f = lqr_output;
    out.saturated = check_saturation(steer_max - std::abs(out.output_steer) < 1e-3, cs, steer_limited);
    return out;
  }

 private:
  LatLqrParams p_;
  std::array<double, 2> x_hat_{0.0, 0.0};
  double i_lqr_ = 0.0;
};

// --- 5) LatControlAngle (latcontrol_angle.py) ---
class LatControlAngle : public LatControlBase {
 public:
  explicit LatControlAngle(double steer_limit_timer = 0.8) noexcept
      : LatControlBase(steer_limit_timer) {
    sat_check_min_speed = 5.0;
  }

  LatControlOutput update(bool active, const LatCarState& cs, const VehicleModel& vm,
                          const LiveLatParams& params, double desired_curvature) noexcept {
    LatControlOutput out{};
    double angle_steers_des = cs.steering_angle_deg;
    if (active) {
      out.active = true;
      angle_steers_des =
          vm.get_steer_from_curvature(-desired_curvature, cs.v_ego, params.roll) * (180.0 / std::numbers::pi) +
          params.angle_offset_deg;
    }
    const bool angle_sat = std::abs(angle_steers_des - cs.steering_angle_deg) > kSteerAngleSaturationThreshold;
    out.saturated = check_saturation(angle_sat, cs, false);
    out.desired_angle_deg = angle_steers_des;
    out.output_steer = 0.0;
    return out;
  }
};

}  // namespace lp
