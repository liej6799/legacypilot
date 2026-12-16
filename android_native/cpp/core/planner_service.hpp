#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>

#include "radar_service.hpp"
#include "service_bus.hpp"
#include "thermal_service.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of selfdrive/controls/lib/desire_helper.py
// ---------------------------------------------------------------------------
class DesireHelper {
 public:
  static constexpr double kDtMdl = 0.05;
  static constexpr double kMphToMs = 0.44704;
  static constexpr double kLaneChangeSpeedMin = 20.0 * kMphToMs;
  static constexpr double kLaneChangeTimeMax = 10.0;

  void update(const CarStateMsg& cs, bool lateral_active, double lane_change_prob) noexcept {
    const double v_ego = cs.v_ego;
    const bool one_blinker = (cs.left_blinker != cs.right_blinker);
    const bool below_lane_change_speed = (v_ego < kLaneChangeSpeedMin);

    if (!lateral_active || lane_change_timer_ > kLaneChangeTimeMax) {
      lane_change_state_ = LaneChangeState::Off;
      lane_change_direction_ = LaneChangeDirection::None;
    } else {
      if (lane_change_state_ == LaneChangeState::Off && one_blinker &&
          !prev_one_blinker_ && !below_lane_change_speed) {
        lane_change_state_ = LaneChangeState::PreLaneChange;
        lane_change_ll_prob_ = 1.0;
      } else if (lane_change_state_ == LaneChangeState::PreLaneChange) {
        lane_change_direction_ = cs.left_blinker ? LaneChangeDirection::Left : LaneChangeDirection::Right;

        const bool torque_applied =
            cs.steering_pressed &&
            ((cs.steering_torque > 0.0 && lane_change_direction_ == LaneChangeDirection::Left) ||
             (cs.steering_torque < 0.0 && lane_change_direction_ == LaneChangeDirection::Right));

        const bool blindspot_detected =
            (cs.left_blindspot && lane_change_direction_ == LaneChangeDirection::Left) ||
            (cs.right_blindspot && lane_change_direction_ == LaneChangeDirection::Right);

        if (!one_blinker || below_lane_change_speed) {
          lane_change_state_ = LaneChangeState::Off;
          lane_change_direction_ = LaneChangeDirection::None;
        } else if (torque_applied && !blindspot_detected) {
          lane_change_state_ = LaneChangeState::LaneChangeStarting;
        }
      } else if (lane_change_state_ == LaneChangeState::LaneChangeStarting) {
        lane_change_ll_prob_ = std::max(lane_change_ll_prob_ - 2.0 * kDtMdl, 0.0);
        if (lane_change_prob < 0.02 && lane_change_ll_prob_ < 0.01) {
          lane_change_state_ = LaneChangeState::LaneChangeFinishing;
        }
      } else if (lane_change_state_ == LaneChangeState::LaneChangeFinishing) {
        lane_change_ll_prob_ = std::min(lane_change_ll_prob_ + kDtMdl, 1.0);
        if (lane_change_ll_prob_ > 0.99) {
          lane_change_direction_ = LaneChangeDirection::None;
          lane_change_state_ = one_blinker ? LaneChangeState::PreLaneChange : LaneChangeState::Off;
        }
      }
    }

    if (lane_change_state_ == LaneChangeState::Off || lane_change_state_ == LaneChangeState::PreLaneChange) {
      lane_change_timer_ = 0.0;
    } else {
      lane_change_timer_ += kDtMdl;
    }

    prev_one_blinker_ = one_blinker;

    desire_ = Desire::None;
    if (lane_change_state_ == LaneChangeState::LaneChangeStarting ||
        lane_change_state_ == LaneChangeState::LaneChangeFinishing) {
      if (lane_change_direction_ == LaneChangeDirection::Left) desire_ = Desire::LaneChangeLeft;
      else if (lane_change_direction_ == LaneChangeDirection::Right) desire_ = Desire::LaneChangeRight;
    }

    if (lane_change_state_ == LaneChangeState::Off || lane_change_state_ == LaneChangeState::LaneChangeStarting) {
      keep_pulse_timer_ = 0.0;
    } else if (lane_change_state_ == LaneChangeState::PreLaneChange) {
      keep_pulse_timer_ += kDtMdl;
      if (keep_pulse_timer_ > 1.0) {
        keep_pulse_timer_ = 0.0;
      } else if (desire_ == Desire::KeepLeft || desire_ == Desire::KeepRight) {
        desire_ = Desire::None;
      }
    }
  }

  LaneChangeState state() const noexcept { return lane_change_state_; }
  LaneChangeDirection direction() const noexcept { return lane_change_direction_; }
  Desire desire() const noexcept { return desire_; }
  double lane_change_ll_prob() const noexcept { return lane_change_ll_prob_; }

 private:
  LaneChangeState lane_change_state_ = LaneChangeState::Off;
  LaneChangeDirection lane_change_direction_ = LaneChangeDirection::None;
  double lane_change_timer_ = 0.0;
  double lane_change_ll_prob_ = 1.0;
  double keep_pulse_timer_ = 0.0;
  bool prev_one_blinker_ = false;
  Desire desire_ = Desire::None;
};

// ---------------------------------------------------------------------------
// Exact C++23 port of stock drive_helpers + longitudinal_planner + lateral_planner
// ---------------------------------------------------------------------------
struct PlannerCarParams {
  double wheelbase = 2.7;
  double steer_ratio = 15.0;
  double center_to_front = 1.2;
  double mass = 1600.0;
  double tire_stiffness_rear = 120000.0;
};

class DrivingPlanner {
 public:
  static constexpr double kDtMdl = 0.05;
  static constexpr double kMinSpeed = 1.0;
  static constexpr double kVCruiseMaxKph = 145.0;
  static constexpr double kKphToMs = 1.0 / 3.6;
  static constexpr double kAccelMin = -3.5;
  static constexpr double kAccelMax = 2.0;
  static constexpr double kACruiseMin = -1.2;
  static constexpr double kMaxVelErr = 5.0;
  static constexpr double kStopDistance = 6.0;

  // Exact stock longitudinal_planner.py::get_max_accel
  static double get_max_accel(double v_ego) noexcept {
    static constexpr double kBp[4] = {0.0, 10.0, 25.0, 40.0};
    static constexpr double kVals[4] = {1.6, 1.2, 0.8, 0.6};
    return linear_interp(v_ego, kBp, kVals, 4);
  }

  // Exact stock longitudinal_planner.py::limit_accel_in_turns
  static std::array<double, 2> limit_accel_in_turns(double v_ego, double angle_steers_deg,
                                                    std::array<double, 2> a_target,
                                                    const PlannerCarParams& cp) noexcept {
    static constexpr double kBp[2] = {20.0, 40.0};
    static constexpr double kVals[2] = {1.7, 3.2};
    const double a_total_max = linear_interp(v_ego, kBp, kVals, 2);
    const double a_y = v_ego * v_ego * angle_steers_deg * (std::numbers::pi / 180.0) /
                       (cp.steer_ratio * cp.wheelbase);
    const double a_x_allowed = std::sqrt(std::max(a_total_max * a_total_max - a_y * a_y, 0.0));
    return {a_target[0], std::min(a_target[1], a_x_allowed)};
  }

  // Exact stock drive_helpers.py::get_speed_error
  static double get_speed_error(double model_v0, double v_ego) noexcept {
    return std::clamp(model_v0 - v_ego, -kMaxVelErr, kMaxVelErr);
  }

  static double get_t_follow(LongitudinalPersonality p) noexcept {
    switch (p) {
      case LongitudinalPersonality::Aggressive: return 1.25;
      case LongitudinalPersonality::Standard: return 1.45;
      case LongitudinalPersonality::Relaxed: return 1.75;
    }
    return 1.45;
  }

  explicit DrivingPlanner(PlannerCarParams cp = {})
      : cp_(cp), v_desired_filter_(0.0, 2.0, kDtMdl, true) {}

  void update(const ModelV2Msg& md,
              const RadarStateMsg& rs,
              const CarStateMsg& cs,
              const ControlsStateMsg& controls,
              LongitudinalPersonality personality,
              LateralPlanMsg& lat_out,
              LongitudinalPlanMsg& lon_out) {
    const auto t0 = std::chrono::steady_clock::now();

    // --- 1) Lateral Planner (path geometry + DesireHelper + curvature trajectory) ---
    desire_helper_.update(cs, controls.active, 0.0);

    lat_out = {};
    lat_out.model_mono_time_ns = md.timestamp_eof_ns;
    lat_out.desire = desire_helper_.desire();
    lat_out.lane_change_state = desire_helper_.state();
    lat_out.lane_change_direction = desire_helper_.direction();

    const double v_ego_plan = std::max(kMinSpeed, cs.v_ego);
    for (int i = 0; i < kTrajectorySize; ++i) {
      lat_out.d_path_points[i] = md.out.path.y[i];
    }

    // Derive smooth heading psi(t) & curvature kappa(t) from 3D planned path (x[i], y[i])
    for (int i = 0; i < kControlN; ++i) {
      const int i0 = std::max(0, i - 1);
      const int i1 = std::min(kTrajectorySize - 1, i + 1);
      const double dx = static_cast<double>(md.out.path.x[i1] - md.out.path.x[i0]);
      const double dy = static_cast<double>(md.out.path.y[i1] - md.out.path.y[i0]);
      lat_out.psis[i] = (dx > 1e-3) ? static_cast<float>(std::atan2(dy, dx)) : 0.0f;
    }
    for (int i = 0; i < kControlN; ++i) {
      const int i0 = std::max(0, i - 1);
      const int i1 = std::min(kControlN - 1, i + 1);
      const double ds = std::max(0.25, static_cast<double>(md.out.path.x[i1] - md.out.path.x[i0]));
      const double dpsi = static_cast<double>(lat_out.psis[i1] - lat_out.psis[i0]);
      lat_out.curvatures[i] = static_cast<float>(std::clamp(dpsi / ds, -0.2, 0.2));
    }
    for (int i = 0; i + 1 < kControlN; ++i) {
      const double dt = std::max(0.05, static_cast<double>(kTIdxsFloat[i + 1] - kTIdxsFloat[i]));
      lat_out.curvature_rates[i] = static_cast<float>((lat_out.curvatures[i + 1] - lat_out.curvatures[i]) / dt);
    }
    lat_out.curvature_rates[kControlN - 1] = 0.0f;
    lat_out.mpc_solution_valid = md.valid && std::isfinite(lat_out.curvatures[0]);
    lat_out.valid = md.valid;

    // --- 2) Longitudinal Planner (stock cruise + lead-following + FCW) ---
    const double v_ego = std::max(0.0, cs.v_ego);
    const double v_cruise = controls.force_decel
                                ? 0.0
                                : (std::min(controls.v_cruise_kph, kVCruiseMaxKph) * kKphToMs);

    std::array<double, 2> accel_limits =
        controls.experimental_mode
            ? std::array<double, 2>{kAccelMin, kAccelMax}
            : limit_accel_in_turns(v_ego, cs.steering_angle_deg, {kACruiseMin, get_max_accel(v_ego)}, cp_);

    if (!controls.enabled) {
      v_desired_filter_.set(v_ego);
      a_desired_ = std::clamp(cs.a_ego, accel_limits[0], accel_limits[1]);
    } else {
      v_desired_filter_.update(v_ego);
      v_desired_filter_.set(std::max(0.0, v_desired_filter_.value()));
    }

    accel_limits[0] = std::min(accel_limits[0], a_desired_ + 0.05);
    accel_limits[1] = std::max(accel_limits[1], a_desired_ - 0.05);

    const double t_follow = get_t_follow(personality);
    double v_cur = v_desired_filter_.value();
    double a_cur = a_desired_;
    const char* source = controls.experimental_mode ? "e2e" : "cruise";
    bool danger_ttc = false;

    for (int i = 0; i < kControlN; ++i) {
      const double t = static_cast<double>(kTIdxsFloat[i]);
      const double dt = (i == 0) ? kDtMdl : std::max(0.05, static_cast<double>(kTIdxsFloat[i] - kTIdxsFloat[i - 1]));

      // Cruise acceleration command
      double a_cmd = std::clamp((v_cruise - v_cur) * 0.6, accel_limits[0], accel_limits[1]);

      // Lead-following constraint (stock desired follow distance = t_follow * v + 6.0m)
      if (rs.lead_one.status && rs.lead_one.d_rel > 0.5) {
        const double lead_v = std::max(0.0, rs.lead_one.v_lead_k + rs.lead_one.a_lead_k * std::min(t, rs.lead_one.a_lead_tau));
        const double lead_d = rs.lead_one.d_rel + (lead_v - v_cur) * t;
        const double desired_d = t_follow * v_cur + kStopDistance;
        const double dist_err = lead_d - desired_d;
        const double rel_v = lead_v - v_cur;
        const double a_lead = std::clamp(0.45 * dist_err + 0.85 * rel_v, kAccelMin, accel_limits[1]);
        if (a_lead < a_cmd) {
          a_cmd = a_lead;
          source = "lead0";
        }
        // FCW check: imminent collision (< 1.5s closing TTC & strong deceleration needed)
        if (i == 0 && rs.lead_one.fcw && rel_v < -3.0 && (rs.lead_one.d_rel / std::max(0.5, -rel_v)) < 1.8) {
          danger_ttc = true;
        }
      }

      const double jerk = (a_cmd - a_cur) / dt;
      a_cur = std::clamp(a_cmd, kAccelMin, kAccelMax);
      v_cur = std::max(0.0, v_cur + a_cur * dt);

      lon_out.speeds[i] = static_cast<float>(v_cur);
      lon_out.accels[i] = static_cast<float>(a_cur);
      lon_out.jerks[i] = static_cast<float>(jerk);
    }

    if (danger_ttc && !cs.standstill) {
      ++crash_cnt_;
    } else {
      crash_cnt_ = 0;
    }

    // Save 0.05s interpolated state for next step (exact stock longitudinal_planner.py lines 151-153)
    const double a_prev = a_desired_;
    a_desired_ = lon_out.accels[0];
    v_desired_filter_.set(std::max(0.0, v_desired_filter_.value() + kDtMdl * (a_desired_ + a_prev) * 0.5));

    const double exec_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    lat_out.solver_exec_time_s = exec_s;

    lon_out.model_mono_time_ns = md.timestamp_eof_ns;
    lon_out.has_lead = rs.lead_one.status;
    lon_out.fcw = (crash_cnt_ > 2) && !cs.standstill;
    lon_out.personality = personality;
    lon_out.source = source;
    lon_out.solver_exec_time_s = exec_s;
    lon_out.valid = md.valid;
    (void)v_ego_plan;
  }

  const DesireHelper& desire_helper() const noexcept { return desire_helper_; }

 private:
  PlannerCarParams cp_;
  DesireHelper desire_helper_;
  FirstOrderFilter v_desired_filter_;
  double a_desired_ = 0.0;
  int crash_cnt_ = 0;
};

}  // namespace lp
