#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>

#include "radar_service.hpp"
#include "service_bus.hpp"
#include "thermal_service.hpp"

#ifdef LP_USE_ACADOS_MPC
#include "acados_mpc.hpp"
#endif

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
// Exact C++23 port of stock plannerd.py + lateral_planner.py + longitudinal_planner.py
// Uses the real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers when LP_USE_ACADOS_MPC is defined!
// ---------------------------------------------------------------------------
struct PlannerCarParams {
  double wheelbase = 2.7;
  double steer_ratio = 15.0;
  double center_to_front = 1.2;
  double mass = 1600.0;
  double tire_stiffness_rear = 120000.0;
};

inline std::array<double, kTrajectorySize> cumtrapz_33(
    const std::array<double, kTrajectorySize>& x,
    const std::array<double, kTrajectorySize>& t) noexcept {
  std::array<double, kTrajectorySize> res{};
  res[0] = 0.0;
  for (int i = 1; i < kTrajectorySize; ++i) {
    res[i] = res[i - 1] + 0.5 * (x[i - 1] + x[i]) * (t[i] - t[i - 1]);
  }
  return res;
}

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

  // Exact stock lateral_planner.py cost weights
  static constexpr double kPathCost = 1.0;
  static constexpr double kLateralMotionCost = 0.11;
  static constexpr double kLateralAccelCost = 0.0;
  static constexpr double kLateralJerkCost = 0.04;
  static constexpr double kSteeringRateCost = 700.0;

  static constexpr std::array<double, kTrajectorySize> kTIdxsD = []() consteval {
    std::array<double, kTrajectorySize> a{};
    for (int i = 0; i < kTrajectorySize; ++i) {
      const double f = static_cast<double>(i) / 32.0;
      a[i] = 10.0 * f * f;
    }
    return a;
  }();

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
      : cp_(cp),
        factor1_(cp.wheelbase - cp.center_to_front),
        factor2_((cp.center_to_front * cp.mass) / (cp.wheelbase * cp.tire_stiffness_rear)),
        v_desired_filter_(0.0, 2.0, kDtMdl, false) {
    v_plan_.fill(kMinSpeed);
    v_desired_trajectory_full_.fill(0.0);
    a_desired_trajectory_full_.fill(0.0);
#ifdef LP_USE_ACADOS_MPC
    lat_mpc_.reset(lat_x0_);
#endif
  }

  void update(const ModelV2Msg& md,
              const RadarStateMsg& rs,
              const CarStateMsg& cs,
              const ControlsStateMsg& controls,
              LongitudinalPersonality personality,
              LateralPlanMsg& lat_out,
              LongitudinalPlanMsg& lon_out,
              UiPlanMsg* ui_plan_out = nullptr) {
    const auto t0 = std::chrono::steady_clock::now();

    // --- 1) DesireHelper (exact stock desire_helper.py) ---
    const double lane_change_prob =
        static_cast<double>(md.out.desire_state[static_cast<size_t>(Desire::LaneChangeLeft)]) +
        static_cast<double>(md.out.desire_state[static_cast<size_t>(Desire::LaneChangeRight)]);
    desire_helper_.update(cs, controls.active, lane_change_prob);

    lat_out = {};
    lat_out.model_mono_time_ns = md.timestamp_eof_ns;
    lat_out.desire = desire_helper_.desire();
    lat_out.lane_change_state = desire_helper_.state();
    lat_out.lane_change_direction = desire_helper_.direction();

    const double v_model_err = get_speed_error(static_cast<double>(md.out.pose_trans[0]), cs.v_ego);

    std::array<double, kTrajectorySize> y_pts{}, heading_pts{}, yaw_rate_pts{}, path_z{};
    for (int i = 0; i < kTrajectorySize; ++i) {
      y_pts[i] = static_cast<double>(md.out.path.y[i]);
      path_z[i] = static_cast<double>(md.out.path.z[i]);
      heading_pts[i] = static_cast<double>(md.out.orientation.z[i]);
      yaw_rate_pts[i] = static_cast<double>(md.out.orientation_rate.z[i]);
      const double vx = static_cast<double>(md.out.velocity.x[i]);
      const double vy = static_cast<double>(md.out.velocity.y[i]);
      const double vz = static_cast<double>(md.out.velocity.z[i]);
      const double car_speed = std::sqrt(vx * vx + vy * vy + vz * vz) - v_model_err;
      v_plan_[i] = std::max(kMinSpeed, car_speed);
      lat_out.d_path_points[i] = md.out.path.y[i];
    }
    const double v_ego_lat = v_plan_[0];

#ifdef LP_USE_ACADOS_MPC
    // --- 2A) REAL STOCK ACADOS LateralMpc (N=32) ---
    lat_mpc_.set_weights(kPathCost, kLateralMotionCost, kLateralAccelCost, kLateralJerkCost, kSteeringRateCost);
    std::array<std::array<double, LateralMpc::kPDim>, LateralMpc::kN + 1> lat_p{};
    for (int i = 0; i <= LateralMpc::kN; ++i) {
      lat_p[i][0] = v_plan_[i];
      lat_p[i][1] = std::max(0.0, factor1_ - factor2_ * v_plan_[i] * v_plan_[i]);
    }
    lat_mpc_.run(lat_x0_, lat_p, y_pts, heading_pts, yaw_rate_pts);

    std::array<double, LateralMpc::kN + 1> x_sol_3{};
    bool mpc_nans = false;
    for (int i = 0; i <= LateralMpc::kN; ++i) {
      x_sol_3[i] = lat_mpc_.x_sol[i][3];
      if (!std::isfinite(x_sol_3[i])) mpc_nans = true;
    }
    lat_x0_[3] = linear_interp(kDtMdl, kTIdxsD.data(), x_sol_3.data(), LateralMpc::kN + 1);

    if (mpc_nans || lat_mpc_.solution_status != 0) {
      lat_x0_.fill(0.0);
      lat_mpc_.reset(lat_x0_);
      lat_x0_[3] = controls.curvature * v_ego_lat;
    }
    if (lat_mpc_.cost > 1e6 || mpc_nans) {
      ++solution_invalid_cnt_;
    } else {
      solution_invalid_cnt_ = 0;
    }

    for (int i = 0; i < kControlN; ++i) {
      lat_out.psis[i] = static_cast<float>(lat_mpc_.x_sol[i][2]);
      lat_out.curvatures[i] = static_cast<float>(lat_mpc_.x_sol[i][3] / v_ego_lat);
      lat_out.curvature_rates[i] = (i + 1 < kControlN)
                                       ? static_cast<float>(lat_mpc_.u_sol[i] / v_ego_lat)
                                       : 0.0f;
    }
    lat_out.mpc_solution_valid = md.valid && (solution_invalid_cnt_ < 2);
    lat_out.solver_exec_time_s = lat_mpc_.solve_time;
    lat_out.valid = md.valid;

    // --- 3A) REAL STOCK ACADOS LongitudinalMpc (N=12) ---
    long_mpc_.set_mode_blended(controls.experimental_mode);
    const double v_ego = std::max(0.0, cs.v_ego);
    double v_cruise = std::min(controls.v_cruise_kph, kVCruiseMaxKph) * kKphToMs;
    const bool reset_state = !controls.enabled;
    const bool prev_accel_constraint = !(reset_state || cs.standstill);

    std::array<double, 2> accel_limits =
        !long_mpc_.is_blended()
            ? std::array<double, 2>{kACruiseMin, get_max_accel(v_ego)}
            : std::array<double, 2>{kAccelMin, kAccelMax};
    std::array<double, 2> accel_limits_turns =
        !long_mpc_.is_blended()
            ? limit_accel_in_turns(v_ego, cs.steering_angle_deg, accel_limits, cp_)
            : std::array<double, 2>{kAccelMin, kAccelMax};

    if (reset_state) {
      v_desired_filter_.set(v_ego);
      a_desired_ = std::clamp(cs.a_ego, accel_limits[0], accel_limits[1]);
    }
    v_desired_filter_.set(std::max(0.0, v_desired_filter_.update(v_ego)));
    if (controls.force_decel) v_cruise = 0.0;

    accel_limits_turns[0] = std::min(accel_limits_turns[0], a_desired_ + 0.05);
    accel_limits_turns[1] = std::max(accel_limits_turns[1], a_desired_ - 0.05);

    long_mpc_.set_weights(prev_accel_constraint, personality);
    long_mpc_.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1]);
    long_mpc_.set_cur_state(v_desired_filter_.value(), a_desired_);

    // Exact stock LongitudinalPlanner::parse_model
    std::array<double, kTrajectorySize> px_d{}, vx_d{}, ax_d{};
    for (int i = 0; i < kTrajectorySize; ++i) {
      px_d[i] = static_cast<double>(md.out.path.x[i]);
      vx_d[i] = static_cast<double>(md.out.velocity.x[i]);
      ax_d[i] = static_cast<double>(md.out.acceleration.x[i]);
    }
    std::array<double, LongitudinalMpc::kN + 1> mx{}, mv{}, ma{}, mj{};
    if (md.valid) {
      for (int i = 0; i <= LongitudinalMpc::kN; ++i) {
        const double t = LongitudinalMpc::kTIdxs[i];
        mx[i] = linear_interp(t, kTIdxsD.data(), px_d.data(), kTrajectorySize) - v_model_err * t;
        mv[i] = linear_interp(t, kTIdxsD.data(), vx_d.data(), kTrajectorySize) - v_model_err;
        ma[i] = linear_interp(t, kTIdxsD.data(), ax_d.data(), kTrajectorySize);
        mj[i] = 0.0;
      }
    }

    long_mpc_.update(rs, v_cruise, mx, mv, ma, mj, personality);

    for (int i = 0; i < kTrajectorySize; ++i) {
      v_desired_trajectory_full_[i] =
          linear_interp(kTIdxsD[i], LongitudinalMpc::kTIdxs.data(), long_mpc_.v_solution.data(), LongitudinalMpc::kN + 1);
      a_desired_trajectory_full_[i] =
          linear_interp(kTIdxsD[i], LongitudinalMpc::kTIdxs.data(), long_mpc_.a_solution.data(), LongitudinalMpc::kN + 1);
    }
    for (int i = 0; i < kControlN; ++i) {
      v_desired_trajectory_[i] = v_desired_trajectory_full_[i];
      a_desired_trajectory_[i] = a_desired_trajectory_full_[i];
      j_desired_trajectory_[i] =
          linear_interp(kTIdxsD[i], LongitudinalMpc::kTIdxs.data(), long_mpc_.j_solution.data(), LongitudinalMpc::kN);
      lon_out.speeds[i] = static_cast<float>(v_desired_trajectory_[i]);
      lon_out.accels[i] = static_cast<float>(a_desired_trajectory_[i]);
      lon_out.jerks[i] = static_cast<float>(j_desired_trajectory_[i]);
    }
    for (int i = 0; i < kTrajectorySize; ++i) {
      path_xyz_[i] = {static_cast<double>(md.out.path.x[i]),
                      static_cast<double>(md.out.path.y[i]),
                      static_cast<double>(md.out.path.z[i])};
      velocity_xyz_[i] = {static_cast<double>(md.out.velocity.x[i]),
                          static_cast<double>(md.out.velocity.y[i]),
                          static_cast<double>(md.out.velocity.z[i])};
      plan_yaw_[i] = static_cast<double>(md.out.orientation.z[i]);
      plan_yaw_rate_[i] = static_cast<double>(md.out.orientation_rate.z[i]);
    }

    const double a_prev = a_desired_;
    a_desired_ = linear_interp(kDtMdl, kTIdxsD.data(), a_desired_trajectory_full_.data(), kControlN);
    v_desired_filter_.set(v_desired_filter_.value() + kDtMdl * (a_desired_ + a_prev) * 0.5);

    lon_out.model_mono_time_ns = md.timestamp_eof_ns;
    lon_out.has_lead = rs.lead_one.status;
    lon_out.fcw = (long_mpc_.crash_cnt > 2.0) && !cs.standstill;
    lon_out.personality = personality;
    lon_out.source = long_mpc_.source;
    lon_out.solver_exec_time_s = long_mpc_.solve_time;
    lon_out.valid = md.valid;

    // --- 4) Exact stock plannerd.py::publish_ui_plan ---
    if (ui_plan_out) {
      const auto plan_odo = cumtrapz_33(v_desired_trajectory_full_, kTIdxsD);
      const auto model_odo = cumtrapz_33(v_plan_, kTIdxsD);
      std::array<double, kTrajectorySize> lat_x{}, lat_y{};
      for (int i = 0; i < kTrajectorySize; ++i) {
        lat_x[i] = lat_mpc_.x_sol[i][0];
        lat_y[i] = lat_mpc_.x_sol[i][1];
      }
      ui_plan_out->frame_id = md.frame_id;
      for (int i = 0; i < kTrajectorySize; ++i) {
        ui_plan_out->pos_x[i] = static_cast<float>(linear_interp(plan_odo[i], model_odo.data(), lat_x.data(), kTrajectorySize));
        ui_plan_out->pos_y[i] = static_cast<float>(linear_interp(plan_odo[i], model_odo.data(), lat_y.data(), kTrajectorySize));
        ui_plan_out->pos_z[i] = static_cast<float>(linear_interp(plan_odo[i], model_odo.data(), path_z.data(), kTrajectorySize));
        ui_plan_out->accel[i] = static_cast<float>(a_desired_trajectory_full_[i]);
      }
      ui_plan_out->valid = md.valid;
    }
    (void)t0;
#else
    // Lightweight fallback only when compiled without ACADOS (e.g. header-only micro tests)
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
      lat_out.curvatures[i] = static_cast<float>(std::clamp(static_cast<double>(lat_out.psis[i1] - lat_out.psis[i0]) / ds, -0.2, 0.2));
    }
    for (int i = 0; i + 1 < kControlN; ++i) {
      const double dt = std::max(0.05, static_cast<double>(kTIdxsFloat[i + 1] - kTIdxsFloat[i]));
      lat_out.curvature_rates[i] = static_cast<float>((lat_out.curvatures[i + 1] - lat_out.curvatures[i]) / dt);
    }
    lat_out.mpc_solution_valid = md.valid && std::isfinite(lat_out.curvatures[0]);
    lat_out.valid = md.valid;

    const double exec_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    lat_out.solver_exec_time_s = exec_s;
    lon_out.model_mono_time_ns = md.timestamp_eof_ns;
    lon_out.has_lead = rs.lead_one.status;
    lon_out.personality = personality;
    lon_out.source = "cruise";
    lon_out.solver_exec_time_s = exec_s;
    lon_out.valid = md.valid;
    (void)v_ego_lat;
    (void)y_pts;
    (void)heading_pts;
    (void)yaw_rate_pts;
    (void)path_z;
    (void)ui_plan_out;
#endif
  }

  const DesireHelper& desire_helper() const noexcept { return desire_helper_; }
#ifdef LP_USE_ACADOS_MPC
  const LateralMpc& lat_mpc() const noexcept { return lat_mpc_; }
  const LongitudinalMpc& long_mpc() const noexcept { return long_mpc_; }
#endif

 private:
  PlannerCarParams cp_;
  double factor1_ = 1.5;
  double factor2_ = 0.0;
  DesireHelper desire_helper_;
  FirstOrderFilter v_desired_filter_;
  double a_desired_ = 0.0;
  std::array<double, kTrajectorySize> v_plan_{};
  std::array<std::array<double, 3>, kTrajectorySize> path_xyz_{};
  std::array<std::array<double, 3>, kTrajectorySize> velocity_xyz_{};
  std::array<double, kTrajectorySize> plan_yaw_{};
  std::array<double, kTrajectorySize> plan_yaw_rate_{};
  std::array<double, kControlN> v_desired_trajectory_{};
  std::array<double, kControlN> a_desired_trajectory_{};
  std::array<double, kControlN> j_desired_trajectory_{};
  std::array<double, kTrajectorySize> v_desired_trajectory_full_{};
  std::array<double, kTrajectorySize> a_desired_trajectory_full_{};
#ifdef LP_USE_ACADOS_MPC
  LateralMpc lat_mpc_;
  LongitudinalMpc long_mpc_;
  std::array<double, LateralMpc::kXDim> lat_x0_{0.0, 0.0, 0.0, 0.0};
  int solution_invalid_cnt_ = 0;
#endif
};

}  // namespace lp
