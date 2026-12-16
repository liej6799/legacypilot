#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>

#include "../generated/lat_mpc/acados_solver_lat.h"
#include "../generated/long_mpc/acados_solver_long.h"
#include "radar_service.hpp"
#include "service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 wrapper around stock ACADOS LateralMpc (N=32) & LongitudinalMpc (N=12)
// Matches selfdrive/controls/lib/{lateral_mpc_lib/lat_mpc.py, longitudinal_mpc_lib/long_mpc.py}
// bit-for-bit using the exact generated SQP_RTI + HPIPM + BLASFEO C solvers!
// ---------------------------------------------------------------------------

class LateralMpc {
 public:
  static constexpr int kN = LAT_N;               // 32
  static constexpr int kXDim = LAT_NX;           // 4
  static constexpr int kPDim = LAT_NP;           // 2
  static constexpr int kCostEDim = LAT_NYN;      // 3
  static constexpr int kCostDim = LAT_NY;        // 5
  static constexpr double kSpeedOffset = 10.0;

  LateralMpc() {
    capsule_ = lat_acados_create_capsule();
    lat_acados_create(capsule_);
    reset();
  }

  ~LateralMpc() {
    if (capsule_) {
      lat_acados_free(capsule_);
      lat_acados_free_capsule(capsule_);
      capsule_ = nullptr;
    }
  }

  LateralMpc(const LateralMpc&) = delete;
  LateralMpc& operator=(const LateralMpc&) = delete;

  void reset(const std::array<double, kXDim>& x0 = {0.0, 0.0, 0.0, 0.0}) {
    auto* cfg = lat_acados_get_nlp_config(capsule_);
    auto* dims = lat_acados_get_nlp_dims(capsule_);
    auto* in = lat_acados_get_nlp_in(capsule_);
    auto* out = lat_acados_get_nlp_out(capsule_);

    for (auto& r : x_sol) r.fill(0.0);
    u_sol.fill(0.0);
    for (auto& r : yref_) r.fill(0.0);

    for (int i = 0; i < kN; ++i) {
      ocp_nlp_cost_model_set(cfg, dims, in, i, "yref", yref_[i].data());
    }
    ocp_nlp_cost_model_set(cfg, dims, in, kN, "yref", yref_[kN].data());

    double z_x[kXDim]{};
    double z_p[kPDim]{};
    for (int i = 0; i <= kN; ++i) {
      ocp_nlp_out_set(cfg, dims, out, i, "x", z_x);
      lat_acados_update_params(capsule_, i, z_p, kPDim);
    }

    double x0_buf[kXDim] = {x0[0], x0[1], x0[2], x0[3]};
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "lbx", x0_buf);
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "ubx", x0_buf);
    lat_acados_solve(capsule_);
    solution_status = 0;
    solve_time = 0.0;
    cost = 0.0;
  }

  void set_weights(double path_weight,
                   double heading_weight,
                   double lat_accel_weight,
                   double lat_jerk_weight,
                   double steering_rate_weight) {
    auto* cfg = lat_acados_get_nlp_config(capsule_);
    auto* dims = lat_acados_get_nlp_dims(capsule_);
    auto* in = lat_acados_get_nlp_in(capsule_);

    // Column-major diagonal 5x5 matrix W (matches np.asfortranarray(np.diag(...)))
    double W[kCostDim * kCostDim]{};
    W[0 * kCostDim + 0] = path_weight;
    W[1 * kCostDim + 1] = heading_weight;
    W[2 * kCostDim + 2] = lat_accel_weight;
    W[3 * kCostDim + 3] = lat_jerk_weight;
    W[4 * kCostDim + 4] = steering_rate_weight;
    for (int i = 0; i < kN; ++i) {
      ocp_nlp_cost_model_set(cfg, dims, in, i, "W", W);
    }
    double W_e[kCostEDim * kCostEDim]{};
    W_e[0 * kCostEDim + 0] = path_weight;
    W_e[1 * kCostEDim + 1] = heading_weight;
    W_e[2 * kCostEDim + 2] = lat_accel_weight;
    ocp_nlp_cost_model_set(cfg, dims, in, kN, "W", W_e);
  }

  void run(const std::array<double, kXDim>& x0,
           const std::array<std::array<double, kPDim>, kN + 1>& p,
           const std::array<double, kN + 1>& y_pts,
           const std::array<double, kN + 1>& heading_pts,
           const std::array<double, kN + 1>& yaw_rate_pts) {
    auto* cfg = lat_acados_get_nlp_config(capsule_);
    auto* dims = lat_acados_get_nlp_dims(capsule_);
    auto* in = lat_acados_get_nlp_in(capsule_);
    auto* out = lat_acados_get_nlp_out(capsule_);
    auto* solver = lat_acados_get_nlp_solver(capsule_);

    double x0_buf[kXDim] = {x0[0], x0[1], x0[2], x0[3]};
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "lbx", x0_buf);
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "ubx", x0_buf);

    const double v_ego = p[0][0];
    const double v_off = v_ego + kSpeedOffset;
    for (int i = 0; i <= kN; ++i) {
      yref_[i][0] = y_pts[i];
      yref_[i][1] = heading_pts[i] * v_off;
      yref_[i][2] = yaw_rate_pts[i] * v_off;
      yref_[i][3] = 0.0;
      yref_[i][4] = 0.0;
      double p_buf[kPDim] = {p[i][0], p[i][1]};
      lat_acados_update_params(capsule_, i, p_buf, kPDim);
      if (i < kN) {
        ocp_nlp_cost_model_set(cfg, dims, in, i, "yref", yref_[i].data());
      } else {
        ocp_nlp_cost_model_set(cfg, dims, in, kN, "yref", yref_[kN].data());
      }
    }

    const auto t0 = std::chrono::steady_clock::now();
    solution_status = lat_acados_solve(capsule_);
    solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    for (int i = 0; i <= kN; ++i) {
      ocp_nlp_out_get(cfg, dims, out, i, "x", x_sol[i].data());
    }
    for (int i = 0; i < kN; ++i) {
      ocp_nlp_out_get(cfg, dims, out, i, "u", &u_sol[i]);
    }
    ocp_nlp_eval_cost(solver, in, out);
    ocp_nlp_get(cfg, solver, "cost_value", &cost);
  }

  std::array<std::array<double, kXDim>, kN + 1> x_sol{};
  std::array<double, kN> u_sol{};
  int solution_status = 0;
  double solve_time = 0.0;
  double cost = 0.0;

 private:
  lat_solver_capsule* capsule_ = nullptr;
  std::array<std::array<double, kCostDim>, kN + 1> yref_{};
};

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py
// ---------------------------------------------------------------------------
class LongitudinalMpc {
 public:
  static constexpr int kN = LONG_N;                 // 12
  static constexpr int kXDim = LONG_NX;             // 3
  static constexpr int kUDim = LONG_NU;             // 1
  static constexpr int kParamDim = LONG_NP;         // 6
  static constexpr int kCostEDim = LONG_NYN;        // 5
  static constexpr int kCostDim = LONG_NY;          // 6
  static constexpr int kConstrDim = LONG_NH;        // 4

  static constexpr double kXEgoObstacleCost = 3.0;
  static constexpr double kXEgoCost = 0.0;
  static constexpr double kVEgoCost = 0.0;
  static constexpr double kAEgoCost = 0.0;
  static constexpr double kJEgoCost = 5.0;
  static constexpr double kAChangeCost = 200.0;
  static constexpr double kDangerZoneCost = 100.0;
  static constexpr double kCrashDistance = 0.25;
  static constexpr double kLeadDangerFactor = 0.75;
  static constexpr double kLimitCost = 1e6;
  static constexpr double kMaxT = 10.0;
  static constexpr double kComfortBrake = 2.5;
  static constexpr double kStopDistance = 6.0;
  static constexpr double kAccelMin = -3.5;
  static constexpr double kLeadAccelTau = 1.5;

  static constexpr std::array<double, kN + 1> kTIdxs = []() consteval {
    std::array<double, kN + 1> a{};
    for (int i = 0; i <= kN; ++i) {
      const double f = static_cast<double>(i) / static_cast<double>(kN);
      a[i] = kMaxT * f * f;
    }
    return a;
  }();

  static constexpr std::array<double, kN + 1> kTDiffs = []() consteval {
    std::array<double, kN + 1> d{};
    d[0] = 0.0;
    for (int i = 1; i <= kN; ++i) d[i] = kTIdxs[i] - kTIdxs[i - 1];
    return d;
  }();

  static constexpr double get_jerk_factor(LongitudinalPersonality p = LongitudinalPersonality::Standard) noexcept {
    switch (p) {
      case LongitudinalPersonality::Aggressive: return 0.5;
      case LongitudinalPersonality::Standard: return 1.0;
      case LongitudinalPersonality::Relaxed: return 1.0;
    }
    return 1.0;
  }

  static constexpr double get_t_follow(LongitudinalPersonality p = LongitudinalPersonality::Standard) noexcept {
    switch (p) {
      case LongitudinalPersonality::Aggressive: return 1.25;
      case LongitudinalPersonality::Standard: return 1.45;
      case LongitudinalPersonality::Relaxed: return 1.75;
    }
    return 1.45;
  }

  static constexpr double get_stopped_equivalence_factor(double v_lead) noexcept {
    return (v_lead * v_lead) / (2.0 * kComfortBrake);
  }

  static constexpr double get_safe_obstacle_distance(double v_ego, double t_follow) noexcept {
    return (v_ego * v_ego) / (2.0 * kComfortBrake) + t_follow * v_ego + kStopDistance;
  }

  static constexpr double desired_follow_distance(double v_ego, double v_lead, double t_follow = 1.45) noexcept {
    return get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead);
  }

  static void extrapolate_lead(double x_lead, double v_lead, double a_lead, double a_lead_tau,
                               std::array<double, kN + 1>& x_traj,
                               std::array<double, kN + 1>& v_traj) noexcept {
    double v_sum = 0.0;
    double x_sum = 0.0;
    for (int i = 0; i <= kN; ++i) {
      const double a_i = a_lead * std::exp(-a_lead_tau * (kTIdxs[i] * kTIdxs[i]) / 2.0);
      v_sum += kTDiffs[i] * a_i;
      const double v_i = std::clamp(v_lead + v_sum, 0.0, 1e8);
      x_sum += kTDiffs[i] * v_i;
      v_traj[i] = v_i;
      x_traj[i] = x_lead + x_sum;
    }
  }

  explicit LongitudinalMpc(bool blended_mode = false) : blended_mode_(blended_mode) {
    capsule_ = long_acados_create_capsule();
    long_acados_create(capsule_);
    reset();
  }

  ~LongitudinalMpc() {
    if (capsule_) {
      long_acados_free(capsule_);
      long_acados_free_capsule(capsule_);
      capsule_ = nullptr;
    }
  }

  LongitudinalMpc(const LongitudinalMpc&) = delete;
  LongitudinalMpc& operator=(const LongitudinalMpc&) = delete;

  void set_mode_blended(bool blended) noexcept { blended_mode_ = blended; }
  bool is_blended() const noexcept { return blended_mode_; }

  void reset() {
    long_acados_reset(capsule_, 1);
    auto* cfg = long_acados_get_nlp_config(capsule_);
    auto* dims = long_acados_get_nlp_dims(capsule_);
    auto* in = long_acados_get_nlp_in(capsule_);
    auto* out = long_acados_get_nlp_out(capsule_);

    v_solution.fill(0.0);
    a_solution.fill(0.0);
    prev_a_.fill(0.0);
    j_solution.fill(0.0);
    for (auto& r : yref_) r.fill(0.0);
    for (auto& r : x_sol) r.fill(0.0);
    u_sol.fill(0.0);
    for (auto& r : params_) r.fill(0.0);
    x0_.fill(0.0);

    for (int i = 0; i < kN; ++i) {
      ocp_nlp_cost_model_set(cfg, dims, in, i, "yref", yref_[i].data());
    }
    ocp_nlp_cost_model_set(cfg, dims, in, kN, "yref", yref_[kN].data());
    double z_x[kXDim]{};
    for (int i = 0; i <= kN; ++i) {
      ocp_nlp_out_set(cfg, dims, out, i, "x", z_x);
    }
    status = false;
    crash_cnt = 0.0;
    solution_status = 0;
    solve_time = 0.0;
    source = "cruise";
    set_weights(true, LongitudinalPersonality::Standard);
  }

  void set_cost_weights(const std::array<double, kCostDim>& cost_weights,
                        const std::array<double, kConstrDim>& constraint_cost_weights) {
    auto* cfg = long_acados_get_nlp_config(capsule_);
    auto* dims = long_acados_get_nlp_dims(capsule_);
    auto* in = long_acados_get_nlp_in(capsule_);

    static constexpr double kBp[3] = {0.0, 1.0, 2.0};
    static constexpr double kFp[3] = {1.0, 1.0, 0.0};

    double W[kCostDim * kCostDim]{};
    for (int j = 0; j < kCostDim; ++j) W[j * kCostDim + j] = cost_weights[j];

    for (int i = 0; i < kN; ++i) {
      W[4 * kCostDim + 4] = cost_weights[4] * linear_interp(kTIdxs[i], kBp, kFp, 3);
      ocp_nlp_cost_model_set(cfg, dims, in, i, "W", W);
    }

    double W_e[kCostEDim * kCostEDim]{};
    for (int j = 0; j < kCostEDim; ++j) W_e[j * kCostEDim + j] = W[j * kCostDim + j];
    ocp_nlp_cost_model_set(cfg, dims, in, kN, "W", W_e);

    double Zl[kConstrDim] = {constraint_cost_weights[0], constraint_cost_weights[1],
                             constraint_cost_weights[2], constraint_cost_weights[3]};
    for (int i = 0; i < kN; ++i) {
      ocp_nlp_cost_model_set(cfg, dims, in, i, "Zl", Zl);
    }
  }

  void set_weights(bool prev_accel_constraint = true,
                   LongitudinalPersonality personality = LongitudinalPersonality::Standard) {
    const double jf = get_jerk_factor(personality);
    if (!blended_mode_) {
      const double a_change = prev_accel_constraint ? kAChangeCost : 0.0;
      set_cost_weights({kXEgoObstacleCost, kXEgoCost, kVEgoCost, kAEgoCost, jf * a_change, jf * kJEgoCost},
                       {kLimitCost, kLimitCost, kLimitCost, kDangerZoneCost});
    } else {
      const double a_change = prev_accel_constraint ? 40.0 : 0.0;
      set_cost_weights({0.0, 0.1, 0.2, 5.0, a_change, 1.0},
                       {kLimitCost, kLimitCost, kLimitCost, 50.0});
    }
  }

  void set_cur_state(double v, double a) {
    const double v_prev = x0_[1];
    x0_[1] = v;
    x0_[2] = a;
    if (std::abs(v_prev - v) > 2.0) {
      auto* cfg = long_acados_get_nlp_config(capsule_);
      auto* dims = long_acados_get_nlp_dims(capsule_);
      auto* out = long_acados_get_nlp_out(capsule_);
      for (int i = 0; i <= kN; ++i) {
        ocp_nlp_out_set(cfg, dims, out, i, "x", x0_.data());
      }
    }
  }

  void set_accel_limits(double min_a, double max_a) noexcept {
    cruise_min_a_ = min_a;
    max_a_ = max_a;
  }

  void process_lead(const LeadData& lead,
                    std::array<double, kN + 1>& x_traj,
                    std::array<double, kN + 1>& v_traj) const noexcept {
    const double v_ego = x0_[1];
    double x_lead, v_lead, a_lead, a_lead_tau;
    if (lead.status) {
      x_lead = lead.d_rel;
      v_lead = lead.v_lead;
      a_lead = lead.a_lead_k;
      a_lead_tau = lead.a_lead_tau;
    } else {
      x_lead = 50.0;
      v_lead = v_ego + 10.0;
      a_lead = 0.0;
      a_lead_tau = kLeadAccelTau;
    }
    const double min_x_lead = ((v_ego + v_lead) * 0.5) * (v_ego - v_lead) / (-kAccelMin * 2.0);
    x_lead = std::clamp(x_lead, min_x_lead, 1e8);
    v_lead = std::clamp(v_lead, 0.0, 1e8);
    a_lead = std::clamp(a_lead, -10.0, 5.0);
    extrapolate_lead(x_lead, v_lead, a_lead, a_lead_tau, x_traj, v_traj);
  }

  void update(const RadarStateMsg& rs,
              double v_cruise,
              std::array<double, kN + 1> x,
              std::array<double, kN + 1> v,
              std::array<double, kN + 1> a,
              std::array<double, kN + 1> j,
              LongitudinalPersonality personality = LongitudinalPersonality::Standard) {
    const double t_follow = get_t_follow(personality);
    const double v_ego = x0_[1];
    status = rs.lead_one.status || rs.lead_two.status;

    std::array<double, kN + 1> l0_x{}, l0_v{}, l1_x{}, l1_v{};
    process_lead(rs.lead_one, l0_x, l0_v);
    process_lead(rs.lead_two, l1_x, l1_v);

    std::array<double, kN + 1> lead_0_obs{}, lead_1_obs{}, min_obs{};
    for (int i = 0; i <= kN; ++i) {
      lead_0_obs[i] = l0_x[i] + get_stopped_equivalence_factor(l0_v[i]);
      lead_1_obs[i] = l1_x[i] + get_stopped_equivalence_factor(l1_v[i]);
      params_[i][0] = kAccelMin;
      params_[i][1] = max_a_;
    }

    if (!blended_mode_) {
      double cruise_sum = 0.0;
      std::array<double, kN + 1> cruise_obs{};
      for (int i = 0; i <= kN; ++i) {
        params_[i][5] = kLeadDangerFactor;
        const double v_lo = v_ego + kTIdxs[i] * cruise_min_a_ * 1.05;
        const double v_hi = v_ego + kTIdxs[i] * max_a_ * 1.05;
        const double vc = std::clamp(v_cruise, v_lo, v_hi);
        cruise_sum += kTDiffs[i] * vc;
        cruise_obs[i] = cruise_sum + get_safe_obstacle_distance(vc, t_follow);
        min_obs[i] = std::min({lead_0_obs[i], lead_1_obs[i], cruise_obs[i]});
      }
      if (lead_0_obs[0] <= lead_1_obs[0] && lead_0_obs[0] <= cruise_obs[0]) source = "lead0";
      else if (lead_1_obs[0] <= cruise_obs[0]) source = "lead1";
      else source = "cruise";
      x.fill(0.0); v.fill(0.0); a.fill(0.0); j.fill(0.0);
    } else {
      double x_acc = x[0];
      std::array<double, kN + 1> x_fwd{};
      x_fwd[0] = x[0];
      for (int i = 1; i <= kN; ++i) {
        x_acc += ((v[i] + v[i - 1]) * 0.5) * (kTIdxs[i] - kTIdxs[i - 1]);
        x_fwd[i] = x_acc;
      }
      double c1 = 0.0, e1 = 0.0;
      for (int i = 0; i <= kN; ++i) {
        params_[i][5] = 1.0;
        min_obs[i] = std::min(lead_0_obs[i], lead_1_obs[i]);
        const double ct = kTIdxs[i] * std::clamp(v_cruise, v_ego - 2.0, 1e3) + x[0];
        if (i == 1) { e1 = x_fwd[1]; c1 = ct; }
        x[i] = std::min(x_fwd[i], ct);
      }
      source = (e1 < c1) ? "e2e" : "cruise";
    }

    auto* cfg = long_acados_get_nlp_config(capsule_);
    auto* dims = long_acados_get_nlp_dims(capsule_);
    auto* in = long_acados_get_nlp_in(capsule_);
    for (int i = 0; i <= kN; ++i) {
      yref_[i][0] = 0.0;
      yref_[i][1] = x[i];
      yref_[i][2] = v[i];
      yref_[i][3] = a[i];
      yref_[i][4] = 0.0;
      yref_[i][5] = j[i];
      params_[i][2] = min_obs[i];
      params_[i][3] = prev_a_[i];
      params_[i][4] = t_follow;
      if (i < kN) {
        ocp_nlp_cost_model_set(cfg, dims, in, i, "yref", yref_[i].data());
      } else {
        ocp_nlp_cost_model_set(cfg, dims, in, kN, "yref", yref_[kN].data());
      }
    }

    run();

    bool crash = false;
    for (int i = 0; i <= kN; ++i) {
      if (kTIdxs[i] < 5.0 && (l0_x[i] - x_sol[i][0] < kCrashDistance)) {
        crash = true;
        break;
      }
    }
    if (crash && rs.lead_one.model_prob > 0.9) {
      crash_cnt += 1.0;
    } else {
      crash_cnt = 0.0;
    }

    if (blended_mode_) {
      for (int i = 0; i <= kN; ++i) {
        const double safe_d = get_safe_obstacle_distance(x_sol[i][1], t_follow);
        if ((lead_0_obs[i] - safe_d) - x_sol[i][0] < 0.0) {
          source = "lead0";
          break;
        }
      }
      if (lead_1_obs[0] != lead_0_obs[0]) {
        for (int i = 0; i <= kN; ++i) {
          const double safe_d = get_safe_obstacle_distance(x_sol[i][1], t_follow);
          if ((lead_1_obs[i] - safe_d) - x_sol[i][0] < 0.0) {
            source = "lead1";
            break;
          }
        }
      }
    }
  }

  void run() {
    auto* cfg = long_acados_get_nlp_config(capsule_);
    auto* dims = long_acados_get_nlp_dims(capsule_);
    auto* in = long_acados_get_nlp_in(capsule_);
    auto* out = long_acados_get_nlp_out(capsule_);
    auto* solver = long_acados_get_nlp_solver(capsule_);

    for (int i = 0; i <= kN; ++i) {
      long_acados_update_params(capsule_, i, params_[i].data(), kParamDim);
    }
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "lbx", x0_.data());
    ocp_nlp_constraints_model_set(cfg, dims, in, 0, "ubx", x0_.data());

    solution_status = long_acados_solve(capsule_);
    ocp_nlp_get(cfg, solver, "time_tot", &solve_time);

    for (int i = 0; i <= kN; ++i) {
      ocp_nlp_out_get(cfg, dims, out, i, "x", x_sol[i].data());
      v_solution[i] = x_sol[i][1];
      a_solution[i] = x_sol[i][2];
    }
    for (int i = 0; i < kN; ++i) {
      ocp_nlp_out_get(cfg, dims, out, i, "u", &u_sol[i]);
      j_solution[i] = u_sol[i];
    }
    for (int i = 0; i <= kN; ++i) {
      prev_a_[i] = linear_interp(kTIdxs[i] + 0.05, kTIdxs.data(), a_solution.data(), kN + 1);
    }
    if (solution_status != 0) {
      reset();
    }
  }

  std::array<std::array<double, kXDim>, kN + 1> x_sol{};
  std::array<double, kN> u_sol{};
  std::array<double, kN + 1> v_solution{};
  std::array<double, kN + 1> a_solution{};
  std::array<double, kN> j_solution{};
  bool status = false;
  double crash_cnt = 0.0;
  int solution_status = 0;
  double solve_time = 0.0;
  const char* source = "cruise";

 private:
  bool blended_mode_ = false;
  long_solver_capsule* capsule_ = nullptr;
  std::array<double, kXDim> x0_{};
  std::array<double, kN + 1> prev_a_{};
  std::array<std::array<double, kCostDim>, kN + 1> yref_{};
  std::array<std::array<double, kParamDim>, kN + 1> params_{};
  double cruise_min_a_ = -1.2;
  double max_a_ = 1.6;
};

}  // namespace lp
