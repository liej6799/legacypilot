#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "radar_service.hpp"
#include "service_bus.hpp"
#include "thermal_service.hpp"
#include "vehicle_model.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/locationd/helpers.py + torqued.py
// Online lateral torque learning (TorqueBuckets + 3x3 TLS/SVD + FirstOrderFilter)
// ---------------------------------------------------------------------------
class TorqueBuckets {
 public:
  static constexpr int kNumBuckets = 8;
  static constexpr std::array<std::pair<double, double>, kNumBuckets> kSteerBounds = {{
      {-0.5, -0.3}, {-0.3, -0.2}, {-0.2, -0.1}, {-0.1, 0.0},
      {0.0, 0.1},   {0.1, 0.2},   {0.2, 0.3},   {0.3, 0.5},
  }};
  static constexpr std::array<double, kNumBuckets> kDefaultMinBucketPoints = {
      100.0, 300.0, 500.0, 500.0, 500.0, 500.0, 300.0, 100.0};

  TorqueBuckets(std::array<double, kNumBuckets> min_points,
                int min_points_total,
                size_t points_per_bucket = 1500)
      : min_points_(min_points),
        min_points_total_(min_points_total),
        points_per_bucket_(points_per_bucket) {}

  void add_point(double x, double y) {
    for (int i = 0; i < kNumBuckets; ++i) {
      if (x >= kSteerBounds[i].first && x < kSteerBounds[i].second) {
        auto& q = buckets_[i];
        if (q.size() >= points_per_bucket_) {
          q.pop_front();
        }
        q.push_back({x, 1.0, y});
        break;
      }
    }
  }

  void load_points(const std::vector<std::array<double, 2>>& pts) {
    for (const auto& p : pts) {
      add_point(p[0], p[1]);
    }
  }

  size_t total_points() const noexcept {
    size_t n = 0;
    for (const auto& b : buckets_) n += b.size();
    return n;
  }

  bool is_valid() const noexcept {
    if (static_cast<int>(total_points()) < min_points_total_) return false;
    for (int i = 0; i < kNumBuckets; ++i) {
      if (static_cast<double>(buckets_[i].size()) < min_points_[i]) return false;
    }
    return true;
  }

  std::vector<std::array<double, 3>> get_all_points() const {
    std::vector<std::array<double, 3>> pts;
    pts.reserve(total_points());
    for (const auto& b : buckets_) {
      pts.insert(pts.end(), b.begin(), b.end());
    }
    return pts;
  }

  std::vector<std::array<double, 3>> get_points(size_t num_points, uint64_t seed = 0) const {
    auto all = get_all_points();
    if (num_points == 0 || all.size() <= num_points) return all;
    std::mt19937_64 rng(seed == 0 ? 0x517cc1b727220a95ULL : seed);
    std::vector<size_t> idx(all.size());
    std::iota(idx.begin(), idx.end(), 0);
    std::shuffle(idx.begin(), idx.end(), rng);
    std::vector<std::array<double, 3>> sub;
    sub.reserve(num_points);
    for (size_t i = 0; i < num_points; ++i) sub.push_back(all[idx[i]]);
    return sub;
  }

 private:
  std::array<std::deque<std::array<double, 3>>, kNumBuckets> buckets_;
  std::array<double, kNumBuckets> min_points_{};
  int min_points_total_ = 4000;
  size_t points_per_bucket_ = 1500;
};

struct TorqueEstimatorConfig {
  double steer_actuator_delay = 0.1;
  double offline_lat_accel_factor = 2.5;
  double offline_friction = 0.1;
  bool use_params = false;
  bool decimated = false;
  std::string car_fingerprint;
  std::string lateral_tuning = "torque";
};

class TorqueEstimator {
 public:
  static constexpr double kDtMdl = 0.05;
  static constexpr double kHistoryS = 5.0;
  static constexpr size_t kPointsPerBucket = 1500;
  static constexpr int kMinPointsTotal = 4000;
  static constexpr int kMinPointsTotalQlog = 600;
  static constexpr size_t kFitPointsTotal = 2000;
  static constexpr size_t kFitPointsTotalQlog = 600;
  static constexpr double kMinVel = 15.0;
  static constexpr double kFrictionFactor = 1.5;
  static constexpr double kFactorSanity = 0.3;
  static constexpr double kFactorSanityQlog = 0.5;
  static constexpr double kFrictionSanity = 0.5;
  static constexpr double kFrictionSanityQlog = 0.8;
  static constexpr double kSteerMinThreshold = 0.02;
  static constexpr double kMinFilterDecay = 50.0;
  static constexpr double kMaxFilterDecay = 250.0;
  static constexpr double kLatAccThreshold = 1.0;
  static constexpr double kMinEngageBuffer = 2.0;
  static constexpr int kVersion = 1;

  // Exact stock torqued.py::slope2rot
  static std::array<std::array<double, 2>, 2> slope2rot(double slope) noexcept {
    const double s2 = slope * slope;
    const double sin_v = std::sqrt(s2 / (s2 + 1.0));
    const double cos_v = std::sqrt(1.0 / (s2 + 1.0));
    return {{{cos_v, -sin_v}, {sin_v, cos_v}}};
  }

  // Exact TLS/SVD solution on an Nx3 matrix [x, 1.0, y] (matches np.linalg.svd(points))
  static bool estimate_from_points(const std::vector<std::array<double, 3>>& points,
                                   double& slope_out,
                                   double& offset_out,
                                   double& friction_out) noexcept {
    if (points.size() < 3) return false;

    // Build 3x3 symmetric Gram matrix G = P^T P
    double G[3][3]{};
    for (const auto& p : points) {
      for (int r = 0; r < 3; ++r) {
        for (int c = r; c < 3; ++c) {
          G[r][c] += p[r] * p[c];
        }
      }
    }
    G[1][0] = G[0][1];
    G[2][0] = G[0][2];
    G[2][1] = G[1][2];

    // 3x3 symmetric Jacobi eigendecomposition (converges to ~1e-16 in <25 sweeps)
    double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int sweep = 0; sweep < 50; ++sweep) {
      double off = std::abs(G[0][1]) + std::abs(G[0][2]) + std::abs(G[1][2]);
      if (off < 1e-15 * (std::abs(G[0][0]) + std::abs(G[1][1]) + std::abs(G[2][2]) + 1e-30)) break;
      for (int p = 0; p < 3; ++p) {
        for (int q = p + 1; q < 3; ++q) {
          const double gpq = G[p][q];
          if (std::abs(gpq) < 1e-30) continue;
          const double tau = (G[q][q] - G[p][p]) / (2.0 * gpq);
          const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                        : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
          const double c = 1.0 / std::sqrt(1.0 + t * t);
          const double s = t * c;
          const double gpp = G[p][p];
          const double gqq = G[q][q];
          G[p][p] = gpp - t * gpq;
          G[q][q] = gqq + t * gpq;
          G[p][q] = G[q][p] = 0.0;
          for (int k = 0; k < 3; ++k) {
            if (k != p && k != q) {
              const double gkp = G[k][p];
              const double gkq = G[k][q];
              G[k][p] = G[p][k] = c * gkp - s * gkq;
              G[k][q] = G[q][k] = s * gkp + c * gkq;
            }
          }
          for (int k = 0; k < 3; ++k) {
            const double vkp = V[k][p];
            const double vkq = V[k][q];
            V[k][p] = c * vkp - s * vkq;
            V[k][q] = s * vkp + c * vkq;
          }
        }
      }
    }

    // Smallest eigenvalue column = right singular vector corresponding to smallest singular value
    int min_col = 0;
    if (G[1][1] < G[min_col][min_col]) min_col = 1;
    if (G[2][2] < G[min_col][min_col]) min_col = 2;

    const double v0 = V[0][min_col];
    const double v1 = V[1][min_col];
    const double v2 = V[2][min_col];
    if (std::abs(v2) < 1e-15) return false;

    slope_out = -v0 / v2;
    offset_out = -v1 / v2;

    const auto rot = slope2rot(slope_out);
    // spread = points[:, [0, 2]] @ rot[:, 1] = x * (-sin) + y * cos
    double mean_sp = 0.0;
    for (const auto& pt : points) {
      mean_sp += pt[0] * rot[0][1] + pt[2] * rot[1][1];
    }
    mean_sp /= static_cast<double>(points.size());

    double var_sp = 0.0;
    for (const auto& pt : points) {
      const double sp = pt[0] * rot[0][1] + pt[2] * rot[1][1] - mean_sp;
      var_sp += sp * sp;
    }
    var_sp /= static_cast<double>(points.size());
    friction_out = std::sqrt(var_sp) * kFrictionFactor;
    return std::isfinite(slope_out) && std::isfinite(offset_out) && std::isfinite(friction_out);
  }

  explicit TorqueEstimator(const TorqueEstimatorConfig& cfg = {})
      : cfg_(cfg),
        hist_len_(static_cast<size_t>(kHistoryS / kDtMdl)),
        lag_(cfg.steer_actuator_delay + 0.2),
        use_params_(cfg.use_params),
        filtered_points_(TorqueBuckets::kDefaultMinBucketPoints, kMinPointsTotal, kPointsPerBucket),
        lat_accel_factor_filter_(cfg.offline_lat_accel_factor, kMinFilterDecay, kDtMdl, true),
        lat_accel_offset_filter_(0.0, kMinFilterDecay, kDtMdl, true),
        friction_filter_(cfg.offline_friction, kMinFilterDecay, kDtMdl, true) {
    if (cfg.decimated) {
      for (int i = 0; i < TorqueBuckets::kNumBuckets; ++i) {
        min_bucket_points_[i] = TorqueBuckets::kDefaultMinBucketPoints[i] / 10.0;
      }
      min_points_total_ = kMinPointsTotalQlog;
      fit_points_ = kFitPointsTotalQlog;
      factor_sanity_ = kFactorSanityQlog;
      friction_sanity_ = kFrictionSanityQlog;
    } else {
      min_bucket_points_ = TorqueBuckets::kDefaultMinBucketPoints;
      min_points_total_ = kMinPointsTotal;
      fit_points_ = kFitPointsTotal;
      factor_sanity_ = kFactorSanity;
      friction_sanity_ = kFrictionSanity;
    }
    min_lataccel_factor_ = (1.0 - factor_sanity_) * cfg.offline_lat_accel_factor;
    max_lataccel_factor_ = (1.0 + factor_sanity_) * cfg.offline_lat_accel_factor;
    min_friction_ = (1.0 - friction_sanity_) * cfg.offline_friction;
    max_friction_ = (1.0 + friction_sanity_) * cfg.offline_friction;
    reset();
  }

  std::string get_restore_key() const {
    return cfg_.car_fingerprint + "|" + cfg_.lateral_tuning + "|" +
           std::to_string(cfg_.offline_friction) + "|" +
           std::to_string(cfg_.offline_lat_accel_factor) + "|" +
           std::to_string(kVersion);
  }

  void reset() {
    resets_ += 1.0;
    decay_ = kMinFilterDecay;
    cc_t_.clear();
    steer_torque_.clear();
    lat_active_.clear();
    cs_t_.clear();
    vego_.clear();
    steer_override_.clear();
    filtered_points_ = TorqueBuckets(min_bucket_points_, min_points_total_, kPointsPerBucket);
  }

  void handle_car_control(double t_s, double actuators_output_steer, bool lat_active) {
    push_hist(cc_t_, t_s + lag_);
    push_hist(steer_torque_, -actuators_output_steer);
    push_hist(lat_active_, lat_active ? 1.0 : 0.0);
  }

  void handle_car_state(double t_s, double v_ego, bool steering_pressed) {
    push_hist(cs_t_, t_s + lag_);
    push_hist(vego_, v_ego);
    push_hist(steer_override_, steering_pressed ? 1.0 : 0.0);
  }

  void handle_live_location(double t_s, double yaw_rate_rad_s, double roll_rad) {
    if (steer_torque_.size() < hist_len_ || cs_t_.empty() || cc_t_.empty()) return;

    bool all_active = true;
    bool any_override = false;
    for (double ts = t_s - kMinEngageBuffer; ts < t_s - 1e-9; ts += kDtMdl) {
      if (interp_deque(ts, cc_t_, lat_active_) == 0.0) all_active = false;
      if (interp_deque(ts, cs_t_, steer_override_) != 0.0) any_override = true;
    }

    const double vego = interp_deque(t_s, cs_t_, vego_);
    const double steer = interp_deque(t_s, cc_t_, steer_torque_);
    const double lat_acc = (vego * yaw_rate_rad_s) - (std::sin(roll_rad) * kAccelerationDueToGravity);

    if (all_active && !any_override && (vego > kMinVel) &&
        (std::abs(steer) > kSteerMinThreshold) && (std::abs(lat_acc) <= kLatAccThreshold)) {
      filtered_points_.add_point(steer, lat_acc);
    }
  }

  void update_params(double lat_accel_factor, double lat_accel_offset, double friction) noexcept {
    decay_ = std::min(decay_ + kDtMdl, kMaxFilterDecay);
    lat_accel_factor_filter_.update(lat_accel_factor);
    lat_accel_factor_filter_.update_alpha(decay_);
    lat_accel_offset_filter_.update(lat_accel_offset);
    lat_accel_offset_filter_.update_alpha(decay_);
    friction_filter_.update(friction);
    friction_filter_.update_alpha(decay_);
  }

  LiveTorqueParametersMsg get_msg(bool valid = true, bool use_all_points_deterministic = false) {
    LiveTorqueParametersMsg msg{};
    msg.valid = valid;
    msg.version = kVersion;
    msg.use_params = use_params_;

    if (filtered_points_.is_valid()) {
      const auto pts = use_all_points_deterministic
                           ? filtered_points_.get_all_points()
                           : filtered_points_.get_points(fit_points_);
      double slope = 0.0, offset = 0.0, fric = 0.0;
      if (estimate_from_points(pts, slope, offset, fric)) {
        msg.lat_accel_factor_raw = slope;
        msg.lat_accel_offset_raw = offset;
        msg.friction_coeff_raw = fric;
        msg.live_valid = true;
        const double clamped_factor = std::clamp(slope, min_lataccel_factor_, max_lataccel_factor_);
        const double clamped_fric = std::clamp(fric, min_friction_, max_friction_);
        update_params(clamped_factor, offset, clamped_fric);
      } else {
        msg.live_valid = false;
        reset();
      }
    } else {
      msg.live_valid = false;
    }

    msg.lat_accel_factor_filtered = lat_accel_factor_filter_.value();
    msg.lat_accel_offset_filtered = lat_accel_offset_filter_.value();
    msg.friction_coeff_filtered = friction_filter_.value();
    msg.total_bucket_points = static_cast<int>(filtered_points_.total_points());
    msg.decay = decay_;
    msg.max_resets = resets_;
    return msg;
  }

  TorqueBuckets& buckets() noexcept { return filtered_points_; }

 private:
  void push_hist(std::deque<double>& q, double val) {
    if (q.size() >= hist_len_) q.pop_front();
    q.push_back(val);
  }

  static double interp_deque(double x, const std::deque<double>& xp, const std::deque<double>& fp) noexcept {
    if (xp.empty()) return 0.0;
    if (x <= xp.front()) return fp.front();
    if (x >= xp.back()) return fp.back();
    for (size_t i = 0; i + 1 < xp.size(); ++i) {
      if (x <= xp[i + 1]) {
        const double dx = xp[i + 1] - xp[i];
        if (dx <= 0.0) return fp[i];
        return fp[i] + ((x - xp[i]) / dx) * (fp[i + 1] - fp[i]);
      }
    }
    return fp.back();
  }

  TorqueEstimatorConfig cfg_;
  size_t hist_len_ = 100;
  double lag_ = 0.3;
  bool use_params_ = false;
  std::array<double, TorqueBuckets::kNumBuckets> min_bucket_points_{};
  int min_points_total_ = kMinPointsTotal;
  size_t fit_points_ = kFitPointsTotal;
  double factor_sanity_ = kFactorSanity;
  double friction_sanity_ = kFrictionSanity;
  double min_lataccel_factor_ = 0.0;
  double max_lataccel_factor_ = 0.0;
  double min_friction_ = 0.0;
  double max_friction_ = 0.0;
  double decay_ = kMinFilterDecay;
  double resets_ = 0.0;

  std::deque<double> cc_t_, steer_torque_, lat_active_;
  std::deque<double> cs_t_, vego_, steer_override_;
  TorqueBuckets filtered_points_;
  FirstOrderFilter lat_accel_factor_filter_;
  FirstOrderFilter lat_accel_offset_filter_;
  FirstOrderFilter friction_filter_;
};

}  // namespace lp
