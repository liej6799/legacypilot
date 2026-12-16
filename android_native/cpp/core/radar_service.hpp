#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include "service_bus.hpp"

namespace lp {

// Exact 1D piecewise-linear interpolation matching openpilot/common/numpy_fast.py::interp
inline double linear_interp(double x, const double* xp, const double* fp, size_t n) noexcept {
  if (n == 0) return 0.0;
  if (x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  for (size_t i = 0; i + 1 < n; ++i) {
    if (x >= xp[i] && x <= xp[i + 1]) {
      const double t = (x - xp[i]) / (xp[i + 1] - xp[i]);
      return fp[i] + t * (fp[i + 1] - fp[i]);
    }
  }
  return fp[n - 1];
}

// ---------------------------------------------------------------------------
// Exact C++23 port of selfdrive/controls/radard.py (ZERO Python!)
// ---------------------------------------------------------------------------

struct RadarPointInput {
  int track_id = 0;
  double d_rel = 0.0;
  double y_rel = 0.0;
  double v_rel = 0.0;
  bool measured = true;
};

struct VisionLeadInput {
  double x = 0.0;
  double y = 0.0;
  double v = 0.0;
  double x_std = 1.0;
  double y_std = 1.0;
  double v_std = 1.0;
  double prob = 0.0;
};

class RadarD {
 public:
  static constexpr double kLeadAccelTau = 1.5;
  static constexpr double kVEgoStationary = 4.0;
  static constexpr double kRadarToCamera = 1.52;

  struct KalmanParams {
    double dt = 0.05;
    double k0 = 0.0;
    double k1 = 0.0;

    explicit KalmanParams(double radar_ts) noexcept : dt(radar_ts) {
      static constexpr double kDts[20] = {
          0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.10,
          0.11, 0.12, 0.13, 0.14, 0.15, 0.16, 0.17, 0.18, 0.19, 0.20,
      };
      static constexpr double kK0[20] = {
          0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124,
      };
      static constexpr double kK1[20] = {
          0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425,
      };
      k0 = linear_interp(dt, kDts, kK0, 20);
      k1 = linear_interp(dt, kDts, kK1, 20);
    }
  };

  class Track {
   public:
    Track(int id, double v_lead_init, const KalmanParams& kp) noexcept
        : identifier(id), kp_(kp), x0_(v_lead_init), x1_(0.0) {}

    // Exact KF1D steady-state Kalman update matching common/kalman/simple_kalman.py
    void update(double d_rel_in, double y_rel_in, double v_rel_in, double v_lead_in, bool meas_in) noexcept {
      d_rel = d_rel_in;
      y_rel = y_rel_in;
      v_rel = v_rel_in;
      v_lead = v_lead_in;
      measured = meas_in;

      if (cnt > 0) {
        // x_pred = A * x = [x0 + dt * x1, x1]
        // x = x_pred + K * (meas - C * x_pred)  where C = [1, 0]
        // Exact stock simple_kalman_impl.pyx order:
        //   x0_new = (A00 - K0*C0*A00)*x0 + (A01 - K0*C0*A01)*x1 + K0*meas
        //   x1_new = (A10 - K1*C0*A00)*x0 + (A11 - K1*C0*A01)*x1 + K1*meas
        const double pred0 = x0_ + kp_.dt * x1_;
        const double err = v_lead - pred0;
        x0_ = pred0 + kp_.k0 * err;
        x1_ = x1_ + kp_.k1 * err;
      }

      v_lead_k = x0_;
      a_lead_k = x1_;

      if (std::abs(a_lead_k) < 0.5) {
        a_lead_tau = kLeadAccelTau;
      } else {
        a_lead_tau *= 0.9;
      }
      ++cnt;
    }

    bool potential_low_speed_lead(double v_ego) const noexcept {
      return std::abs(y_rel) < 1.0 && (v_ego < kVEgoStationary) && (0.75 < d_rel && d_rel < 25.0);
    }

    bool is_potential_fcw(double model_prob) const noexcept {
      return model_prob > 0.9;
    }

    LeadData to_lead_data(double model_prob = 0.0) const noexcept {
      LeadData ld{};
      ld.d_rel = d_rel;
      ld.y_rel = y_rel;
      ld.v_rel = v_rel;
      ld.v_lead = v_lead;
      ld.v_lead_k = v_lead_k;
      ld.a_lead_k = a_lead_k;
      ld.a_lead_tau = a_lead_tau;
      ld.status = true;
      ld.fcw = is_potential_fcw(model_prob);
      ld.model_prob = model_prob;
      ld.radar = true;
      ld.radar_track_id = identifier;
      return ld;
    }

    int identifier = 0;
    int cnt = 0;
    double d_rel = 0.0;
    double y_rel = 0.0;
    double v_rel = 0.0;
    double v_lead = 0.0;
    double v_lead_k = 0.0;
    double a_lead_k = 0.0;
    double a_lead_tau = kLeadAccelTau;
    bool measured = false;

   private:
    KalmanParams kp_;
    double x0_ = 0.0;
    double x1_ = 0.0;
  };

  explicit RadarD(double radar_ts = 0.05, int delay = 0)
      : kp_(radar_ts), max_hist_(static_cast<size_t>(delay + 1)) {
    v_ego_hist_.push_back(0.0);
  }

  static double laplacian_pdf(double x, double mu, double b) noexcept {
    const double bb = std::max(b, 1e-4);
    return std::exp(-std::abs(x - mu) / bb);
  }

  static const Track* match_vision_to_track(double v_ego,
                                            const VisionLeadInput& lead,
                                            const std::unordered_map<int, Track>& tracks) noexcept {
    if (tracks.empty()) return nullptr;
    const double offset_vision_dist = lead.x - kRadarToCamera;
    const Track* best = nullptr;
    double best_prob = -1.0;
    for (const auto& [tid, c] : tracks) {
      const double prob_d = laplacian_pdf(c.d_rel, offset_vision_dist, lead.x_std);
      const double prob_y = laplacian_pdf(c.y_rel, -lead.y, lead.y_std);
      const double prob_v = laplacian_pdf(c.v_rel + v_ego, lead.v, lead.v_std);
      const double p = prob_d * prob_y * prob_v;
      if (p > best_prob) {
        best_prob = p;
        best = &c;
      }
    }
    if (!best) return nullptr;

    const bool dist_sane = std::abs(best->d_rel - offset_vision_dist) < std::max(offset_vision_dist * 0.25, 5.0);
    const bool vel_sane = (std::abs(best->v_rel + v_ego - lead.v) < 10.0) || (v_ego + best->v_rel > 3.0);
    return (dist_sane && vel_sane) ? best : nullptr;
  }

  static LeadData lead_from_vision(const VisionLeadInput& lead, double v_ego, double model_v_ego) noexcept {
    const double lead_v_rel_pred = lead.v - model_v_ego;
    LeadData ld{};
    ld.d_rel = lead.x - kRadarToCamera;
    ld.y_rel = -lead.y;
    ld.v_rel = lead_v_rel_pred;
    ld.v_lead = v_ego + lead_v_rel_pred;
    ld.v_lead_k = v_ego + lead_v_rel_pred;
    ld.a_lead_k = 0.0;
    ld.a_lead_tau = 0.3;
    ld.fcw = false;
    ld.model_prob = lead.prob;
    ld.status = true;
    ld.radar = false;
    ld.radar_track_id = -1;
    return ld;
  }

  static LeadData get_lead(double v_ego, bool ready,
                           const std::unordered_map<int, Track>& tracks,
                           const VisionLeadInput& lead_msg,
                           double model_v_ego,
                           bool low_speed_override = true) noexcept {
    const Track* track = (!tracks.empty() && ready && lead_msg.prob > 0.5)
                             ? match_vision_to_track(v_ego, lead_msg, tracks)
                             : nullptr;

    LeadData lead_out{};
    if (track != nullptr) {
      lead_out = track->to_lead_data(lead_msg.prob);
    } else if (track == nullptr && ready && lead_msg.prob > 0.5) {
      lead_out = lead_from_vision(lead_msg, v_ego, model_v_ego);
    }

    if (low_speed_override) {
      const Track* closest = nullptr;
      for (const auto& [tid, c] : tracks) {
        if (c.potential_low_speed_lead(v_ego)) {
          if (!closest || c.d_rel < closest->d_rel) closest = &c;
        }
      }
      if (closest && (!lead_out.status || closest->d_rel < lead_out.d_rel)) {
        lead_out = closest->to_lead_data(0.0);
      }
    }
    return lead_out;
  }

  RadarStateMsg update(double v_ego_in, bool car_state_updated,
                       const VisionLeadInput& vis_lead0,
                       const VisionLeadInput& vis_lead1,
                       double model_v_ego,
                       bool model_updated,
                       const std::vector<RadarPointInput>& radar_points,
                       int64_t md_ts_ns = 0,
                       int64_t cs_ts_ns = 0) {
    if (car_state_updated) {
      v_ego_ = v_ego_in;
      v_ego_hist_.push_back(v_ego_);
      while (v_ego_hist_.size() > max_hist_) v_ego_hist_.pop_front();
    }
    if (model_updated) ready_ = true;

    std::unordered_map<int, RadarPointInput> ar_pts;
    for (const auto& pt : radar_points) ar_pts[pt.track_id] = pt;

    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (ar_pts.find(it->first) == ar_pts.end()) it = tracks_.erase(it);
      else ++it;
    }

    for (const auto& [tid, rpt] : ar_pts) {
      const double v_lead = rpt.v_rel + v_ego_hist_.front();
      auto it = tracks_.find(tid);
      if (it == tracks_.end()) {
        it = tracks_.emplace(tid, Track(tid, v_lead, kp_)).first;
      }
      it->second.update(rpt.d_rel, rpt.y_rel, rpt.v_rel, v_lead, rpt.measured);
    }

    RadarStateMsg out{};
    out.md_mono_time_ns = md_ts_ns;
    out.car_state_mono_time_ns = cs_ts_ns;
    out.lead_one = get_lead(v_ego_, ready_, tracks_, vis_lead0, model_v_ego, true);
    out.lead_two = get_lead(v_ego_, ready_, tracks_, vis_lead1, model_v_ego, false);
    out.valid = ready_;
    return out;
  }

 private:
  KalmanParams kp_;
  size_t max_hist_ = 1;
  double v_ego_ = 0.0;
  std::deque<double> v_ego_hist_;
  std::unordered_map<int, Track> tracks_;
  bool ready_ = false;
};

}  // namespace lp
