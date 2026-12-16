#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include "camera_math.hpp"

namespace lp {

// Pure C++23 bit-perfect port of stock selfdrive/locationd/calibrationd.py (ZERO Python!)
class LiveCalibrator {
 public:
  enum class Status : int {
    Uncalibrated = 0,
    Calibrated = 1,
    Invalid = 2,
    Recalibrating = 3,
  };

  struct Snapshot {
    Status status = Status::Uncalibrated;
    int cal_perc = 0;               // 0..100% (exact stock formula)
    int valid_blocks = 0;           // 0..50 (needs 5 blocks for Calibrated)
    int block_idx = 0;              // current circular block index (0..49)
    int block_sample_idx = 0;       // current sample inside block (0..99)
    uint64_t total_frames = 0;      // total camera odometry frames received
    uint64_t total_accepted = 0;    // total accepted frames
    Vec3d smooth_rpy{};             // smoothed [roll, pitch, yaw] rad
    Vec3d rpy_calib{};              // block mean [roll, pitch, yaw] rad
    Vec3d rpy_spread{};             // max-min spread across valid blocks rad
    Vec3d wide_from_device_euler{}; // rad
    double height = 1.22;           // meters

    // Live per-frame captured pose & filter gates (for Settings / Config visibility)
    double v_ego_ms = 0.0;
    Vec3d last_trans{};             // supercombo pose velocity_mean (m/s)
    Vec3d last_rot{};               // supercombo pose rotation_mean (rad/s)
    Vec3d last_trans_std{};         // exp(velocity_std)
    double last_vel_angle_std = 0.0;// atan2(trans_std[1], trans[0]) rad
    Vec3d last_observed_rpy{};      // instantaneous [0, -atan2(vz, vx), atan2(vy, vx)]
    Vec3d last_new_rpy{};           // clipped new_rpy when accepted
    bool gate_speed_ok = false;     // v_ego > 15 mph && trans[0] > 15 mph
    bool gate_yaw_rate_ok = false;  // |rot[2]| < 2 deg/s
    bool gate_std_ok = false;       // vel_angle_std < 0.25 deg
    bool last_accepted = false;
    bool write_this_cycle = false;
    const char* reject_reason = "Waiting for camera";
  };

  static constexpr double kMphToMs = 0.44704;
  static constexpr double kMinSpeedFilter = 15.0 * kMphToMs;
  static constexpr double kDegToRad = std::numbers::pi / 180.0;
  static constexpr double kMaxVelAngleStd = 0.25 * kDegToRad;
  static constexpr double kMaxYawRateFilter = 2.0 * kDegToRad;
  static constexpr double kMaxHeightStd = 0.0301973834223185;  // exp(-3.5)

  static constexpr int kSmoothCycles = 10;
  static constexpr int kBlockSize = 100;
  static constexpr int kInputsNeeded = 5;
  static constexpr int kInputsWanted = 50;
  static constexpr double kMaxAllowedSpread = 2.0 * kDegToRad;

  static constexpr std::array<double, 2> kPitchLimits{-0.09074112085129739, 0.17};
  static constexpr std::array<double, 2> kYawLimits{-0.06912048084718224, 0.06912048084718235};

  LiveCalibrator() {
    reset();
    update_status();
  }

  static constexpr const char* status_name(Status st) noexcept {
    switch (st) {
      case Status::Uncalibrated: return "UNCALIBRATED";
      case Status::Calibrated: return "CALIBRATED";
      case Status::Invalid: return "INVALID";
      case Status::Recalibrating: return "RECALIBRATING";
    }
    return "UNKNOWN";
  }

  static constexpr bool is_calibration_valid(const Vec3d& rpy) noexcept {
    return (kPitchLimits[0] < rpy[1] && rpy[1] < kPitchLimits[1]) &&
           (kYawLimits[0] < rpy[2] && rpy[2] < kYawLimits[1]);
  }

  static Vec3d sanity_clip(const Vec3d& rpy) noexcept {
    if (!std::isfinite(rpy[0]) || !std::isfinite(rpy[1]) || !std::isfinite(rpy[2])) {
      return {{0.0, 0.0, 0.0}};
    }
    return {{
        rpy[0],
        std::clamp(rpy[1], kPitchLimits[0] - 0.005, kPitchLimits[1] + 0.005),
        std::clamp(rpy[2], kYawLimits[0] - 0.005, kYawLimits[1] + 0.005),
    }};
  }

  static Vec3d moving_avg_with_linear_decay(const Vec3d& prev_mean, const Vec3d& new_val,
                                            int idx, double block_size) noexcept {
    const double w_prev = static_cast<double>(idx);
    const double w_new = block_size - w_prev;
    return {{
        (w_prev * prev_mean[0] + w_new * new_val[0]) / block_size,
        (w_prev * prev_mean[1] + w_new * new_val[1]) / block_size,
        (w_prev * prev_mean[2] + w_new * new_val[2]) / block_size,
    }};
  }

  void reset(const Vec3d& rpy_init = {{0.0, 0.0, 0.0}},
             int valid_blocks_init = 0,
             double height_init = 1.22,
             std::optional<Vec3d> smooth_from = std::nullopt,
             const Vec3d& wide_from_device_euler_init = {{0.0, 0.0, 0.0}}) noexcept {
    if (!std::isfinite(rpy_init[0]) || !std::isfinite(rpy_init[1]) || !std::isfinite(rpy_init[2])) {
      rpy_ = {{0.0, 0.0, 0.0}};
    } else {
      rpy_ = rpy_init;
    }
    if (!std::isfinite(wide_from_device_euler_init[0]) ||
        !std::isfinite(wide_from_device_euler_init[1]) ||
        !std::isfinite(wide_from_device_euler_init[2])) {
      wide_from_device_euler_ = {{0.0, 0.0, 0.0}};
    } else {
      wide_from_device_euler_ = wide_from_device_euler_init;
    }
    height_ = std::isfinite(height_init) ? height_init : 1.22;
    valid_blocks_ = (valid_blocks_init < 0) ? 0 : valid_blocks_init;

    rpys_.fill(rpy_);
    wide_from_device_eulers_.fill(wide_from_device_euler_);
    heights_.fill(height_);
    idx_ = 0;
    block_idx_ = 0;
    v_ego_ = 0.0;
    write_this_cycle_ = false;
    if (smooth_from.has_value()) {
      old_rpy_ = *smooth_from;
      old_rpy_weight_ = 1.0;
    } else {
      old_rpy_ = {{0.0, 0.0, 0.0}};
      old_rpy_weight_ = 0.0;
      status_ = Status::Uncalibrated;
    }
  }

  // Persist / restore CalibrationParams matching stock calibrationd.py Params("CalibrationParams")
  bool save_to_file(const std::string& path) const {
    if (path.empty()) return false;
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open()) return false;
    const Vec3d sr = get_smooth_rpy();
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "valid_blocks=%d\nrpy=%.17g %.17g %.17g\nwide=%.17g %.17g %.17g\nheight=%.17g\n",
                  valid_blocks_, sr[0], sr[1], sr[2],
                  wide_from_device_euler_[0], wide_from_device_euler_[1], wide_from_device_euler_[2],
                  height_);
    ofs << buf;
    return ofs.good();
  }

  bool load_from_file(const std::string& path) {
    if (path.empty()) return false;
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    Vec3d rpy_init{{0.0, 0.0, 0.0}};
    Vec3d wide_init{{0.0, 0.0, 0.0}};
    double h_init = 1.22;
    int vb = 0;
    bool got_any = false;
    std::string line;
    while (std::getline(ifs, line)) {
      if (line.rfind("valid_blocks=", 0) == 0) {
        vb = std::atoi(line.c_str() + 13);
        got_any = true;
      } else if (line.rfind("rpy=", 0) == 0) {
        std::sscanf(line.c_str() + 4, "%lf %lf %lf", &rpy_init[0], &rpy_init[1], &rpy_init[2]);
        got_any = true;
      } else if (line.rfind("wide=", 0) == 0) {
        std::sscanf(line.c_str() + 5, "%lf %lf %lf", &wide_init[0], &wide_init[1], &wide_init[2]);
      } else if (line.rfind("height=", 0) == 0) {
        std::sscanf(line.c_str() + 7, "%lf", &h_init);
      }
    }
    if (!got_any) return false;
    reset(rpy_init, vb, h_init, std::nullopt, wide_init);
    update_status();
    return true;
  }

  void handle_v_ego(double v_ego) noexcept { v_ego_ = v_ego; }

  Vec3d get_smooth_rpy() const noexcept {
    if (old_rpy_weight_ > 0.0) {
      const double w = old_rpy_weight_;
      return {{
          w * old_rpy_[0] + (1.0 - w) * rpy_[0],
          w * old_rpy_[1] + (1.0 - w) * rpy_[1],
          w * old_rpy_[2] + (1.0 - w) * rpy_[2],
      }};
    }
    return rpy_;
  }

  // Matches stock calibrationd.py::handle_cam_odom bit-for-bit
  std::optional<Vec3d> handle_cam_odom(const Vec3d& trans,
                                       const Vec3d& rot,
                                       const Vec3d& trans_std,
                                       std::optional<double> road_height = std::nullopt,
                                       std::optional<double> road_height_std = std::nullopt,
                                       std::optional<Vec3d> wide_from_device_euler = std::nullopt) noexcept {
    ++total_frames_;
    last_trans_ = trans;
    last_rot_ = rot;
    last_trans_std_ = trans_std;
    write_this_cycle_ = false;

    old_rpy_weight_ = std::max(0.0, old_rpy_weight_ - 1.0 / static_cast<double>(kSmoothCycles));

    const bool speed_ok = (v_ego_ > kMinSpeedFilter) && (trans[0] > kMinSpeedFilter);
    const bool yaw_rate_ok = (std::abs(rot[2]) < kMaxYawRateFilter);
    const bool straight_and_fast = speed_ok && yaw_rate_ok;
    const double vel_angle_std = std::atan2(trans_std[1], trans[0]);
    const bool rpy_certain = vel_angle_std < kMaxVelAngleStd;
    const bool height_certain = !road_height_std.has_value() || (*road_height_std < kMaxHeightStd);
    const bool certain_if_calib = (rpy_certain && height_certain) || (valid_blocks_ < kInputsNeeded);

    last_vel_angle_std_ = vel_angle_std;
    last_gate_speed_ok_ = speed_ok;
    last_gate_yaw_rate_ok_ = yaw_rate_ok;
    last_gate_std_ok_ = rpy_certain && height_certain;
    last_observed_rpy_ = (trans[0] > 0.1)
                             ? Vec3d{{0.0, -std::atan2(trans[2], trans[0]), std::atan2(trans[1], trans[0])}}
                             : Vec3d{{0.0, 0.0, 0.0}};

    if (!(straight_and_fast && certain_if_calib)) {
      last_accepted_ = false;
      if (!speed_ok) {
        reject_reason_ = "Drive > 15 mph (6.7 m/s)";
      } else if (!yaw_rate_ok) {
        reject_reason_ = "Drive straight (< 2 deg/s)";
      } else if (!rpy_certain) {
        reject_reason_ = "High pose uncertainty";
      } else {
        reject_reason_ = "High height uncertainty";
      }
      return std::nullopt;
    }

    const Vec3d observed_rpy{{
        0.0,
        -std::atan2(trans[2], trans[0]),
        std::atan2(trans[1], trans[0]),
    }};
    last_observed_rpy_ = observed_rpy;

    Vec3d new_rpy = rot2euler(matmul3d(euler2rot(get_smooth_rpy()), euler2rot(observed_rpy)));
    new_rpy = sanity_clip(new_rpy);
    const Vec3d new_wide = wide_from_device_euler.value_or(Vec3d{{0.0, 0.0, 0.0}});
    const double new_height = road_height.value_or(1.22);

    rpys_[block_idx_] = moving_avg_with_linear_decay(rpys_[block_idx_], new_rpy, idx_, static_cast<double>(kBlockSize));
    wide_from_device_eulers_[block_idx_] =
        moving_avg_with_linear_decay(wide_from_device_eulers_[block_idx_], new_wide, idx_, static_cast<double>(kBlockSize));
    heights_[block_idx_] =
        (static_cast<double>(idx_) * heights_[block_idx_] + static_cast<double>(kBlockSize - idx_) * new_height) /
        static_cast<double>(kBlockSize);

    idx_ = (idx_ + 1) % kBlockSize;
    if (idx_ == 0) {
      block_idx_ += 1;
      valid_blocks_ = std::max(block_idx_, valid_blocks_);
      block_idx_ = block_idx_ % kInputsWanted;
    }

    last_new_rpy_ = new_rpy;
    last_accepted_ = true;
    reject_reason_ = "Capturing samples";
    ++total_accepted_;

    update_status();
    return new_rpy;
  }

  Status status() const noexcept { return status_; }
  int valid_blocks() const noexcept { return valid_blocks_; }
  int block_idx() const noexcept { return block_idx_; }
  int sample_idx() const noexcept { return idx_; }
  int cal_perc() const noexcept {
    return std::min(100 * (valid_blocks_ * kBlockSize + idx_) / (kInputsNeeded * kBlockSize), 100);
  }
  Vec3d rpy() const noexcept { return rpy_; }
  Vec3d spread() const noexcept { return calib_spread_; }
  Vec3d wide_from_device_euler() const noexcept { return wide_from_device_euler_; }
  double height() const noexcept { return height_; }
  bool write_this_cycle() const noexcept { return write_this_cycle_; }

  Snapshot snapshot() const noexcept {
    Snapshot s{};
    s.status = status_;
    s.cal_perc = cal_perc();
    s.valid_blocks = valid_blocks_;
    s.block_idx = block_idx_;
    s.block_sample_idx = idx_;
    s.total_frames = total_frames_;
    s.total_accepted = total_accepted_;
    s.smooth_rpy = get_smooth_rpy();
    s.rpy_calib = rpy_;
    s.rpy_spread = calib_spread_;
    s.wide_from_device_euler = wide_from_device_euler_;
    s.height = height_;
    s.v_ego_ms = v_ego_;
    s.last_trans = last_trans_;
    s.last_rot = last_rot_;
    s.last_trans_std = last_trans_std_;
    s.last_vel_angle_std = last_vel_angle_std_;
    s.last_observed_rpy = last_observed_rpy_;
    s.last_new_rpy = last_new_rpy_;
    s.gate_speed_ok = last_gate_speed_ok_;
    s.gate_yaw_rate_ok = last_gate_yaw_rate_ok_;
    s.gate_std_ok = last_gate_std_ok_;
    s.last_accepted = last_accepted_;
    s.write_this_cycle = write_this_cycle_;
    s.reject_reason = reject_reason_;
    return s;
  }

 private:
  void update_status() noexcept {
    std::vector<int> valid_idxs;
    valid_idxs.reserve(kInputsWanted);
    for (int i = 0; i < block_idx_; ++i) valid_idxs.push_back(i);
    for (int i = std::min(valid_blocks_, block_idx_ + 1); i < valid_blocks_; ++i) valid_idxs.push_back(i);

    if (!valid_idxs.empty()) {
      Vec3d sum{{0.0, 0.0, 0.0}};
      Vec3d wide_sum{{0.0, 0.0, 0.0}};
      Vec3d min_v = rpys_[valid_idxs[0]];
      Vec3d max_v = rpys_[valid_idxs[0]];
      double h_sum = 0.0;
      for (int i : valid_idxs) {
        h_sum += heights_[i];
        for (int k = 0; k < 3; ++k) {
          sum[k] += rpys_[i][k];
          wide_sum[k] += wide_from_device_eulers_[i][k];
          min_v[k] = std::min(min_v[k], rpys_[i][k]);
          max_v[k] = std::max(max_v[k], rpys_[i][k]);
        }
      }
      const double inv_n = 1.0 / static_cast<double>(valid_idxs.size());
      height_ = h_sum * inv_n;
      for (int k = 0; k < 3; ++k) {
        rpy_[k] = sum[k] * inv_n;
        wide_from_device_euler_[k] = wide_sum[k] * inv_n;
        calib_spread_[k] = std::abs(max_v[k] - min_v[k]);
      }
    } else {
      calib_spread_ = {{0.0, 0.0, 0.0}};
    }

    if (valid_blocks_ < kInputsNeeded) {
      if (status_ != Status::Recalibrating) {
        status_ = Status::Uncalibrated;
      }
    } else if (is_calibration_valid(rpy_)) {
      status_ = Status::Calibrated;
    } else {
      status_ = Status::Invalid;
    }

    const double max_spread = std::max({calib_spread_[0], calib_spread_[1], calib_spread_[2]});
    if (max_spread > kMaxAllowedSpread && status_ == Status::Calibrated) {
      const int prev_block = (block_idx_ - 1 + kInputsWanted) % kInputsWanted;
      const Vec3d prev_rpy = rpys_[prev_block];
      const Vec3d old_mean = rpy_;
      reset(prev_rpy, 1, 1.22, old_mean);
      status_ = Status::Recalibrating;
    }

    // Exact stock calibrationd.py line 164 persistence trigger
    write_this_cycle_ = (idx_ == 0) && ((block_idx_ % (kInputsWanted / 5)) == 5);
  }

  std::array<Vec3d, kInputsWanted> rpys_{};
  std::array<Vec3d, kInputsWanted> wide_from_device_eulers_{};
  std::array<double, kInputsWanted> heights_{};
  Vec3d rpy_{{0.0, 0.0, 0.0}};
  Vec3d wide_from_device_euler_{{0.0, 0.0, 0.0}};
  Vec3d old_rpy_{{0.0, 0.0, 0.0}};
  Vec3d calib_spread_{{0.0, 0.0, 0.0}};
  double height_ = 1.22;
  double old_rpy_weight_ = 0.0;
  double v_ego_ = 0.0;
  int idx_ = 0;
  int block_idx_ = 0;
  int valid_blocks_ = 0;
  Status status_ = Status::Uncalibrated;
  bool write_this_cycle_ = false;

  // Diagnostic telemetry
  uint64_t total_frames_ = 0;
  uint64_t total_accepted_ = 0;
  Vec3d last_trans_{};
  Vec3d last_rot_{};
  Vec3d last_trans_std_{};
  double last_vel_angle_std_ = 0.0;
  Vec3d last_observed_rpy_{};
  Vec3d last_new_rpy_{};
  bool last_gate_speed_ok_ = false;
  bool last_gate_yaw_rate_ok_ = false;
  bool last_gate_std_ok_ = false;
  bool last_accepted_ = false;
  const char* reject_reason_ = "Waiting for camera";
};

}  // namespace lp
