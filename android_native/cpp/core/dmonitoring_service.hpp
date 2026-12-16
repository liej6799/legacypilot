#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "events_table.hpp"
#include "service_bus.hpp"
#include "thermal_service.hpp"  // FirstOrderFilter

namespace lp {

// ============================================================================
// Exact port of common/stat_live.py::{RunningStat, RunningStatFilter}
// ============================================================================
class RunningStat {
 public:
  explicit RunningStat(int max_trackable = -1) : max_trackable_(max_trackable) { reset(); }

  RunningStat(double m, double s, int n, int max_trackable = -1)
      : max_trackable_(max_trackable), m_(m), s_(s), m_last_(m), s_last_(s), n_(n) {}

  void reset() noexcept {
    m_ = 0.0;
    s_ = 0.0;
    m_last_ = 0.0;
    s_last_ = 0.0;
    n_ = 0;
  }

  void push_data(double new_data) noexcept {
    if (max_trackable_ < 0 || n_ < max_trackable_) {
      n_ += 1;
    }
    if (n_ == 0) {
      m_last_ = new_data;
      m_ = m_last_;
      s_last_ = 0.0;
    } else {
      m_ = m_last_ + (new_data - m_last_) / static_cast<double>(n_);
      s_ = s_last_ + (new_data - m_last_) * (new_data - m_);
      m_last_ = m_;
      s_last_ = s_;
    }
  }

  double mean() const noexcept { return m_; }
  double variance() const noexcept { return (n_ >= 2) ? (s_ / static_cast<double>(n_ - 1)) : 0.0; }
  double std() const noexcept { return std::sqrt(variance()); }
  int count() const noexcept { return n_; }
  double sum_sq() const noexcept { return s_; }

 private:
  int max_trackable_ = -1;
  double m_ = 0.0;
  double s_ = 0.0;
  double m_last_ = 0.0;
  double s_last_ = 0.0;
  int n_ = 0;
};

class RunningStatFilter {
 public:
  explicit RunningStatFilter(int max_trackable = -1)
      : raw_stat(-1), filtered_stat(max_trackable) {}

  void reset() noexcept {
    raw_stat.reset();
    filtered_stat.reset();
  }

  void push_and_update(double new_data) noexcept {
    const double std_last = raw_stat.std();
    raw_stat.push_data(new_data);
    const double delta_std = raw_stat.std() - std_last;
    if (delta_std <= 0.0) {
      filtered_stat.push_data(new_data);
    }
  }

  RunningStat raw_stat;
  RunningStat filtered_stat;
};

// ============================================================================
// Exact port of selfdrive/hybrid_modeld/models/dmonitoring.{h,cc}
// ============================================================================
struct DriverStateMsg {
  uint32_t frame_id = 0;
  float model_execution_time = 0.0f;
  float dsp_execution_time = 0.0f;
  std::array<float, 3> face_orientation{0.0f, 0.0f, 0.0f};
  std::array<float, 3> face_orientation_std{0.0f, 0.0f, 0.0f};
  std::array<float, 2> face_position{0.0f, 0.0f};
  std::array<float, 2> face_position_std{0.0f, 0.0f};
  float face_prob = 0.0f;
  float left_eye_prob = 0.0f;
  float right_eye_prob = 0.0f;
  float left_blink_prob = 0.0f;
  float right_blink_prob = 0.0f;
  float sunglasses_prob = 0.0f;
  float poor_vision = 0.0f;
  float partial_face = 0.0f;
  float distracted_pose = 0.0f;
  float distracted_eyes = 0.0f;
  float occluded_prob = 0.0f;
  bool valid = false;
};

class DMonitoringModelParser {
 public:
  static constexpr int kOutputSize = 39;
  static constexpr int kModelWidth = 320;
  static constexpr int kModelHeight = 640;
  static constexpr int kTiciCamWidth = 1928;
  static constexpr int kTiciCropXOffset = -72;
  static constexpr int kTiciCropYOffset = -144;
  static constexpr int kTiciCropWidth = 954;
  static constexpr int kLegacyAdaptWidth = 372;

  struct Rect {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
  };

  DMonitoringModelParser() noexcept {
    for (int x = 0; x < 256; ++x) {
      tensor_lut_[static_cast<size_t>(x)] = (static_cast<float>(x) - 128.0f) * 0.0078125f;
    }
  }

  // Exact stock commonmodel.h::softplus
  static float softplus(float input) noexcept {
    const float max_val = std::max(input, 0.0f);
    return max_val + std::log1p(std::exp(-std::abs(input)));
  }

  // Exact stock dmonitoring.cc crop rect selection
  static Rect compute_crop_rect(int width, int height, bool is_rhd) noexcept {
    Rect crop{};
    if (width == kTiciCamWidth) {
      const int cropped_height = static_cast<int>(kTiciCropWidth / 1.33);
      crop = {width / 2 - kTiciCropWidth / 2 + kTiciCropXOffset,
              height / 2 - cropped_height / 2 + kTiciCropYOffset,
              cropped_height / 2,
              cropped_height};
      if (!is_rhd) {
        crop.x += kTiciCropWidth - crop.w;
      }
    } else {
      const int adapt_w = std::min(kLegacyAdaptWidth, width);
      crop = {0, 0, adapt_w, height};
      if (!is_rhd) {
        crop.x += width - crop.w;
      }
    }
    return crop;
  }

  // Exact stock dmonitoring.cc::crop_yuv
  static void crop_yuv(const uint8_t* raw, int width, int height,
                       uint8_t* y, uint8_t* u, uint8_t* v, const Rect& rect) noexcept {
    const uint8_t* raw_y = raw;
    const uint8_t* raw_u = raw_y + (width * height);
    const uint8_t* raw_v = raw_u + ((width / 2) * (height / 2));
    for (int r = 0; r < rect.h / 2; ++r) {
      std::memcpy(y + 2 * r * rect.w, raw_y + (2 * r + rect.y) * width + rect.x, static_cast<size_t>(rect.w));
      std::memcpy(y + (2 * r + 1) * rect.w, raw_y + (2 * r + rect.y + 1) * width + rect.x, static_cast<size_t>(rect.w));
      std::memcpy(u + r * (rect.w / 2), raw_u + (r + (rect.y / 2)) * (width / 2) + (rect.x / 2), static_cast<size_t>(rect.w / 2));
      std::memcpy(v + r * (rect.w / 2), raw_v + (r + (rect.y / 2)) * (width / 2) + (rect.x / 2), static_cast<size_t>(rect.w / 2));
    }
  }

  // Exact stock dmonitoring.cc yuvframe2tensor (Y|u|v -> 6x(H/2)x(W/2) normalized float)
  void yuv_to_tensor(const uint8_t* resized_y, const uint8_t* resized_u, const uint8_t* resized_v,
                     float* net_input_buf) const noexcept {
    constexpr int half_w = kModelWidth / 2;
    constexpr int half_h = kModelHeight / 2;
    constexpr int plane_sz = half_w * half_h;
    for (int r = 0; r < half_h; ++r) {
      for (int c = 0; c < half_w; ++c) {
        const int idx = r * half_w + c;
        net_input_buf[idx + 0 * plane_sz] = tensor_lut_[resized_y[(2 * r) * kModelWidth + 2 * c]];
        net_input_buf[idx + 1 * plane_sz] = tensor_lut_[resized_y[(2 * r + 1) * kModelWidth + 2 * c]];
        net_input_buf[idx + 2 * plane_sz] = tensor_lut_[resized_y[(2 * r) * kModelWidth + 2 * c + 1]];
        net_input_buf[idx + 3 * plane_sz] = tensor_lut_[resized_y[(2 * r + 1) * kModelWidth + 2 * c + 1]];
        net_input_buf[idx + 4 * plane_sz] = tensor_lut_[resized_u[r * half_w + c]];
        net_input_buf[idx + 5 * plane_sz] = tensor_lut_[resized_v[r * half_w + c]];
      }
    }
  }

  // Exact stock dmonitoring.cc lines 164-185 output unpacking
  static DriverStateMsg parse_output(const float* output, uint32_t frame_id = 0,
                                     float exec_s = 0.0f) noexcept {
    DriverStateMsg ret{};
    ret.frame_id = frame_id;
    ret.model_execution_time = exec_s;
    ret.dsp_execution_time = exec_s;
    for (int i = 0; i < 3; ++i) {
      ret.face_orientation[static_cast<size_t>(i)] = output[i];
      ret.face_orientation_std[static_cast<size_t>(i)] = softplus(output[6 + i]);
    }
    for (int i = 0; i < 2; ++i) {
      ret.face_position[static_cast<size_t>(i)] = output[3 + i];
      ret.face_position_std[static_cast<size_t>(i)] = softplus(output[9 + i]);
    }
    ret.face_prob = output[12];
    ret.left_eye_prob = output[21];
    ret.right_eye_prob = output[30];
    ret.left_blink_prob = output[31];
    ret.right_blink_prob = output[32];
    ret.sunglasses_prob = output[33];
    ret.poor_vision = output[34];
    ret.partial_face = output[35];
    ret.distracted_pose = output[36];
    ret.distracted_eyes = output[37];
    ret.occluded_prob = output[38];
    ret.valid = true;
    return ret;
  }

 private:
  std::array<float, 256> tensor_lut_{};
};

// ============================================================================
// Exact port of selfdrive/legacy_monitoring/driver_monitor.py + dmonitoringd.py
// ============================================================================
struct DriverMonitorSettings {
  double dt_dmon = 0.1;
  double awareness_time = 35.0;
  double awareness_pre_time_till_terminal = 12.0;
  double awareness_prompt_time_till_terminal = 6.0;
  double distracted_time = 11.0;
  double distracted_pre_time_till_terminal = 8.0;
  double distracted_prompt_time_till_terminal = 6.0;

  double face_threshold = 0.5;
  double partial_face_threshold = 0.43;
  double eye_threshold = 0.55;
  double sg_threshold = 0.86;
  double blink_threshold = 0.588;
  double blink_threshold_slack = 0.77;
  double blink_threshold_strict = 0.588;

  double pose_pitch_threshold = 0.3237;
  double pose_pitch_threshold_slack = 0.3657;
  double pose_pitch_threshold_strict = 0.3237;
  double pose_yaw_threshold = 0.3109;
  double pose_yaw_threshold_slack = 0.4294;
  double pose_yaw_threshold_strict = 0.3109;
  double pitch_natural_offset = 0.057;
  double yaw_natural_offset = 0.11;
  double pitch_max_offset = 0.124;
  double pitch_min_offset = -0.0881;
  double yaw_max_offset = 0.289;
  double yaw_min_offset = -0.0246;

  double posestd_threshold = 0.3;
  int hi_std_fallback_time = 100;
  double distracted_filter_ts = 0.25;

  double pose_calib_min_speed = 13.0;
  int pose_offset_min_count = 600;
  int pose_offset_max_count = 3600;

  double recovery_factor_max = 5.0;
  double recovery_factor_min = 1.25;

  int max_terminal_alerts = 3;
  int max_terminal_duration = 300;

  explicit DriverMonitorSettings(bool tici = false, double dt = -1.0) noexcept {
    dt_dmon = (dt > 0.0) ? dt : (tici ? 0.05 : 0.1);
    partial_face_threshold = tici ? 0.765 : 0.43;
    eye_threshold = tici ? 0.61 : 0.55;
    sg_threshold = tici ? 0.89 : 0.86;
    blink_threshold = tici ? 0.82 : 0.588;
    blink_threshold_slack = tici ? 0.9 : 0.77;
    blink_threshold_strict = blink_threshold;
    posestd_threshold = tici ? 0.38 : 0.3;
    hi_std_fallback_time = static_cast<int>(10.0 / dt_dmon);
    pose_offset_min_count = static_cast<int>(60.0 / dt_dmon);
    pose_offset_max_count = static_cast<int>(360.0 / dt_dmon);
    max_terminal_duration = static_cast<int>(30.0 / dt_dmon);
  }
};

enum class DistractedType : int {
  NotDistracted = 0,
  BadPose = 1,
  BadBlink = 2,
};

inline constexpr double kDmResizedFocal = 320.0;
inline constexpr int kDmCropH = 320;
inline constexpr int kDmCropW = 160;
inline constexpr int kDmFullW = 426;

inline std::array<double, 3> face_orientation_from_net(const std::array<float, 3>& angles_desc,
                                                       const std::array<float, 2>& pos_desc,
                                                       const std::array<double, 3>& rpy_calib,
                                                       bool is_rhd) noexcept {
  const double pitch_net = angles_desc[0];
  const double yaw_net = angles_desc[1];
  const double roll_net = angles_desc[2];

  const double face_px_x = (static_cast<double>(pos_desc[0]) + 0.5) * kDmCropW - kDmCropW + kDmFullW;
  const double face_px_y = (static_cast<double>(pos_desc[1]) + 0.5) * kDmCropH;
  const double yaw_focal_angle = std::atan2(face_px_x - static_cast<double>(kDmFullW / 2), kDmResizedFocal);
  const double pitch_focal_angle = std::atan2(face_px_y - static_cast<double>(kDmCropH / 2), kDmResizedFocal);

  double pitch = pitch_net + pitch_focal_angle;
  double yaw = -yaw_net + yaw_focal_angle;

  pitch -= rpy_calib[1];
  yaw -= rpy_calib[2] * (1 - 2 * static_cast<int>(is_rhd));
  return {roll_net, pitch, yaw};
}

struct DriverPose {
  double yaw = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
  double yaw_std = 0.0;
  double pitch_std = 0.0;
  double roll_std = 0.0;
  RunningStatFilter pitch_offseter;
  RunningStatFilter yaw_offseter;
  bool low_std = true;
  double cfactor_pitch = 1.0;
  double cfactor_yaw = 1.0;

  explicit DriverPose(int max_trackable)
      : pitch_offseter(max_trackable), yaw_offseter(max_trackable) {}
};

struct DriverBlink {
  double left_blink = 0.0;
  double right_blink = 0.0;
  double cfactor = 1.0;
};

class DriverStatus {
 public:
  explicit DriverStatus(bool rhd = false, DriverMonitorSettings settings = DriverMonitorSettings())
      : settings_(settings),
        is_rhd_region_(rhd),
        pose_(settings.pose_offset_max_count),
        driver_distraction_filter_(0.0, settings.distracted_filter_ts, settings.dt_dmon) {
    threshold_pre_ = settings_.distracted_pre_time_till_terminal / settings_.distracted_time;
    threshold_prompt_ = settings_.distracted_prompt_time_till_terminal / settings_.distracted_time;
    set_timers(true);
  }

  static double interp3(double x, double x0, double x1, double x2,
                        double y0, double y1, double y2) noexcept {
    if (x <= x0) return y0;
    if (x >= x2) return y2;
    if (x <= x1) return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
    return y1 + (y2 - y1) * (x - x1) / (x2 - x1);
  }

  static double interp2(double x, double x0, double x1, double y0, double y1) noexcept {
    if (x <= x0) return y0;
    if (x >= x1) return y1;
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
  }

  void set_policy(double engaged_prob, double brake_disengage_prob_2s, double car_speed) noexcept {
    const double ep = std::min(engaged_prob, 0.8) / 0.8;
    const double bp = brake_disengage_prob_2s;
    blink_.cfactor = interp3(ep, 0.0, 0.5, 1.0,
                             settings_.blink_threshold_strict,
                             settings_.blink_threshold,
                             settings_.blink_threshold_slack) /
                     settings_.blink_threshold;
    const double k1 = std::max(-0.00156 * std::pow(car_speed - 16.0, 2) + 0.6, 0.2);
    const double bp_normal = std::max(std::min(bp / k1, 0.5), 0.0);
    pose_.cfactor_pitch = interp2(bp_normal, 0.0, 0.5,
                                  settings_.pose_pitch_threshold_slack,
                                  settings_.pose_pitch_threshold_strict) /
                          settings_.pose_pitch_threshold;
    pose_.cfactor_yaw = interp2(bp_normal, 0.0, 0.5,
                                settings_.pose_yaw_threshold_slack,
                                settings_.pose_yaw_threshold_strict) /
                        settings_.pose_yaw_threshold;
  }

  void get_pose(const DriverStateMsg& driver_state, const std::array<double, 3>& cal_rpy,
                double car_speed, bool op_engaged) noexcept {
    face_partial_ = static_cast<double>(driver_state.partial_face) > settings_.partial_face_threshold;
    face_detected_ = static_cast<double>(driver_state.face_prob) > settings_.face_threshold || face_partial_;
    const auto rpy = face_orientation_from_net(driver_state.face_orientation,
                                               driver_state.face_position, cal_rpy, is_rhd_region_);
    pose_.roll = rpy[0];
    pose_.pitch = rpy[1];
    pose_.yaw = rpy[2];
    pose_.pitch_std = driver_state.face_orientation_std[0];
    pose_.yaw_std = driver_state.face_orientation_std[1];
    const double model_std_max = std::max(pose_.pitch_std, pose_.yaw_std);
    pose_.low_std = (model_std_max < settings_.posestd_threshold) && !face_partial_;

    blink_.left_blink = static_cast<double>(driver_state.left_blink_prob) *
                        (static_cast<double>(driver_state.left_eye_prob) > settings_.eye_threshold ? 1.0 : 0.0) *
                        (static_cast<double>(driver_state.sunglasses_prob) < settings_.sg_threshold ? 1.0 : 0.0);
    blink_.right_blink = static_cast<double>(driver_state.right_blink_prob) *
                         (static_cast<double>(driver_state.right_eye_prob) > settings_.eye_threshold ? 1.0 : 0.0) *
                         (static_cast<double>(driver_state.sunglasses_prob) < settings_.sg_threshold ? 1.0 : 0.0);

    driver_distracted_ = (static_cast<int>(is_driver_distracted(pose_, blink_)) > 0) &&
                         (static_cast<double>(driver_state.face_prob) > settings_.face_threshold) &&
                         pose_.low_std;
    driver_distraction_filter_.update(driver_distracted_ ? 1.0 : 0.0);

    if (face_detected_ && car_speed > settings_.pose_calib_min_speed && pose_.low_std &&
        (!op_engaged || !driver_distracted_)) {
      pose_.pitch_offseter.push_and_update(pose_.pitch);
      pose_.yaw_offseter.push_and_update(pose_.yaw);
    }

    pose_calibrated_ = (pose_.pitch_offseter.filtered_stat.count() > settings_.pose_offset_min_count) &&
                       (pose_.yaw_offseter.filtered_stat.count() > settings_.pose_offset_min_count);

    is_model_uncertain_ = hi_stds_ > settings_.hi_std_fallback_time;
    set_timers(face_detected_ && !is_model_uncertain_);
    if (face_detected_ && !pose_.low_std && !driver_distracted_) {
      hi_stds_ += 1;
    } else if (face_detected_ && pose_.low_std) {
      hi_stds_ = 0;
    }
  }

  void update(std::vector<StockEventName>& events, bool driver_engaged,
              bool ctrl_active, bool standstill) {
    if ((driver_engaged && awareness_ > 0.0) || !ctrl_active) {
      awareness_ = 1.0;
      awareness_active_ = 1.0;
      awareness_passive_ = 1.0;
      return;
    }

    const bool driver_attentive = driver_distraction_filter_.value() < 0.37;
    const double awareness_prev = awareness_;

    if (driver_attentive && face_detected_ && pose_.low_std && awareness_ > 0.0) {
      awareness_ = std::min(
          awareness_ + ((settings_.recovery_factor_max - settings_.recovery_factor_min) * (1.0 - awareness_) +
                        settings_.recovery_factor_min) *
                           step_change_,
          1.0);
      if (awareness_ == 1.0) {
        awareness_passive_ = std::min(awareness_passive_ + step_change_, 1.0);
      }
      if (awareness_ > threshold_prompt_) {
        return;
      }
    }

    const bool standstill_exemption = standstill && (awareness_ - step_change_ <= threshold_prompt_);
    const bool certainly_distracted =
        (driver_distraction_filter_.value() > 0.63) && driver_distracted_ && face_detected_;
    const bool maybe_distracted = (hi_stds_ > settings_.hi_std_fallback_time) || !face_detected_;
    if (certainly_distracted || maybe_distracted) {
      if (!standstill_exemption) {
        awareness_ = std::max(awareness_ - step_change_, -0.1);
      }
    }

    bool has_alert = false;
    StockEventName alert = StockEventName::CanError;
    if (awareness_ <= 0.0) {
      alert = active_monitoring_mode_ ? StockEventName::DriverDistracted
                                      : StockEventName::DriverUnresponsive;
      has_alert = true;
      terminal_time_ += 1;
      if (awareness_prev > 0.0) {
        terminal_alert_cnt_ += 1;
      }
    } else if (awareness_ <= threshold_prompt_) {
      alert = active_monitoring_mode_ ? StockEventName::PromptDriverDistracted
                                      : StockEventName::PromptDriverUnresponsive;
      has_alert = true;
    } else if (awareness_ <= threshold_pre_) {
      alert = active_monitoring_mode_ ? StockEventName::PreDriverDistracted
                                      : StockEventName::PreDriverUnresponsive;
      has_alert = true;
    }

    if (has_alert) {
      events.push_back(alert);
    }
  }

  // Exact dmonitoringd.py loop step
  DriverMonitoringStateMsg step_daemon(const DriverStateMsg& ds,
                                       const std::array<double, 3>& cal_rpy,
                                       const CarStateMsg& cs,
                                       bool ctrl_enabled,
                                       double engaged_prob = 0.5,
                                       double brake_disengage_prob_2s = 0.0) {
    const double v_cruise = cs.cruise_speed_ms;
    const bool driver_engaged = (v_cruise != v_cruise_last_) || cs.steering_pressed || cs.gas_pressed;
    v_cruise_last_ = v_cruise;

    set_policy(engaged_prob, brake_disengage_prob_2s, cs.v_ego);

    std::vector<StockEventName> evs;
    if (ds.valid) {
      get_pose(ds, cal_rpy, cs.v_ego, ctrl_enabled);
    }
    if (terminal_alert_cnt_ >= settings_.max_terminal_alerts ||
        terminal_time_ >= settings_.max_terminal_duration) {
      evs.push_back(StockEventName::TooDistracted);
    }
    update(evs, driver_engaged, ctrl_enabled, cs.standstill);

    DriverMonitoringStateMsg msg{};
    msg.face_detected = face_detected_;
    msg.is_distracted = driver_distracted_;
    msg.is_rhd = is_rhd_region_;
    msg.awareness_status = static_cast<float>(awareness_);
    msg.awareness_active = static_cast<float>(awareness_active_);
    msg.awareness_passive = static_cast<float>(awareness_passive_);
    msg.step_change = static_cast<float>(step_change_);
    msg.pose_pitch_offset = static_cast<float>(pose_.pitch_offseter.filtered_stat.mean());
    msg.pose_pitch_valid_count = static_cast<uint32_t>(pose_.pitch_offseter.filtered_stat.count());
    msg.pose_yaw_offset = static_cast<float>(pose_.yaw_offseter.filtered_stat.mean());
    msg.pose_yaw_valid_count = static_cast<uint32_t>(pose_.yaw_offseter.filtered_stat.count());
    msg.is_low_std = pose_.low_std;
    msg.hi_std_count = static_cast<uint32_t>(hi_stds_);
    msg.is_active_mode = active_monitoring_mode_;
    msg.events.clear();
    for (auto e : evs) msg.events.push_back(static_cast<uint16_t>(e));
    msg.valid = true;
    return msg;
  }

  const DriverMonitorSettings& settings() const noexcept { return settings_; }
  double awareness() const noexcept { return awareness_; }
  double awareness_active() const noexcept { return awareness_active_; }
  double awareness_passive() const noexcept { return awareness_passive_; }
  bool face_detected() const noexcept { return face_detected_; }
  bool face_partial() const noexcept { return face_partial_; }
  bool driver_distracted() const noexcept { return driver_distracted_; }
  bool pose_calibrated() const noexcept { return pose_calibrated_; }
  bool active_monitoring_mode() const noexcept { return active_monitoring_mode_; }
  bool is_model_uncertain() const noexcept { return is_model_uncertain_; }
  int hi_stds() const noexcept { return hi_stds_; }
  int terminal_alert_cnt() const noexcept { return terminal_alert_cnt_; }
  int terminal_time() const noexcept { return terminal_time_; }
  double step_change() const noexcept { return step_change_; }
  const DriverPose& pose() const noexcept { return pose_; }
  const DriverBlink& blink() const noexcept { return blink_; }

 private:
  void set_timers(bool active_monitoring) noexcept {
    if (active_monitoring_mode_ && awareness_ <= threshold_prompt_) {
      if (active_monitoring) {
        step_change_ = settings_.dt_dmon / settings_.distracted_time;
      } else {
        step_change_ = 0.0;
      }
      return;
    } else if (awareness_ <= 0.0) {
      return;
    }

    if (active_monitoring) {
      if (!active_monitoring_mode_) {
        awareness_passive_ = awareness_;
        awareness_ = awareness_active_;
      }
      threshold_pre_ = settings_.distracted_pre_time_till_terminal / settings_.distracted_time;
      threshold_prompt_ = settings_.distracted_prompt_time_till_terminal / settings_.distracted_time;
      step_change_ = settings_.dt_dmon / settings_.distracted_time;
      active_monitoring_mode_ = true;
    } else {
      if (active_monitoring_mode_) {
        awareness_active_ = awareness_;
        awareness_ = awareness_passive_;
      }
      threshold_pre_ = settings_.awareness_pre_time_till_terminal / settings_.awareness_time;
      threshold_prompt_ = settings_.awareness_prompt_time_till_terminal / settings_.awareness_time;
      step_change_ = settings_.dt_dmon / settings_.awareness_time;
      active_monitoring_mode_ = false;
    }
  }

  DistractedType is_driver_distracted(const DriverPose& pose, const DriverBlink& blink) const noexcept {
    double pitch_error = 0.0;
    double yaw_error = 0.0;
    if (!pose_calibrated_) {
      pitch_error = pose.pitch - settings_.pitch_natural_offset;
      yaw_error = pose.yaw - settings_.yaw_natural_offset;
    } else {
      const double p_off = std::min(std::max(pose.pitch_offseter.filtered_stat.mean(),
                                             settings_.pitch_min_offset),
                                    settings_.pitch_max_offset);
      const double y_off = std::min(std::max(pose.yaw_offseter.filtered_stat.mean(),
                                             settings_.yaw_min_offset),
                                    settings_.yaw_max_offset);
      pitch_error = pose.pitch - p_off;
      yaw_error = pose.yaw - y_off;
    }

    pitch_error = (pitch_error > 0.0) ? 0.0 : std::abs(pitch_error);
    yaw_error = std::abs(yaw_error);

    if (pitch_error > settings_.pose_pitch_threshold * pose.cfactor_pitch ||
        yaw_error > settings_.pose_yaw_threshold * pose.cfactor_yaw) {
      return DistractedType::BadPose;
    } else if ((blink.left_blink + blink.right_blink) * 0.5 >
               settings_.blink_threshold * blink.cfactor) {
      return DistractedType::BadBlink;
    }
    return DistractedType::NotDistracted;
  }

  DriverMonitorSettings settings_;
  bool is_rhd_region_ = false;
  DriverPose pose_;
  bool pose_calibrated_ = false;
  DriverBlink blink_{};
  double awareness_ = 1.0;
  double awareness_active_ = 1.0;
  double awareness_passive_ = 1.0;
  bool driver_distracted_ = false;
  FirstOrderFilter driver_distraction_filter_;
  bool face_detected_ = false;
  bool face_partial_ = false;
  int terminal_alert_cnt_ = 0;
  int terminal_time_ = 0;
  double step_change_ = 0.0;
  bool active_monitoring_mode_ = true;
  bool is_model_uncertain_ = false;
  int hi_stds_ = 0;
  double threshold_pre_ = 0.0;
  double threshold_prompt_ = 0.0;
  double v_cruise_last_ = 0.0;
};

}  // namespace lp
