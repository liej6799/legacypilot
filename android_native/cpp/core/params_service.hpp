#pragma once

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <unordered_map>
#include <vector>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>

#include "../../../../rednose_repo/rednose/helpers/ekf_sym.h"
#include "../generated/rednose/live_kf_constants.h"
#include "service_bus.hpp"
#include "vehicle_model.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/locationd/paramsd.py + models/car_kf.py
// Runs the literal stock Rednose 9-state CarKalman EKF on Android NDK + Eigen3!
// ---------------------------------------------------------------------------
class NativeCarKalman {
 public:
  using MatrixXdr = EKFS::MatrixXdr;

  // Exact stock car_kf.py state indices
  static constexpr int kIdxStiffness = 0;
  static constexpr int kIdxSteerRatio = 1;
  static constexpr int kIdxAngleOffset = 2;
  static constexpr int kIdxAngleOffsetFast = 3;
  static constexpr int kIdxVelX = 4;
  static constexpr int kIdxVelY = 5;
  static constexpr int kIdxYawRate = 6;
  static constexpr int kIdxSteerAngle = 7;
  static constexpr int kIdxRoadRoll = 8;
  static constexpr int kDimState = 9;

  NativeCarKalman(double steer_ratio = 15.0,
                  double stiffness_factor = 1.0,
                  double angle_offset_deg = 0.0) {
    constexpr double kDegToRad = std::numbers::pi / 180.0;
    initial_x_.resize(kDimState);
    initial_x_ << stiffness_factor, steer_ratio, angle_offset_deg * kDegToRad, 0.0,
        10.0, 0.0, 0.0, 0.0, 0.0;

    Eigen::VectorXd q_diag(kDimState);
    q_diag << std::pow(0.05 / 100.0, 2),
        std::pow(0.01, 2),
        std::pow(0.02 * kDegToRad, 2),
        std::pow(0.25 * kDegToRad, 2),
        std::pow(0.1, 2),
        std::pow(0.01, 2),
        std::pow(0.1 * kDegToRad, 2),
        std::pow(0.1 * kDegToRad, 2),
        std::pow(1.0 * kDegToRad, 2);
    Q_ = q_diag.asDiagonal();
    P_initial_ = Q_;

    auto mat1 = [](double v) {
      MatrixXdr m(1, 1);
      m(0, 0) = v;
      return m;
    };
    obs_noise_[OBSERVATION_STEER_ANGLE] = mat1(std::pow(0.05 * kDegToRad, 2));
    obs_noise_[OBSERVATION_ANGLE_OFFSET_FAST] = mat1(std::pow(10.0 * kDegToRad, 2));
    obs_noise_[OBSERVATION_ROAD_ROLL] = mat1(std::pow(1.0 * kDegToRad, 2));
    obs_noise_[OBSERVATION_STEER_RATIO] = mat1(std::pow(5.0, 2));
    obs_noise_[OBSERVATION_STIFFNESS] = mat1(std::pow(0.5, 2));
    obs_noise_[OBSERVATION_ROAD_FRAME_X_SPEED] = mat1(std::pow(0.1, 2));

    const std::vector<std::string> globals = {
        "mass", "rotational_inertia", "center_to_front",
        "center_to_rear", "stiffness_front", "stiffness_rear",
    };

    filter_ = std::make_shared<EKFS::EKFSym>(
        "car", map_mat(Q_), map_vec(initial_x_), map_mat(P_initial_),
        kDimState, kDimState, 0, 0, 0, std::vector<int>{},
        std::vector<int>{}, globals, 1.0);
  }

  void set_global(const std::string& name, double val) { filter_->set_global(name, val); }
  void set_filter_time(double t) { filter_->set_filter_time(t); }
  void reset_rewind() { filter_->reset_rewind(); }
  Eigen::VectorXd state() const { return filter_->state(); }
  MatrixXdr covs() const { return filter_->covs(); }

  void predict_and_observe(double t, int kind, double val, double R_override = -1.0) {
    Eigen::VectorXd z(1);
    z(0) = val;
    MatrixXdr R = (R_override >= 0.0) ? ([&] { MatrixXdr m(1, 1); m(0, 0) = R_override; return m; }())
                                      : obs_noise_[kind];
    std::vector<Eigen::Map<Eigen::VectorXd>> zv{map_vec(z)};
    std::vector<Eigen::Map<MatrixXdr>> rv{map_mat(R)};
    filter_->predict_and_update_batch(t, kind, zv, rv);
  }

 private:
  static Eigen::Map<Eigen::VectorXd> map_vec(Eigen::VectorXd& v) {
    return Eigen::Map<Eigen::VectorXd>(v.data(), v.rows(), v.cols());
  }
  static Eigen::Map<MatrixXdr> map_mat(MatrixXdr& m) {
    return Eigen::Map<MatrixXdr>(m.data(), m.rows(), m.cols());
  }

  std::shared_ptr<EKFS::EKFSym> filter_;
  Eigen::VectorXd initial_x_;
  MatrixXdr Q_;
  MatrixXdr P_initial_;
  std::unordered_map<int, MatrixXdr> obs_noise_;
};

class ParamsLearnerService {
 public:
  static constexpr double kDtMdl = 0.05;
  static constexpr double kDegToRad = std::numbers::pi / 180.0;
  static constexpr double kRadToDeg = 180.0 / std::numbers::pi;
  static constexpr double kMaxAngleOffsetDelta = 20.0 * kDtMdl;
  static constexpr double kRollMaxDelta = 20.0 * kDegToRad * kDtMdl;
  static constexpr double kRollMin = -10.0 * kDegToRad;
  static constexpr double kRollMax = 10.0 * kDegToRad;
  static constexpr double kRollLoweredMax = 8.0 * kDegToRad;
  static constexpr double kRollStdMax = 1.5 * kDegToRad;
  static constexpr double kLateralAccSensorThreshold = 4.0;
  static constexpr double kOffsetMax = 10.0;
  static constexpr double kOffsetLoweredMax = 8.0;

  static constexpr bool check_valid_with_hysteresis(
      bool current_valid, double val, double threshold, double lowered_threshold) noexcept {
    return current_valid ? (std::abs(val) < threshold) : (std::abs(val) < lowered_threshold);
  }

  explicit ParamsLearnerService(const VehicleModelParams& cp = {},
                                double steer_ratio = 15.0,
                                double stiffness_factor = 1.0,
                                double angle_offset_deg = 0.0)
      : cp_(cp),
        kf_(steer_ratio, stiffness_factor, angle_offset_deg) {
    kf_.set_global("mass", cp.mass);
    kf_.set_global("rotational_inertia", cp.rotational_inertia);
    kf_.set_global("center_to_front", cp.center_to_front);
    kf_.set_global("center_to_rear", cp.wheelbase - cp.center_to_front);
    kf_.set_global("stiffness_front", cp.tire_stiffness_front);
    kf_.set_global("stiffness_rear", cp.tire_stiffness_rear);
  }

  void handle_live_location(double t_s, const LiveLocationKalmanMsg& llk) {
    yaw_rate_ = llk.angular_velocity_calib[2];
    yaw_rate_std_ = llk.angular_velocity_calib_std[2];
    const double localizer_roll = llk.orientation_ned[0];
    const double localizer_roll_std = std::isnan(llk.orientation_ned_std[0])
                                          ? (1.0 * kDegToRad)
                                          : llk.orientation_ned_std[0];
    roll_valid_ = (localizer_roll_std < kRollStdMax) &&
                  (localizer_roll > kRollMin) && (localizer_roll < kRollMax) &&
                  llk.sensors_ok;
    const double roll_in = roll_valid_ ? localizer_roll : 0.0;
    const double roll_std = roll_valid_ ? (2.0 * localizer_roll_std) : (10.0 * kDegToRad);
    roll_ = std::clamp(roll_in, roll_ - kRollMaxDelta, roll_ + kRollMaxDelta);

    const bool yaw_rate_valid = llk.angular_velocity_calib_valid &&
                                (yaw_rate_std_ > 0.0 && yaw_rate_std_ < 10.0) &&
                                (std::abs(yaw_rate_) < 1.0);

    if (active_) {
      if (llk.posenet_ok) {
        if (yaw_rate_valid) {
          kf_.predict_and_observe(t_s, OBSERVATION_ROAD_FRAME_YAW_RATE, -yaw_rate_, yaw_rate_std_ * yaw_rate_std_);
        }
        kf_.predict_and_observe(t_s, OBSERVATION_ROAD_ROLL, roll_, roll_std * roll_std);
      }
      kf_.predict_and_observe(t_s, OBSERVATION_ANGLE_OFFSET_FAST, 0.0);

      const auto x = kf_.state();
      kf_.predict_and_observe(t_s, OBSERVATION_STIFFNESS, x(NativeCarKalman::kIdxStiffness));
      kf_.predict_and_observe(t_s, OBSERVATION_STEER_RATIO, x(NativeCarKalman::kIdxSteerRatio));
    } else {
      kf_.set_filter_time(t_s);
      kf_.reset_rewind();
    }
  }

  void handle_car_state(double t_s, const CarStateMsg& cs) {
    steering_angle_deg_ = cs.steering_angle_deg;
    speed_ = cs.v_ego;
    active_ = (speed_ > 1.0) && (std::abs(steering_angle_deg_) < 45.0);
    if (active_) {
      kf_.predict_and_observe(t_s, OBSERVATION_STEER_ANGLE, steering_angle_deg_ * kDegToRad);
      kf_.predict_and_observe(t_s, OBSERVATION_ROAD_FRAME_X_SPEED, speed_);
    } else {
      kf_.set_filter_time(t_s);
      kf_.reset_rewind();
    }
  }

  LiveParametersMsg get_msg() {
    const auto x = kf_.state();
    const auto P = kf_.covs();
    const double angle_offset_avg = x(NativeCarKalman::kIdxAngleOffset) * kRadToDeg;
    const double angle_offset_total =
        (x(NativeCarKalman::kIdxAngleOffset) + x(NativeCarKalman::kIdxAngleOffsetFast)) * kRadToDeg;
    const double stiffness = std::clamp(x(NativeCarKalman::kIdxStiffness), 0.5, 2.0);
    const double steer_ratio = std::clamp(x(NativeCarKalman::kIdxSteerRatio),
                                          cp_.steer_ratio * 0.5, cp_.steer_ratio * 2.0);

    offset_valid_ = check_valid_with_hysteresis(offset_valid_, angle_offset_total, kOffsetMax, kOffsetLoweredMax);
    roll_hyst_valid_ = check_valid_with_hysteresis(roll_hyst_valid_, roll_, kRollMax, kRollLoweredMax);

    LiveParametersMsg msg{};
    msg.angle_offset_average_deg = angle_offset_avg;
    msg.angle_offset_deg = angle_offset_total;
    msg.angle_offset_average_std = std::sqrt(std::max(0.0, P(NativeCarKalman::kIdxAngleOffset, NativeCarKalman::kIdxAngleOffset))) * kRadToDeg;
    msg.angle_offset_fast_std = std::sqrt(std::max(0.0, P(NativeCarKalman::kIdxAngleOffsetFast, NativeCarKalman::kIdxAngleOffsetFast))) * kRadToDeg;
    msg.stiffness_factor = stiffness;
    msg.stiffness_factor_std = std::sqrt(std::max(0.0, P(NativeCarKalman::kIdxStiffness, NativeCarKalman::kIdxStiffness)));
    msg.steer_ratio = steer_ratio;
    msg.steer_ratio_std = std::sqrt(std::max(0.0, P(NativeCarKalman::kIdxSteerRatio, NativeCarKalman::kIdxSteerRatio)));
    msg.roll = roll_;
    msg.sensor_valid = true;
    msg.posenet_valid = true;
    msg.valid = offset_valid_ && roll_hyst_valid_ && std::isfinite(steer_ratio) && std::isfinite(stiffness);
    return msg;
  }

  Eigen::VectorXd state() const { return kf_.state(); }

 private:
  VehicleModelParams cp_;
  NativeCarKalman kf_;
  bool active_ = false;
  bool roll_valid_ = false;
  bool offset_valid_ = true;
  bool roll_hyst_valid_ = true;
  double speed_ = 0.0;
  double yaw_rate_ = 0.0;
  double yaw_rate_std_ = 0.0;
  double roll_ = 0.0;
  double steering_angle_deg_ = 0.0;
};

}  // namespace lp
