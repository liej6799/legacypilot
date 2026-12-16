#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <unordered_map>
#include <vector>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>

#include "../../../../common/transformations/coordinates.hpp"
#include "../../../../common/transformations/orientation.hpp"
#include "../../../../rednose_repo/rednose/helpers/ekf_sym.h"
#include "../generated/rednose/live_kf_constants.h"
#include "service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/locationd/locationd.{h,cc} + live_kf.{h,cc}
// Runs the literal stock Rednose 22-state ESKF (LiveKalman) on Android NDK + Eigen3!
// ---------------------------------------------------------------------------
class NativeLiveKalman {
 public:
  using MatrixXdr = EKFS::MatrixXdr;

  NativeLiveKalman() {
    dim_state_ = static_cast<int>(live_initial_x.rows());
    dim_state_err_ = static_cast<int>(live_initial_P_diag.rows());
    initial_x_ = live_initial_x;
    initial_P_ = live_initial_P_diag.asDiagonal();
    fake_gps_pos_cov_ = live_fake_gps_pos_cov_diag.asDiagonal();
    fake_gps_vel_cov_ = live_fake_gps_vel_cov_diag.asDiagonal();
    reset_orientation_P_ = live_reset_orientation_diag.asDiagonal();
    Q_ = live_Q_diag.asDiagonal();
    for (const auto& kv : live_obs_noise_diag) {
      obs_noise_[kv.first] = kv.second.asDiagonal();
    }
    filter_ = std::make_shared<EKFS::EKFSym>(
        "live", map_mat(Q_), map_vec(initial_x_), map_mat(initial_P_),
        dim_state_, dim_state_err_, 0, 0, 0, std::vector<int>{},
        std::vector<int>{3}, std::vector<std::string>{}, 0.8);
  }

  void init_state(Eigen::VectorXd& state, MatrixXdr& covs, double filter_time) {
    filter_->init_state(map_vec(state), map_mat(covs), filter_time);
  }

  Eigen::VectorXd get_x() const { return filter_->state(); }
  MatrixXdr get_P() const { return filter_->covs(); }
  double get_filter_time() const { return filter_->get_filter_time(); }
  void predict(double t) { filter_->predict(t); }

  std::optional<EKFS::Estimate> predict_and_observe(
      double t, int kind, std::vector<Eigen::VectorXd> meas, std::vector<MatrixXdr> R = {}) {
    if (R.empty()) {
      R.assign(meas.size(), obs_noise_[kind]);
    }
    std::vector<Eigen::Map<Eigen::VectorXd>> zv;
    std::vector<Eigen::Map<MatrixXdr>> rv;
    zv.reserve(meas.size());
    rv.reserve(R.size());
    for (auto& m : meas) zv.push_back(map_vec(m));
    for (auto& r : R) rv.push_back(map_mat(r));
    return filter_->predict_and_update_batch(t, kind, zv, rv);
  }

  MatrixXdr H(Eigen::VectorXd in) const {
    Eigen::Matrix<double, 3, 6, Eigen::RowMajor> res;
    filter_->get_extra_routine("H")(in.data(), res.data());
    return res;
  }

  const Eigen::VectorXd& get_initial_x() const noexcept { return initial_x_; }
  const MatrixXdr& get_initial_P() const noexcept { return initial_P_; }
  const MatrixXdr& get_fake_gps_pos_cov() const noexcept { return fake_gps_pos_cov_; }
  const MatrixXdr& get_fake_gps_vel_cov() const noexcept { return fake_gps_vel_cov_; }
  const MatrixXdr& get_reset_orientation_P() const noexcept { return reset_orientation_P_; }

 private:
  static Eigen::Map<Eigen::VectorXd> map_vec(Eigen::VectorXd& v) {
    return Eigen::Map<Eigen::VectorXd>(v.data(), v.rows(), v.cols());
  }
  static Eigen::Map<MatrixXdr> map_mat(MatrixXdr& m) {
    return Eigen::Map<MatrixXdr>(m.data(), m.rows(), m.cols());
  }

  std::shared_ptr<EKFS::EKFSym> filter_;
  int dim_state_ = 22;
  int dim_state_err_ = 21;
  Eigen::VectorXd initial_x_;
  MatrixXdr initial_P_;
  MatrixXdr fake_gps_pos_cov_;
  MatrixXdr fake_gps_vel_cov_;
  MatrixXdr reset_orientation_P_;
  MatrixXdr Q_;
  std::unordered_map<int, MatrixXdr> obs_noise_;
};

class LocalizerService {
 public:
  using MatrixXdr = EKFS::MatrixXdr;

  // Exact stock locationd.h & locationd.cc constants
  static constexpr int kVisionDecimation = 2;
  static constexpr int kSensorDecimation = 10;
  static constexpr int kPosenetStdHistHalf = 20;
  static constexpr double kAccelSanityCheck = 100.0;
  static constexpr double kRotationSanityCheck = 10.0;
  static constexpr double kTransSanityCheck = 200.0;
  static constexpr double kCalibRpySanityCheck = 0.5;
  static constexpr double kAltitudeSanityCheck = 10000.0;
  static constexpr double kMinStdSanityCheck = 1e-5;
  static constexpr double kValidTimeSinceReset = 1.0;
  static constexpr double kValidPosStd = 50.0;
  static constexpr double kMaxResetTracker = 5.0;
  static constexpr double kSaneGpsUncertainty = 1500.0;
  static constexpr double kInputInvalidThreshold = 5.0;
  static constexpr double kDecay = 0.99995;
  static constexpr double kMaxFilterRewindTime = 0.8;

  LocalizerService() {
    kf_ = std::make_unique<NativeLiveKalman>();
    reset_kalman(NAN);
    calib_ = Eigen::Vector3d(0.0, 0.0, 0.0);
    device_from_calib_ = MatrixXdr::Identity(3, 3);
    calib_from_device_ = MatrixXdr::Identity(3, 3);
    for (int i = 0; i < kPosenetStdHistHalf * 2; ++i) posenet_stds_.push_back(10.0);
    Eigen::VectorXd ecef_pos = kf_->get_x().segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START);
    converter_ = std::make_unique<LocalCoord>(ECEF{ecef_pos[0], ecef_pos[1], ecef_pos[2]});
  }

  void reset_kalman(double current_time = NAN) {
    Eigen::VectorXd init_x = kf_->get_initial_x();
    MatrixXdr init_P = kf_->get_initial_P();
    reset_kalman(current_time, init_x, init_P);
  }

  void reset_kalman(double current_time, Eigen::VectorXd init_x, MatrixXdr init_P) {
    kf_->init_state(init_x, init_P, current_time);
    last_reset_time_ = current_time;
    reset_tracker_ += 1.0;
  }

  void finite_check(double current_time = NAN) {
    const bool all_finite = kf_->get_x().array().isFinite().all() && kf_->get_P().array().isFinite().all();
    if (!all_finite) reset_kalman(current_time);
  }

  void time_check(double current_time = NAN) {
    if (std::isnan(last_reset_time_)) last_reset_time_ = current_time;
    if (std::isnan(first_valid_log_time_)) first_valid_log_time_ = current_time;
    const double ft = kf_->get_filter_time();
    if (!std::isnan(ft) && (current_time - ft > 10.0)) {
      reset_kalman(current_time);
    }
  }

  bool is_timestamp_valid(double current_time) const noexcept {
    const double ft = kf_->get_filter_time();
    return std::isnan(ft) || ((ft - current_time) < kMaxFilterRewindTime);
  }

  bool are_inputs_ok() const noexcept {
    for (const auto& [k, v] : observation_values_invalid_) {
      if (v > kInputInvalidThreshold) return false;
    }
    return !observation_timings_invalid_;
  }

  void handle_imu(double current_time_s, const ImuSensorMsg& imu) {
    if (!imu.valid) return;
    time_check(current_time_s);
    if (!is_timestamp_valid(current_time_s)) {
      observation_timings_invalid_ = true;
      return;
    }
    const auto& g = imu.has_gyro_uncal ? imu.gyro_uncal_rad_s : imu.gyro_rad_s;
    Eigen::Vector3d gyro_meas(-g[2], -g[1], -g[0]);
    if (gyro_meas.norm() < kRotationSanityCheck) {
      kf_->predict_and_observe(current_time_s, OBSERVATION_PHONE_GYRO, {gyro_meas});
      observation_values_invalid_["gyroscope"] *= kDecay;
    } else {
      observation_values_invalid_["gyroscope"] += 1.0;
    }

    Eigen::Vector3d accel_meas(-imu.accel_m_s2[2], -imu.accel_m_s2[1], -imu.accel_m_s2[0]);
    if (accel_meas.norm() < kAccelSanityCheck) {
      kf_->predict_and_observe(current_time_s, OBSERVATION_PHONE_ACCEL, {accel_meas});
      observation_values_invalid_["accelerometer"] *= kDecay;
    } else {
      observation_values_invalid_["accelerometer"] += 1.0;
    }
    finite_check(current_time_s);
  }

  void handle_car_state(double current_time_s, const CarStateMsg& cs) {
    time_check(current_time_s);
    car_speed_ = std::abs(cs.v_ego);
    standstill_ = cs.standstill;
    if (standstill_) {
      kf_->predict_and_observe(current_time_s, OBSERVATION_NO_ROT, {Eigen::Vector3d::Zero()});
      kf_->predict_and_observe(current_time_s, OBSERVATION_NO_ACCEL, {Eigen::Vector3d::Zero()});
    }
    finite_check(current_time_s);
  }

  void handle_cam_odo(double current_time_s, const CameraOdometryMsg& odom) {
    if (!odom.valid) return;
    time_check(current_time_s);
    if (!is_timestamp_valid(current_time_s)) {
      observation_timings_invalid_ = true;
      return;
    }
    Eigen::Vector3d rot_v(odom.rot[0], odom.rot[1], odom.rot[2]);
    Eigen::Vector3d trans_v(odom.trans[0], odom.trans[1], odom.trans[2]);
    Eigen::VectorXd rot_device = device_from_calib_ * rot_v;
    Eigen::VectorXd trans_device = device_from_calib_ * trans_v;
    if (rot_device.norm() > kRotationSanityCheck || trans_device.norm() > kTransSanityCheck) {
      observation_values_invalid_["cameraOdometry"] += 1.0;
      return;
    }
    Eigen::Vector3d rot_std(odom.rot_std[0], odom.rot_std[1], odom.rot_std[2]);
    Eigen::Vector3d trans_std(odom.trans_std[0], odom.trans_std[1], odom.trans_std[2]);
    if (rot_std.minCoeff() <= kMinStdSanityCheck || trans_std.minCoeff() <= kMinStdSanityCheck ||
        rot_std.norm() > 10.0 * kRotationSanityCheck || trans_std.norm() > 10.0 * kTransSanityCheck) {
      observation_values_invalid_["cameraOdometry"] += 1.0;
      return;
    }
    posenet_stds_.pop_front();
    posenet_stds_.push_back(trans_std[0]);
    trans_std *= 10.0;
    rot_std *= 10.0;
    MatrixXdr rot_cov = rotate_std(device_from_calib_, rot_std).array().square().matrix().asDiagonal();
    MatrixXdr trans_cov = rotate_std(device_from_calib_, trans_std).array().square().matrix().asDiagonal();
    kf_->predict_and_observe(current_time_s, OBSERVATION_CAMERA_ODO_ROTATION, {rot_device}, {rot_cov});
    kf_->predict_and_observe(current_time_s, OBSERVATION_CAMERA_ODO_TRANSLATION, {trans_device}, {trans_cov});
    observation_values_invalid_["cameraOdometry"] *= kDecay;
    finite_check(current_time_s);
  }

  void handle_live_calib(double current_time_s, const LiveCalibrationMsg& cal) {
    if (!cal.valid) return;
    if (!is_timestamp_valid(current_time_s)) {
      observation_timings_invalid_ = true;
      return;
    }
    Eigen::Vector3d rpy(cal.snap.smooth_rpy[0], cal.snap.smooth_rpy[1], cal.snap.smooth_rpy[2]);
    if (rpy.minCoeff() < -kCalibRpySanityCheck || rpy.maxCoeff() > kCalibRpySanityCheck) {
      observation_values_invalid_["liveCalibration"] += 1.0;
      return;
    }
    calib_ = rpy;
    device_from_calib_ = ::euler2rot(calib_);
    calib_from_device_ = device_from_calib_.transpose();
    calibrated_ = (cal.snap.status == LiveCalibrator::Status::Calibrated);
    observation_values_invalid_["liveCalibration"] *= kDecay;
  }

  void input_fake_gps_observations(double current_time_s) {
    kf_->predict(current_time_s);
    Eigen::VectorXd cur_x = kf_->get_x();
    Eigen::VectorXd ecef_pos = cur_x.segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START);
    Eigen::VectorXd ecef_vel = cur_x.segment<STATE_ECEF_VELOCITY_LEN>(STATE_ECEF_VELOCITY_START);
    kf_->predict_and_observe(current_time_s, OBSERVATION_ECEF_POS, {ecef_pos}, {kf_->get_fake_gps_pos_cov()});
    kf_->predict_and_observe(current_time_s, OBSERVATION_ECEF_VEL, {ecef_vel}, {kf_->get_fake_gps_vel_cov()});
    finite_check(current_time_s);
  }

  LiveLocationKalmanMsg build_live_location(double current_time_s) {
    if (!gps_mode_) {
      input_fake_gps_observations(current_time_s);
    }
    const Eigen::VectorXd x = kf_->get_x();
    const MatrixXdr P = kf_->get_P();
    const Eigen::VectorXd sd = P.diagonal().array().sqrt();

    const Eigen::VectorXd fix_ecef = x.segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START);
    const ECEF fix_ecef_s{fix_ecef(0), fix_ecef(1), fix_ecef(2)};
    const Eigen::VectorXd fix_ecef_std = sd.segment<STATE_ECEF_POS_ERR_LEN>(STATE_ECEF_POS_ERR_START);
    const Eigen::VectorXd vel_ecef = x.segment<STATE_ECEF_VELOCITY_LEN>(STATE_ECEF_VELOCITY_START);
    const Geodetic geo = ecef2geodetic(fix_ecef_s);

    const Eigen::VectorXd qv = x.segment<STATE_ECEF_ORIENTATION_LEN>(STATE_ECEF_ORIENTATION_START);
    const Eigen::VectorXd orient_ecef = ::quat2euler(Eigen::Quaterniond(qv(0), qv(1), qv(2), qv(3)));
    const MatrixXdr orient_ecef_cov =
        P.block<STATE_ECEF_ORIENTATION_ERR_LEN, STATE_ECEF_ORIENTATION_ERR_LEN>(
            STATE_ECEF_ORIENTATION_ERR_START, STATE_ECEF_ORIENTATION_ERR_START);
    const MatrixXdr device_from_ecef = ::euler2rot(orient_ecef).transpose();
    const Eigen::VectorXd calib_orient_ecef = ::rot2euler((calib_from_device_ * device_from_ecef).transpose());

    const Eigen::VectorXd acc_dev = x.segment<STATE_ACCELERATION_LEN>(STATE_ACCELERATION_START);
    const Eigen::VectorXd acc_calib = calib_from_device_ * acc_dev;
    const Eigen::VectorXd ang_vel_dev = x.segment<STATE_ANGULAR_VELOCITY_LEN>(STATE_ANGULAR_VELOCITY_START);
    const Eigen::VectorXd ang_vel_calib = calib_from_device_ * ang_vel_dev;
    const MatrixXdr ang_cov =
        P.block<STATE_ANGULAR_VELOCITY_ERR_LEN, STATE_ANGULAR_VELOCITY_ERR_LEN>(
            STATE_ANGULAR_VELOCITY_ERR_START, STATE_ANGULAR_VELOCITY_ERR_START);
    const Eigen::VectorXd ang_vel_calib_std = rotate_cov(calib_from_device_, ang_cov).diagonal().array().sqrt();

    const Eigen::VectorXd vel_dev = device_from_ecef * vel_ecef;
    const Eigen::VectorXd vel_calib = calib_from_device_ * vel_dev;
    const Eigen::VectorXd orient_ned = ned_euler_from_ecef(fix_ecef_s, orient_ecef);
    const Eigen::VectorXd orient_ned_std =
        rotate_cov(converter_->ecef2ned_matrix, orient_ecef_cov).diagonal().array().sqrt();
    const Eigen::VectorXd calib_orient_ned = ned_euler_from_ecef(fix_ecef_s, calib_orient_ecef);

    double old_mean = 0.0, new_mean = 0.0;
    int idx = 0;
    for (double v : posenet_stds_) {
      if (idx++ < kPosenetStdHistHalf) old_mean += v;
      else new_mean += v;
    }
    old_mean /= kPosenetStdHistHalf;
    new_mean /= kPosenetStdHistHalf;
    const bool std_spike = (old_mean > 0.0) && (new_mean / old_mean > 4.0 && new_mean > 7.0);

    LiveLocationKalmanMsg msg{};
    msg.position_geodetic = {{geo.lat, geo.lon, geo.alt}};
    msg.position_ecef = {{fix_ecef(0), fix_ecef(1), fix_ecef(2)}};
    msg.position_ecef_std = {{fix_ecef_std(0), fix_ecef_std(1), fix_ecef_std(2)}};
    msg.velocity_ecef = {{vel_ecef(0), vel_ecef(1), vel_ecef(2)}};
    msg.velocity_device = {{vel_dev(0), vel_dev(1), vel_dev(2)}};
    msg.velocity_calib = {{vel_calib(0), vel_calib(1), vel_calib(2)}};
    msg.acceleration_device = {{acc_dev(0), acc_dev(1), acc_dev(2)}};
    msg.acceleration_calib = {{acc_calib(0), acc_calib(1), acc_calib(2)}};
    msg.orientation_ecef = {{orient_ecef(0), orient_ecef(1), orient_ecef(2)}};
    msg.orientation_ned = {{orient_ned(0), orient_ned(1), orient_ned(2)}};
    msg.orientation_ned_std = {{orient_ned_std(0), orient_ned_std(1), orient_ned_std(2)}};
    msg.calibrated_orientation_ned = {{calib_orient_ned(0), calib_orient_ned(1), calib_orient_ned(2)}};
    msg.angular_velocity_device = {{ang_vel_dev(0), ang_vel_dev(1), ang_vel_dev(2)}};
    msg.angular_velocity_calib = {{ang_vel_calib(0), ang_vel_calib(1), ang_vel_calib(2)}};
    msg.angular_velocity_calib_std = {{ang_vel_calib_std(0), ang_vel_calib_std(1), ang_vel_calib_std(2)}};
    msg.angular_velocity_calib_valid = calibrated_;
    msg.posenet_ok = !(std_spike && car_speed_ > 5.0);
    msg.device_stable = !device_fell_;
    msg.excessive_resets = (reset_tracker_ > kMaxResetTracker);
    msg.inputs_ok = are_inputs_ok();
    msg.sensors_ok = msg.inputs_ok;
    msg.gps_ok = is_gps_ok();
    msg.time_since_reset = kf_->get_filter_time() - last_reset_time_;
    update_reset_tracker();

    if (fix_ecef_std.norm() < kValidPosStd && calibrated_ && msg.time_since_reset > kValidTimeSinceReset) {
      msg.status = LiveLocationKalmanMsg::Status::Valid;
    } else if (fix_ecef_std.norm() < kValidPosStd && msg.time_since_reset > kValidTimeSinceReset) {
      msg.status = LiveLocationKalmanMsg::Status::Uncalibrated;
    } else {
      msg.status = LiveLocationKalmanMsg::Status::Uninitialized;
    }
    msg.valid = msg.inputs_ok;
    return msg;
  }

  // Exact stock selfdrive/locationd/locationd.cc:349-405 handle_gps()
  static constexpr double kGpsTimeout = 10.0;

  void determine_gps_mode(double current_time) noexcept {
    if (!std::isnan(last_gps_msg_) && (current_time - last_gps_msg_) > kGpsTimeout) {
      gps_mode_ = false;
    }
  }

  bool is_gps_ok() const noexcept { return gps_mode_; }

  // Exact stock selfdrive/locationd/locationd.cc:585-592 update_reset_tracker()
  void update_reset_tracker() noexcept {
    if (is_gps_ok()) {
      reset_tracker_ *= kDecay;
    } else {
      reset_tracker_ = 0.0;
    }
  }

  void handle_gps(double current_time, const GpsLocationMsg& log, double sensor_time_offset = 0.0) {
    const bool gps_invalid_flag = (log.flags % 2U == 0U);
    const bool gps_unreasonable =
        Eigen::Vector2d(log.accuracy, log.vertical_accuracy).norm() >= kSaneGpsUncertainty;
    const bool gps_accuracy_insane =
        (log.vertical_accuracy <= 0.0) || (log.speed_accuracy <= 0.0) || (log.bearing_accuracy_deg <= 0.0);
    const bool gps_lat_lng_alt_insane =
        (std::abs(log.latitude) > 90.0) || (std::abs(log.longitude) > 180.0) ||
        (std::abs(log.altitude) > kAltitudeSanityCheck);
    const Eigen::Vector3d v_ned(log.v_ned[0], log.v_ned[1], log.v_ned[2]);
    const bool gps_vel_insane = v_ned.norm() > kTransSanityCheck;

    if (gps_invalid_flag || gps_unreasonable || gps_accuracy_insane ||
        gps_lat_lng_alt_insane || gps_vel_insane) {
      determine_gps_mode(current_time);
      return;
    }

    const double sensor_time = current_time - sensor_time_offset;
    gps_mode_ = true;
    const Geodetic geodetic{log.latitude, log.longitude, log.altitude};
    converter_ = std::make_unique<LocalCoord>(geodetic);

    const Eigen::VectorXd ecef_pos = converter_->ned2ecef({0.0, 0.0, 0.0}).to_vector();
    const Eigen::VectorXd ecef_vel =
        converter_->ned2ecef({v_ned(0), v_ned(1), v_ned(2)}).to_vector() - ecef_pos;
    const double ecef_pos_std =
        std::sqrt(std::pow(log.accuracy, 2) + std::pow(log.vertical_accuracy, 2));
    const MatrixXdr ecef_pos_R =
        Eigen::Vector3d::Constant(std::pow(ecef_pos_std, 2)).asDiagonal();
    const MatrixXdr ecef_vel_R =
        Eigen::Vector3d::Constant(std::pow(log.speed_accuracy, 2)).asDiagonal();

    unix_timestamp_millis_ = log.unix_timestamp_millis;
    const Eigen::VectorXd x = kf_->get_x();
    const double gps_est_error =
        (x.segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START) - ecef_pos).norm();

    const Eigen::VectorXd qv = x.segment<STATE_ECEF_ORIENTATION_LEN>(STATE_ECEF_ORIENTATION_START);
    const Eigen::VectorXd orientation_ecef = ::quat2euler(Eigen::Quaterniond(qv(0), qv(1), qv(2), qv(3)));
    const Eigen::VectorXd orientation_ned =
        ned_euler_from_ecef({ecef_pos(0), ecef_pos(1), ecef_pos(2)}, orientation_ecef);
    const Eigen::Vector3d orientation_ned_gps(0.0, 0.0, log.bearing_deg * (std::numbers::pi / 180.0));
    Eigen::Vector3d orientation_error = (orientation_ned - orientation_ned_gps).array() - std::numbers::pi;
    for (int i = 0; i < 3; ++i) {
      orientation_error(i) = std::fmod(orientation_error(i), 2.0 * std::numbers::pi);
      if (orientation_error(i) < 0.0) orientation_error(i) += 2.0 * std::numbers::pi;
      orientation_error(i) -= std::numbers::pi;
    }

    const Eigen::Quaterniond init_q =
        ::euler2quat(ecef_euler_from_ned({ecef_pos(0), ecef_pos(1), ecef_pos(2)}, orientation_ned_gps));
    Eigen::VectorXd initial_pose_ecef_quat(4);
    initial_pose_ecef_quat << init_q.w(), init_q.x(), init_q.y(), init_q.z();

    if (ecef_vel.norm() > 5.0 && orientation_error.norm() > 1.0) {
      reset_kalman_from_gps(sensor_time, initial_pose_ecef_quat, ecef_pos, ecef_vel, ecef_pos_R, ecef_vel_R);
      kf_->predict_and_observe(sensor_time, OBSERVATION_ECEF_ORIENTATION_FROM_GPS, {initial_pose_ecef_quat});
    } else if (gps_est_error > 100.0) {
      reset_kalman_from_gps(sensor_time, initial_pose_ecef_quat, ecef_pos, ecef_vel, ecef_pos_R, ecef_vel_R);
    }

    last_gps_msg_ = sensor_time;
    kf_->predict_and_observe(sensor_time, OBSERVATION_ECEF_POS, {ecef_pos}, {ecef_pos_R});
    kf_->predict_and_observe(sensor_time, OBSERVATION_ECEF_VEL, {ecef_vel}, {ecef_vel_R});
  }

  // Exact stock selfdrive/locationd/locationd.cc:407-470 handle_gnss() (laikad GnssMeasurements)
  void handle_gnss(double current_time, const GnssMeasurementsMsg& log, double gps_time_offset = 0.0) {
    if (!log.pos_valid || !log.vel_valid) {
      determine_gps_mode(current_time);
      return;
    }
    const double sensor_time = static_cast<double>(log.meas_time_ns) * 1e-9 - gps_time_offset;
    const Eigen::Vector3d ecef_pos(log.pos_ecef[0], log.pos_ecef[1], log.pos_ecef[2]);
    const Eigen::Vector3d ecef_vel(log.vel_ecef[0], log.vel_ecef[1], log.vel_ecef[2]);
    if (!ecef_pos.allFinite() || !ecef_vel.allFinite() ||
        log.pos_ecef_std[0] <= 0.0 || log.pos_ecef_std[0] >= kSaneGpsUncertainty ||
        log.vel_ecef_std[0] <= 0.0 || ecef_vel.norm() > kTransSanityCheck) {
      determine_gps_mode(current_time);
      return;
    }

    gps_mode_ = true;
    const ECEF fix_e{ecef_pos(0), ecef_pos(1), ecef_pos(2)};
    converter_ = std::make_unique<LocalCoord>(ecef2geodetic(fix_e));

    const MatrixXdr ecef_pos_R = Eigen::Vector3d::Constant(std::pow(log.pos_ecef_std[0], 2)).asDiagonal();
    const MatrixXdr ecef_vel_R = Eigen::Vector3d::Constant(std::pow(log.vel_ecef_std[0], 2)).asDiagonal();

    const Eigen::VectorXd x = kf_->get_x();
    const double gps_est_error =
        (x.segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START) - ecef_pos).norm();
    if (gps_est_error > 100.0) {
      const Eigen::VectorXd init_q = x.segment<STATE_ECEF_ORIENTATION_LEN>(STATE_ECEF_ORIENTATION_START);
      reset_kalman_from_gps(sensor_time, init_q, ecef_pos, ecef_vel, ecef_pos_R, ecef_vel_R);
    }
    last_gps_msg_ = sensor_time;
    kf_->predict_and_observe(sensor_time, OBSERVATION_ECEF_POS, {ecef_pos}, {ecef_pos_R});
    kf_->predict_and_observe(sensor_time, OBSERVATION_ECEF_VEL, {ecef_vel}, {ecef_vel_R});
  }

  // Exact stock locationd.cc helpers: observation_timings_invalid_reset, critical_services_valid, configure_gnss_source
  void observation_timings_invalid_reset() noexcept { observation_timings_invalid_ = false; }

  bool critical_services_valid(bool imu_valid, bool cam_odo_valid) const noexcept {
    return imu_valid && cam_odo_valid && are_inputs_ok();
  }

  void configure_gnss_source(bool use_gnss_measurements) noexcept {
    use_gnss_measurements_ = use_gnss_measurements;
  }

  Eigen::VectorXd state() const { return kf_->get_x(); }

 private:
  void reset_kalman_from_gps(double current_time,
                             const Eigen::VectorXd& init_orient,
                             const Eigen::VectorXd& init_pos,
                             const Eigen::VectorXd& init_vel,
                             const MatrixXdr& init_pos_R,
                             const MatrixXdr& init_vel_R) {
    Eigen::VectorXd cur_x = kf_->get_x();
    MatrixXdr cur_P = kf_->get_P();
    MatrixXdr init_P = kf_->get_initial_P();
    cur_x.segment<STATE_ECEF_ORIENTATION_LEN>(STATE_ECEF_ORIENTATION_START) = init_orient;
    cur_x.segment<STATE_ECEF_VELOCITY_LEN>(STATE_ECEF_VELOCITY_START) = init_vel;
    cur_x.segment<STATE_ECEF_POS_LEN>(STATE_ECEF_POS_START) = init_pos;
    init_P.block<STATE_ECEF_POS_ERR_LEN, STATE_ECEF_POS_ERR_LEN>(
        STATE_ECEF_POS_ERR_START, STATE_ECEF_POS_ERR_START).diagonal() = init_pos_R.diagonal();
    init_P.block<STATE_ECEF_VELOCITY_ERR_LEN, STATE_ECEF_VELOCITY_ERR_LEN>(
        STATE_ECEF_VELOCITY_ERR_START, STATE_ECEF_VELOCITY_ERR_START).diagonal() = init_vel_R.diagonal();
    const int rem = static_cast<int>(init_P.rows()) -
                    (STATE_ECEF_POS_ERR_LEN + STATE_ECEF_ORIENTATION_ERR_LEN + STATE_ECEF_VELOCITY_ERR_LEN);
    if (rem > 0) {
      init_P.block(STATE_ANGULAR_VELOCITY_ERR_START, STATE_ANGULAR_VELOCITY_ERR_START, rem, rem).diagonal() =
          cur_P.block(STATE_ANGULAR_VELOCITY_ERR_START, STATE_ANGULAR_VELOCITY_ERR_START, rem, rem).diagonal();
    }
    kf_->init_state(cur_x, init_P, current_time);
    last_reset_time_ = current_time;
    reset_tracker_ += 1.0;
  }

  static MatrixXdr rotate_cov(const MatrixXdr& R, const MatrixXdr& cov) {
    return (R * cov) * R.transpose();
  }
  static Eigen::VectorXd rotate_std(const MatrixXdr& R, const Eigen::VectorXd& sd) {
    return rotate_cov(R, sd.array().square().matrix().asDiagonal()).diagonal().array().sqrt();
  }

  std::unique_ptr<NativeLiveKalman> kf_;
  std::unique_ptr<LocalCoord> converter_;
  Eigen::Vector3d calib_{0.0, 0.0, 0.0};
  MatrixXdr device_from_calib_;
  MatrixXdr calib_from_device_;
  std::deque<double> posenet_stds_;
  std::map<std::string, double> observation_values_invalid_;
  bool calibrated_ = false;
  bool gps_mode_ = false;
  bool standstill_ = true;
  bool device_fell_ = false;
  bool observation_timings_invalid_ = false;
  bool use_gnss_measurements_ = false;
  double car_speed_ = 0.0;
  double last_reset_time_ = NAN;
  double first_valid_log_time_ = NAN;
  double last_gps_msg_ = NAN;
  int64_t unix_timestamp_millis_ = 0;
  double reset_tracker_ = 0.0;
};

}  // namespace lp
