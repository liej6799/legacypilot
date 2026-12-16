#!/usr/bin/env python3
"""
Ubuntu PC verification of real Rednose C++/Eigen EKFs:
  1) LocalizerService (locationd.cc + 22-state ESKF LiveKalman)
  2) ParamsLearnerService (paramsd.py + 9-state EKF CarKalman)
"""

import subprocess
from pathlib import Path

ROOT = Path("/root/legacypilot")
GEN_RN = ROOT / "android_native" / "cpp" / "generated" / "rednose"

CPP_TEST = r'''
#include <cmath>
#include <cstdio>

#include "/root/legacypilot/android_native/cpp/core/location_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/params_service.hpp"

int main() {
  // === 1) Verify LocalizerService (22-state Rednose LiveKalman ESKF) ===
  lp::LocalizerService loc;
  lp::LiveCalibrationMsg cal{};
  cal.valid = true;
  cal.snap.status = lp::LiveCalibrator::Status::Calibrated;
  cal.snap.smooth_rpy = {{0.0, 0.02, -0.01}};
  loc.handle_live_calib(1.0, cal);

  lp::ImuSensorMsg imu{};
  imu.valid = true;
  imu.gyro_rad_s = {{0.0, 0.0, 0.05}};       // 0.05 rad/s turn rate
  imu.accel_m_s2 = {{0.0, 0.0, 9.81}};       // Gravity along device Z

  lp::CameraOdometryMsg odom{};
  odom.valid = true;
  odom.trans = {{15.0, 0.0, 0.0}};
  odom.rot = {{0.0, 0.0, -0.05}};
  odom.trans_std = {{0.2, 0.2, 0.2}};
  odom.rot_std = {{0.01, 0.01, 0.01}};

  lp::CarStateMsg cs{};
  cs.v_ego = 15.0;
  cs.standstill = false;

  lp::LiveLocationKalmanMsg llk{};
  for (int i = 0; i < 60; ++i) {
    const double t = 1.0 + i * 0.05;
    loc.handle_imu(t, imu);
    loc.handle_car_state(t, cs);
    loc.handle_cam_odo(t, odom);
    llk = loc.build_live_location(t);
  }
  std::printf("LOCATIOND status=%d inputs_ok=%d posenet_ok=%d ang_vel_calib=[%.4f,%.4f,%.4f] orient_ned=[%.4f,%.4f,%.4f]\n",
              static_cast<int>(llk.status), llk.inputs_ok ? 1 : 0, llk.posenet_ok ? 1 : 0,
              llk.angular_velocity_calib[0], llk.angular_velocity_calib[1], llk.angular_velocity_calib[2],
              llk.orientation_ned[0], llk.orientation_ned[1], llk.orientation_ned[2]);
  if (!llk.valid || !llk.inputs_ok || !llk.posenet_ok) return 1;
  if (!std::isfinite(llk.angular_velocity_calib[2]) || !std::isfinite(llk.orientation_ned[0])) return 2;
  if (llk.status != lp::LiveLocationKalmanMsg::Status::Valid) return 3;

  // Inject posenet std spike (exact stock spike rule: new_mean/old_mean > 4 && new_mean > 7)
  odom.trans_std = {{50.0, 0.2, 0.2}};
  for (int i = 0; i < 20; ++i) {
    const double t = 4.0 + i * 0.05;
    loc.handle_cam_odo(t, odom);
    llk = loc.build_live_location(t);
  }
  if (llk.posenet_ok) return 4;  // Must detect posenet std spike!

  // Verify handle_gps() + update_reset_tracker() (exact stock locationd.cc:349-405 & 585-592)
  lp::GpsLocationMsg gps{};
  gps.latitude = 37.7749;
  gps.longitude = -122.4194;
  gps.altitude = 15.0;
  gps.v_ned = {{10.0, 0.0, 0.0}};
  gps.bearing_deg = 0.0;
  gps.accuracy = 2.0;
  gps.vertical_accuracy = 3.0;
  gps.speed_accuracy = 0.2;
  gps.bearing_accuracy_deg = 2.0;
  gps.flags = 1;
  gps.unix_timestamp_millis = 1700000000000LL;
  gps.valid = true;
  loc.handle_gps(5.5, gps);
  llk = loc.build_live_location(5.5);
  if (!llk.gps_ok || !std::isfinite(llk.position_geodetic[0])) return 9;
  std::printf("LOCATIOND_GPS gps_ok=%d geodetic=[%.4f,%.4f,%.1f]\n",
              llk.gps_ok ? 1 : 0, llk.position_geodetic[0], llk.position_geodetic[1], llk.position_geodetic[2]);

  // Verify handle_gnss() + observation_timings_invalid_reset() + critical_services_valid() + configure_gnss_source()
  loc.configure_gnss_source(true);
  loc.observation_timings_invalid_reset();
  if (!loc.critical_services_valid(true, true)) return 10;
  lp::GnssMeasurementsMsg gnss{};
  gnss.meas_time_ns = 6000000000LL;  // 6.0 s
  gnss.pos_ecef = {llk.position_ecef[0], llk.position_ecef[1], llk.position_ecef[2]};
  gnss.pos_ecef_std = {2.5, 2.5, 2.5};
  gnss.vel_ecef = {1.0, 0.0, 0.0};
  gnss.vel_ecef_std = {0.3, 0.3, 0.3};
  gnss.pos_valid = true;
  gnss.vel_valid = true;
  loc.handle_gnss(6.0, gnss);
  llk = loc.build_live_location(6.0);
  if (!llk.gps_ok || !std::isfinite(llk.position_ecef[0])) return 11;
  std::printf("LOCATIOND_GNSS gps_ok=%d ecef=[%.1f,%.1f,%.1f]\n",
              llk.gps_ok ? 1 : 0, llk.position_ecef[0], llk.position_ecef[1], llk.position_ecef[2]);

  // === 2) Verify ParamsLearnerService (9-state Rednose CarKalman EKF) ===
  lp::VehicleModelParams vmp{};
  vmp.mass = 1600.0;
  vmp.rotational_inertia = 2500.0;
  vmp.wheelbase = 2.7;
  vmp.center_to_front = 1.2;
  vmp.steer_ratio = 15.0;
  vmp.tire_stiffness_front = 120000.0;
  vmp.tire_stiffness_rear = 120000.0;

  lp::ParamsLearnerService paramsd(vmp, 15.0, 1.0, 0.0);

  // Simulate straight driving (yaw_rate = 0) with a +1.5 deg sensor steering angle offset
  lp::CarStateMsg pcs{};
  pcs.v_ego = 20.0;
  pcs.steering_angle_deg = 1.5;

  lp::LiveLocationKalmanMsg pllk{};
  pllk.posenet_ok = true;
  pllk.sensors_ok = true;
  pllk.angular_velocity_calib_valid = true;
  pllk.angular_velocity_calib = {{0.0, 0.0, 0.0}};
  pllk.angular_velocity_calib_std = {{0.01, 0.01, 0.005}};
  pllk.orientation_ned = {{0.0, 0.0, 0.0}};
  pllk.orientation_ned_std = {{0.005, 0.005, 0.005}};

  lp::LiveParametersMsg lp_msg{};
  for (int i = 0; i < 200; ++i) {
    const double t = 10.0 + i * 0.05;
    paramsd.handle_car_state(t, pcs);
    paramsd.handle_live_location(t, pllk);
    lp_msg = paramsd.get_msg();
  }
  std::printf("PARAMSD valid=%d angle_offset=%.4f deg (avg=%.4f) steer_ratio=%.3f stiffness=%.3f roll=%.4f\n",
              lp_msg.valid ? 1 : 0, lp_msg.angle_offset_deg, lp_msg.angle_offset_average_deg,
              lp_msg.steer_ratio, lp_msg.stiffness_factor, lp_msg.roll);
  if (!lp_msg.valid) return 5;
  if (std::abs(lp_msg.angle_offset_deg - 1.5) > 0.25) return 6;  // Must converge cleanly toward +1.5 deg offset!

  // Verify check_valid_with_hysteresis
  if (!lp::ParamsLearnerService::check_valid_with_hysteresis(true, 9.0, 10.0, 8.0)) return 7;
  if (lp::ParamsLearnerService::check_valid_with_hysteresis(false, 9.0, 10.0, 8.0)) return 8;

  std::printf("ALL REAL REDNOSE C++/EIGEN LOCATIOND (22-STATE) & PARAMSD (9-STATE) TESTS PASSED!\n");
  return 0;
}
'''

Path("/tmp/test_rednose_ekf.cpp").write_text(CPP_TEST)

srcs = [
    str(ROOT / "rednose_repo/rednose/helpers/ekf_sym.cc"),
    str(ROOT / "rednose_repo/rednose/helpers/common_ekf.cc"),
    str(ROOT / "common/transformations/coordinates.cc"),
    str(ROOT / "common/transformations/orientation.cc"),
    str(GEN_RN / "car.cpp"),
    str(GEN_RN / "live.cpp"),
    "/tmp/test_rednose_ekf.cpp",
]

subprocess.check_call([
    "clang++-19", "-std=c++23", "-O2",
    f"-I{ROOT}",
    f"-I{ROOT}/rednose_repo",
    f"-I{ROOT}/rednose_repo/rednose",
    f"-I{GEN_RN}",
    "-Wno-unused",
    *srcs,
    "-lm",
    "-o", "/tmp/test_rednose_ekf",
])

res = subprocess.run(["/tmp/test_rednose_ekf"], capture_output=True, text=True, check=True)
print(res.stdout.strip())
