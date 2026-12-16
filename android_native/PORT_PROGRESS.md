# LegacyPilot Native Android (NDK C++23) — Exact Audit vs. Stock Ubuntu OpenPilot

[![services](docs/badge-services.svg)](#service-by-service-audit) [![functions](docs/badge-functions.svg)](#function-level-port-checklist) [![parity](docs/badge-parity.svg)](#verified-benchmarks--parity-tests) [![device](docs/badge-perf.svg)](#verified-benchmarks--parity-tests)

![LegacyPilot Native Android Progress Map](docs/progress.svg)

<sub>* **Core Driving Functions**: **90/153 (58.8%)** bit-exact ported, **4** partial/simplified, **59** remaining to port across **15** stock openpilot driving services (**12/15** running on device, **4** at 100%). Vehicle-specific CAN interfaces (`selfdrive/car/*`, `pandad`, `boardd`) are intentionally left blank (`SafetyMode::NoOutput`) for now. Regenerate with `python3 android_native/tools/generate_progress_map.py`.</sub>

---

## Service-by-Service Audit

| Service | Stock Ubuntu Source | Native C++23 Port | Functions | Status | Remaining Functions to Port |
|---|---|---|---:|---|---|
| **`camerad`** | `selfdrive/camerad` | `android_native/cpp/android/camera_ndk.cpp` | `7/7` | 🟢 **100%** | None (100% bit-exact) |
| **`modeld`** | `selfdrive/hybrid_modeld/models/driving.cc` | `android_native/cpp/core/thneed_runner.cpp, cl_preprocess.cpp, model_output.hpp` | `8/12` | 🟡 **67%** | `parse_velocity_and_accel_33`, `parse_orientation_and_rate_33`, `parse_meta_desireState_8`, `parse_leadsV3_stds_and_lead1` |
| **`calibrationd`** | `selfdrive/locationd/calibrationd.py` | `android_native/cpp/core/live_calibration.hpp` | `11/11` | 🟢 **100%** | None (100% bit-exact) |
| **`sensord`** | `system/sensord` | `android_native/cpp/android/sensor_ndk.cpp` | `3/6` | 🟡 **50%** | `uncalibrated_gyro_bias_stream`, `magnetometer_stream`, `monotonic_sensor_ts_sync` |
| **`managerd`** | `selfdrive/manager/manager.py, process.py` | `android_native/cpp/core/process_manager.hpp` | `7/8` | 🟡 **88%** | `params_persistent_store` |
| **`ui`** | `selfdrive/ui/qt/*` | `android_native/cpp/android/stock_ui.cpp, gl_renderer.cpp, ui_canvas.cpp` | `10/11` | 🟡 **91%** | `StockUi_uiPlan_path_rendering` |
| **`thermald`** | `selfdrive/thermald/thermald.py, power_monitoring.py` | `android_native/cpp/core/thermal_service.hpp` | `5/11` | 🟡 **45%** | `PowerMonitoring::calculate`, `PowerMonitoring::_perform_integration`, `PowerMonitoring::get_power_used`, `PowerMonitoring::get_car_battery_capacity`, `PowerMonitoring::should_shutdown`, `set_offroad_alert_if_changed` |
| **`radard`** | `selfdrive/controls/radard.py` | `android_native/cpp/core/radar_service.hpp` | `13/13` | 🟢 **100%** | None (100% bit-exact) |
| **`desire_helper`** | `selfdrive/controls/lib/desire_helper.py` | `android_native/cpp/core/planner_service.hpp` | `4/4` | 🟢 **100%** | None (100% bit-exact) |
| **`plannerd (MPC)`** | `selfdrive/controls/plannerd.py, lateral_planner.py, longitudinal_planner.py, lat_mpc.py, long_mpc.py` | `android_native/cpp/core/planner_service.hpp` | `4/14` | 🟡 **29%** | `LateralPlanner::update`, `LongitudinalPlanner::update`, `LongitudinalPlanner::parse_model`, `LateralMpc_acados_c_solver_N32`, `LateralMpc::set_weights_and_run`, `LongitudinalMpc_acados_c_solver_N12`, `LongitudinalMpc::extrapolate_and_process_lead`, `LongitudinalMpc::set_weights_and_update`, `LongitudinalMpc::get_jerk_factor_and_safe_dist`, `cumtrapz_and_publish_ui_plan` |
| **`controlsd`** | `selfdrive/controls/controlsd.py, events.py, alertmanager.py, pid.py, vehicle_model.py, longcontrol.py, latcontrol*.py, drive_helpers.py` | `android_native/cpp/core/controls_service.hpp` | `5/19` | 🟡 **26%** | `AlertManager::add_many_and_process_alerts`, `PIDController::update`, `VehicleModel::calc_curvature_and_roll_comp`, `VehicleModel::steady_state_dyn_and_kin`, `LongControl::long_control_state_trans`, `LongControl::update`, `LatControlPID::update`, `LatControlTorque::update`, `LatControlINDI::update`, `LatControlLQR::update`, `LatControlAngle::update`, `VCruiseHelper::update_v_cruise`, `drive_helpers::get_lag_adjusted_curvature`, `drive_helpers::clip_curvature_and_rate_limit` |
| **`safety_model`** | `panda/board/safety.h` | `android_native/cpp/core/safety_model.hpp` | `13/15` | 🟡 **87%** | `steer_angle_cmd_checks`, `update_sample_6slot_minmax` |
| **`locationd`** | `selfdrive/locationd/locationd.cc, models/live_kf.py` | `Not yet ported (stock C++ + Eigen Rednose EKF)` | `0/10` | ⚪ **0%** | `LiveKalman_rednose_eigen_ekf`, `Localizer::reset_kalman`, `Localizer::handle_sensors_imu`, `Localizer::handle_cam_odo`, `Localizer::handle_car_state`, `Localizer::handle_live_calib`, `Localizer::handle_gps_and_gnss`, `Localizer::finite_and_time_check`, `Localizer::are_inputs_ok_and_posenetOK`, `Localizer::build_live_location` |
| **`paramsd`** | `selfdrive/locationd/paramsd.py, models/car_kf.py` | `Not yet ported (Rednose CarKalman C++/Eigen EKF)` | `0/5` | ⚪ **0%** | `CarKalman_rednose_eigen_ekf`, `ParamsLearner::handle_liveLocationKalman`, `ParamsLearner::handle_carState`, `check_valid_with_hysteresis`, `liveParameters_publish_and_cache` |
| **`torqued`** | `selfdrive/locationd/torqued.py, helpers.py` | `Not yet ported` | `0/7` | ⚪ **0%** | `slope2rot`, `TorqueBuckets::add_point`, `TorqueEstimator::reset_and_restore`, `TorqueEstimator::estimate_params_svd`, `TorqueEstimator::update_params`, `TorqueEstimator::handle_log`, `TorqueEstimator::get_msg` |
| **`Vehicle / CAN`** | `selfdrive/car/*`, `pandad`, `boardd` | `BlankNoOutputHooks` | `—` | ⚪ **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) |

---

## Function-Level Port Checklist

Legend: `- [x]` **Bit-exact ported** · `🟡` **Partial / simplified** · `- [ ]` **Remaining to port**

### `camerad` — 7/7 (100%)
- **Stock**: `selfdrive/camerad` → **Port**: `android_native/cpp/android/camera_ndk.cpp`
- **Notes**: NDK Camera2 zero-copy AHB, 20-30 Hz, 0 dropped frames
  - [x] `enumerate_cameras`
  - [x] `select_4x3_stream_and_fps`
  - [x] `AImageReader_ahb_zero_copy`
  - [x] `acquire_latest_refcounted`
  - [x] `camera_switch_hot_reload`
  - [x] `sensor_intrinsics_from_metadata`
  - [x] `roadCameraState_publish`

### `modeld` — 8/12 (67%)
- **Stock**: `selfdrive/hybrid_modeld/models/driving.cc` → **Port**: `android_native/cpp/core/thneed_runner.cpp, cl_preprocess.cpp, model_output.hpp`
- **Notes**: FP16 IMAGE=2 OpenCL Thneed + 512x256 YUV warp verified; needs extra modelV2 fields unpacked
  - [x] `compute_model_warp_matrix`
  - [x] `gl_oes_to_warped_ahb_zero_copy`
  - [x] `cl_loadyuv_temporal_shift`
  - [x] `thneed_fp16_opencl_execute`
  - [x] `opencl_program_binary_cache`
  - [x] `parse_position_lanes_edges`
  - [x] `parse_pose_cameraOdometry`
  - [x] `parse_lead0_mean`
  - [ ] `parse_velocity_and_accel_33`
  - [ ] `parse_orientation_and_rate_33`
  - [ ] `parse_meta_desireState_8`
  - [ ] `parse_leadsV3_stds_and_lead1`

### `calibrationd` — 11/11 (100%)
- **Stock**: `selfdrive/locationd/calibrationd.py` → **Port**: `android_native/cpp/core/live_calibration.hpp`
- **Notes**: Bit-exact vs stock calibrationd.py (2500 steps, max err 4.16e-17 rad)
  - [x] `is_calibration_valid`
  - [x] `sanity_clip`
  - [x] `moving_avg_with_linear_decay`
  - [x] `Calibrator::reset`
  - [x] `Calibrator::get_valid_idxs`
  - [x] `Calibrator::update_status`
  - [x] `Calibrator::handle_v_ego`
  - [x] `Calibrator::get_smooth_rpy`
  - [x] `Calibrator::handle_cam_odom`
  - [x] `Calibrator::get_msg_and_persist`
  - [x] `IntrinsicCalibrator_9x6_Zhang_LM`

### `sensord` — 3/6 (50%)
- **Stock**: `system/sensord` → **Port**: `android_native/cpp/android/sensor_ndk.cpp`
- **Notes**: NDK ASensorManager Gyro + Accel @ ~100 Hz; mag/bias alignment for locationd pending
  - [x] `ASensorManager_gyroscope_100Hz`
  - [x] `ASensorManager_accelerometer_100Hz`
  - [x] `imu_sensor_bus_publish`
  - [ ] `uncalibrated_gyro_bias_stream`
  - [ ] `magnetometer_stream`
  - [ ] 🟡 `monotonic_sensor_ts_sync` *(partial / simplified)*

### `managerd` — 7/8 (88%)
- **Stock**: `selfdrive/manager/manager.py, process.py` → **Port**: `android_native/cpp/core/process_manager.hpp`
- **Notes**: 9 managed threads, AlwaysRun/OnlyOnroad/OnlyOffroad, watchdog & auto-restart verified
  - [x] `ManagedThread::start_and_stop`
  - [x] `ManagedThread::heartbeat_hz`
  - [x] `ManagedThread::check_watchdog`
  - [x] `ManagedThread::crash_auto_restart`
  - [x] `ProcessManager::onroad_offroad_policy`
  - [x] `ProcessManager::managerState_publish`
  - [x] `ProcessManager::clean_shutdown`
  - [ ] 🟡 `params_persistent_store` *(partial / simplified)*

### `ui` — 10/11 (91%)
- **Stock**: `selfdrive/ui/qt/*` → **Port**: `android_native/cpp/android/stock_ui.cpp, gl_renderer.cpp, ui_canvas.cpp`
- **Notes**: Stock GLES 3.2 UI, HarfBuzz GPOS Inter/Mono fonts, < 3 ms touch latency
  - [x] `GlRenderer_egl_camera_lanes_path`
  - [x] `GlRenderer_offscreen_pbuffer_ctx`
  - [x] `UiCanvas_harfbuzz_gpos_kerning`
  - [x] `StockUi_spinner_boot`
  - [x] `StockUi_onroad_hud_and_lead_chevron`
  - [x] `StockUi_onroad_alerts`
  - [x] `StockUi_sidebar_3_cards`
  - [x] `StockUi_offroad_home`
  - [x] `StockUi_settings_device_toggles_software`
  - [x] `StockUi_settings_camera_and_intrinsics_page`
  - [ ] `StockUi_uiPlan_path_rendering`

### `thermald` — 5/11 (45%)
- **Stock**: `selfdrive/thermald/thermald.py, power_monitoring.py` → **Port**: `android_native/cpp/core/thermal_service.hpp`
- **Notes**: Thermal hysteresis bit-exact (5.4e-13 C) + Android sysfs; PowerMonitoring remaining
  - [x] `FirstOrderFilter`
  - [x] `THERMAL_BANDS_hysteresis`
  - [x] `read_tz_android_sysfs`
  - [x] `read_battery_meminfo_statvfs`
  - [x] `deviceState_publish_2Hz`
  - [ ] `PowerMonitoring::calculate`
  - [ ] `PowerMonitoring::_perform_integration`
  - [ ] `PowerMonitoring::get_power_used`
  - [ ] `PowerMonitoring::get_car_battery_capacity`
  - [ ] `PowerMonitoring::should_shutdown`
  - [ ] `set_offroad_alert_if_changed`

### `radard` — 13/13 (100%)
- **Stock**: `selfdrive/controls/radard.py` → **Port**: `android_native/cpp/core/radar_service.hpp`
- **Notes**: 100% bit-exact vs stock radard.py (500 steps / 1000 leads, max err 1.42e-13)
  - [x] `KalmanParams`
  - [x] `KF1D_predict_and_update`
  - [x] `Track::update`
  - [x] `Track::get_key_for_cluster`
  - [x] `Track::reset_a_lead`
  - [x] `Track::get_RadarState`
  - [x] `Track::potential_low_speed_lead`
  - [x] `Track::is_potential_fcw`
  - [x] `laplacian_pdf`
  - [x] `match_vision_to_track`
  - [x] `get_RadarState_from_vision`
  - [x] `get_lead`
  - [x] `RadarD::update_and_publish`

### `desire_helper` — 4/4 (100%)
- **Stock**: `selfdrive/controls/lib/desire_helper.py` → **Port**: `android_native/cpp/core/planner_service.hpp`
- **Notes**: 100% bit-exact vs stock desire_helper.py (1000 steps, max err 3.33e-16)
  - [x] `DesireHelper::update`
  - [x] `lane_change_state_machine`
  - [x] `blindspot_and_torque_gating`
  - [x] `keep_pulse_timer`

### `plannerd (MPC)` — 4/14 (29%)
- **Stock**: `selfdrive/controls/plannerd.py, lateral_planner.py, longitudinal_planner.py, lat_mpc.py, long_mpc.py` → **Port**: `android_native/cpp/core/planner_service.hpp`
- **Notes**: Helpers bit-exact (9.1e-14); real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers remaining
  - [x] `get_max_accel`
  - [x] `limit_accel_in_turns`
  - [x] `get_speed_error`
  - [x] `get_T_FOLLOW`
  - [ ] 🟡 `LateralPlanner::update` *(partial / simplified)*
  - [ ] 🟡 `LongitudinalPlanner::update` *(partial / simplified)*
  - [ ] `LongitudinalPlanner::parse_model`
  - [ ] `LateralMpc_acados_c_solver_N32`
  - [ ] `LateralMpc::set_weights_and_run`
  - [ ] `LongitudinalMpc_acados_c_solver_N12`
  - [ ] `LongitudinalMpc::extrapolate_and_process_lead`
  - [ ] `LongitudinalMpc::set_weights_and_update`
  - [ ] `LongitudinalMpc::get_jerk_factor_and_safe_dist`
  - [ ] `cumtrapz_and_publish_ui_plan`

### `controlsd` — 5/19 (26%)
- **Stock**: `selfdrive/controls/controlsd.py, events.py, alertmanager.py, pid.py, vehicle_model.py, longcontrol.py, latcontrol*.py, drive_helpers.py` → **Port**: `android_native/cpp/core/controls_service.hpp`
- **Notes**: 5-state machine & 14-fault fail-closed enforcement verified; closed-loop controllers & AlertManager remaining
  - [x] `Controls::update_events_core_health`
  - [x] `Controls::state_transition_5_states`
  - [x] `Controls::soft_disable_3s_timer`
  - [x] `Controls::controls_mismatch_guard`
  - [x] `Controls::publish_controlsState`
  - [ ] `AlertManager::add_many_and_process_alerts`
  - [ ] `PIDController::update`
  - [ ] `VehicleModel::calc_curvature_and_roll_comp`
  - [ ] `VehicleModel::steady_state_dyn_and_kin`
  - [ ] `LongControl::long_control_state_trans`
  - [ ] `LongControl::update`
  - [ ] `LatControlPID::update`
  - [ ] `LatControlTorque::update`
  - [ ] `LatControlINDI::update`
  - [ ] `LatControlLQR::update`
  - [ ] `LatControlAngle::update`
  - [ ] `VCruiseHelper::update_v_cruise`
  - [ ] `drive_helpers::get_lag_adjusted_curvature`
  - [ ] `drive_helpers::clip_curvature_and_rate_limit`

### `safety_model` — 13/15 (87%)
- **Stock**: `panda/board/safety.h` → **Port**: `android_native/cpp/core/safety_model.hpp`
- **Notes**: Generic safety layer verified (vehicle CAN hooks intentionally blank: NO_OUTPUT)
  - [x] `BlankNoOutputHooks_fail_closed`
  - [x] `max_limit_check`
  - [x] `rt_rate_limit_check`
  - [x] `dist_to_meas_check`
  - [x] `driver_limit_check`
  - [x] `steer_torque_cmd_checks`
  - [x] `get_longitudinal_allowed`
  - [x] `longitudinal_accel_checks`
  - [x] `longitudinal_gas_checks`
  - [x] `longitudinal_brake_checks`
  - [x] `generic_rx_checks_pedals_cruise`
  - [x] `heartbeat_1hz_watchdog_2s`
  - [x] `relay_malfunction_and_force_disallow`
  - [ ] `steer_angle_cmd_checks`
  - [ ] `update_sample_6slot_minmax`

### `locationd` — 0/10 (0%)
- **Stock**: `selfdrive/locationd/locationd.cc, models/live_kf.py` → **Port**: `Not yet ported (stock C++ + Eigen Rednose EKF)`
- **Notes**: 0% ported — uses Eigen3 + Rednose LiveKalman C++ codegen
  - [ ] `LiveKalman_rednose_eigen_ekf`
  - [ ] `Localizer::reset_kalman`
  - [ ] `Localizer::handle_sensors_imu`
  - [ ] `Localizer::handle_cam_odo`
  - [ ] `Localizer::handle_car_state`
  - [ ] `Localizer::handle_live_calib`
  - [ ] `Localizer::handle_gps_and_gnss`
  - [ ] `Localizer::finite_and_time_check`
  - [ ] `Localizer::are_inputs_ok_and_posenetOK`
  - [ ] `Localizer::build_live_location`

### `paramsd` — 0/5 (0%)
- **Stock**: `selfdrive/locationd/paramsd.py, models/car_kf.py` → **Port**: `Not yet ported (Rednose CarKalman C++/Eigen EKF)`
- **Notes**: 0% ported — online steerRatio, stiffnessFactor, angleOffsetDeg & roll EKF
  - [ ] `CarKalman_rednose_eigen_ekf`
  - [ ] `ParamsLearner::handle_liveLocationKalman`
  - [ ] `ParamsLearner::handle_carState`
  - [ ] `check_valid_with_hysteresis`
  - [ ] `liveParameters_publish_and_cache`

### `torqued` — 0/7 (0%)
- **Stock**: `selfdrive/locationd/torqued.py, helpers.py` → **Port**: `Not yet ported`
- **Notes**: 0% ported — online TorqueBuckets + SVD/TLS lateral torque learning
  - [ ] `slope2rot`
  - [ ] `TorqueBuckets::add_point`
  - [ ] `TorqueEstimator::reset_and_restore`
  - [ ] `TorqueEstimator::estimate_params_svd`
  - [ ] `TorqueEstimator::update_params`
  - [ ] `TorqueEstimator::handle_log`
  - [ ] `TorqueEstimator::get_msg`

---

## Verified Benchmarks & Parity Tests

- **Hardware Verified (POCO X6 5G — Snapdragon 7s Gen 2, Adreno 710, Android 16)**:
  - **Inference Rate**: **20.01 Hz** sustained over 5 minutes (`0` dropped frames; latest build `19.67–20.46 Hz`, `drop=0`)
  - **Latency**: `e2e_ms = 27.6–29.9 ms` (`pre_ms = 1.22 ms`, `inf_ms = 25.6–27.3 ms` FP16 OpenCL, `gl_ms = 2.25 ms`)
  - **UI Touch-to-Swap**: **`2.23–3.20 ms`** (Onroad decoupled), **`1.87–2.64 ms`** (Settings UI)
  - **5-Minute Leak Check**: CPU `3.93%` (8-core total), PSS `185.99 → 186.06 MB`, Native Heap `15.14 → 15.17 MB`, Temp `39.7 → 40.0 °C`
  - **Live Managed Threads (`managerd`)**: 9/9 green (`rst:0`) — `thermald`, `sensord`, `camerad`, `modeld`, `calibrationd`, `radard`, `plannerd`, `controlsd`, `ui`
- **Automated C++23 vs. Stock Ubuntu Parity Suites**:
  - `android_native/tests/run_services_parity.py`: **8 / 8 suites passing** (`ProcessManager`, `RadarD` `1.4e-13`, `DesireHelper` `3.3e-16`, `LongitudinalPlanner` helpers `9.1e-14`, `ThermalMonitor` `5.4e-13 C`, `ControlsManager` alerts & `NoOutput`, `SafetyModel` limits/pedals/heartbeat, `ControlsManager` 5-state machine + 14 fault-injection modes)
  - `android_native/tests/test_calib_and_intrinsics.cpp`: **PASS** (`12/12` views, `0.264 px` RMSE, `LiveCalibrator` `4.2e-17 rad`)
  - `android_native/tests/run_extensive_comparison.py`: **PASS** (warp, preprocess & Thneed model vs. stock Ubuntu)
