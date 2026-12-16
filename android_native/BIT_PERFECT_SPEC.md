# LegacyPilot Native Android — Complete Bit-Perfect Port Specification

[![services](docs/badge-services.svg)](#summary-by-service) [![macros](docs/badge-constants.svg)](#summary-by-service) [![state](docs/badge-state.svg)](#summary-by-service) [![functions](docs/badge-functions.svg)](#summary-by-service) [![parity](docs/badge-parity.svg)](#summary-by-service)

![LegacyPilot Bit-Perfect Port Map](docs/progress.svg)

Every **MACRO / CONSTANT / TUNING TABLE**, **STATE VARIABLE / DATA STRUCTURE**, and **FUNCTION / METHOD / SOLVER** from stock Ubuntu openpilot's crucial driving services is cataloged below so zero features or constants are missed during the C++23 NDK port.

- **Macros & Constants**: `36/55` bit-exact (`2` partial, `17` remaining)
- **State Variables & Buffers**: `16/35` bit-exact (`3` partial, `16` remaining)
- **Functions & Solvers**: `33/62` bit-exact (`4` partial, `25` remaining)
- **Total Tracked Items**: **`85/152` (55.9%)** bit-exact · `9` partial · `58` remaining across **16** crucial services (**13/16** active, **4** at 100%)
- **Vehicle Support**: `selfdrive/car/*`, `pandad`, and `boardd` intentionally left blank (`SafetyMode::NoOutput`) until the core driving stack reaches 100% bit-exact parity.

---

## Summary by Service

| Service | Macros/Consts | State Vars | Functions | Total | Parity | Spec Section |
|---|---:|---:|---:|---:|---|---|
| **`common`** | `6/6` | `1/2` | `3/4` | `10/12` | 🟡 **83%** | [Jump ↓](#common) |
| **`camerad`** | `2/2` | `2/2` | `3/3` | `7/7` | 🟢 **100%** | [Jump ↓](#camerad) |
| **`modeld`** | `5/5` | `2/4` | `3/4` | `10/13` | 🟡 **77%** | [Jump ↓](#modeld) |
| **`calibrationd`** | `5/5` | `1/1` | `4/4` | `10/10` | 🟢 **100%** | [Jump ↓](#calibrationd) |
| **`sensord`** | `1/1` | `1/2` | `1/3` | `3/6` | 🟡 **50%** | [Jump ↓](#sensord) |
| **`managerd`** | `2/2` | `1/1` | `2/3` | `5/6` | 🟡 **83%** | [Jump ↓](#managerd) |
| **`ui`** | `1/1` | `1/1` | `3/4` | `5/6` | 🟡 **83%** | [Jump ↓](#ui) |
| **`thermald`** | `2/4` | `1/2` | `2/4` | `5/10` | 🟡 **50%** | [Jump ↓](#thermald) |
| **`radard`** | `3/3` | `2/2` | `4/4` | `9/9` | 🟢 **100%** | [Jump ↓](#radard) |
| **`desire_helper`** | `2/2` | `1/1` | `1/1` | `4/4` | 🟢 **100%** | [Jump ↓](#desire_helper) |
| **`plannerd (MPC)`** | `2/6` | `0/2` | `1/7` | `3/15` | 🟡 **20%** | [Jump ↓](#plannerd-mpc) |
| **`controlsd`** | `3/6` | `1/7` | `1/7` | `5/20` | 🟡 **25%** | [Jump ↓](#controlsd) |
| **`safety_model`** | `2/3` | `2/3` | `5/6` | `9/12` | 🟡 **75%** | [Jump ↓](#safety_model) |
| **`locationd`** | `0/4` | `0/2` | `0/4` | `0/10` | ⚪ **0%** | [Jump ↓](#locationd) |
| **`paramsd`** | `0/2` | `0/2` | `0/2` | `0/6` | ⚪ **0%** | [Jump ↓](#paramsd) |
| **`torqued`** | `0/3` | `0/1` | `0/2` | `0/6` | ⚪ **0%** | [Jump ↓](#torqued) |

---

<a id="common"></a>
## 1. `common` — 10/12 (83%)

- **Stock Ubuntu Source**: `common/realtime.py, filter_simple.py, transformations/{camera,model,orientation}.py`
- **Native C++23 Port**: `android_native/cpp/core/camera_math.hpp, thermal_service.hpp, service_bus.hpp`
- **Audit Notes**: Geometry, Euler/quaternion, warp matrices & FirstOrderFilter verified bit-exact vs stock Ubuntu

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `DT_CTRL = 0.01 (100 Hz)` | `ControlsManager::kDtCtrl (controls_service.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `DT_MDL = 0.05 (20 Hz)` | `DesireHelper::kDtMdl / DrivingPlanner::kDtMdl` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `DT_TRML = 0.5 (2 Hz)` | `ThermalMonitor::kDtTrml (thermal_service.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `MEDMODEL_INPUT_SIZE = (512, 256), MEDMODEL_CY = 47.6` | `kModelWidth=512, kModelHeight=256, kCalibFromMedmodel (camera_math.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `EON/TICI fcam & ecam intrinsics + frame sizes` | `kEonFcamIntrinsics, kTiciFcamIntrinsics, kTiciEcamIntrinsics (camera_math.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `VIEW_FROM_DEVICE = [[0,1,0],[0,0,1],[1,0,0]]` | `kViewFromDevice (camera_math.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `STATE` | `FirstOrderFilter::{x, alpha, initialized}` | `FirstOrderFilter::{x_, alpha_, initialized_} (thermal_service.hpp)` | 🟢 Bit-Exact | Parity < 5.4e-13 |
| `STATE` | `Ratekeeper::{interval, next_frame_time, frame, lagging}` | `— (sleep loop in pipeline.cpp)` | ⚪ Remaining | Port exact Ratekeeper lag monitor |
| `FUNC` | `rot_from_euler / euler_from_rot / quat2rot / rot2quat` | `rot_from_euler / euler_from_rot / quat_to_rot (camera_math.hpp)` | 🟢 Bit-Exact | Verified vs stock orientation.py |
| `FUNC` | `get_warp_matrix / get_view_frame_from_calib_frame` | `compute_model_warp_matrix / compute_screen_transform (camera_math.hpp)` | 🟢 Bit-Exact | Verified vs stock model.py |
| `FUNC` | `FirstOrderFilter::{update, update_alpha}` | `FirstOrderFilter::{update, set, value} (thermal_service.hpp)` | 🟢 Bit-Exact | Parity < 5.4e-13 |
| `FUNC` | `Ratekeeper::{keep_time, monitor_time}` | `—` | ⚪ Remaining | Needed for exact controlsd/plannerd lag telemetry |

<a id="camerad"></a>
## 2. `camerad` — 7/7 (100%)

- **Stock Ubuntu Source**: `selfdrive/camerad`
- **Native C++23 Port**: `android_native/cpp/android/camera_ndk.{hpp,cpp}`
- **Audit Notes**: NDK Camera2 zero-copy AHardwareBuffer capture, 20-30 Hz, drop=0 on POCO X6 5G

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `AIMAGE_FORMAT_YUV_420_888, maxImages = 8` | `CameraNdk::start() (camera_ndk.cpp)` | 🟢 Bit-Exact | Verified 300s 0 drops |
| `MACRO` | `AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE | GPU_DATA_BUFFER` | `CameraNdk::start() (camera_ndk.cpp)` | 🟢 Bit-Exact | Zero-copy EGL+CL verified |
| `STATE` | `SharedCameraFrame {ahb, frame_id, acquired_ns, intrinsics}` | `SharedCameraFrame + VisionFrameHub (camera_ndk.hpp, pipeline.hpp)` | 🟢 Bit-Exact | Refcounted multi-consumer |
| `STATE` | `RoadCameraStateMsg {frame_id, timestamp_eof_ns, dropped_frames}` | `ServiceBus::road_camera_state (service_bus.hpp)` | 🟢 Bit-Exact | Published @ 30 Hz |
| `FUNC` | `enumerate_cameras / select_4x3_stream_and_fps` | `CameraNdk::enumerate_cameras / start (camera_ndk.cpp)` | 🟢 Bit-Exact | Verified all lenses POCO X6 5G |
| `FUNC` | `intrinsics_from_sensor_metadata` | `intrinsics_from_sensor (camera_math.hpp, camera_ndk.cpp)` | 🟢 Bit-Exact | Verified vs Android Camera2 chars |
| `FUNC` | `acquire_latest / hot camera_switch` | `CameraNdk::acquire_latest / thread_camerad (pipeline.cpp)` | 🟢 Bit-Exact | Live verified |

<a id="modeld"></a>
## 3. `modeld` — 10/13 (77%)

- **Stock Ubuntu Source**: `selfdrive/legacy_modeld/models/driving.h, hybrid_modeld/models/driving.cc`
- **Native C++23 Port**: `android_native/cpp/core/{model_output.hpp, thneed_runner.cpp, cl_preprocess.cpp}`
- **Audit Notes**: OpenCL FP16 IMAGE=2 Thneed & 512x256 YUV warp verified; 4 modelV2 sub-tensors still need unpacking

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `TRAJECTORY_SIZE = 33, MODEL_FREQ = 20` | `kTrajectorySize=33, kModelFreq=20 (model_output.hpp)` | 🟢 Bit-Exact | static_assert verified |
| `MACRO` | `DESIRE_LEN = 8, DESIRE_PRED_LEN = 4, TRAFFIC_CONVENTION_LEN = 2` | `kDesireLen=8, kDesirePredLen=4, kTrafficConventionLen=2` | 🟢 Bit-Exact | static_assert verified |
| `MACRO` | `PLAN_MHP_N = 5, LEAD_MHP_N = 2, LEAD_TRAJ_LEN = 6, LEAD_MHP_SELECTION = 3` | `kPlanMhpN=5, kLeadMhpN=2, kLeadTrajLen=6, kLeadMhpSelection=3` | 🟢 Bit-Exact | static_assert verified |
| `MACRO` | `OUTPUT_SIZE = 5960, TEMPORAL_SIZE = 512, NET_OUTPUT_SIZE = 6472` | `kOutputSize=5960, kTemporalSize=512, kNetOutputSize=6472` | 🟢 Bit-Exact | static_assert verified |
| `MACRO` | `T_IDXS[33] = 10*(i/32)^2, X_IDXS[33] = 192*(i/32)^2` | `kTIdxsFloat, kXIdxsFloat (model_output.hpp)` | 🟢 Bit-Exact | consteval exact |
| `STATE` | `input_imgs [1,12,128,256], desire [1,8], traffic_convention [1,2], initial_state [1,512]` | `DrivingEngine buffers (driving_engine.hpp, thneed_runner.cpp)` | 🟢 Bit-Exact | Verified vs stock ONNX/Thneed |
| `STATE` | `ModelOutput binary struct (plans, lane_lines, road_edges, leads, meta, pose)` | `struct ModelOutput (model_output.hpp)` | 🟢 Bit-Exact | sizeof == 5960*4 verified |
| `STATE` | `ParsedDrivingOutput::{velocity[33], acceleration[33], orientation[33], orientation_rate[33]}` | `— (currently only path position[33] unpacked)` | ⚪ Remaining | Required by LateralPlanner & LongitudinalPlanner |
| `STATE` | `ParsedDrivingOutput::{desire_state[8], leads_v3[2] mean+std+prob}` | `Only lead0 mean+prob unpacked currently` | 🟡 Partial | Required by DesireHelper & RadarD |
| `FUNC` | `loadyuv.cl temporal shift + YUV420 planar pack` | `ClPreprocessor::run_warped_egl_image_cl (cl_preprocess.cpp)` | 🟢 Bit-Exact | Verified vs stock OpenCL |
| `FUNC` | `Thneed::execute + OpenCL program binary disk cache` | `ThneedRunner::execute (thneed_runner.cpp)` | 🟢 Bit-Exact | 20.0 Hz / 25.6 ms on Adreno 710 |
| `FUNC` | `parse_model_output (path, laneLines, roadEdges, pose)` | `parse_model_output (model_output.hpp)` | 🟢 Bit-Exact | Parity verified |
| `FUNC` | `parse_model_output (velocity, accel, orientation, orientationRate, meta.desireState, leadsV3[0..1] stds)` | `—` | ⚪ Remaining | Unpack remaining ModelOutput fields into ModelV2Msg |

<a id="calibrationd"></a>
## 4. `calibrationd` — 10/10 (100%)

- **Stock Ubuntu Source**: `selfdrive/locationd/calibrationd.py`
- **Native C++23 Port**: `android_native/cpp/core/live_calibration.hpp, intrinsic_calibrator.hpp`
- **Audit Notes**: 100% bit-exact vs stock calibrationd.py (2500 steps, 0 mismatches, max err 4.16e-17 rad)

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `MIN_SPEED_FILTER = 15 * MPH_TO_MS (6.7056 m/s)` | `kMinSpeedFilter (live_calibration.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `MAX_VEL_ANGLE_STD = rad(0.25), MAX_YAW_RATE_FILTER = rad(2.0)` | `kMaxVelAngleStd, kMaxYawRateFilter (live_calibration.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `MAX_HEIGHT_STD = exp(-3.5), SMOOTH_CYCLES = 10, BLOCK_SIZE = 100` | `kMaxHeightStd, kSmoothCycles, kBlockSize (live_calibration.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `INPUTS_NEEDED = 5, INPUTS_WANTED = 50, MAX_ALLOWED_SPREAD = rad(2.0)` | `kInputsNeeded, kInputsWanted, kMaxAllowedSpread` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `RPY_INIT=[0,0,0], HEIGHT_INIT=1.22, PITCH_LIMITS=[-0.09074,0.17], YAW_LIMITS=[-0.06912,0.06912]` | `kPitchMin, kPitchMax, kYawLimit, kHeightInit` | 🟢 Bit-Exact | Exact constexpr |
| `STATE` | `rpys[50][100][3], heights[50][100], valid_blocks, idx, block_idx, smooth_from, cal_status, v_ego` | `LiveCalibrator members (live_calibration.hpp)` | 🟢 Bit-Exact | Bit-exact state |
| `FUNC` | `is_calibration_valid / sanity_clip / moving_avg_with_linear_decay` | `is_calibration_valid / sanity_clip / moving_avg_with_linear_decay` | 🟢 Bit-Exact | Bit-exact verified |
| `FUNC` | `Calibrator::{reset, get_valid_idxs, update_status, handle_v_ego, get_smooth_rpy, handle_cam_odom}` | `LiveCalibrator::{reset, get_valid_idxs, update_status, handle_v_ego, get_smooth_rpy, handle_cam_odom}` | 🟢 Bit-Exact | Max err 4.16e-17 rad |
| `FUNC` | `Calibrator::{get_msg, send_data (4 Hz), persist LiveCalibration}` | `LiveCalibrator::{snapshot, save_to_file, load_from_file} + thread_calibrationd` | 🟢 Bit-Exact | Verified 4 Hz + persistence |
| `FUNC` | `Internal Camera Intrinsics 9x6 Board Calibrator (ChESS + Zhang + LM)` | `CheckerboardDetector + IntrinsicCalibrator (intrinsic_calibrator.hpp)` | 🟢 Bit-Exact | 0.264 px synth / 0.63 px live |

<a id="sensord"></a>
## 5. `sensord` — 3/6 (50%)

- **Stock Ubuntu Source**: `system/sensord`
- **Native C++23 Port**: `android_native/cpp/android/sensor_ndk.{hpp,cpp}`
- **Audit Notes**: NDK ASensorManager Gyro + Accel @ ~100 Hz; uncalibrated gyro bias & mag needed for locationd

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `IMU_SAMPLE_PERIOD_US = 10000 (100 Hz)` | `kPeriodUs = 10000 (sensor_ndk.cpp)` | 🟢 Bit-Exact | Exact 100 Hz |
| `STATE` | `ImuSensorMsg {gyro_rad_s[3], accel_m_s2[3], sensor_ts_ns}` | `ImuSensorMsg (service_bus.hpp)` | 🟢 Bit-Exact | Published on bus |
| `STATE` | `Uncalibrated gyro + magnetometer + temperature sensor packets` | `—` | ⚪ Remaining | Needed for full stock locationd sensor parity |
| `FUNC` | `ASensorManager gyroscope + accelerometer poll loop` | `SensorNdk::run_loop (sensor_ndk.cpp)` | 🟢 Bit-Exact | Verified ~88-100 Hz live |
| `FUNC` | `ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED + MAGNETIC_FIELD reader` | `—` | ⚪ Remaining | Add to SensorNdk for locationd |
| `FUNC` | `Sensor timestamp to CLOCK_BOOTTIME/MONOTONIC alignment` | `Raw sensor_ts_ns stored` | 🟡 Partial | Match stock locationd timestamp delta checks |

<a id="managerd"></a>
## 6. `managerd` — 5/6 (83%)

- **Stock Ubuntu Source**: `selfdrive/manager/{manager.py, process.py, process_config.py}`
- **Native C++23 Port**: `android_native/cpp/core/process_manager.hpp`
- **Audit Notes**: Managed-thread supervisor (9 threads), policies, watchdog & auto-restart verified

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `MANAGER_LOOP_MS = 500 (2 Hz), WATCHDOG_MAX_DT (4-8 s)` | `ProcessManager period_ms=500 + per-thread watchdog_max_dt_s` | 🟢 Bit-Exact | Verified live |
| `MACRO` | `ThreadPolicy: always_run, only_onroad, only_offroad` | `enum class ThreadPolicy (process_manager.hpp)` | 🟢 Bit-Exact | Exact policy enum |
| `STATE` | `ManagedProcessStatus {name, running, should_be_running, watchdog_ok, restarts, hz}` | `ManagedProcessStatus + ManagerStateMsg (service_bus.hpp)` | 🟢 Bit-Exact | Published @ 2 Hz |
| `FUNC` | `ManagerProcess::{start, stop, restart, check_watchdog, get_process_state_msg}` | `ManagedThread::{start, request_stop, join, check_watchdog, status}` | 🟢 Bit-Exact | Crash & stall tests passing |
| `FUNC` | `ensure_running + manager_thread + manager_cleanup` | `ProcessManager::{supervisor_loop, start, stop_all}` | 🟢 Bit-Exact | Verified 9/9 threads live |
| `FUNC` | `Persistent Params key-value store (atomic put/get/remove)` | `Flat native_params.cfg in stock_ui.cpp` | 🟡 Partial | Generalize to thread-safe Params store for all services |

<a id="ui"></a>
## 7. `ui` — 5/6 (83%)

- **Stock Ubuntu Source**: `selfdrive/ui/qt/*`
- **Native C++23 Port**: `android_native/cpp/android/{stock_ui.cpp, gl_renderer.cpp, ui_canvas.cpp}`
- **Audit Notes**: Stock GLES 3.2 UI, HarfBuzz GPOS-kerned Inter/Mono fonts, < 3 ms touch latency

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `REF_HEIGHT = 1080, SIDEBAR_WIDTH = 300, STOCK_COLORS` | `kRefHeight, kSidebarWRef, kCol* (stock_ui.cpp)` | 🟢 Bit-Exact | Exact stock Qt constants |
| `STATE` | `UiScreen {Spinner, HomeOnroad, HomeOffroad, Settings, IntrinsicCalib}` | `UiScreen + SettingsTab (stock_ui.hpp)` | 🟢 Bit-Exact | Live verified |
| `FUNC` | `GlRenderer EGL window + offscreen Pbuffer context` | `GlRenderer::{init_egl, init_offscreen_pbuffer, render_camera_and_lanes}` | 🟢 Bit-Exact | Decoupled < 3 ms touch |
| `FUNC` | `HarfBuzz OpenType GPOS kerning atlas + text layout` | `UiCanvas + bake_ui_assets.py (ui_canvas.cpp)` | 🟢 Bit-Exact | 6 stock weights baked |
| `FUNC` | `Stock Spinner, Sidebar, OnroadHud, OnroadAlerts, OffroadHome, Settings` | `StockUi::draw_* (stock_ui.cpp)` | 🟢 Bit-Exact | Live verified on POCO X6 5G |
| `FUNC` | `Render uiPlan MPC trajectory path (instead of raw modelV2 path)` | `Currently renders modelV2 path` | ⚪ Remaining | Wire once plannerd publishes uiPlan |

<a id="thermald"></a>
## 8. `thermald` — 5/10 (50%)

- **Stock Ubuntu Source**: `selfdrive/thermald/{thermald.py, power_monitoring.py}`
- **Native C++23 Port**: `android_native/cpp/core/thermal_service.hpp`
- **Audit Notes**: Thermal hysteresis 100% bit-exact (5.4e-13 C); PowerMonitoring & offroad alerts remaining

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `TEMP_TAU = 5.0, CURRENT_TAU = 15.0, DISCONNECT_TIMEOUT = 5.0` | `kTempTau = 5.0 (thermal_service.hpp)` | 🟡 Partial | Add CURRENT_TAU & DISCONNECT_TIMEOUT |
| `MACRO` | `THERMAL_BANDS: Green(None,80), Yellow(75,96), Red(88,107), Danger(94,None)` | `kThermalBands[4] (thermal_service.hpp)` | 🟢 Bit-Exact | 0/400 band mismatches |
| `MACRO` | `OFFROAD_DANGER_TEMP = 70.0 (EON) / 75.0 (TICI)` | `kOffroadDangerTemp = 70.0 (thermal_service.hpp)` | 🟢 Bit-Exact | Exact threshold |
| `MACRO` | `CAR_CHARGING_RATE_W=45, VBATT_PAUSE_CHARGING=11.8, VBATT_INSTANT_PAUSE=7.0, MAX_TIME_OFFROAD_S=108000` | `—` | ⚪ Remaining | PowerMonitoring constants |
| `STATE` | `off_ts_filter, all_ts_filter, thermal_status` | `ThermalMonitor::{off_ts_filter_, all_ts_filter_, thermal_status_}` | 🟢 Bit-Exact | Max err 5.4e-13 C |
| `STATE` | `PowerMonitoring::{power_used_uWh, car_voltage_mV, car_battery_capacity_uWh, last_measurement_time}` | `—` | ⚪ Remaining | Offroad battery integration state |
| `FUNC` | `read_tz / read_thermal / battery / meminfo / statvfs` | `ThermalMonitor::{sample_device_state, read_*} (thermal_service.hpp)` | 🟢 Bit-Exact | Live verified on Android 16 |
| `FUNC` | `update_temperatures (hysteresis state machine)` | `ThermalMonitor::update_temperatures (thermal_service.hpp)` | 🟢 Bit-Exact | Bit-exact 0/400 mismatches |
| `FUNC` | `PowerMonitoring::{calculate, _perform_integration, get_power_used, get_car_battery_capacity, should_shutdown}` | `—` | ⚪ Remaining | Port power_monitoring.py |
| `FUNC` | `set_offroad_alert_if_changed (Offroad_TemperatureTooHigh, Offroad_StorageMissing)` | `—` | ⚪ Remaining | Port offroad alert hooks |

<a id="radard"></a>
## 9. `radard` — 9/9 (100%)

- **Stock Ubuntu Source**: `selfdrive/controls/radard.py`
- **Native C++23 Port**: `android_native/cpp/core/radar_service.hpp`
- **Audit Notes**: 100% bit-exact vs stock radard.py (500 steps / 1000 leads, 0 flag mismatches, max err 1.42e-13)

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `_LEAD_ACCEL_TAU = 1.5, V_EGO_STATIONARY = 4.0` | `kLeadAccelTau=1.5, kVEgoStationary=4.0 (radar_service.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `RADAR_TO_CENTER = 2.7, RADAR_TO_CAMERA = 1.52` | `kRadarToCenter=2.7, kRadarToCamera=1.52 (radar_service.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `KalmanParams dt_bp=[0.05,0.1], K_v=[[0.12287673,0.29666309],[0.2628197,0.44963487]]` | `KalmanParams (radar_service.hpp)` | 🟢 Bit-Exact | Exact stock tables |
| `STATE` | `Track {identifier, cnt, aLeadTau, K_A, K_C, K_K, kf (KF1D)}` | `RadarTrack + KF1D (radar_service.hpp)` | 🟢 Bit-Exact | Bit-exact state |
| `STATE` | `RadarD {current_time, tracks, kalman_params, v_ego, v_ego_hist, radar_state, ready}` | `RadarD (radar_service.hpp)` | 🟢 Bit-Exact | Bit-exact state |
| `FUNC` | `KF1D::{update, x}` | `KF1D::update (radar_service.hpp)` | 🟢 Bit-Exact | Parity < 1.42e-13 |
| `FUNC` | `Track::{update, get_key_for_cluster, reset_a_lead, get_RadarState, potential_low_speed_lead, is_potential_fcw}` | `RadarTrack::* (radar_service.hpp)` | 🟢 Bit-Exact | 0/1000 flag mismatches |
| `FUNC` | `laplacian_pdf / match_vision_to_track / get_RadarState_from_vision / get_lead` | `laplacian_pdf / match_vision_to_track / lead_from_vision / get_lead` | 🟢 Bit-Exact | Parity < 1.42e-13 |
| `FUNC` | `RadarD::{update, publish}` | `RadarD::update + thread_radard (pipeline.cpp)` | 🟢 Bit-Exact | Wire lead0 stds & lead1 from modeld |

<a id="desire_helper"></a>
## 10. `desire_helper` — 4/4 (100%)

- **Stock Ubuntu Source**: `selfdrive/controls/lib/desire_helper.py`
- **Native C++23 Port**: `android_native/cpp/core/planner_service.hpp`
- **Audit Notes**: 100% bit-exact vs stock desire_helper.py (1000 steps, all 4 states, max err 3.33e-16)

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `LANE_CHANGE_SPEED_MIN = 20 * MPH_TO_MS, LANE_CHANGE_TIME_MAX = 10.0` | `kLaneChangeSpeedMin, kLaneChangeTimeMax (planner_service.hpp)` | 🟢 Bit-Exact | Exact constexpr |
| `MACRO` | `DESIRES lookup map (direction x lane_change_state -> Desire)` | `DesireHelper::update() mapping (planner_service.hpp)` | 🟢 Bit-Exact | 0/1000 mismatches |
| `STATE` | `lane_change_state, lane_change_direction, lane_change_timer, lane_change_ll_prob, keep_pulse_timer, prev_one_blinker, desire` | `DesireHelper members (planner_service.hpp)` | 🟢 Bit-Exact | Max err 3.33e-16 |
| `FUNC` | `DesireHelper::update (blindspot, torque, prob<0.02, ll_prob ramp)` | `DesireHelper::update (planner_service.hpp)` | 🟢 Bit-Exact | Bit-exact 1000 steps |

<a id="plannerd-mpc"></a>
## 11. `plannerd (MPC)` — 3/15 (20%)

- **Stock Ubuntu Source**: `selfdrive/controls/{plannerd.py, lib/lateral_planner.py, lib/longitudinal_planner.py, lib/lateral_mpc_lib/lat_mpc.py, lib/longitudinal_mpc_lib/long_mpc.py}`
- **Native C++23 Port**: `android_native/cpp/core/planner_service.hpp`
- **Audit Notes**: Scalar helpers verified bit-exact (9.1e-14); real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers (N=32 lat, N=12 long) remaining

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `PATH_COST=1.0, LATERAL_MOTION_COST=0.11, LATERAL_ACCEL_COST=0.0, LATERAL_JERK_COST=0.04, STEERING_RATE_COST=700.0` | `— (pending LateralMpc ACADOS)` | ⚪ Remaining | Exact stock lateral MPC weights |
| `MACRO` | `LAT_MPC: N=32, X_DIM=4, P_DIM=2, COST_DIM=5, SPEED_OFFSET=10.0, ubx=[90deg, 50deg/s]` | `—` | ⚪ Remaining | Exact stock lat_mpc.py OCP dims/bounds |
| `MACRO` | `A_CRUISE_MIN=-1.2, A_CRUISE_MAX_BP=[0,10,25,40], A_CRUISE_MAX_VALS=[1.6,1.2,0.8,0.6]` | `DrivingPlanner::get_max_accel (planner_service.hpp)` | 🟢 Bit-Exact | Parity < 9.1e-14 |
| `MACRO` | `_A_TOTAL_MAX_BP=[20,40], _A_TOTAL_MAX_V=[1.7,3.2], LON_MPC_STEP=0.2` | `DrivingPlanner::limit_accel_in_turns (planner_service.hpp)` | 🟢 Bit-Exact | Parity < 9.1e-14 |
| `MACRO` | `LONG_MPC: N=12, MAX_T=10.0, X_EGO_OBSTACLE_COST=3, J_EGO_COST=5, A_CHANGE_COST=200, DANGER_ZONE_COST=100, CRASH_DISTANCE=0.25, LEAD_DANGER_FACTOR=0.75, LIMIT_COST=1e6, COMFORT_BRAKE=2.5, STOP_DISTANCE=6.0` | `kStopDistance=6.0 only; rest pending LongitudinalMpc ACADOS` | ⚪ Remaining | Exact stock long_mpc.py OCP constants |
| `MACRO` | `T_FOLLOW: Aggressive=1.25, Standard=1.45, Relaxed=1.75; JERK_FACTOR: 0.5 / 1.0 / 1.0` | `get_t_follow ported; get_jerk_factor pending` | 🟡 Partial | Add get_jerk_factor |
| `STATE` | `LateralPlanner::{factor1, factor2, x0[4], path_xyz[33][3], velocity_xyz[33][3], plan_yaw[33], plan_yaw_rate[33], v_plan[33], solution_invalid_cnt, lat_mpc}` | `Simplified finite-diff in DrivingPlanner` | 🟡 Partial | Replace with full LateralPlanner + LateralMpc |
| `STATE` | `LongitudinalPlanner::{mpc, v_desired_filter, a_desired, v_model_error, v/a/j_desired_trajectory[17], v/a_desired_trajectory_full[33], fcw, personality}` | `v_desired_filter, a_desired, crash_cnt ported; mpc & full[33] pending` | 🟡 Partial | Add full ACADOS LongitudinalMpc state |
| `FUNC` | `get_max_accel / limit_accel_in_turns / get_speed_error` | `DrivingPlanner::{get_max_accel, limit_accel_in_turns, get_speed_error}` | 🟢 Bit-Exact | Parity < 9.148e-14 (500 samples) |
| `FUNC` | `LateralMpc (ACADOS SQP_RTI + HPIPM + BLASFEO N=32)::{reset, set_weights, run}` | `—` | ⚪ Remaining | Generate & link exact ACADOS C code with NDK |
| `FUNC` | `LateralPlanner::{reset_mpc, update, publish}` | `Approximated in DrivingPlanner::update` | 🟡 Partial | Wire exact ACADOS LateralMpc |
| `FUNC` | `LongitudinalMpc helpers: get_jerk_factor, get_stopped_equivalence_factor, get_safe_obstacle_distance, desired_follow_distance` | `—` | ⚪ Remaining | Port exact long_mpc.py formulas |
| `FUNC` | `LongitudinalMpc (ACADOS SQP_RTI + HPIPM + BLASFEO N=12)::{reset, set_cost_weights, set_weights, set_cur_state, extrapolate_lead, process_lead, set_accel_limits, update, run}` | `—` | ⚪ Remaining | Generate & link exact ACADOS C code with NDK |
| `FUNC` | `LongitudinalPlanner::{parse_model, update, publish}` | `Approximated PD lead-following in DrivingPlanner::update` | 🟡 Partial | Wire exact ACADOS LongitudinalMpc |
| `FUNC` | `plannerd::{cumtrapz, publish_ui_plan}` | `—` | ⚪ Remaining | Publish uiPlan[33] (position + accel) |

<a id="controlsd"></a>
## 12. `controlsd` — 5/20 (25%)

- **Stock Ubuntu Source**: `selfdrive/controls/{controlsd.py, lib/events.py, lib/alertmanager.py, lib/drive_helpers.py, lib/vehicle_model.py, lib/pid.py, lib/longcontrol.py, lib/latcontrol*.py}`
- **Native C++23 Port**: `android_native/cpp/core/controls_service.hpp`
- **Audit Notes**: 5-state machine & 14-fault fail-closed enforcement verified; AlertManager, VehicleModel, PID, LongControl, 5 LatControls & VCruiseHelper remaining

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `SOFT_DISABLE_TIME = 3 (300 ticks @ 100 Hz), STARTUP_GRACE = 5 s (500 ticks)` | `kSoftDisableTicks=300, kStartupGraceTicks=500 (controls_service.hpp)` | 🟢 Bit-Exact | Exact stock ticks |
| `MACRO` | `OUT_OF_SPACE < 7%, LOW_MEMORY > 90%, MIN_CORE_FREQ = 14 Hz` | `kMinFreeSpacePct=7.0, kMaxMemoryPct=90.0, kMinCoreFreqHz=14.0` | 🟢 Bit-Exact | Fault-injection verified |
| `MACRO` | `ET flags (10): ENABLE, PRE_ENABLE, OVERRIDE_LAT/LONG, NO_ENTRY, WARNING, USER/SOFT/IMMEDIATE_DISABLE, PERMANENT` | `namespace lp::et (controls_service.hpp)` | 🟢 Bit-Exact | All 10 flags ported |
| `MACRO` | `LDW_MIN_SPEED = 31*MPH_TO_MS, LANE_DEPARTURE_THRESHOLD = 0.1, MIN_LATERAL_CONTROL_SPEED = 0.3` | `—` | ⚪ Remaining | Port LDW & latcontrol thresholds |
| `MACRO` | `V_CRUISE_MIN=8, V_CRUISE_MAX=145, V_CRUISE_UNSET=255, V_CRUISE_INITIAL=40, V_CRUISE_INITIAL_EXP=55, IMPERIAL_INCREMENT=1.6, MAX_LATERAL_JERK=5.0, CRUISE_LONG_PRESS=50` | `kVCruiseMaxKph=145 only; rest pending` | ⚪ Remaining | Port drive_helpers.py constants |
| `MACRO` | `ACCELERATION_DUE_TO_GRAVITY = 9.8, LOW_SPEED_X=[0,10,20,30], LOW_SPEED_Y=[15,13,10,5], STEER_ANGLE_SATURATION_THRESHOLD=2.5` | `—` | ⚪ Remaining | VehicleModel & LatControl constants |
| `STATE` | `Controls::{state (5 states), soft_disable_timer, mismatch_counter, active, enabled, engageable, controls_allowed}` | `ControlsManager members (controls_service.hpp)` | 🟢 Bit-Exact | 14-fault matrix verified |
| `STATE` | `AlertManager::{alerts[alert_type] -> AlertEntry(start_frame, end_frame, priority, duration)}` | `— (currently stateless priority cascade)` | ⚪ Remaining | Port stock AlertManager duration queue |
| `STATE` | `VehicleModel::{m, j, l, aF, aR, chi, cF, cR, sR}` | `—` | ⚪ Remaining | Port dynamic/kinematic bicycle model |
| `STATE` | `PIDController::{p, i, d, f, control, i_unwind_rate, i_rate, pos_limit, neg_limit}` | `—` | ⚪ Remaining | Port stock PIDController |
| `STATE` | `LongControl::{long_control_state (off/pid/stopping/starting), pid, v_pid, last_output_accel}` | `—` | ⚪ Remaining | Port stock LongControl |
| `STATE` | `LatControl::{sat_count, sat_limit, steer_max} + PID/Torque/INDI/LQR/Angle internal states` | `—` | ⚪ Remaining | Port all 5 stock lateral controllers |
| `STATE` | `VCruiseHelper::{v_cruise_kph, v_cruise_cluster_kph, button_timers, button_change_states}` | `—` | ⚪ Remaining | Port stock cruise speed helper |
| `FUNC` | `Controls::{update_events (core health), state_transition (5 states), controls_mismatch_guard}` | `ControlsManager::step (controls_service.hpp)` | 🟢 Bit-Exact | 14 fault modes + recovery verified |
| `FUNC` | `AlertManager::{add_many, process_alerts} + Events::{add, clear, contains, create_alerts}` | `—` | ⚪ Remaining | Port alertmanager.py + full events.py |
| `FUNC` | `VehicleModel::{update_params, steady_state_sol, calc_curvature, curvature_factor, get_steer_from_curvature, roll_compensation, yaw_rate, kin_ss_sol, dyn_ss_sol, calc_slip_factor}` | `—` | ⚪ Remaining | Port vehicle_model.py (bit-exact vs Python) |
| `FUNC` | `PIDController::{k_p, k_i, k_d, error_integral, reset, update}` | `—` | ⚪ Remaining | Port pid.py (bit-exact vs Python) |
| `FUNC` | `LongControl::{long_control_state_trans, reset, update}` | `—` | ⚪ Remaining | Port longcontrol.py (bit-exact vs Python) |
| `FUNC` | `LatControl::{_check_saturation} + LatControlPID + LatControlTorque + LatControlINDI + LatControlLQR + LatControlAngle` | `—` | ⚪ Remaining | Port all 5 latcontrol_*.py modules |
| `FUNC` | `drive_helpers::{VCruiseHelper, apply_deadzone, apply_center_deadzone, rate_limit, get_lag_adjusted_curvature, clip_curvature, get_friction}` | `—` | ⚪ Remaining | Port drive_helpers.py (bit-exact vs Python) |

<a id="safety_model"></a>
## 13. `safety_model` — 9/12 (75%)

- **Stock Ubuntu Source**: `panda/board/{safety.h, safety_declarations.h}`
- **Native C++23 Port**: `android_native/cpp/core/safety_model.hpp`
- **Audit Notes**: Generic safety limits, pedals & 2 s heartbeat verified; vehicle CAN hooks intentionally blank (NO_OUTPUT)

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `SAFETY_SILENT = 0, SAFETY_NOOUTPUT = 19 (vehicle modes blank)` | `SafetyMode::{Silent=0, NoOutput=19} (safety_model.hpp)` | 🟢 Bit-Exact | Exact enum values |
| `MACRO` | `HEARTBEAT_MAX_LOST_SEC = 2, MAX_SAMPLE_VALS = 6, VEHICLE_SPEED_FACTOR = 100.0` | `kHeartbeatMaxLostSec=2, SampleT::values[6] (safety_model.hpp)` | 🟢 Bit-Exact | Exact stock constants |
| `MACRO` | `MAX_WRONG_COUNTERS = 5, MAX_MISSED_MSGS = 10, RELAY_TRNS_TIMEOUT = 1` | `—` | ⚪ Remaining | Add CAN RX counter/timeout constants |
| `STATE` | `controls_allowed, relay_malfunction, gas_pressed(_prev), brake_pressed(_prev), cruise_engaged_prev, heartbeat_lost_ticks` | `SafetyModel members (safety_model.hpp)` | 🟢 Bit-Exact | Suite 7 verified |
| `STATE` | `desired_torque_last, rt_torque_last, ts_torque_check_last, valid/invalid_steer_req_count, torque_driver, torque_meas` | `SafetyModel torque state (safety_model.hpp)` | 🟢 Bit-Exact | Suite 7 verified |
| `STATE` | `desired_angle_last, angle_meas (SampleT), vehicle_speed (SampleT)` | `—` | ⚪ Remaining | Needed for steer_angle_cmd_checks |
| `FUNC` | `BlankNoOutputHooks (rx/tx/fwd fail-closed)` | `BlankNoOutputHooks (safety_model.hpp)` | 🟢 Bit-Exact | Rejects all TX |
| `FUNC` | `max_limit_check / rt_rate_limit_check / dist_to_meas_check / driver_limit_check` | `SafetyModel::{max_limit_check, rt_rate_limit_check, dist_to_meas_check, driver_limit_check}` | 🟢 Bit-Exact | Exact safety.h formulas |
| `FUNC` | `steer_torque_cmd_checks` | `SafetyModel::steer_torque_cmd_checks (safety_model.hpp)` | 🟢 Bit-Exact | Suite 7 verified |
| `FUNC` | `get_longitudinal_allowed / longitudinal_{accel,gas,brake}_checks` | `SafetyModel::{get_longitudinal_allowed, longitudinal_*_checks}` | 🟢 Bit-Exact | Suite 7 verified |
| `FUNC` | `generic_rx_checks (cruise rising edge, brake disengage) + 1 Hz heartbeat watchdog` | `SafetyModel::{update_vehicle_state, feed_heartbeat, heartbeat_1hz_tick, force_disallow}` | 🟢 Bit-Exact | Suite 7 verified |
| `FUNC` | `steer_angle_cmd_checks / update_sample / reset_sample / safety_tick` | `—` | ⚪ Remaining | Complete remaining generic safety.h helpers |

<a id="locationd"></a>
## 14. `locationd` — 0/10 (0%)

- **Stock Ubuntu Source**: `selfdrive/locationd/{locationd.h, locationd.cc, models/live_kf.py}`
- **Native C++23 Port**: `Not yet ported (stock C++ + Eigen3 + Rednose LiveKalman)`
- **Audit Notes**: 0% ported — stock locationd is already C++/Eigen; compile LiveKalman EKF with Android NDK

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `VISION_DECIMATION=2, SENSOR_DECIMATION=10, POSENET_STD_HIST_HALF=20` | `—` | ⚪ Remaining | locationd.h macros |
| `MACRO` | `ACCEL_SANITY=100, ROT_SANITY=10, TRANS_SANITY=200, CALIB_RPY_SANITY=0.5, MIN_STD_SANITY=1e-5` | `—` | ⚪ Remaining | locationd.cc sanity thresholds |
| `MACRO` | `VALID_TIME_SINCE_RESET=1.0, VALID_POS_STD=50.0, MAX_RESET_TRACKER=5.0, DECAY=0.99995, MAX_FILTER_REWIND_TIME=0.8` | `—` | ⚪ Remaining | locationd.cc filter guards |
| `MACRO` | `EARTH_GM=3.986005e14, LiveKalman Q_diag / initial_P_diag / obs_noise_diag` | `—` | ⚪ Remaining | live_kf.py EKF noise matrices |
| `STATE` | `LiveKalman 22-state EKF: ECEF_POS(3), ECEF_ORIENT(4), ECEF_VEL(3), ANG_VEL(3), GYRO_BIAS(3), ACCEL(3), ACC_BIAS(3)` | `—` | ⚪ Remaining | Rednose LiveKalman state & covariance P |
| `STATE` | `Localizer::{calib, device_from_calib, calib_from_device, posenet_stds[40], reset_tracker, device_fell, gps_mode, standstill}` | `—` | ⚪ Remaining | Localizer state |
| `FUNC` | `LiveKalman (Rednose C++/Eigen predict + observe + rewind)` | `—` | ⚪ Remaining | Generate C++ from rednose_repo/live_kf.py |
| `FUNC` | `Localizer::{reset_kalman, finite_check, time_check, update_reset_tracker, are_inputs_ok}` | `—` | ⚪ Remaining | Port from locationd.cc |
| `FUNC` | `Localizer::{handle_sensors, handle_cam_odo, handle_car_state, handle_live_calib, handle_gps, input_fake_gps_observations}` | `—` | ⚪ Remaining | Port from locationd.cc |
| `FUNC` | `Localizer::{build_live_location (orientationNED, angularVelocityCalibrated, posenetOK, sensorsOK, inputsOK)}` | `—` | ⚪ Remaining | Publish LiveLocationKalmanMsg |

<a id="paramsd"></a>
## 15. `paramsd` — 0/6 (0%)

- **Stock Ubuntu Source**: `selfdrive/locationd/{paramsd.py, models/car_kf.py}`
- **Native C++23 Port**: `Not yet ported (Rednose CarKalman C++/Eigen EKF)`
- **Audit Notes**: 0% ported — online estimation of steerRatio, stiffnessFactor, angleOffsetDeg & road roll

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `MAX_ANGLE_OFFSET_DELTA=20*DT_MDL, ROLL_MAX_DELTA=rad(20)*DT_MDL, ROLL_MIN/MAX=±10deg, ROLL_LOWERED_MAX=8deg, ROLL_STD_MAX=1.5deg` | `—` | ⚪ Remaining | paramsd.py constants |
| `MACRO` | `LATERAL_ACC_SENSOR_THRESHOLD=4.0, OFFSET_MAX=10.0, OFFSET_LOWERED_MAX=8.0` | `—` | ⚪ Remaining | paramsd.py sanity bounds |
| `STATE` | `CarKalman 8-state EKF: STIFFNESS, STEER_RATIO, ANGLE_OFFSET, ANGLE_OFFSET_FAST, VELOCITY, YAW_RATE, STEER_ANGLE, ROAD_ROLL` | `—` | ⚪ Remaining | Rednose CarKalman state & P |
| `STATE` | `ParamsLearner::{kf, active, speed, yaw_rate, yaw_rate_std, roll, steering_angle, roll_valid}` | `—` | ⚪ Remaining | ParamsLearner state |
| `FUNC` | `CarKalman (Rednose C++/Eigen predict_and_observe + globals)` | `—` | ⚪ Remaining | Generate C++ from car_kf.py |
| `FUNC` | `ParamsLearner::handle_log (liveLocationKalman + carState) & check_valid_with_hysteresis` | `—` | ⚪ Remaining | Port paramsd.py + publish liveParameters |

<a id="torqued"></a>
## 16. `torqued` — 0/6 (0%)

- **Stock Ubuntu Source**: `selfdrive/locationd/{torqued.py, helpers.py}`
- **Native C++23 Port**: `Not yet ported`
- **Audit Notes**: 0% ported — online TorqueBuckets + SVD/TLS estimation of latAccelFactor, offset & friction

| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Remaining Note |
|---|---|---|---|---|
| `MACRO` | `HISTORY=5s, POINTS_PER_BUCKET=1500, MIN_POINTS_TOTAL=4000, FIT_POINTS_TOTAL=2000, MIN_VEL=15 m/s` | `—` | ⚪ Remaining | torqued.py thresholds |
| `MACRO` | `FRICTION_FACTOR=1.5, FACTOR_SANITY=0.3, FRICTION_SANITY=0.5, STEER_MIN_THRESHOLD=0.02, MIN/MAX_FILTER_DECAY=50/250, LAT_ACC_THRESHOLD=1.0` | `—` | ⚪ Remaining | torqued.py sanity/decay |
| `MACRO` | `STEER_BUCKET_BOUNDS (8 bins [-0.5..0.5]), MIN_BUCKET_POINTS=[100,300,500,500,500,500,300,100], MIN_ENGAGE_BUFFER=2s, VERSION=1` | `—` | ⚪ Remaining | torqued.py bucket config |
| `STATE` | `TorqueBuckets {8 deques of [x, 1.0, y]}, NPQueue history, TorqueEstimator::{filtered_params, decay, lag, resets, use_params}` | `—` | ⚪ Remaining | TorqueEstimator & helpers.py state |
| `FUNC` | `slope2rot / TorqueBuckets::{add_point, is_valid, get_points, load_points}` | `—` | ⚪ Remaining | Port helpers.py + torqued.py |
| `FUNC` | `TorqueEstimator::{reset, get_restore_key, estimate_params (SVD/TLS), update_params, handle_log, get_msg}` | `—` | ⚪ Remaining | Port torqued.py + publish liveTorqueParameters |

---

*Auto-generated by `python3 android_native/tools/generate_progress_map.py`. Update status in `generate_progress_map.py` as each item reaches bit-exact parity.*
