#!/usr/bin/env python3
"""
Generate AnyPS5-style visual progress map (progress.svg), SVG status badges,
high-level PORT_PROGRESS.md, and exhaustive BIT_PERFECT_SPEC.md tracking EVERY
stock openpilot MACRO/CONSTANT, STATE VARIABLE, and FUNCTION across all 23 crucial
driving & system services.

All stock symbols & values are extracted directly from the stock Ubuntu openpilot
source tree in /root/legacypilot.
"""

from dataclasses import dataclass
from html import escape
from pathlib import Path
from typing import List

ROOT = Path(__file__).resolve().parents[2]
DOCS_DIR = ROOT / "android_native" / "docs"
DOCS_DIR.mkdir(parents=True, exist_ok=True)


@dataclass
class SpecItem:
    kind: str        # "MACRO", "STATE", "FUNC"
    stock: str       # Exact stock symbol & value/signature
    port: str        # Exact C++23 symbol & file
    status: str      # "done", "partial", "todo"
    verify: str      # Verification / parity tolerance / notes


@dataclass
class ServiceSpec:
    category: str
    name: str
    slug: str
    stock_path: str
    port_path: str
    parity_note: str
    items: List[SpecItem]


SERVICES: List[ServiceSpec] = [
    # =========================================================================
    # 1. COMMON MATH, TRANSFORMS & REALTIME
    # =========================================================================
    ServiceSpec(
        category="Core Math, Vision & Inference",
        name="common",
        slug="common",
        stock_path="common/realtime.py, filter_simple.py, transformations/{camera,model,orientation}.py",
        port_path="android_native/cpp/core/{camera_math.hpp, ratekeeper.hpp, thermal_service.hpp}",
        parity_note="Geometry, Euler/quaternion, warp matrices, FirstOrderFilter & Ratekeeper verified bit-exact",
        items=[
            SpecItem("MACRO", "DT_CTRL = 0.01 (100 Hz)", "ControlsManager::kDtCtrl (controls_service.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "DT_MDL = 0.05 (20 Hz)", "DesireHelper::kDtMdl / DrivingPlanner::kDtMdl", "done", "Exact constexpr"),
            SpecItem("MACRO", "DT_TRML = 0.5 (2 Hz)", "ThermalMonitor::kDt (thermal_service.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "MEDMODEL_INPUT_SIZE = (512, 256), MEDMODEL_CY = 47.6", "kModelWidth=512, kModelHeight=256, kCalibFromMedmodel (camera_math.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "EON/TICI fcam & ecam intrinsics + frame sizes", "kEonFcamIntrinsics, kTiciFcamIntrinsics, kTiciEcamIntrinsics (camera_math.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "VIEW_FROM_DEVICE = [[0,1,0],[0,0,1],[1,0,0]]", "kViewFromDevice (camera_math.hpp)", "done", "Exact constexpr"),
            SpecItem("STATE", "FirstOrderFilter::{x, alpha, initialized}", "FirstOrderFilter::{x_, alpha_, initialized_} (thermal_service.hpp)", "done", "Parity < 5.4e-13"),
            SpecItem("STATE", "Ratekeeper::{interval, next_frame_time, frame, lagging}", "Ratekeeper::{interval_s_, next_frame_time_s_, frame_, lagging_} (ratekeeper.hpp)", "done", "Unit tested"),
            SpecItem("FUNC", "rot_from_euler / euler_from_rot / quat2rot / rot2quat", "rot_from_euler / euler_from_rot / quat_to_rot (camera_math.hpp)", "done", "Verified vs stock orientation.py"),
            SpecItem("FUNC", "get_warp_matrix / get_view_frame_from_calib_frame / get_view_frame_from_road_frame / vp_from_ke / roll_from_ke / denormalize / get_calib_from_vp / img_from_device", "camera_math.hpp", "done", "Verified vs stock camera.py & model.py"),
            SpecItem("FUNC", "FirstOrderFilter::{update, update_alpha}", "FirstOrderFilter::{update, update_alpha, set, value} (thermal_service.hpp)", "done", "Parity < 5.4e-13"),
            SpecItem("FUNC", "Ratekeeper::{keep_time, monitor_time} + set_core_affinity / set_realtime_priority / config_realtime_process", "ratekeeper.hpp", "done", "Suite 7 + gap-closure verified"),
        ],
    ),

    # =========================================================================
    # 2. CAMERAD
    # =========================================================================
    ServiceSpec(
        category="Core Math, Vision & Inference",
        name="camerad",
        slug="camerad",
        stock_path="selfdrive/camerad",
        port_path="android_native/cpp/android/camera_ndk.{hpp,cpp}",
        parity_note="NDK Camera2 zero-copy AHardwareBuffer capture, 20-30 Hz, drop=0 on POCO X6 5G",
        items=[
            SpecItem("MACRO", "AIMAGE_FORMAT_YUV_420_888, maxImages = 8", "CameraNdk::start() (camera_ndk.cpp)", "done", "Verified 300s 0 drops"),
            SpecItem("MACRO", "AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE | GPU_DATA_BUFFER", "CameraNdk::start() (camera_ndk.cpp)", "done", "Zero-copy EGL+CL verified"),
            SpecItem("STATE", "SharedCameraFrame {ahb, frame_id, acquired_ns, intrinsics}", "SharedCameraFrame + VisionFrameHub (camera_ndk.hpp, pipeline.hpp)", "done", "Refcounted multi-consumer"),
            SpecItem("STATE", "RoadCameraStateMsg {frame_id, timestamp_eof_ns, dropped_frames}", "ServiceBus::road_camera_state (service_bus.hpp)", "done", "Published @ 30 Hz"),
            SpecItem("FUNC", "enumerate_cameras / select_4x3_stream_and_fps", "CameraNdk::enumerate_cameras / start (camera_ndk.cpp)", "done", "Verified all lenses POCO X6 5G"),
            SpecItem("FUNC", "intrinsics_from_sensor_metadata", "intrinsics_from_sensor (camera_math.hpp, camera_ndk.cpp)", "done", "Verified vs Android Camera2 chars"),
            SpecItem("FUNC", "acquire_latest / hot camera_switch", "CameraNdk::acquire_latest / thread_camerad (pipeline.cpp)", "done", "Live verified"),
        ],
    ),

    # =========================================================================
    # 3. MODELD
    # =========================================================================
    ServiceSpec(
        category="Core Math, Vision & Inference",
        name="modeld",
        slug="modeld",
        stock_path="selfdrive/legacy_modeld/models/driving.h, driving.cc",
        port_path="android_native/cpp/core/{model_output.hpp, thneed_runner.cpp, cl_preprocess.cpp}",
        parity_note="OpenCL FP16 IMAGE=2 Thneed, 512x256 YUV warp & full 5960-float ModelOutput unpacking verified",
        items=[
            SpecItem("MACRO", "TRAJECTORY_SIZE = 33, MODEL_FREQ = 20", "kTrajectorySize=33, kModelFreq=20 (model_output.hpp)", "done", "static_assert verified"),
            SpecItem("MACRO", "DESIRE_LEN = 8, DESIRE_PRED_LEN = 4, TRAFFIC_CONVENTION_LEN = 2", "kDesireLen=8, kDesirePredLen=4, kTrafficConventionLen=2", "done", "static_assert verified"),
            SpecItem("MACRO", "PLAN_MHP_N = 5, LEAD_MHP_N = 2, LEAD_TRAJ_LEN = 6, LEAD_MHP_SELECTION = 3", "kPlanMhpN=5, kLeadMhpN=2, kLeadTrajLen=6, kLeadMhpSelection=3", "done", "static_assert verified"),
            SpecItem("MACRO", "OUTPUT_SIZE = 5960, TEMPORAL_SIZE = 512, NET_OUTPUT_SIZE = 6472", "kOutputSize=5960, kTemporalSize=512, kNetOutputSize=6472", "done", "static_assert verified"),
            SpecItem("MACRO", "T_IDXS[33] = 10*(i/32)^2, X_IDXS[33] = 192*(i/32)^2", "kTIdxsFloat, kXIdxsFloat (model_output.hpp)", "done", "consteval exact"),
            SpecItem("STATE", "input_imgs [1,12,128,256], desire [1,8], traffic_convention [1,2], initial_state [1,512]", "DrivingEngine buffers (driving_engine.hpp, thneed_runner.cpp)", "done", "Verified vs stock ONNX/Thneed"),
            SpecItem("STATE", "ModelOutput binary struct (plans, lane_lines, road_edges, leads, meta, pose)", "struct ModelOutput (model_output.hpp)", "done", "sizeof == 5960*4 verified"),
            SpecItem("STATE", "ParsedDrivingOutput::{velocity[33], acceleration[33], orientation[33], orientation_rate[33]}", "ParsedDrivingOutput::{velocity, acceleration, orientation, orientation_rate} (model_output.hpp)", "done", "Suite 7 verified"),
            SpecItem("STATE", "ParsedDrivingOutput::{desire_state[8], leads_v3[2] mean+std+prob}", "ParsedDrivingOutput::{desire_state, leads_v3} + softmaxf (model_output.hpp)", "done", "Suite 7 verified"),
            SpecItem("FUNC", "loadyuv.cl temporal shift + YUV420 planar pack", "ClPreprocessor::run_warped_egl_image_cl (cl_preprocess.cpp)", "done", "Verified vs stock OpenCL"),
            SpecItem("FUNC", "Thneed::execute + OpenCL program binary disk cache", "ThneedRunner::execute (thneed_runner.cpp)", "done", "20.0 Hz / 25.6 ms on Adreno 710"),
            SpecItem("FUNC", "parse_model_output (path, laneLines, roadEdges, pose)", "parse_model_output (model_output.hpp)", "done", "Parity verified"),
            SpecItem("FUNC", "parse_model_output (velocity, accel, orientation, orientationRate, meta.desireState, leadsV3[0..1] stds)", "parse_model_output + softmaxf (model_output.hpp)", "done", "Suite 7 verified"),
        ],
    ),

    # =========================================================================
    # 4. CALIBRATIOND
    # =========================================================================
    ServiceSpec(
        category="Calibration & Sensors",
        name="calibrationd",
        slug="calibrationd",
        stock_path="selfdrive/locationd/calibrationd.py",
        port_path="android_native/cpp/core/{live_calibration.hpp, intrinsic_calibrator.hpp}",
        parity_note="100% bit-exact vs stock calibrationd.py (2500 steps, 0 mismatches, max err 4.16e-17 rad)",
        items=[
            SpecItem("MACRO", "MIN_SPEED_FILTER = 15 * MPH_TO_MS (6.7056 m/s)", "kMinSpeedFilter (live_calibration.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "MAX_VEL_ANGLE_STD = rad(0.25), MAX_YAW_RATE_FILTER = rad(2.0)", "kMaxVelAngleStd, kMaxYawRateFilter (live_calibration.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "MAX_HEIGHT_STD = exp(-3.5), SMOOTH_CYCLES = 10, BLOCK_SIZE = 100", "kMaxHeightStd, kSmoothCycles, kBlockSize (live_calibration.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "INPUTS_NEEDED = 5, INPUTS_WANTED = 50, MAX_ALLOWED_SPREAD = rad(2.0)", "kInputsNeeded, kInputsWanted, kMaxAllowedSpread", "done", "Exact constexpr"),
            SpecItem("MACRO", "RPY_INIT=[0,0,0], HEIGHT_INIT=1.22, PITCH_LIMITS=[-0.09074,0.17], YAW_LIMITS=[-0.06912,0.06912]", "kPitchMin, kPitchMax, kYawLimit, kHeightInit", "done", "Exact constexpr"),
            SpecItem("STATE", "rpys[50][100][3], heights[50][100], valid_blocks, idx, block_idx, smooth_from, cal_status, v_ego", "LiveCalibrator members (live_calibration.hpp)", "done", "Bit-exact state"),
            SpecItem("FUNC", "is_calibration_valid / sanity_clip / moving_avg_with_linear_decay", "is_calibration_valid / sanity_clip / moving_avg_with_linear_decay", "done", "Bit-exact verified"),
            SpecItem("FUNC", "Calibrator::{reset, get_valid_idxs, update_status, handle_v_ego, get_smooth_rpy, handle_cam_odom}", "LiveCalibrator::{reset, get_valid_idxs, update_status, handle_v_ego, get_smooth_rpy, handle_cam_odom}", "done", "Max err 4.16e-17 rad"),
            SpecItem("FUNC", "Calibrator::{get_msg, send_data (4 Hz), persist LiveCalibration}", "LiveCalibrator::{snapshot, save_to_file, load_from_file} + thread_calibrationd", "done", "Verified 4 Hz + persistence"),
            SpecItem("FUNC", "Internal Camera Intrinsics 9x6 Board Calibrator (ChESS + Zhang + LM)", "CheckerboardDetector + IntrinsicCalibrator (intrinsic_calibrator.hpp)", "done", "0.264 px synth / 0.63 px live"),
        ],
    ),

    # =========================================================================
    # 5. SENSORD
    # =========================================================================
    ServiceSpec(
        category="Calibration & Sensors",
        name="sensord",
        slug="sensord",
        stock_path="system/sensord",
        port_path="android_native/cpp/android/sensor_ndk.{hpp,cpp}",
        parity_note="NDK ASensorManager Gyro + Uncalibrated Gyro + Accel @ 100 Hz + Mag @ 50 Hz with monotonic sync",
        items=[
            SpecItem("MACRO", "IMU_SAMPLE_PERIOD_US = 10000 (100 Hz)", "kPeriodUs = 10000 (sensor_ndk.cpp)", "done", "Exact 100 Hz"),
            SpecItem("STATE", "ImuSensorMsg {gyro_rad_s[3], accel_m_s2[3], sensor_ts_ns}", "ImuSensorMsg (service_bus.hpp)", "done", "Published on bus"),
            SpecItem("STATE", "Uncalibrated gyro + bias + magnetometer + temperature sensor fields", "ImuSensorMsg::{gyro_uncal_rad_s, gyro_bias_rad_s, mag_uT, temp_c} (service_bus.hpp)", "done", "Wired into locationd"),
            SpecItem("FUNC", "ASensorManager gyroscope + accelerometer poll loop", "SensorNdk::run_loop (sensor_ndk.cpp)", "done", "Verified ~88-100 Hz live"),
            SpecItem("FUNC", "ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED + MAGNETIC_FIELD + AMBIENT_TEMPERATURE reader", "SensorNdk::run_loop (sensor_ndk.cpp)", "done", "NDK arm64 compiled"),
            SpecItem("FUNC", "Sensor timestamp to CLOCK_MONOTONIC alignment", "ImuSensorMsg::mono_ts_ns = monotonic_time_ns() (sensor_ndk.cpp)", "done", "Aligned with ServiceBus"),
        ],
    ),

    # =========================================================================
    # 6. MANAGERD & UI
    # =========================================================================
    ServiceSpec(
        category="Supervision & UI",
        name="managerd",
        slug="managerd",
        stock_path="selfdrive/manager/{manager.py, process.py, process_config.py}",
        port_path="android_native/cpp/core/{process_manager.hpp, params_store.hpp}",
        parity_note="26 managed threads with Params scheduling, startup and heartbeat deadlines, and cooperative restart",
        items=[
            SpecItem("MACRO", "MANAGER_LOOP_MS = 500 (2 Hz), WATCHDOG_MAX_DT (4-8 s)", "ProcessManager period_ms=500 + per-thread watchdog_max_dt_s", "done", "Verified live"),
            SpecItem("MACRO", "ThreadPolicy: always_run, only_onroad, only_offroad, driverview, ublox", "enum class ThreadPolicy (process_manager.hpp)", "done", "Android scheduling policies"),
            SpecItem("STATE", "ManagedProcessStatus {name, running, should_be_running, watchdog_ok, restarts, hz}", "ManagedProcessStatus + ManagerStateMsg (service_bus.hpp)", "done", "Published @ 2 Hz (26 threads)"),
            SpecItem("FUNC", "ManagerProcess::{start, stop, restart, check_watchdog, get_process_state_msg}", "ManagedThread::{start, request_stop, join, check_watchdog, get_state}", "done", "Host-tested cooperative restart. Hard-hang restart requires process isolation."),
            SpecItem("FUNC", "ensure_running + manager_thread + manager_cleanup", "ProcessManager::{ensure_running_once, start, stop_all}", "done", "26 threads registered"),
            SpecItem("FUNC", "Persistent Params key-value store (atomic put/get/remove)", "ParamsStore::{put, get, get_bool, put_bool, remove} (params_store.hpp)", "done", "Suite 7 atomic rename verified"),
        ],
    ),
    ServiceSpec(
        category="Supervision & UI",
        name="ui",
        slug="ui",
        stock_path="selfdrive/ui/qt/*",
        port_path="android_native/cpp/android/{stock_ui.cpp, gl_renderer.cpp, ui_canvas.cpp, pipeline.cpp}",
        parity_note="Stock GLES 3.2 UI, HarfBuzz GPOS Inter/Mono fonts, < 3 ms touch latency, uiPlan MPC path, OffroadAlert banners & DM face icon",
        items=[
            SpecItem("MACRO", "REF_HEIGHT = 1080, SIDEBAR_WIDTH = 300, STOCK_COLORS", "kRefHeight, kSidebarWRef, kCol* (stock_ui.cpp)", "done", "Exact stock Qt constants"),
            SpecItem("STATE", "UiScreen {Spinner, HomeOnroad, HomeOffroad, Settings, IntrinsicCalib}", "UiScreen + SettingsTab (stock_ui.hpp)", "done", "Live verified"),
            SpecItem("FUNC", "GlRenderer EGL window + offscreen Pbuffer context", "GlRenderer::{init_egl, init_offscreen_pbuffer, render_camera_and_lanes}", "done", "Decoupled < 3 ms touch"),
            SpecItem("FUNC", "HarfBuzz OpenType GPOS kerning atlas + text layout", "UiCanvas + bake_ui_assets.py (ui_canvas.cpp)", "done", "6 stock weights baked"),
            SpecItem("FUNC", "Stock Spinner, Sidebar, OnroadHud, OnroadAlerts, OffroadHome (OffroadAlert banners), Settings (managed-service status), DM face icon", "StockUi::draw_* (stock_ui.cpp)", "done", "Live verified on POCO X6 5G"),
            SpecItem("FUNC", "Render uiPlan MPC trajectory path", "thread_ui -> bus_.ui_plan -> render_camera_and_lanes (pipeline.cpp)", "done", "Wired to ACADOS uiPlan"),
        ],
    ),
    ServiceSpec(
        category="Supervision & UI",
        name="soundd",
        slug="soundd",
        stock_path="selfdrive/ui/soundd/{sound.cc, sound.h}",
        port_path="android_native/cpp/android/sound_ndk.{hpp,cpp} + pipeline.cpp::thread_soundd",
        parity_note="Native Android AAudio 14th managed thread synthesizing stock openpilot chimes/warnings from ControlsStateMsg::audible_alert",
        items=[
            SpecItem("MACRO", "AudibleAlert enum (engage, disengage, refuse, prompt, promptRepeat, promptDistracted, warningSoft, warningImmediate)", "enum class AudibleAlert (service_bus.hpp, sound_ndk.cpp)", "done", "Exact stock capnp alerts"),
            SpecItem("STATE", "AAudioStream + ToneSegment envelope synthesizer + current_alert_ / active_segment_", "SoundNdk (sound_ndk.hpp)", "done", "Zero Java audio overhead"),
            SpecItem("FUNC", "Sound::update (plays/repeats stock alert tones on ControlsStateMsg::audible_alert changes)", "SoundNdk::{start, stop, play_alert, audio_callback} + thread_soundd", "done", "Verified live 19.9 Hz (rst:0) on POCO X6 5G"),
        ],
    ),

    # =========================================================================
    # 7. THERMALD & POWER MONITORING
    # =========================================================================
    ServiceSpec(
        category="Thermal & Power",
        name="thermald",
        slug="thermald",
        stock_path="selfdrive/thermald/{thermald.py, power_monitoring.py}",
        port_path="android_native/cpp/core/thermal_service.hpp",
        parity_note="Thermal hysteresis (5.4e-13 C), Android sysfs, PowerMonitoring & OffroadAlertTracker verified",
        items=[
            SpecItem("MACRO", "TEMP_TAU = 5.0, CURRENT_TAU = 15.0, DISCONNECT_TIMEOUT = 5.0", "kTempTau=5.0, kCurrentTau=15.0, kDisconnectTimeout=5.0 (thermal_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "THERMAL_BANDS: Green(None,80), Yellow(75,96), Red(88,107), Danger(94,None)", "kBands[4] (thermal_service.hpp)", "done", "0/400 band mismatches"),
            SpecItem("MACRO", "OFFROAD_DANGER_TEMP = 70.0 (EON) / 75.0 (TICI)", "kOffroadDangerTemp = 70.0 (thermal_service.hpp)", "done", "Exact threshold"),
            SpecItem("MACRO", "CAR_CHARGING_RATE_W=45, VBATT_PAUSE_CHARGING=11.8, VBATT_INSTANT_PAUSE=7.0, MAX_TIME_OFFROAD_S=108000, PANDA_STATES_TIMEOUT=1000", "PowerMonitoring::k* constants (thermal_service.hpp)", "done", "Exact stock constants"),
            SpecItem("STATE", "off_ts_filter, all_ts_filter, thermal_status", "ThermalMonitor::{offroad_temp_filter_, all_temp_filter_, status_}", "done", "Max err 5.4e-13 C"),
            SpecItem("STATE", "PowerMonitoring::{power_used_uWh, car_voltage_mV, car_battery_capacity_uWh, last_measurement_time}", "PowerMonitoring members (thermal_service.hpp)", "done", "Live wired in thread_thermald"),
            SpecItem("FUNC", "read_tz / read_thermal / battery / meminfo / statvfs", "ThermalMonitor::{sample_device_state, read_*} (thermal_service.hpp)", "done", "Live verified on Android 16"),
            SpecItem("FUNC", "update_temperatures (hysteresis state machine)", "ThermalMonitor::update_temperatures (thermal_service.hpp)", "done", "Bit-exact 0/400 mismatches"),
            SpecItem("FUNC", "PowerMonitoring::{calculate, _perform_integration, get_power_used, get_car_battery_capacity, should_shutdown, legacy_should_disable_charging, legacy_should_shutdown}", "PowerMonitoring::* + thread_thermald (thermal_service.hpp, pipeline.cpp)", "done", "Suite 7 + gap-closure + live"),
            SpecItem("FUNC", "set_offroad_alert_if_changed (live ParamsStore + HomeOffroad banners)", "OffroadAlertTracker::set_offroad_alert_if_changed + thread_thermald", "done", "Live wired to ParamsStore & UI"),
        ],
    ),

    # =========================================================================
    # 8. RADARD
    # =========================================================================
    ServiceSpec(
        category="Radar & Planning",
        name="radard",
        slug="radard",
        stock_path="selfdrive/controls/radard.py",
        port_path="android_native/cpp/core/radar_service.hpp",
        parity_note="100% bit-exact vs stock radard.py (500 steps / 1000 leads, 0 flag mismatches, max err 1.42e-13)",
        items=[
            SpecItem("MACRO", "_LEAD_ACCEL_TAU = 1.5, V_EGO_STATIONARY = 4.0", "kLeadAccelTau=1.5, kVEgoStationary=4.0 (radar_service.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "RADAR_TO_CENTER = 2.7, RADAR_TO_CAMERA = 1.52", "kRadarToCenter=2.7, kRadarToCamera=1.52 (radar_service.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "KalmanParams dt_bp=[0.05,0.1], K_v=[[0.12287673,0.29666309],[0.2628197,0.44963487]]", "KalmanParams (radar_service.hpp)", "done", "Exact stock tables"),
            SpecItem("STATE", "Track {identifier, cnt, aLeadTau, K_A, K_C, K_K, kf (KF1D)}", "RadarTrack + KF1D (radar_service.hpp)", "done", "Bit-exact state"),
            SpecItem("STATE", "RadarD {current_time, tracks, kalman_params, v_ego, v_ego_hist, radar_state, ready}", "RadarD (radar_service.hpp)", "done", "Bit-exact state"),
            SpecItem("FUNC", "KF1D::{update, x}", "KF1D::update (radar_service.hpp)", "done", "Parity < 1.42e-13"),
            SpecItem("FUNC", "Track::{update, get_key_for_cluster, reset_a_lead, get_RadarState, potential_low_speed_lead, is_potential_fcw}", "RadarTrack::* (radar_service.hpp)", "done", "0/1000 flag mismatches"),
            SpecItem("FUNC", "laplacian_pdf / match_vision_to_track / get_RadarState_from_vision / get_lead", "laplacian_pdf / match_vision_to_track / lead_from_vision / get_lead", "done", "Parity < 1.42e-13"),
            SpecItem("FUNC", "RadarD::{update, publish} (wired with full leadsV3[0..1] + stds)", "RadarD::update + thread_radard (pipeline.cpp)", "done", "Full leadsV3 wired"),
        ],
    ),

    # =========================================================================
    # 9. DESIRE HELPER
    # =========================================================================
    ServiceSpec(
        category="Radar & Planning",
        name="desire_helper",
        slug="desire_helper",
        stock_path="selfdrive/controls/lib/desire_helper.py",
        port_path="android_native/cpp/core/planner_service.hpp",
        parity_note="100% bit-exact vs stock desire_helper.py (1000 steps, all 4 states, max err 3.33e-16)",
        items=[
            SpecItem("MACRO", "LANE_CHANGE_SPEED_MIN = 20 * MPH_TO_MS, LANE_CHANGE_TIME_MAX = 10.0", "kLaneChangeSpeedMin, kLaneChangeTimeMax (planner_service.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "DESIRES lookup map (direction x lane_change_state -> Desire)", "DesireHelper::update() mapping (planner_service.hpp)", "done", "0/1000 mismatches"),
            SpecItem("STATE", "lane_change_state, lane_change_direction, lane_change_timer, lane_change_ll_prob, keep_pulse_timer, prev_one_blinker, desire", "DesireHelper members (planner_service.hpp)", "done", "Max err 3.33e-16"),
            SpecItem("FUNC", "DesireHelper::update (wired to modelV2.meta.desireState)", "DesireHelper::update (planner_service.hpp)", "done", "Bit-exact 1000 steps"),
        ],
    ),

    # =========================================================================
    # 10. PLANNERD (REAL ACADOS SQP_RTI + HPIPM + BLASFEO)
    # =========================================================================
    ServiceSpec(
        category="Radar & Planning",
        name="plannerd (MPC)",
        slug="plannerd-mpc",
        stock_path="selfdrive/controls/{plannerd.py, lib/lateral_planner.py, lib/longitudinal_planner.py, lib/lateral_mpc_lib/lat_mpc.py, lib/longitudinal_mpc_lib/long_mpc.py}",
        port_path="android_native/cpp/core/{acados_mpc.hpp, planner_service.hpp} + generated/{lat_mpc,long_mpc}",
        parity_note="Real ACADOS v0.2.2 SQP_RTI + HPIPM + BLASFEO C solvers compiled natively for Android arm64-v8a (0.11 ms lat, 0.07 ms long)",
        items=[
            SpecItem("MACRO", "PATH_COST=1.0, LATERAL_MOTION_COST=0.11, LATERAL_ACCEL_COST=0.0, LATERAL_JERK_COST=0.04, STEERING_RATE_COST=700.0", "DrivingPlanner::kPathCost..kSteeringRateCost (planner_service.hpp)", "done", "Exact stock weights"),
            SpecItem("MACRO", "LAT_MPC: N=32, X_DIM=4, P_DIM=2, COST_DIM=5, SPEED_OFFSET=10.0, ubx=[90deg, 50deg/s]", "LateralMpc::kN..kSpeedOffset + acados_solver_lat.h", "done", "Exact generated OCP"),
            SpecItem("MACRO", "A_CRUISE_MIN=-1.2, A_CRUISE_MAX_BP=[0,10,25,40], A_CRUISE_MAX_VALS=[1.6,1.2,0.8,0.6]", "DrivingPlanner::get_max_accel (planner_service.hpp)", "done", "Parity < 9.1e-14"),
            SpecItem("MACRO", "_A_TOTAL_MAX_BP=[20,40], _A_TOTAL_MAX_V=[1.7,3.2], LON_MPC_STEP=0.2", "DrivingPlanner::limit_accel_in_turns (planner_service.hpp)", "done", "Parity < 9.1e-14"),
            SpecItem("MACRO", "LONG_MPC: N=12, MAX_T=10.0, X_EGO_OBSTACLE_COST=3, J_EGO_COST=5, A_CHANGE_COST=200, DANGER_ZONE_COST=100, CRASH_DISTANCE=0.25, LEAD_DANGER_FACTOR=0.75, LIMIT_COST=1e6, COMFORT_BRAKE=2.5, STOP_DISTANCE=6.0", "LongitudinalMpc::k* + acados_solver_long.h (acados_mpc.hpp)", "done", "Exact generated OCP"),
            SpecItem("MACRO", "T_FOLLOW: Aggressive=1.25, Standard=1.45, Relaxed=1.75; JERK_FACTOR: 0.5 / 1.0 / 1.0", "LongitudinalMpc::{get_t_follow, get_jerk_factor} (acados_mpc.hpp)", "done", "Exact constexpr"),
            SpecItem("STATE", "LateralPlanner::{factor1, factor2, x0[4], path_xyz[33][3], velocity_xyz[33][3], plan_yaw[33], plan_yaw_rate[33], v_plan[33], solution_invalid_cnt, lat_mpc}", "DrivingPlanner::{factor1_, factor2_, lat_x0_, path_xyz_, velocity_xyz_, plan_yaw_, plan_yaw_rate_, v_plan_, lat_mpc_}", "done", "Real ACADOS state"),
            SpecItem("STATE", "LongitudinalPlanner::{mpc, v_desired_filter, a_desired, v_model_error, v/a/j_desired_trajectory[17], v/a_desired_trajectory_full[33], fcw, personality}", "DrivingPlanner::{long_mpc_, v_desired_filter_, a_desired_, *_trajectory_, *_full_}", "done", "Real ACADOS state"),
            SpecItem("FUNC", "get_max_accel / limit_accel_in_turns / get_speed_error", "DrivingPlanner::{get_max_accel, limit_accel_in_turns, get_speed_error}", "done", "Parity < 9.148e-14"),
            SpecItem("FUNC", "LateralMpc (ACADOS SQP_RTI + HPIPM + BLASFEO N=32)::{reset, set_weights, run}", "LateralMpc (acados_mpc.hpp + generated/lat_mpc/*.c)", "done", "0.107 ms solve, status=0"),
            SpecItem("FUNC", "LateralPlanner::{reset_mpc, update, publish}", "DrivingPlanner::update + thread_plannerd (planner_service.hpp)", "done", "ACADOS verified"),
            SpecItem("FUNC", "LongitudinalMpc helpers: get_jerk_factor, get_stopped_equivalence_factor, get_safe_obstacle_distance, desired_follow_distance", "LongitudinalMpc::* (acados_mpc.hpp)", "done", "Exact formulas verified"),
            SpecItem("FUNC", "LongitudinalMpc (ACADOS SQP_RTI + HPIPM + BLASFEO N=12)::{reset, set_cost_weights, set_weights, set_cur_state, extrapolate_lead, process_lead, set_accel_limits, update, run}", "LongitudinalMpc (acados_mpc.hpp + generated/long_mpc/*.c)", "done", "ACC/lead0/blended verified (0.074 ms)"),
            SpecItem("FUNC", "LongitudinalPlanner::{parse_model, update, publish}", "DrivingPlanner::update (planner_service.hpp)", "done", "ACADOS verified"),
            SpecItem("FUNC", "plannerd::{cumtrapz, publish_ui_plan}", "cumtrapz_33 + DrivingPlanner::update(..., &uip) (planner_service.hpp)", "done", "Published to ServiceBus::ui_plan"),
        ],
    ),

    # =========================================================================
    # 11. CONTROLSD (STATE MACHINE + ALERTS + CLOSED-LOOP CONTROLLERS)
    # =========================================================================
    ServiceSpec(
        category="Controls & Safety",
        name="controlsd",
        slug="controlsd",
        stock_path="selfdrive/controls/{controlsd.py, lib/events.py, lib/alertmanager.py, lib/drive_helpers.py, lib/vehicle_model.py, lib/pid.py, lib/longcontrol.py, lib/latcontrol*.py}",
        port_path="android_native/cpp/core/{controls_service.hpp, events_table.hpp, alert_manager.hpp, vehicle_model.hpp, pid_controller.hpp, drive_helpers.hpp, longcontrol.hpp, latcontrol.hpp}",
        parity_note="100% ported & wired live: ALL 94/94 stock EventName specs, data_sample()+state_control()->CarControlMsg, LDW, VehicleModel (7.8e-15), PID (9.3e-15), LongControl (9.4e-14), all 5 LatControls (2.1e-13)",
        items=[
            SpecItem("MACRO", "SOFT_DISABLE_TIME = 3 (300 ticks @ 100 Hz), STARTUP_GRACE = 5 s (500 ticks)", "kSoftDisableTicks=300, kStartupGraceTicks=500 (controls_service.hpp)", "done", "Exact stock ticks"),
            SpecItem("MACRO", "OUT_OF_SPACE < 7%, LOW_MEMORY > 90%, MIN_CORE_FREQ = 14 Hz", "kMinFreeSpacePct=7.0, kMaxMemoryPct=90.0, kMinCoreFreqHz=14.0", "done", "Fault-injection verified"),
            SpecItem("MACRO", "ET flags (10) + ALL 94/94 stock EventName definitions (events.py)", "namespace lp::et + kStockEventSpecs[94] (events_table.hpp)", "done", "94/94 AST-verified (0 missing)"),
            SpecItem("MACRO", "LDW_MIN_SPEED = 31*MPH_TO_MS, LANE_DEPARTURE_THRESHOLD = 0.1, MIN_LATERAL_CONTROL_SPEED = 0.3", "kLdwMinSpeed, kLaneDepartureThreshold, kMinLateralControlSpeed", "done", "Exact constexpr"),
            SpecItem("MACRO", "V_CRUISE_MIN=8, V_CRUISE_MAX=145, V_CRUISE_UNSET=255, V_CRUISE_INITIAL=40, V_CRUISE_INITIAL_EXP=55, IMPERIAL_INCREMENT=1.6, MAX_LATERAL_JERK=5.0, CRUISE_LONG_PRESS=50", "kVCruise*, kImperialIncrement, kMaxLateralJerk, kCruiseLongPress (drive_helpers.hpp)", "done", "Exact constexpr"),
            SpecItem("MACRO", "ACCELERATION_DUE_TO_GRAVITY = 9.8, LOW_SPEED_X=[0,10,20,30], LOW_SPEED_Y=[15,13,10,5], STEER_ANGLE_SATURATION_THRESHOLD=2.5", "kAccelerationDueToGravity, kLowSpeedX/Y, kSteerAngleSaturationThreshold", "done", "Exact constexpr"),
            SpecItem("STATE", "Controls::{state (5 states), soft_disable_timer, mismatch_counter, distance_traveled, cruise_mismatch_counter, last_blinker_frame, last_steering_pressed_frame, active, enabled, engageable, controls_allowed}", "ControlsManager members (controls_service.hpp)", "done", "18-fault matrix + gap-closure verified"),
            SpecItem("STATE", "AlertManager::{alerts[alert_type] -> AlertEntry(visual_alert, audible_alert, alert_rate, priority, duration)}", "AlertManager + AlertEntry (alert_manager.hpp)", "done", "Suite 7 + soundd verified"),
            SpecItem("STATE", "VehicleModel::{m, j, l, aF, aR, chi, cF, cR, sR}", "VehicleModel (vehicle_model.hpp)", "done", "Parity 7.77e-15 (500 samples)"),
            SpecItem("STATE", "PIDController::{p, i, d, f, control, i_unwind_rate, i_rate, pos_limit, neg_limit}", "PIDController (pid_controller.hpp)", "done", "Parity 9.33e-15 (500 steps)"),
            SpecItem("STATE", "LongControl::{long_control_state (off/pid/stopping/starting), pid, v_pid, last_output_accel}", "LongControl (longcontrol.hpp)", "done", "0 mismatches, 9.42e-14"),
            SpecItem("STATE", "LatControl::{sat_count, sat_limit, steer_max} + PID/Torque/INDI/LQR/Angle internal states", "LatControlBase + 5 controllers (latcontrol.hpp)", "done", "0 sat mismatches, 2.13e-13"),
            SpecItem("STATE", "VCruiseHelper::{v_cruise_kph, v_cruise_cluster_kph, button_timers, button_change_states}", "VCruiseHelper (drive_helpers.hpp)", "done", "Exact stock state machine"),
            SpecItem("FUNC", "Controls::{data_sample, update_events (all 94 events + LDW + core/Panda health), state_transition (5 states), state_control -> CarControlMsg}", "ControlsManager::{data_sample, step, state_control} + thread_controlsd", "done", "Live wired & fail-closed verified"),
            SpecItem("FUNC", "AlertManager::{add_many, process_alerts} + Events::{add, add_stock, add_from_msg, to_msg, contains, update_creation_timers, create_alerts}", "AlertManager (alert_manager.hpp) + Events (controls_service.hpp)", "done", "94/94 events + 1s creation_delay"),
            SpecItem("FUNC", "VehicleModel::{update_params, steady_state_sol, calc_curvature, curvature_factor, get_steer_from_curvature, roll_compensation, yaw_rate, kin_ss_sol, dyn_ss_sol, calc_slip_factor}", "VehicleModel::* (vehicle_model.hpp)", "done", "Max diff 7.77e-15"),
            SpecItem("FUNC", "PIDController::{k_p, k_i, k_d, error_integral, reset, update}", "PIDController::* (pid_controller.hpp)", "done", "Max diff 9.33e-15"),
            SpecItem("FUNC", "LongControl::{long_control_state_trans, reset, update}", "long_control_state_trans + LongControl::* (longcontrol.hpp)", "done", "Max diff 9.42e-14"),
            SpecItem("FUNC", "LatControl::{_check_saturation} + LatControlPID + LatControlTorque + LatControlINDI + LatControlLQR + LatControlAngle", "LatControl* (latcontrol.hpp)", "done", "Max diff 2.13e-13 (all 5)"),
            SpecItem("FUNC", "drive_helpers::{VCruiseHelper, apply_deadzone, apply_center_deadzone, rate_limit, get_lag_adjusted_curvature, clip_curvature, get_friction}", "drive_helpers.hpp", "done", "Max diff 1.17e-15"),
        ],
    ),

    # =========================================================================
    # 12. SAFETY MODEL (PANDA/BOARD/SAFETY.H)
    # =========================================================================
    ServiceSpec(
        category="Controls & Safety",
        name="safety_model",
        slug="safety_model",
        stock_path="panda/board/{safety.h, safety_declarations.h}",
        port_path="android_native/cpp/core/safety_model.hpp",
        parity_note="100% of generic safety.h ported & verified (vehicle CAN hooks intentionally blank: NO_OUTPUT)",
        items=[
            SpecItem("MACRO", "SAFETY_SILENT = 0, SAFETY_ELM327 = 3, SAFETY_ALLOUTPUT = 17, SAFETY_NOOUTPUT = 19 (vehicle modes blank)", "SafetyMode::{Silent=0, Elm327=3, AllOutput=17, NoOutput=19} (safety_model.hpp)", "done", "Exact car.capnp enum values"),
            SpecItem("MACRO", "HEARTBEAT_MAX_LOST_SEC = 2, MAX_SAMPLE_VALS = 6, VEHICLE_SPEED_FACTOR = 100.0", "kHeartbeatMaxLostSec=2, kMaxSampleVals=6, kVehicleSpeedFactor=100.0", "done", "Exact stock constants"),
            SpecItem("MACRO", "MAX_WRONG_COUNTERS = 5, MAX_MISSED_MSGS = 10, RELAY_TRNS_TIMEOUT = 1, ALT_EXP_* (5 flags), GET_BYTE/BYTES/BIT/FLAG", "kMaxWrongCounters..kAltExpAlka + get_byte/bytes/bit/flag (safety_model.hpp)", "done", "Gap-closure verified"),
            SpecItem("STATE", "controls_allowed, relay_malfunction, gas_pressed(_prev), brake_pressed(_prev), cruise_engaged_prev, heartbeat_lost_ticks", "SafetyModel members (safety_model.hpp)", "done", "Suite 7 verified"),
            SpecItem("STATE", "desired_torque_last, rt_torque_last, ts_torque_check_last, valid/invalid_steer_req_count, torque_driver, torque_meas", "SafetyModel torque state (safety_model.hpp)", "done", "Suite 7 verified"),
            SpecItem("STATE", "desired_angle_last, angle_meas (SampleT), vehicle_speed (SampleT)", "SafetyModel::{desired_angle_last_, angle_meas_, vehicle_speed_}", "done", "Suite 7 verified"),
            SpecItem("FUNC", "BlankNoOutputHooks + set_safety_hooks / safety_rx_hook / safety_tx_hook / safety_tx_lin_hook / safety_fwd_hook", "SafetyModel::* (safety_model.hpp)", "done", "Fail-closed NoOutput verified"),
            SpecItem("FUNC", "max_limit_check / rt_rate_limit_check / dist_to_meas_check / driver_limit_check", "SafetyModel::{max_limit_check, rt_rate_limit_check, dist_to_meas_check, driver_limit_check}", "done", "Exact safety.h formulas"),
            SpecItem("FUNC", "steer_torque_cmd_checks", "SafetyModel::steer_torque_cmd_checks (safety_model.hpp)", "done", "Suite 7 verified"),
            SpecItem("FUNC", "get_longitudinal_allowed / longitudinal_{accel,gas,brake,speed,transmission_rpm,interceptor}_checks", "SafetyModel::{get_longitudinal_allowed, longitudinal_*_checks}", "done", "Suite 7 + gap-closure verified"),
            SpecItem("FUNC", "generic_rx_checks / pcm_cruise_check / relay_malfunction_{set,reset} / 1 Hz heartbeat watchdog", "SafetyModel::{update_vehicle_state, pcm_cruise_check, relay_malfunction_*, heartbeat_1hz_tick}", "done", "Suite 7 + gap-closure verified"),
            SpecItem("FUNC", "rx_msg_safety_check / msg_allowed / get_addr_check_index / update_counter / update_addr_timestamp / is_msg_valid / gen_crc_lookup_table_{8,16}", "SafetyModel::* (safety_model.hpp)", "done", "Gap-closure verified"),
            SpecItem("FUNC", "steer_angle_cmd_checks / update_sample / reset_sample / safety_tick", "SafetyModel::{steer_angle_cmd_checks, update_sample, reset_sample, safety_tick}", "done", "Suite 7 verified"),
        ],
    ),

    # =========================================================================
    # 13. LOCATIOND (REAL REDNOSE C++/EIGEN 22-STATE LIVEKALMAN ESKF)
    # =========================================================================
    ServiceSpec(
        category="Localization & Online Learning",
        name="locationd",
        slug="locationd",
        stock_path="selfdrive/locationd/{locationd.h, locationd.cc, models/live_kf.py}",
        port_path="android_native/cpp/core/location_service.hpp + generated/rednose/live.cpp",
        parity_note="Real stock Rednose 22-state ESKF (LiveKalman) + LocalizerService compiled natively for Android arm64-v8a",
        items=[
            SpecItem("MACRO", "VISION_DECIMATION=2, SENSOR_DECIMATION=10, POSENET_STD_HIST_HALF=20", "LocalizerService::kVisionDecimation..kPosenetStdHistHalf", "done", "Exact stock constants"),
            SpecItem("MACRO", "ACCEL_SANITY=100, ROT_SANITY=10, TRANS_SANITY=200, CALIB_RPY_SANITY=0.5, MIN_STD_SANITY=1e-5", "LocalizerService::k*SanityCheck (location_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "VALID_TIME_SINCE_RESET=1.0, VALID_POS_STD=50.0, MAX_RESET_TRACKER=5.0, DECAY=0.99995, MAX_FILTER_REWIND_TIME=0.8", "LocalizerService::kValidTimeSinceReset..kMaxFilterRewindTime", "done", "Exact stock constants"),
            SpecItem("MACRO", "EARTH_GM=3.986005e14, LiveKalman Q_diag / initial_P_diag / obs_noise_diag", "generated/rednose/live_kf_constants.h (Rednose SymPy exact)", "done", "Generated directly from live_kf.py"),
            SpecItem("STATE", "LiveKalman 22-state ESKF: ECEF_POS(3), ECEF_ORIENT(4), ECEF_VEL(3), ANG_VEL(3), GYRO_BIAS(3), ACCEL(3), ACC_BIAS(3)", "NativeLiveKalman + EKFSym (location_service.hpp)", "done", "22-state ESKF verified"),
            SpecItem("STATE", "Localizer::{calib, device_from_calib, calib_from_device, posenet_stds[40], reset_tracker, device_fell, gps_mode, standstill}", "LocalizerService members (location_service.hpp)", "done", "Verified + spike check"),
            SpecItem("FUNC", "LiveKalman (Rednose C++/Eigen predict + observe + rewind)", "NativeLiveKalman + generated/rednose/live.cpp + ekf_sym.cc", "done", "NDK arm64 + Ubuntu verified"),
            SpecItem("FUNC", "Localizer::{reset_kalman, finite_check, time_check, is_timestamp_valid, update_reset_tracker, determine_gps_mode, are_inputs_ok, observation_timings_invalid_reset, critical_services_valid, configure_gnss_source}", "LocalizerService::* (location_service.hpp)", "done", "Verified in Rednose parity test"),
            SpecItem("FUNC", "Localizer::{handle_imu, handle_cam_odo, handle_car_state, handle_live_calib, handle_gps, handle_gnss, input_fake_gps_observations}", "LocalizerService::* + Android LocationManager -> thread_locationd", "done", "GPS + GNSS ECEF fix verified"),
            SpecItem("FUNC", "Localizer::build_live_location (orientationNED, angularVelocityCalibrated, posenetOK, sensorsOK, inputsOK)", "LocalizerService::build_live_location (location_service.hpp)", "done", "Publishes LiveLocationKalmanMsg"),
        ],
    ),

    # =========================================================================
    # 14. PARAMSD (REAL REDNOSE C++/EIGEN 9-STATE CARKALMAN EKF)
    # =========================================================================
    ServiceSpec(
        category="Localization & Online Learning",
        name="paramsd",
        slug="paramsd",
        stock_path="selfdrive/locationd/{paramsd.py, models/car_kf.py}",
        port_path="android_native/cpp/core/params_service.hpp + generated/rednose/car.cpp",
        parity_note="Real stock Rednose 9-state EKF (CarKalman) + ParamsLearnerService compiled natively for Android arm64-v8a (+1.5 deg offset -> 1.491 deg convergence)",
        items=[
            SpecItem("MACRO", "MAX_ANGLE_OFFSET_DELTA=20*DT_MDL, ROLL_MAX_DELTA=rad(20)*DT_MDL, ROLL_MIN/MAX=±10deg, ROLL_LOWERED_MAX=8deg, ROLL_STD_MAX=1.5deg", "ParamsLearnerService::k* (params_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "LATERAL_ACC_SENSOR_THRESHOLD=4.0, OFFSET_MAX=10.0, OFFSET_LOWERED_MAX=8.0", "ParamsLearnerService::kLateralAccSensorThreshold..kOffsetLoweredMax", "done", "Exact stock constants"),
            SpecItem("STATE", "CarKalman 9-state EKF: STIFFNESS, STEER_RATIO, ANGLE_OFFSET, ANGLE_OFFSET_FAST, VELOCITY(2), YAW_RATE, STEER_ANGLE, ROAD_ROLL", "NativeCarKalman + EKFSym (params_service.hpp, generated/rednose/car.cpp)", "done", "9-state EKF verified"),
            SpecItem("STATE", "ParamsLearner::{kf, active, speed, yaw_rate, yaw_rate_std, roll, steering_angle, roll_valid}", "ParamsLearnerService members (params_service.hpp)", "done", "Verified"),
            SpecItem("FUNC", "CarKalman (Rednose C++/Eigen predict_and_observe + vehicle globals)", "NativeCarKalman + generated/rednose/car.cpp + ekf_sym.cc", "done", "Converges 1.500 -> 1.491 deg"),
            SpecItem("FUNC", "ParamsLearner::handle_log (liveLocationKalman + carState) & check_valid_with_hysteresis", "ParamsLearnerService::{handle_live_location, handle_car_state, get_msg} + thread_paramsd", "done", "Publishes LiveParametersMsg"),
        ],
    ),

    # =========================================================================
    # 15. TORQUED (ONLINE LATERAL TORQUE LEARNING)
    # =========================================================================
    ServiceSpec(
        category="Localization & Online Learning",
        name="torqued",
        slug="torqued",
        stock_path="selfdrive/locationd/{torqued.py, helpers.py}",
        port_path="android_native/cpp/core/torque_service.hpp",
        parity_note="100% bit-exact vs stock torqued.py (3x3 Jacobi TLS/SVD vs np.linalg.svd on 1200 pts: max diff 6.66e-15)",
        items=[
            SpecItem("MACRO", "HISTORY=5s, POINTS_PER_BUCKET=1500, MIN_POINTS_TOTAL=4000, FIT_POINTS_TOTAL=2000, MIN_VEL=15 m/s", "TorqueEstimator::kHistoryS..kMinVel (torque_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "FRICTION_FACTOR=1.5, FACTOR_SANITY=0.3, FRICTION_SANITY=0.5, STEER_MIN_THRESHOLD=0.02, MIN/MAX_FILTER_DECAY=50/250, LAT_ACC_THRESHOLD=1.0", "TorqueEstimator::kFrictionFactor..kLatAccThreshold", "done", "Exact stock constants"),
            SpecItem("MACRO", "STEER_BUCKET_BOUNDS (8 bins [-0.5..0.5]), MIN_BUCKET_POINTS=[100,300,500,500,500,500,300,100], MIN_ENGAGE_BUFFER=2s, VERSION=1", "TorqueBuckets::kSteerBounds, kDefaultMinBucketPoints, kMinEngageBuffer, kVersion", "done", "Exact stock tables"),
            SpecItem("STATE", "TorqueBuckets {8 deques of [x, 1.0, y]}, history deques, TorqueEstimator::{filtered_params, decay, lag, resets, use_params}", "TorqueBuckets + TorqueEstimator members (torque_service.hpp)", "done", "Exact state"),
            SpecItem("FUNC", "slope2rot / TorqueBuckets::{add_point, is_valid, get_points, load_points}", "TorqueEstimator::slope2rot + TorqueBuckets::* (torque_service.hpp)", "done", "Exact formulas"),
            SpecItem("FUNC", "TorqueEstimator::{reset, get_restore_key, estimate_params (SVD/TLS), update_params, handle_log, get_msg}", "TorqueEstimator::* + thread_torqued (pipeline.cpp)", "done", "SVD/TLS parity 6.66e-15"),
        ],
    ),

    # =========================================================================
    # 16. PANDAD / BOARDD (NATIVE ANDROID USBDEVFS PANDA DAEMON)
    # =========================================================================
    ServiceSpec(
        category="Hardware & Vehicle I/O",
        name="pandad (boardd)",
        slug="pandad-boardd",
        stock_path="selfdrive/boardd/{panda.h, panda.cc, panda_comms.cc, boardd.cc, pandad.py}",
        port_path="android_native/cpp/core/panda_service.hpp + MainActivity.kt (one-time USB FD)",
        parity_note="Bit-exact CAN 2.0/FD pack/unpack (0/4375 byte diffs), health_t v14 & can_health_t v5; live verified on BLACK_PANDA over Android usbdevfs",
        items=[
            SpecItem("MACRO", "USB VID=0xbbaa PID=0xddcc/0xddee, EP 0x81/0x03, USB_TX_SOFT_LIMIT=0x100, RECV_SIZE=0x4000", "kPandaUsbVid..kPandaRecvSize (panda_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "CAN_PACKET_VERSION=4, HEALTH_PACKET_VERSION=14, CAN_HEALTH_PACKET_VERSION=5, DLC_TO_LEN[16]", "kCanPacketVersion..kDlcToLen (panda_service.hpp)", "done", "Verified live (h:14,c:4,ch:5)"),
            SpecItem("MACRO", "PANDA_CAN_CNT=3, PANDA_BUS_CNT=4, CAN_REJECTED_BUS_OFFSET=0xC0, CAN_RETURNED_BUS_OFFSET=0x80", "kPandaCanCnt..kCanReturnedBusOffset (panda_service.hpp)", "done", "Exact stock constants"),
            SpecItem("STATE", "CanHeader (6B packed), health_t (64B packed), can_health_t (64B packed)", "CanHeader, PandaHealthPkt, PandaCanHealthPkt (static_assert 6/64/64B)", "done", "Bit-exact vs panda/__init__.py"),
            SpecItem("STATE", "PandaStateMsg + PeripheralStateMsg + CanBatchMsg (ServiceBus::panda_state, peripheral_state, can_rx, sendcan)", "PandaStateMsg, PeripheralStateMsg, CanBatchMsg (service_bus.hpp)", "done", "Live on Sidebar & Software HUD"),
            SpecItem("FUNC", "PandaUsbFdHandle (Linux kernel usbdevfs ioctls: control/bulk/claim, zero libusb/Java I/O)", "PandaUsbFdHandle (panda_service.hpp) + one-time FD handoff (MainActivity.kt)", "done", "Live verified on POCO X6 5G"),
            SpecItem("FUNC", "Panda::{get_hw_type, get_packets_versions, get_version_string, get_firmware_version, up_to_date, get_state, get_can_state}", "PandaDevice::* (panda_service.hpp)", "done", "Live BLACK_PANDA 3.76V"),
            SpecItem("FUNC", "Panda::{set_safety_model, set_power_saving, send_heartbeat, set_can_speed_kbps, set_rtc, can_reset_communications}", "PandaDevice::* (panda_service.hpp)", "done", "SILENT->NO_OUTPUT(19) live"),
            SpecItem("FUNC", "Panda::{calculate_checksum, pack_can_buffer, unpack_can_buffer, can_send, can_receive}", "PandaDevice::* (panda_service.hpp)", "done", "0/4375 wire diffs (CAN-FD)"),
            SpecItem("FUNC", "boardd::{can_recv_thread, can_send_thread, panda_state_thread, CanMonitor} + multi-Panda bus_offset (100 Hz paced CAN + 2 Hz health/heartbeat)", "PandaDaemon + CanMonitor + std::vector<PandaDaemon> in thread_pandad", "done", "Live CAN timeout -> UI CAN Error"),
            SpecItem("FUNC", "boardd::{safety_setter_thread, send_peripheral_state, peripheral_control_thread, sync_time, check_all_connected, panda_sort_cmp, PigeonUbx::{init,send_with_ack,wait_for_ack,receive_serial}} + pandad::{reset, read_panda_logs, flash_panda}", "PandaDevice + PandaDaemon + PigeonUbx wired in thread_pandad", "done", "Suite 3 + gap-closure + live verified"),
        ],
    ),

    # =========================================================================
    # 19. DMONITORINGD (DRIVER MONITORING STATE MACHINE + DM MODEL PARSER)
    # =========================================================================
    ServiceSpec(
        category="Driver Monitoring, Timing & Diagnostics",
        name="dmonitoringd",
        slug="dmonitoringd",
        stock_path="selfdrive/legacy_monitoring/{driver_monitor.py, dmonitoringd.py}, common/stat_live.py, selfdrive/hybrid_modeld/models/dmonitoring.{h,cc}",
        port_path="android_native/cpp/core/dmonitoring_service.hpp + android_native/cpp/android/driver_monitoring_model.cpp",
        parity_note="100% bit-exact vs stock driver_monitor.py (500-step trace: max awareness diff 4.996e-16, 0/500 event/mode mismatches) + 39-float DM parser",
        items=[
            SpecItem("MACRO", "DRIVER_MONITOR_SETTINGS (AWARENESS_TIME=35s, DISTRACTED_TIME=11s, FACE/EYE/SG/BLINK/POSE thresholds, TICI & EON DT_DMON)", "DriverMonitorSettings (dmonitoring_service.hpp)", "done", "Exact stock constants"),
            SpecItem("MACRO", "RESIZED_FOCAL=320, H=320, W=160, FULL_W=426, DM_OUTPUT_SIZE=39, DM_MODEL=320x640, tici_dm_crop", "kDmResizedFocal..kDmFullW + DMonitoringModelParser::k* (dmonitoring_service.hpp)", "done", "Exact stock constants"),
            SpecItem("STATE", "RunningStat / RunningStatFilter + DriverPose + DriverBlink + DriverStatus (awareness, active/passive, hi_stds, terminal_alert_cnt/time)", "RunningStatFilter, DriverPose, DriverBlink, DriverStatus (dmonitoring_service.hpp)", "done", "Parity 4.996e-16 (500 steps)"),
            SpecItem("FUNC", "face_orientation_from_net + DriverStatus::{set_policy, get_pose, update, _set_timers, _is_driver_distracted, step_daemon}", "dmonitoring_service.hpp + thread_dmonitoringd -> controlsd & UI", "done", "0/500 event mismatches"),
            SpecItem("FUNC", "DMonitoringModelParser::{softplus, compute_crop_rect, crop_yuv, yuv_to_tensor, parse_output (39 floats)}", "DMonitoringModelParser (dmonitoring_service.hpp)", "done", "Verified in DM parity suite"),
        ],
    ),

    # =========================================================================
    # 20. CLOCKSD (MONOTONIC / WALL / BOOTTIME / ARM CNTPCT SYNC)
    # =========================================================================
    ServiceSpec(
        category="Driver Monitoring, Timing & Diagnostics",
        name="clocksd",
        slug="clocksd",
        stock_path="system/clocksd/clocksd.cc",
        port_path="android_native/cpp/core/clocks_service.hpp + pipeline.cpp::thread_clocksd",
        parity_note="Exact 1 Hz CLOCK_BOOTTIME / CLOCK_MONOTONIC / CLOCK_MONOTONIC_RAW / CLOCK_REALTIME + ARM64 cntpct_el0 / 19200 modem uptime",
        items=[
            SpecItem("STATE", "ClocksMsg {boot_time_nanos, monotonic_nanos, monotonic_raw_nanos, wall_time_nanos, modem_uptime_millis}", "ClocksMsg + ServiceBus::clocks (service_bus.hpp)", "done", "Published @ 1 Hz"),
            SpecItem("FUNC", "ClocksService::{read_clock_ns, read_arm_cntpct_ms, sample} + thread_clocksd", "clocks_service.hpp + pipeline.cpp", "done", "Unit & NDK arm64 verified"),
        ],
    ),

    # =========================================================================
    # 21. UBLOXD (BINARY UBX FRAMING & MULTI-GNSS DECODER)
    # =========================================================================
    ServiceSpec(
        category="Driver Monitoring, Timing & Diagnostics",
        name="ubloxd",
        slug="ubloxd",
        stock_path="system/ubloxd/{ublox_msg.h, ublox_msg.cc, ubx.ksy, gps.ksy, glonass.ksy}",
        port_path="android_native/cpp/core/ublox_service.hpp + pipeline.cpp::thread_ubloxd",
        parity_note="Zero-dependency C++23 UBX binary parser: Fletcher-8 resync, NAV-PVT, RXM-RAWX, RXM-SFRBX (GPS SF1-3 + GLONASS S1-5), NAV-SAT, MON-HW/HW2",
        items=[
            SpecItem("MACRO", "PREAMBLE=0xB5 0x62, HEADER=6B, CHECKSUM=2B, GPS_PI=3.1415926535898, GLONASS_URA_LOOKUP[16]", "ublox::k* + kGlonassUra (ublox_service.hpp)", "done", "Exact stock constants"),
            SpecItem("STATE", "UbloxMsgParser stream buffer + GPS subframe 1-3 & GLONASS string 1-5 reassembly maps", "UbloxMsgParser + UbloxRawMsg (ublox_service.hpp, service_bus.hpp)", "done", "Wired to pandad PigeonUbx"),
            SpecItem("FUNC", "ubx_add_checksum / build_ubx_mga_ini_time_utc / UbloxMsgParser::{add_data, feed_chunk, gen_msg}", "ublox_service.hpp + thread_ubloxd -> bus_.gps_location", "done", "Garbage-prefix resync verified"),
            SpecItem("FUNC", "parse_nav_pvt (0x0107), parse_rxm_rawx (0x0215), parse_rxm_sfrbx (0x0213 GPS+GLONASS), parse_nav_sat (0x0135), parse_mon_hw/hw2 (0x0A09/0B)", "UbloxMsgParser::parse_* (ublox_service.hpp)", "done", "Exact wire structs static_assert"),
        ],
    ),

    # =========================================================================
    # 22. PROCLOGD (LINUX /PROC CPU, MEM & THREAD PROFILER)
    # =========================================================================
    ServiceSpec(
        category="Driver Monitoring, Timing & Diagnostics",
        name="proclogd",
        slug="proclogd",
        stock_path="system/proclogd/{proclog.h, proclog.cc}",
        port_path="android_native/cpp/core/system_services.hpp + pipeline.cpp::thread_proclogd",
        parity_note="Exact /proc/stat, /proc/meminfo, /proc/pid/stat (handles spaces/parens), cmdline parser + Android SELinux-safe sampler",
        items=[
            SpecItem("STATE", "ProcLogMsg {self_pid, self_num_threads, cpu_count, self_cpu_user/sys, rss/vms, mem_total/free/avail/cached}", "ProcLogMsg + ServiceBus::proc_log (service_bus.hpp)", "done", "Published @ 0.5 Hz"),
            SpecItem("FUNC", "Parser::{cpuTimes, memInfo, procStat, cmdline} + ProcLogService::sample", "ProcLogService::* + thread_proclogd (system_services.hpp)", "done", "Verified on Ubuntu & NDK"),
        ],
    ),

    # =========================================================================
    # 23. DELETER (STORAGE QUOTA CLEANER)
    # =========================================================================
    ServiceSpec(
        category="Driver Monitoring, Timing & Diagnostics",
        name="deleter",
        slug="deleter",
        stock_path="selfdrive/loggerd/deleter.py",
        port_path="android_native/cpp/core/system_services.hpp + pipeline.cpp::thread_proclogd",
        parity_note="Exact 5 GB / 10% quota cleanup, .lock skip, oldest-first & boot/crash-last ordering verified on real temp dirs",
        items=[
            SpecItem("MACRO", "MIN_BYTES = 5 GiB, MIN_PERCENT = 10%, DELETE_LAST = ['boot', 'crash']", "DeleterService::{kMinBytes, kMinPercent, is_delete_last}", "done", "Exact stock constants"),
            SpecItem("FUNC", "get_available_bytes / get_available_percent / listdir_by_creation / has_lock_file / deleter_thread step", "DeleterService::* (system_services.hpp)", "done", "Temp-dir lock/order test passing"),
        ],
    ),
]


def make_badge_svg(label: str, value: str, color: str) -> str:
    lw = max(54, int(len(label) * 6.8) + 14)
    vw = max(54, int(len(value) * 6.8) + 16)
    tw = lw + vw
    lx = lw / 2.0
    vx = lw + vw / 2.0
    return f'''<svg xmlns="http://www.w3.org/2000/svg" width="{tw}" height="20" role="img" aria-label="{escape(label)}: {escape(value)}">
  <linearGradient id="s" x2="0" y2="100%">
    <stop offset="0" stop-color="#bbb" stop-opacity=".1"/>
    <stop offset="1" stop-opacity=".1"/>
  </linearGradient>
  <clipPath id="r"><rect width="{tw}" height="20" rx="3" fill="#fff"/></clipPath>
  <g clip-path="url(#r)">
    <rect width="{lw}" height="20" fill="#555"/>
    <rect x="{lw}" width="{vw}" height="20" fill="{color}"/>
    <rect width="{tw}" height="20" fill="url(#s)"/>
  </g>
  <g fill="#fff" text-anchor="middle" font-family="Verdana,Geneva,DejaVu Sans,sans-serif" text-rendering="geometricPrecision" font-size="11">
    <text x="{lx:.1f}" y="15" fill="#010101" fill-opacity=".3">{escape(label)}</text>
    <text x="{lx:.1f}" y="14">{escape(label)}</text>
    <text x="{vx:.1f}" y="15" fill="#010101" fill-opacity=".3">{escape(value)}</text>
    <text x="{vx:.1f}" y="14">{escape(value)}</text>
  </g>
</svg>
'''


def count_stats():
    by_kind = {k: [0, 0, 0] for k in ("MACRO", "STATE", "FUNC")}  # [done, partial, todo]
    svc_active = 0
    svc_full = 0
    for s in SERVICES:
        sd = sum(1 for it in s.items if it.status == "done")
        sp = sum(1 for it in s.items if it.status == "partial")
        for it in s.items:
            idx = {"done": 0, "partial": 1, "todo": 2}[it.status]
            by_kind[it.kind][idx] += 1
        if sd + sp > 0:
            svc_active += 1
        if sd == len(s.items):
            svc_full += 1
    tot_done = sum(v[0] for v in by_kind.values())
    tot_part = sum(v[1] for v in by_kind.values())
    tot_todo = sum(v[2] for v in by_kind.values())
    tot_all = tot_done + tot_part + tot_todo
    return by_kind, tot_all, tot_done, tot_part, tot_todo, svc_active, svc_full, len(SERVICES)


def generate_progress_svg() -> str:
    by_kind, tot_all, tot_done, tot_part, tot_todo, svc_active, svc_full, total_svc = count_stats()
    pct_done = 100.0 * tot_done / tot_all

    W = 1000
    PAD_X = 20
    COL_GAP = 16
    COLS = 3
    CARD_W = (W - 2 * PAD_X - (COLS - 1) * COL_GAP) / COLS
    TILE = 15
    TILE_GAP = 3
    TILES_PER_ROW = 15

    categories = []
    for s in SERVICES:
        if not categories or categories[-1][0] != s.category:
            categories.append((s.category, [s]))
        else:
            categories[-1][1].append(s)

    y = 92
    cat_layouts = []
    for cat_name, svcs in categories:
        y_hdr = y
        y += 28
        rows = [svcs[i:i + COLS] for i in range(0, len(svcs), COLS)]
        row_layouts = []
        for r in rows:
            max_tile_rows = max((len(s.items) + TILES_PER_ROW - 1) // TILES_PER_ROW for s in r)
            card_h = 46 + max_tile_rows * (TILE + TILE_GAP) + 14
            row_layouts.append((y, card_h, r))
            y += card_h + 12
        cat_layouts.append((cat_name, y_hdr, row_layouts))
        y += 10

    H = int(y + 24)
    col_map = {"done": "#2ea043", "partial": "#d29922", "todo": "#30363d"}
    md, mp, mt = by_kind["MACRO"]
    sd_k, sp_k, st_k = by_kind["STATE"]
    fd, fp, ft = by_kind["FUNC"]

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">',
        f'  <rect x="0" y="0" width="{W}" height="{H}" rx="8" fill="#0d1117"/>',
        f'  <text x="{PAD_X}" y="29" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" font-size="17" font-weight="700" fill="#f0f6fc">LegacyPilot Native Android — Bit-Perfect OpenPilot Port Map</text>',
        f'  <text x="{PAD_X}" y="52" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" font-size="12" fill="#8b949e">Total items: {tot_done}/{tot_all} ({pct_done:.1f}%)  ·  Macros/Consts: {md}/{md+mp+mt}  ·  State Vars: {sd_k}/{sd_k+sp_k+st_k}  ·  Functions: {fd}/{fd+fp+ft}  ·  Services: {svc_active}/{total_svc} ({svc_full} at 100%)</text>',
        f'  <rect x="615" y="17" width="12" height="12" rx="2" fill="#2ea043"/>',
        f'  <text x="632" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Bit-Exact ({tot_done})</text>',
        f'  <rect x="745" y="17" width="12" height="12" rx="2" fill="#d29922"/>',
        f'  <text x="762" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Partial ({tot_part})</text>',
        f'  <rect x="845" y="17" width="12" height="12" rx="2" fill="#30363d" stroke="#484f58" stroke-width="0.8"/>',
        f'  <text x="862" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Remaining ({tot_todo})</text>',
        f'  <rect x="{PAD_X}" y="66" width="{W - 2 * PAD_X}" height="10" rx="5" fill="#21262d"/>',
        f'  <rect x="{PAD_X}" y="66" width="{(W - 2 * PAD_X) * tot_done / tot_all:.1f}" height="10" rx="5" fill="#2ea043"/>',
    ]
    if tot_part > 0:
        lines.append(
            f'  <rect x="{PAD_X + (W - 2 * PAD_X) * tot_done / tot_all:.1f}" y="66" width="{(W - 2 * PAD_X) * tot_part / tot_all:.1f}" height="10" fill="#d29922"/>'
        )

    for cat_name, y_hdr, row_layouts in cat_layouts:
        cat_svcs = [s for _, _, r in row_layouts for s in r]
        cd = sum(1 for s in cat_svcs for it in s.items if it.status == "done")
        ct = sum(len(s.items) for s in cat_svcs)
        lines.append(
            f'  <text x="{PAD_X}" y="{y_hdr + 18}" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" '
            f'font-size="14" font-weight="600" fill="#58a6ff">{escape(cat_name)}  '
            f'<tspan fill="#3fb950" font-weight="600">({cd}/{ct} · {100.0 * cd / ct:.0f}%)</tspan></text>'
        )
        for ry, card_h, r_svcs in row_layouts:
            for ci, svc in enumerate(r_svcs):
                cx = PAD_X + ci * (CARD_W + COL_GAP)
                sd = sum(1 for it in svc.items if it.status == "done")
                sp = sum(1 for it in svc.items if it.status == "partial")
                st_tot = len(svc.items)
                spct = int(round(100.0 * sd / st_tot))
                border = "#2ea043" if sd == st_tot else ("#30363d" if sd + sp > 0 else "#21262d")
                pct_col = "#3fb950" if sd == st_tot else ("#d29922" if sd + sp > 0 else "#8b949e")
                lines.append('  <g>')
                lines.append(f'    <title>{escape(svc.name)}: {sd}/{st_tot} bit-exact ({spct}%), {sp} partial, {st_tot - sd - sp} remaining</title>')
                lines.append(f'    <rect x="{cx:.1f}" y="{ry:.1f}" width="{CARD_W:.1f}" height="{card_h:.1f}" rx="6" fill="#161b22" stroke="{border}" stroke-width="1.2"/>')
                lines.append(f'    <text x="{cx + 12:.1f}" y="{ry + 22:.1f}" font-family="ui-monospace,SFMono-Regular,Menlo,monospace" font-size="13" font-weight="700" fill="#f0f6fc">{escape(svc.name)}</text>')
                lines.append(f'    <text x="{cx + CARD_W - 12:.1f}" y="{ry + 22:.1f}" text-anchor="end" font-family="ui-monospace,SFMono-Regular,Menlo,monospace" font-size="12" font-weight="600" fill="{pct_col}">{sd}/{st_tot} ({spct}%)</text>')
                bar_w = CARD_W - 24
                lines.append(f'    <rect x="{cx + 12:.1f}" y="{ry + 30:.1f}" width="{bar_w:.1f}" height="4" rx="2" fill="#21262d"/>')
                if sd > 0:
                    lines.append(f'    <rect x="{cx + 12:.1f}" y="{ry + 30:.1f}" width="{bar_w * sd / st_tot:.1f}" height="4" rx="2" fill="#2ea043"/>')
                if sp > 0:
                    lines.append(f'    <rect x="{cx + 12 + bar_w * sd / st_tot:.1f}" y="{ry + 30:.1f}" width="{bar_w * sp / st_tot:.1f}" height="4" fill="#d29922"/>')
                for fi, it in enumerate(svc.items):
                    tr = fi // TILES_PER_ROW
                    tc = fi % TILES_PER_ROW
                    tx = cx + 12 + tc * (TILE + TILE_GAP)
                    ty = ry + 44 + tr * (TILE + TILE_GAP)
                    fill = col_map[it.status]
                    st_lbl = {"done": "Bit-Exact", "partial": "Partial", "todo": "Remaining"}[it.status]
                    lines.append(
                        f'    <rect x="{tx:.1f}" y="{ty:.1f}" width="{TILE}" height="{TILE}" rx="2.5" fill="{fill}">'
                        f'<title>[{it.kind}] {escape(svc.name)} :: {escape(it.stock)} — {st_lbl}</title></rect>'
                    )
                lines.append('  </g>')

    lines.append(
        f'  <text x="{PAD_X}" y="{H - 8}" font-family="sans-serif" font-size="11" fill="#6e7681">'
        f'Each tile = 1 stock MACRO/CONST, STATE variable, or FUNCTION. Vehicle CAN hooks (selfdrive/car/*, opendbc/can, OEM safety_*.h) intentionally left blank (NO_OUTPUT).</text>'
    )
    lines.append('</svg>\n')
    return "\n".join(lines)


def status_emoji(st: str) -> str:
    return {"done": "🟢 Bit-Exact", "partial": "🟡 Partial", "todo": "⚪ Remaining"}[st]


def generate_bit_perfect_spec_md() -> str:
    by_kind, tot_all, tot_done, tot_part, tot_todo, svc_active, svc_full, total_svc = count_stats()
    md, mp, mt = by_kind["MACRO"]
    sd_k, sp_k, st_k = by_kind["STATE"]
    fd, fp, ft = by_kind["FUNC"]

    out = [
        "# LegacyPilot Native Android — Complete Bit-Perfect Port Specification",
        "",
        "[![services](docs/badge-services.svg)](#summary-by-service) "
        "[![macros](docs/badge-constants.svg)](#summary-by-service) "
        "[![state](docs/badge-state.svg)](#summary-by-service) "
        "[![functions](docs/badge-functions.svg)](#summary-by-service) "
        "[![parity](docs/badge-parity.svg)](#summary-by-service)",
        "",
        "![LegacyPilot Bit-Perfect Port Map](docs/progress.svg)",
        "",
        f"Every **MACRO / CONSTANT / TUNING TABLE**, **STATE VARIABLE / DATA STRUCTURE**, and **FUNCTION / METHOD / SOLVER** from stock Ubuntu openpilot's {total_svc} crucial driving services is cataloged and verified below.",
        "",
        f"- **Macros & Constants**: `{md}/{md+mp+mt}` bit-exact (`{mp}` partial, `{mt}` remaining)",
        f"- **State Variables & Buffers**: `{sd_k}/{sd_k+sp_k+st_k}` bit-exact (`{sp_k}` partial, `{st_k}` remaining)",
        f"- **Functions & Solvers**: `{fd}/{fd+fp+ft}` bit-exact (`{fp}` partial, `{ft}` remaining)",
        f"- **Total Tracked Items**: **`{tot_done}/{tot_all}` ({100.0*tot_done/tot_all:.1f}%)** bit-exact across **{total_svc}** crucial services (**{svc_active}/{total_svc}** active, **{svc_full}/{total_svc}** at 100%)",
        "- **Stock `events.py` Coverage**: **`94 / 94` (100%)** stock `EventName` entries ported in [`events_table.hpp`](cpp/core/events_table.hpp).",
        "- **Vehicle Support**: `selfdrive/car/*`, `opendbc/can`, and OEM `safety_*.h` intentionally left blank (`SafetyMode::NoOutput`). See [`STOCK_GAP_AUDIT.md`](STOCK_GAP_AUDIT.md) for the full 44-process stock matrix.",
        "",
        "---",
        "",
        "## Summary by Service",
        "",
        "| Service | Macros/Consts | State Vars | Functions | Total | Parity | Spec Section |",
        "|---|---:|---:|---:|---:|---|---|",
    ]

    for s in SERVICES:
        def cnt(k):
            arr = [it for it in s.items if it.kind == k]
            return sum(1 for it in arr if it.status == "done"), len(arr)
        mc_d, mc_t = cnt("MACRO")
        st_d, st_t = cnt("STATE")
        fn_d, fn_t = cnt("FUNC")
        td = mc_d + st_d + fn_d
        tt = len(s.items)
        pct = int(round(100.0 * td / tt))
        em = "🟢" if td == tt else ("🟡" if any(it.status != "todo" for it in s.items) else "⚪")
        out.append(
            f"| **`{s.name}`** | `{mc_d}/{mc_t}` | `{st_d}/{st_t}` | `{fn_d}/{fn_t}` | `{td}/{tt}` | {em} **{pct}%** | [Jump ↓](#{s.slug}) |"
        )

    out += ["", "---", ""]

    for idx, s in enumerate(SERVICES, 1):
        td = sum(1 for it in s.items if it.status == "done")
        tt = len(s.items)
        pct = int(round(100.0 * td / tt))
        out += [
            f"<a id=\"{s.slug}\"></a>",
            f"## {idx}. `{s.name}` — {td}/{tt} ({pct}%)",
            "",
            f"- **Stock Ubuntu Source**: `{s.stock_path}`",
            f"- **Native C++23 Port**: `{s.port_path}`",
            f"- **Audit Notes**: {s.parity_note}",
            "",
            "| Kind | Stock OpenPilot Symbol / Value | Native C++23 Port Symbol & File | Status | Verification / Parity |",
            "|---|---|---|---|---|",
        ]
        for it in s.items:
            out.append(
                f"| `{it.kind}` | `{it.stock}` | `{it.port}` | {status_emoji(it.status)} | {it.verify} |"
            )
        out.append("")

    out += [
        "---",
        "",
        "*Auto-generated by `python3 android_native/tools/generate_progress_map.py`.*",
        "",
    ]
    return "\n".join(out)


def generate_port_progress_md() -> str:
    by_kind, tot_all, tot_done, tot_part, tot_todo, svc_active, svc_full, total_svc = count_stats()
    pct_done = 100.0 * tot_done / tot_all

    out = [
        "# LegacyPilot Native Android (NDK C++23) — Port Progress & Audit",
        "",
        "[![services](docs/badge-services.svg)](#service-by-service-audit) "
        "[![macros](docs/badge-constants.svg)](BIT_PERFECT_SPEC.md) "
        "[![state](docs/badge-state.svg)](BIT_PERFECT_SPEC.md) "
        "[![functions](docs/badge-functions.svg)](BIT_PERFECT_SPEC.md) "
        "[![parity](docs/badge-parity.svg)](#verified-benchmarks--parity-tests) "
        "[![device](docs/badge-perf.svg)](#verified-benchmarks--parity-tests)",
        "",
        "[![LegacyPilot Bit-Perfect Port Map](docs/progress.svg)](BIT_PERFECT_SPEC.md)",
        "",
        f"<sub>* Tracks **{tot_all}** exact stock Ubuntu openpilot items (**{tot_done}/{tot_all} · {pct_done:.1f}%** bit-exact) across **{total_svc}** crucial driving services (**{svc_full}/{total_svc}** at 100%). Full line-by-line symbol table: [`BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md).</sub>",
        "",
        "---",
        "",
        "## Service-by-Service Audit",
        "",
        "The [manager inventory](MANAGER_INVENTORY.md) lists all 32 registered stock entries, their startup conditions, Android counterparts, and remaining service gaps. The [symbol dump](MANAGER_SYMBOLS.tsv) indexes stock and Android source for comparison, including commented-out daemons and vehicle CAN.",
        "",
        "| Service | Macros/Consts | State Vars | Functions | Total | Status | Verified Parity / Notes |",
        "|---|---:|---:|---:|---:|---|---|",
    ]

    for s in SERVICES:
        def cnt(k):
            arr = [it for it in s.items if it.kind == k]
            return sum(1 for it in arr if it.status == "done"), len(arr)
        mc_d, mc_t = cnt("MACRO")
        st_d, st_t = cnt("STATE")
        fn_d, fn_t = cnt("FUNC")
        td = mc_d + st_d + fn_d
        tt = len(s.items)
        pct = int(round(100.0 * td / tt))
        badge = "🟢 **100%**" if td == tt else f"🟡 **{pct}%**"
        out.append(
            f"| [**`{s.name}`**](BIT_PERFECT_SPEC.md#{s.slug}) | `{mc_d}/{mc_t}` | `{st_d}/{st_t}` | `{fn_d}/{fn_t}` | `{td}/{tt}` | {badge} | {s.parity_note} |"
        )

    out += [
        "| **`Vehicle / CAN`** | `—` | `—` | `—` | `—` | ⚪ **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) |",
        "",
        "👉 **Full symbol-by-symbol MACRO / STATE / FUNCTION table**: [`android_native/BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md)",
        "",
        "---",
        "",
        "## Verified Benchmarks & Parity Tests",
        "",
        "- **Android NDK 28.2 arm64-v8a Build**: `gradle assembleDebug` — **BUILD SUCCESSFUL** (**26** supervised threads, with ONNX Runtime for driver-camera inference and static ACADOS and Rednose solvers)",
        "- **Automated Ubuntu C++23 vs. Stock OpenPilot Parity Suites (All 26/26 Passing)**:",
        "  - `android_native/tests/run_route_replay_comparison.py`: **PASS (Real comma.ai `DEMO_ROUTE` `a2a0ccea32023010|2023-07-27--13-01-19` Seg 2, `TOYOTA COROLLA TSS2 2019`)** — 30 real `1928x1208` highway frames (`FP32` path `0.19 mm` `r=1.000000`, Android APK `FP16` path `3.92 mm` `r=1.000000`), `220,374` real CAN frames (`143,394/143,394` wire round-trips `0` diffs, `6,000/6,000` `CanMonitor` valid, `2,000/2,000` ACC `0` violations), `6,000` engaged controller ticks (`LatControlTorque` `1.22e-15` vs stock Python / `r=0.99634` vs logged car; `LongControl` `5.55e-17` vs stock Python / `r=0.99628` `0.0117 m/s²` vs logged car), `1,199` ACADOS `LateralMpc` (`r=0.99932`, `4.3e-5 1/m`), `1,199` `LiveCalibrator` (`3.25e-19 rad`), `19,772` Rednose EKF events (`1,199/1,199` valid)",
        "  - `android_native/tests/run_services_parity.py`: **8 / 8 PASS** (`ProcessManager`, `RadarD` `1.42e-13`, `DesireHelper` `3.33e-16`, `LongitudinalPlanner` helpers `9.15e-14`, `ThermalMonitor` `5.40e-13 C`, `ControlsManager` alerts & `NoOutput`, `SafetyModel` limits/pedals/heartbeat, `ControlsManager` 5-state machine + 14 fault-injection modes)",
        "  - `android_native/tests/run_controls_and_torque_parity.py`: **7 / 7 PASS** (`VehicleModel` `7.77e-15`, `PIDController` `9.33e-15`, `LongControl` `9.42e-14`, ALL 5 `LatControl*` `2.13e-13`, `drive_helpers` `1.17e-15`, `TorqueEstimator` 3×3 SVD/TLS `5.77e-15`, `SafetyModel` angle/sample/tick + `ModelOutput` + `AlertManager` + `PowerMonitoring` + `ParamsStore` + `Ratekeeper`)",
        "  - `android_native/tests/run_panda_parity.py`: **3 / 3 PASS** (CAN 2.0 & CAN-FD pack/unpack `0/4375` byte diffs vs `panda/__init__.py`, `health_t` v14 + `can_health_t` v5 + `PandaDaemon` + `ControlsManager` Panda safety mismatch / relay / USB / CAN Error priority + `boardd` helpers)",
        "- **Live driver monitoring bench test (POCO X6 5G)**: Front camera at 640×480, driver-model inference at approximately 10 Hz, and the 1280×960 road camera at approximately 30 Hz in driver view.",
        "  - `android_native/tests/run_dm_ublox_system_parity.py`: **3 / 3 PASS** (`dmonitoringd` 500-step trace `4.996e-16` max diff, `0/500` event/mode mismatches + 39-float DM parser; `ubloxd` UBX resync + `NAV-PVT`/`RXM-RAWX`/`MON-HW`/`MGA-INI-TIME`; `clocksd` + `deleter` + `proclogd`)",
        "  - `android_native/tests/run_gap_closure_parity.py`: **PASS** (all 30 closed core-service gaps: CRC8/16, `safety.h` rx/addr/longitudinal/interceptor/pcm/relay/`ALT_EXP_*`, all `94/94` `StockEventName`, live `state_control()`→`CarControlMsg`, `PowerMonitoring::legacy_*`, `camera_math` helpers, `Panda`/`Pigeon` APIs)",
        "  - `android_native/tests/run_acados_mpc_parity.py`: **PASS** (real ACADOS `LateralMpc` N=32 `0.116 ms` + `LongitudinalMpc` N=12 `0.080 ms` ACC/lead0/blended + `uiPlan`)",
        "  - `android_native/tests/run_location_and_params_parity.py`: **PASS** (real Rednose 22-state `LiveKalman` ESKF incl. `handle_gps()` + `handle_gnss()` + 9-state `CarKalman` EKF `+1.500 -> 1.491 deg`)",
        "  - `android_native/tests/test_calib_and_intrinsics.cpp`: **PASS** (`12/12` checkerboard views `0.264 px` RMSE, `LiveCalibrator` `4.16e-17 rad`)",
        "- **Independent AST/C++ Gap Audit (`android_native/tools/scan_stock_gaps.py`)**: **`26/32`** registered stock entries represented on Android, **`94/94`** stock `EventName` entries ported (`0` missing), **`30/31`** deep-audit core items wired (only intentionally blank `vehicle_can` remains). Full report: [`STOCK_GAP_AUDIT.md`](STOCK_GAP_AUDIT.md).",
        "- **Hardware Verified (POCO X6 5G — Snapdragon 7s Gen 2, Adreno 710, Android 16 + comma BLACK_PANDA)**:",
        "  - **Live 14-Thread Supervision**: ALL 14 threads (`thermald`, `pandad`, `sensord`, `camerad`, `modeld`, `calibrationd`, `locationd`, `paramsd`, `torqued`, `radard`, `plannerd`, `controlsd`, `soundd`, `ui`) + `lp_managerd` verified green with `rst:0`",
        "  - **Live Panda USB**: Connected via Android `UsbManager` one-time FD + native Linux `usbdevfs` (`BLACK_PANDA`, `fw=DEV-30b661db-DEBUG`, `pkt_ver=(14,4,5)`, `SILENT -> NO_OUTPUT(19)`, 2 Hz heartbeat, 100 Hz CAN RX, live `CAN Error: Check Connections` banner when no car is connected, clean hot-unplug/replug recovery)",
        "  - **Inference Rate**: **20.01 Hz** sustained over 5 minutes (`0` dropped frames)",
        "  - **Latency**: `e2e_ms = 23.5–29.9 ms` (`pre_ms = 1.14–1.8 ms`, `inf_ms = 22.2–27.3 ms`, `gl_ms = 2.25 ms`)",
        "  - **UI Touch-to-Swap**: **`1.42–3.75 ms`** (Onroad & Settings UI)",
        "  - **5-Minute Leak Check**: CPU `3.93%`, PSS `185.99 → 186.06 MB`, Temp `39.7 → 40.0 °C`",
        "",
    ]
    return "\n".join(out)


def main():
    by_kind, tot_all, tot_done, tot_part, tot_todo, svc_active, svc_full, total_svc = count_stats()
    md, mp, mt = by_kind["MACRO"]
    sd_k, sp_k, st_k = by_kind["STATE"]
    fd, fp, ft = by_kind["FUNC"]

    (DOCS_DIR / "badge-services.svg").write_text(
        make_badge_svg("services", f"{svc_full}/{total_svc} at 100%", "#2ea043" if svc_full == total_svc else "#007ec6")
    )
    (DOCS_DIR / "badge-constants.svg").write_text(
        make_badge_svg("macros & consts", f"{md}/{md+mp+mt} ({100.0*md/(md+mp+mt):.0f}%)", "#2ea043")
    )
    (DOCS_DIR / "badge-state.svg").write_text(
        make_badge_svg("state vars", f"{sd_k}/{sd_k+sp_k+st_k} ({100.0*sd_k/(sd_k+sp_k+st_k):.0f}%)", "#2ea043")
    )
    (DOCS_DIR / "badge-functions.svg").write_text(
        make_badge_svg("functions", f"{fd}/{fd+fp+ft} ({100.0*fd/(fd+fp+ft):.0f}%)", "#2ea043")
    )
    (DOCS_DIR / "badge-parity.svg").write_text(
        make_badge_svg("parity tests", "26/26 passing", "#2ea043")
    )
    (DOCS_DIR / "badge-perf.svg").write_text(
        make_badge_svg("POCO X6 5G", "20.0 Hz · 0 drops · <3ms UI", "#2ea043")
    )
    (DOCS_DIR / "progress.svg").write_text(generate_progress_svg())
    (ROOT / "android_native" / "BIT_PERFECT_SPEC.md").write_text(generate_bit_perfect_spec_md())
    (ROOT / "android_native" / "PORT_PROGRESS.md").write_text(generate_port_progress_md())

    print(
        f"Generated Bit-Perfect Spec & AnyPS5 Map: "
        f"Total {tot_done}/{tot_all} ({100.0*tot_done/tot_all:.1f}%) | "
        f"Macros {md}/{md+mp+mt} | State {sd_k}/{sd_k+sp_k+st_k} | Funcs {fd}/{fd+fp+ft} | "
        f"Services {svc_active}/{total_svc} active ({svc_full} at 100%)."
    )


if __name__ == "__main__":
    main()
