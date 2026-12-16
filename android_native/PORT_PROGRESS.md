# LegacyPilot Native Android (NDK C++23) Port Progress

Branch: `native-android` (branched from pre-LXC commit `4042aa6`, Feb 2024)  
Architecture: **Pure Android NDK C++23 (`Clang 19 / NDK 28.2`), Zero Python on Android, Zero Per-Frame Java/Kotlin, Zero-Copy Camera2 → EGL/GLES 3.2 → OpenCL FP16 Thneed GPU Inference**  
Reference Hardware Verified: **POCO X6 5G** (Snapdragon 7s Gen 2, Adreno 710, Android 16)

---

## Overall Progress Summary

| Area | Completion | Notes |
|---|---:|---|
| Camera + Zero-Copy GPU Inference (`camerad` + `modeld`) | **95%** | 20.0 Hz sustained (`drop=0`, `ZC-EGL-IMG-CL`); needs full `modelV2` field unpacking (`velocity`, `acceleration`, `orientation`, `orientationRate`, `meta.desireState`, `leadsV3` stds & `lead1`) |
| Stock OpenPilot GLES 3.2 UI (`ui`) | **95%** | Stock `Spinner`, `Sidebar`, `OnroadWindow`, `OnroadAlerts`, `OffroadHome`, `Settings` (`Device`/`Camera`/`Toggles`/`Software`), HarfBuzz GPOS-kerned `Inter` + `JetBrainsMono`, `< 3 ms` decoupled touch latency |
| Camera Intrinsics & Extrinsics Calibration (`calibrationd` + Board Calib) | **100%** | `calibrationd` bit-exact (`4.2e-17 rad`), live 9×6 checkerboard Zhang + LM intrinsics verified on device (`RMSE=0.63 px`), stock `OnroadAlerts` + `DevicePanel` UI |
| Process Supervision (`managerd` → Managed Threads) | **90%** | 9 supervised threads with policies, heartbeat watchdogs, crash auto-restart & live `managerState` |
| Core Driving Services (`radard`, `thermald`, `sensord`, `plannerd`, `controlsd`) | **65%** | `radard` & `desire_helper` 100% bit-exact; `plannerd` needs real ACADOS C solvers (`LateralMpc` N=32, `LongitudinalMpc` N=12); `controlsd` needs `AlertManager`, `VehicleModel`, `PIDController`, `LongControl`, `LatControl*`, `drive_helpers` |
| Safety Model (`panda/board/safety.h` + Fail-Closed Health) | **95%** | Generic safety limits, pedals, 2 s heartbeat watchdog & 14-fault fail-closed `controlsd` enforcement verified; vehicle CAN hooks intentionally left blank (`NO_OUTPUT`) |
| Localization & Online Learning (`locationd`, `paramsd`, `torqued`) | **0%** | Next milestone: native C++/Eigen `LiveKalman` (`locationd`), `CarKalman` (`paramsd`), and `TorqueEstimator` (`torqued`) |

---

## Service-by-Service Parity Matrix (vs. Stock Ubuntu OpenPilot)

| Service / Library | Stock Source | Native C++23 Port | Parity / Progress | Remaining to 100% Bit-Exact |
|---|---|---|---:|---|
| **`camerad`** | `selfdrive/camerad` | `cpp/android/camera_ndk.cpp` | **100%** | NDK Camera2 zero-copy AHB (`drop=0`, 20–30 Hz) |
| **`modeld`** | `selfdrive/hybrid_modeld/models/driving.cc` | `cpp/core/thneed_runner.cpp`, `model_output.hpp` | **85%** | Unpack `velocity[33]`, `acceleration[33]`, `orientation[33]`, `orientationRate[33]`, `meta.desireState[8]`, `leadsV3` stds & `lead1` |
| **`ui`** | `selfdrive/ui/qt/*` | `cpp/android/stock_ui.cpp`, `gl_renderer.cpp` | **95%** | Stock GLES 3.2 UI + HarfBuzz GPOS `Inter` fonts + `< 3 ms` touch latency |
| **`calibrationd`** | `selfdrive/locationd/calibrationd.py` | `cpp/core/live_calibration.hpp` | **100%** | Bit-exact verified (`4.2e-17 rad`) + 9×6 board intrinsics (`RMSE=0.63 px`) |
| **`radard`** | `selfdrive/controls/radard.py` | `cpp/core/radar_service.hpp` | **100%** | Bit-exact verified (`1.4e-13`); wire `leadsV3` stds & `lead1` from `modeld` |
| **`desire_helper`** | `selfdrive/controls/lib/desire_helper.py` | `cpp/core/planner_service.hpp` | **100%** | Bit-exact verified (`3.3e-16`); wire `meta.desireState` from `modeld` |
| **`plannerd` (MPC)** | `selfdrive/controls/plannerd.py`, `lat_mpc.py`, `long_mpc.py` | `cpp/core/planner_service.hpp` | **35%** | Helpers bit-exact (`9.1e-14`); port real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers (`LateralMpc` N=32, `LongitudinalMpc` N=12) + `publish_ui_plan` |
| **`controlsd`** | `selfdrive/controls/controlsd.py`, `events.py`, `lib/*` | `cpp/core/controls_service.hpp` | **45%** | 5-state machine & 14-fault fail-closed checks verified; port `AlertManager`, `VehicleModel`, `PIDController`, `LongControl`, `LatControl*`, `drive_helpers` |
| **`safety_model`** | `panda/board/safety.h` | `cpp/core/safety_model.hpp` | **95%** | Generic limits, pedals & 2 s heartbeat verified (vehicle CAN hooks blank `NO_OUTPUT`); add `steer_angle_cmd_checks` & `update_sample()` |
| **`thermald`** | `selfdrive/thermald/thermald.py`, `power_monitoring.py` | `cpp/core/thermal_service.hpp` | **70%** | Thermal hysteresis bit-exact (`5.4e-13 °C`); port `PowerMonitoring` |
| **`managerd`** | `selfdrive/manager/manager.py`, `process.py` | `cpp/core/process_manager.hpp` | **90%** | 9 supervised threads, policies, watchdog & crash auto-restart verified |
| **`sensord`** | `system/sensord` | `cpp/android/sensor_ndk.cpp` | **85%** | NDK `ASensorManager` gyro + accel (~90–100 Hz); add mag/bias alignment for `locationd` |
| **`locationd`** | `selfdrive/locationd/locationd.cc` + `live_kf` | *Not yet ported* | **0%** | Port stock C++/Eigen Rednose `LiveKalman` EKF (`liveLocationKalman`) |
| **`paramsd`** | `selfdrive/locationd/paramsd.py` + `car_kf` | *Not yet ported* | **0%** | Port Rednose `CarKalman` C++/Eigen EKF (`liveParameters`) |
| **`torqued`** | `selfdrive/locationd/torqued.py` | *Not yet ported* | **0%** | Port `TorqueBuckets` + SVD/TLS estimator (`liveTorqueParameters`) |
| **Vehicle / CAN** | `selfdrive/car/*`, `pandad`, `boardd` | `BlankNoOutputHooks` | **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) until core stack is 100% |

### 1. Completed & Bit-Exact Verified (100% Core Logic Parity)
- **`calibrationd`** (`selfdrive/locationd/calibrationd.py` → `cpp/core/live_calibration.hpp`)
  - 2,500-step cross-test across all 4 states `[Uncalibrated, Calibrated, Invalid, Recalibrating]`: `0` mismatches, max `smooth_rpy` error `4.163e-17 rad`, max spread error `2.776e-17 rad`.
  - Uses honest `carState.v_ego` (no synthetic pose speed fallback) + stock `OnroadAlerts` & `DevicePanel` UI.
- **`radard`** (`selfdrive/controls/radard.py` → `cpp/core/radar_service.hpp`)
  - 500-step / 1,000-lead cross-test (`KF1D`, `KalmanParams`, `Track`, `laplacian_pdf`, `match_vision_to_track`, `lead_from_vision`, `get_lead`, `RadarD`): `0` flag mismatches, max float error `1.421e-13`.
  - *Remaining wiring*: pass `leadsV3[0]` stds and `leadsV3[1]` once `model_output.hpp` unpacks them.
- **`desire_helper`** (`selfdrive/controls/lib/desire_helper.py` → `cpp/core/planner_service.hpp`)
  - 1,000-step cross-test across all 4 lane-change states: `0` mismatches, max `lane_change_ll_prob` error `3.331e-16`.
  - *Remaining wiring*: pass `meta.desireState` lane-change probabilities once `model_output.hpp` unpacks them.
- **Internal Camera Intrinsics Calibration** (`cpp/core/intrinsic_calibrator.hpp`)
  - Pure C++23 multi-scale ChESS saddle detector + `cornerSubPix` + 9×6 grid growth + Zhang DLT/conic + Schur-complement LM (`fx, fy, cx, cy, k1, k2`).
  - Synthetic test: `12/12` views, `0.11%` fx error, `0.264 px` RMSE. Live POCO X6 5G test: `23` views, `RMSE=0.63 px`, persisted across restarts.
- **Zero-Copy Camera2 + OpenCL Thneed Inference** (`cpp/android/camera_ndk.*`, `cpp/android/gl_renderer.*`, `cpp/core/thneed_runner.cpp`, `cpp/core/cl_preprocess.cpp`)
  - Exact stock `medmodel` 512×256 YUV420 6-channel warp + FP16 `IMAGE=2` OpenCL runner, verified against stock Ubuntu ONNX/Thneed.

### 2. Ported & Running — Remaining Gaps to Reach 100% Bit-Exact Parity
- **`modeld` Output Unpacking** (`selfdrive/hybrid_modeld/models/driving.cc` → `cpp/core/model_output.hpp`) — **~85%**
  - Binary `ModelOutput` layout is 100% verified (5,960 floats + 512 recurrent = 6,472 floats).
  - *Remaining*: unpack `velocity[33]`, `acceleration[33]`, `orientation[33]`, `orientationRate[33]`, `meta.desireState[8]`, `leadsV3[0]` stds (`xStd/yStd/vStd`), and `leadsV3[1]`.
- **`plannerd` (Lateral & Longitudinal MPC)** (`selfdrive/controls/plannerd.py`, `lateral_planner.py`, `longitudinal_planner.py`, `lat_mpc.py`, `long_mpc.py` → `cpp/core/planner_service.hpp`) — **~35%**
  - Helper functions (`get_max_accel`, `limit_accel_in_turns`, `get_speed_error`, `get_t_follow`) verified to `9.148e-14`.
  - *Remaining*: replace lightweight curvature/PD approximation with real **ACADOS SQP_RTI + HPIPM + BLASFEO** generated C solvers (`LateralMpc` N=32, `LongitudinalMpc` N=12) compiled natively for Android NDK + `publish_ui_plan`.
- **`controlsd` (Closed-Loop Controllers & Alerts)** (`selfdrive/controls/controlsd.py` + `lib/*` → `cpp/core/controls_service.hpp`) — **~45%**
  - 5-state machine (`Disabled`, `PreEnabled`, `Enabled`, `SoftDisabling` 3.0 s, `Overriding`), `ET` event mask, and all 14 core-service fail-closed checks ported & fault-injection tested.
  - *Remaining*: `AlertManager` (`alertmanager.py`), `VehicleModel` (`vehicle_model.py`), `PIDController` (`pid.py`), `LongControl` (`longcontrol.py`), `LatControl{PID,Torque,INDI,LQR,Angle}` (`latcontrol*.py`), `drive_helpers.py` (`VCruiseHelper`, lag-adjusted curvature, rate limits).
- **`safety_model`** (`panda/board/safety.h` → `cpp/core/safety_model.hpp`) — **~95%**
  - Generic safety limits (`max_limit_check`, `rt_rate_limit_check`, `dist_to_meas_check`, `driver_limit_check`, `steer_torque_cmd_checks`, `longitudinal_{accel,gas,brake}_checks`), pedal/cruise rules, 2 s heartbeat watchdog, and blank `NoOutput` hooks verified.
  - *Remaining*: `steer_angle_cmd_checks`, `update_sample()` rolling 6-sample min/max helper; vehicle-specific CAN hooks intentionally left blank.
- **`thermald`** (`selfdrive/thermald/thermald.py` + `power_monitoring.py` → `cpp/core/thermal_service.hpp`) — **~70%**
  - `FirstOrderFilter` + `THERMAL_BANDS` hysteresis verified (`0/400` mismatches, `5.4e-13 °C`) + live Android sysfs readers.
  - *Remaining*: `PowerMonitoring` (`power_monitoring.py`) offroad battery/voltage integration.
- **`managerd`** (`selfdrive/manager/manager.py` → `cpp/core/process_manager.hpp`) — **~90%**
  - Managed-thread supervisor (`AlwaysRun`/`OnlyOnroad`/`OnlyOffroad`), watchdog timeout detection, crash auto-restart, and `ManagerStateMsg` verified.
- **`sensord`** (`system/sensord` → `cpp/android/sensor_ndk.*`) — **~85%**
  - NDK `ASensorManager` gyro + accelerometer streaming at ~90–100 Hz into `ServiceBus::imu_sensor`.
  - *Remaining*: magnetometer/uncalibrated bias fields & timestamp alignment for `locationd`.

### 3. Not Yet Ported (Next Milestones)
- **Core Driving Stack (Planned Next)**:
  - **`locationd`** (`selfdrive/locationd/locationd.cc` + Rednose `LiveKalman` C++/Eigen EKF)
  - **`paramsd`** (`selfdrive/locationd/paramsd.py` + Rednose `CarKalman` C++/Eigen EKF)
  - **`torqued`** (`selfdrive/locationd/torqued.py` — `TorqueBuckets` + SVD/TLS online estimator)
- **Vehicle / Non-Driving / Hardware Daemons (Deferred)**:
  - Vehicle-specific CAN interfaces & Panda (`pandad`, `boardd`, `selfdrive/car/*`) — intentionally left blank for now
  - Driver monitoring (`dmonitoringmodeld`, `dmonitoringd`)
  - Audio alerts (`soundd`), telemetry logging (`loggerd`, `deleter`, `uploader`), GPS (`ubloxd`, `laikad`), cloud (`manage_athenad`, `updated`)

---

## Live Benchmarks & Verified Test Suites

### POCO X6 5G Live Telemetry (9 Managed Threads, 5-Min Steady-State + Latest Build)
- **Inference Rate**: **20.01 Hz** (`0` dropped frames across 300 s; latest build `19.67–20.46 Hz`, `drop=0`)
- **Latency**: `e2e_ms = 27.6–29.9 ms` (`pre_ms = 1.22 ms`, `inf_ms = 25.6–27.3 ms` Adreno 710 OpenCL, `gl_ms = 2.25 ms`)
- **UI Touch-to-Swap Latency**: **`2.23–3.20 ms`** (Onroad decoupled), **`1.87–2.64 ms`** (Settings UI)
- **5-Minute Resource Stability (Zero Leak)**: CPU `3.93%` (8-core total), PSS `185.99 → 186.06 MB`, Native Heap `15.14 → 15.17 MB`, Temp `39.7 → 40.0 °C`
- **Live Managed Threads (`managerd`)**: All 9 running green with `rst:0` (`thermald`, `sensord`, `camerad`, `modeld`, `calibrationd`, `radard`, `plannerd`, `controlsd`, `ui`) and `Safety Model: NO_OUTPUT (Blank Vehicle) | DISABLED | Health: OK`

### Automated C++23 vs. Stock Ubuntu Parity Tests
- `android_native/tests/run_services_parity.py`: **8 / 8 suites passing** (ProcessManager lifecycle/crash/watchdog, RadarD, DesireHelper, LongitudinalPlanner helpers, ThermalMonitor, ControlsManager alerts & blank NoOutput fail-closed, SafetyModel limits/pedals/heartbeat, ControlsManager 5-state machine + 14 core-service fault-injection modes)
- `android_native/tests/test_calib_and_intrinsics.cpp`: **PASS** (`12/12` checkerboard views, `0.264 px` RMSE, `LiveCalibrator`)
- `android_native/tests/run_extensive_comparison.py`: **PASS** (C++23 warp/preprocess/model vs. stock Ubuntu openpilot)
- `android_native/tests/run_5min_profile.py`: **PASS** (300 s real-device thermal/memory/FPS stress profile)
