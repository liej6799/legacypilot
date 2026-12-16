# LegacyPilot Native Android (NDK C++23) — Port Progress & Audit

[![services](docs/badge-services.svg)](#service-by-service-audit) [![macros](docs/badge-constants.svg)](BIT_PERFECT_SPEC.md) [![state](docs/badge-state.svg)](BIT_PERFECT_SPEC.md) [![functions](docs/badge-functions.svg)](BIT_PERFECT_SPEC.md) [![parity](docs/badge-parity.svg)](#verified-benchmarks--parity-tests) [![device](docs/badge-perf.svg)](#verified-benchmarks--parity-tests)

[![LegacyPilot Bit-Perfect Port Map](docs/progress.svg)](BIT_PERFECT_SPEC.md)

<sub>* Tracks **152** exact stock Ubuntu openpilot items (**85** bit-exact / **55.9%**, **9** partial, **58** remaining) — including every MACRO/CONSTANT, STATE variable, and FUNCTION across **16** crucial services (**13/16** active, **4** at 100%). Full line-by-line symbol table: [`BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md).</sub>

---

## Service-by-Service Audit

| Service | Macros/Consts | State Vars | Functions | Total | Status | Remaining Items to Port |
|---|---:|---:|---:|---:|---|---|
| [**`common`**](BIT_PERFECT_SPEC.md#common) | `6/6` | `1/2` | `3/4` | `10/12` | 🟡 **83%** | `Ratekeeper::{interval, next_frame_time, fram`, `Ratekeeper::{keep_time, monitor_time}` |
| [**`camerad`**](BIT_PERFECT_SPEC.md#camerad) | `2/2` | `2/2` | `3/3` | `7/7` | 🟢 **100%** | None (100% bit-exact) |
| [**`modeld`**](BIT_PERFECT_SPEC.md#modeld) | `5/5` | `2/4` | `3/4` | `10/13` | 🟡 **77%** | `ParsedDrivingOutput::{velocity[33], accelera`, `ParsedDrivingOutput::{desire_state[8], leads`, `parse_model_output` |
| [**`calibrationd`**](BIT_PERFECT_SPEC.md#calibrationd) | `5/5` | `1/1` | `4/4` | `10/10` | 🟢 **100%** | None (100% bit-exact) |
| [**`sensord`**](BIT_PERFECT_SPEC.md#sensord) | `1/1` | `1/2` | `1/3` | `3/6` | 🟡 **50%** | `Uncalibrated gyro + magnetometer + temperatu`, `ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED + MAGNET`, `Sensor timestamp to CLOCK_BOOTTIME/MONOTONIC` |
| [**`managerd`**](BIT_PERFECT_SPEC.md#managerd) | `2/2` | `1/1` | `2/3` | `5/6` | 🟡 **83%** | `Persistent Params key-value store` |
| [**`ui`**](BIT_PERFECT_SPEC.md#ui) | `1/1` | `1/1` | `3/4` | `5/6` | 🟡 **83%** | `Render uiPlan MPC trajectory path` |
| [**`thermald`**](BIT_PERFECT_SPEC.md#thermald) | `2/4` | `1/2` | `2/4` | `5/10` | 🟡 **50%** | `TEMP_TAU`, `CAR_CHARGING_RATE_W`, `PowerMonitoring::{power_used_uWh, car_voltag`, `PowerMonitoring::{calculate, _perform_integr`, `set_offroad_alert_if_changed` |
| [**`radard`**](BIT_PERFECT_SPEC.md#radard) | `3/3` | `2/2` | `4/4` | `9/9` | 🟢 **100%** | None (100% bit-exact) |
| [**`desire_helper`**](BIT_PERFECT_SPEC.md#desire_helper) | `2/2` | `1/1` | `1/1` | `4/4` | 🟢 **100%** | None (100% bit-exact) |
| [**`plannerd (MPC)`**](BIT_PERFECT_SPEC.md#plannerd-mpc) | `2/6` | `0/2` | `1/7` | `3/15` | 🟡 **20%** | `PATH_COST`, `LAT_MPC: N`, `LONG_MPC: N`, `T_FOLLOW: Aggressive`, `LateralPlanner::{factor1, factor2, x0[4], pa` (+7 more — [spec](BIT_PERFECT_SPEC.md#plannerd-mpc)) |
| [**`controlsd`**](BIT_PERFECT_SPEC.md#controlsd) | `3/6` | `1/7` | `1/7` | `5/20` | 🟡 **25%** | `LDW_MIN_SPEED`, `V_CRUISE_MIN`, `ACCELERATION_DUE_TO_GRAVITY`, `AlertManager::{alerts[alert_type] -> AlertEn`, `VehicleModel::{m, j, l, aF, aR, chi, cF, cR,` (+10 more — [spec](BIT_PERFECT_SPEC.md#controlsd)) |
| [**`safety_model`**](BIT_PERFECT_SPEC.md#safety_model) | `2/3` | `2/3` | `5/6` | `9/12` | 🟡 **75%** | `MAX_WRONG_COUNTERS`, `desired_angle_last, angle_meas`, `steer_angle_cmd_checks / update_sample / res` |
| [**`locationd`**](BIT_PERFECT_SPEC.md#locationd) | `0/4` | `0/2` | `0/4` | `0/10` | ⚪ **0%** | `VISION_DECIMATION`, `ACCEL_SANITY`, `VALID_TIME_SINCE_RESET`, `EARTH_GM` (+6 more — [spec](BIT_PERFECT_SPEC.md#locationd)) |
| [**`paramsd`**](BIT_PERFECT_SPEC.md#paramsd) | `0/2` | `0/2` | `0/2` | `0/6` | ⚪ **0%** | `MAX_ANGLE_OFFSET_DELTA`, `LATERAL_ACC_SENSOR_THRESHOLD`, `CarKalman 8-state EKF: STIFFNESS, STEER_RATI`, `ParamsLearner::{kf, active, speed, yaw_rate,` (+2 more — [spec](BIT_PERFECT_SPEC.md#paramsd)) |
| [**`torqued`**](BIT_PERFECT_SPEC.md#torqued) | `0/3` | `0/1` | `0/2` | `0/6` | ⚪ **0%** | `HISTORY`, `FRICTION_FACTOR`, `STEER_BUCKET_BOUNDS`, `TorqueBuckets {8 deques of [x, 1.0, y]}, NPQ` (+2 more — [spec](BIT_PERFECT_SPEC.md#torqued)) |
| **`Vehicle / CAN`** | `—` | `—` | `—` | `—` | ⚪ **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) |

👉 **Full symbol-by-symbol MACRO / STATE / FUNCTION table**: [`android_native/BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md)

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
