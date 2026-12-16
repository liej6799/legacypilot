# LegacyPilot Native Android (NDK C++23, Zero-Copy GPU, 20 Hz)

Pure native Android NDK **C++23** implementation of stock openpilot (`legacy_modeld` `supercombo` + road camera + lane-line/road-edge/path UI + managed driving services + fail-closed safety model) branched from Feb 28, 2024 (`4042aa6`, prior to LXC support).

## Port Progress vs. Stock Ubuntu OpenPilot

See [`PORT_PROGRESS.md`](PORT_PROGRESS.md) for full parity numbers & device benchmarks.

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

## Design Principles

- **Zero per-frame Java / JNI overhead**: `MainActivity.kt` (~95 lines, no AndroidX) requests `CAMERA` permission **once** and passes the `Surface` + `AssetManager` + binary cache directory **once** to C++. All camera capture, GPU preprocessing, inference, calibration, and OpenGL ES 3.2 UI rendering execute in dedicated native C++23 pthreads.
- **Zero Python on Android**: All openpilot Python geometry, camera intrinsics, Euler/quaternion rotations, warp matrices (`common/transformations/camera.py`, `model.py`, `orientation.py`), and online `LiveCalibrator` (`selfdrive/locationd/calibrationd.py`) are ported directly to `cpp/core/` in C++23 (`-std=c++23`) and regression-tested against stock openpilot on Ubuntu PC.
- **True Zero-Copy GPU Pipeline targeting 20 Hz**:
  1. **NDK Camera2 (`camera_ndk.cpp`)**: Captures `AIMAGE_FORMAT_YUV_420_888` at stock Comma 2 / Infinix road resolution (`1164x874`, or closest supported 4:3 resolution with scaled intrinsics) locked to 20 Hz (`AImageReader_newWithUsage` with `AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE | AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER`).
  2. **Zero-Copy Display + Warp (`gl_renderer.cpp`)**: Imports each `AHardwareBuffer*` via `eglCreateImageKHR(EGL_NATIVE_BUFFER_ANDROID)` -> `GL_TEXTURE_EXTERNAL_OES` (handles AFBC/NV12/NV21/tiled hardware buffers in GPU hardware with zero CPU copy). Warps directly into a single pre-allocated 512x256 GPU `AHardwareBuffer` imported **once** into OpenCL via `clImportMemoryARM(CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM)` (with automatic direct camera AHB `clImportMemoryARM` support for linear YUV).
  3. **Zero-Copy OpenCL Preprocess + FP16 Thneed (`cl_preprocess.cpp`, `thneed_runner.cpp`)**: Executes stock `loadyuv.cl` temporal frame shift directly into Thneed's GPU `input_imgs` (`1x12x128x256`) buffer on the same OpenCL command queue, runs FP16 `IMAGE=2` `supercombo.thneed`, and caches compiled GPU binaries on disk for instant subsequent launches.
  4. **OpenGL ES 3.2 Lane-Line UI (`gl_renderer.cpp`)**: Projects 3D predictions (`4 lane lines`, `2 road edges`, `driving path`) identically to stock `selfdrive/ui/ui.cc` and renders the camera feed + overlays + lightweight GPU bitmap-font telemetry HUD directly to `ANativeWindow`.

## Directory Layout

- `cpp/core/` — Portable C++23 core (compiles identically on Android NDK `arm64-v8a` and Ubuntu Linux x86_64):
  - `camera_math.hpp`, `live_calibration.hpp`, `model_output.hpp`, `json_min.hpp`
  - `cl_loader.{hpp,cpp}`, `cl_preprocess.{hpp,cpp}`, `thneed_runner.{hpp,cpp}`, `driving_engine.hpp`
- `cpp/android/` — Android NDK C++23 runtime (`camera_ndk`, `gl_renderer`, `pipeline`, `jni_bridge`)
- `app/` — Minimal Gradle 8.9 / AGP 8.5.2 / NDK 28.2.13676358 project bundling `assets/supercombo.thneed`
- `tools/compile_portable_thneed.py` — Compiles stock `selfdrive/legacy_modeld/models/supercombo.onnx` to portable OpenCL `.thneed`
- `tests/` — Ubuntu PC numerical parity & regression suite comparing stock openpilot vs native C++23
- `tools/benchmark_compare.sh` — On-device ADB installation and 20 Hz latency/FPS benchmark script

## Build & Test Commands

### 1. Ubuntu PC Parity & Regression Test (Stock openpilot vs Native C++23)
```bash
cmake -S android_native -B /tmp/lp_host_build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/lp_host_build -j$(nproc)
/tmp/lp_venv/bin/python android_native/tests/run_comparison_test.py \
  /tmp/lp_host_build/test_core_parity \
  android_native/app/app/src/main/assets/supercombo.thneed \
  /tmp/supercombo_fp32.thneed
```

### 2. Build Android NDK C++23 APK (`arm64-v8a`)
```bash
cd android_native/app
gradle assembleDebug
# Output: android_native/app/app/build/outputs/apk/debug/app-debug.apk
```

### 3. On-Device 20 Hz Benchmark
```bash
./android_native/tools/benchmark_compare.sh
```
