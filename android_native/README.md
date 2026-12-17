# LegacyPilot Native Android (NDK C++23, Zero-Copy GPU, 20 Hz)

Pure native Android NDK **C++23** implementation of stock openpilot (`legacy_modeld` `supercombo` + road camera + lane-line/road-edge/path UI + managed driving services + fail-closed safety model) branched from Feb 28, 2024 (`4042aa6`, prior to LXC support).

## Status

[![services](docs/badge-services.svg)](BIT_PERFECT_SPEC.md#summary-by-service) [![macros & consts](docs/badge-constants.svg)](BIT_PERFECT_SPEC.md) [![state vars](docs/badge-state.svg)](BIT_PERFECT_SPEC.md) [![functions](docs/badge-functions.svg)](BIT_PERFECT_SPEC.md) [![parity tests](docs/badge-parity.svg)](PORT_PROGRESS.md#verified-benchmarks--parity-tests) [![POCO X6 5G](docs/badge-perf.svg)](PORT_PROGRESS.md#verified-benchmarks--parity-tests)

[![LegacyPilot Bit-Perfect Port Map](docs/progress.svg)](BIT_PERFECT_SPEC.md)

<sub>* Tracks **182** exact stock Ubuntu openpilot items (**182/182 · 100.0%** bit-exact: **63/63** macros & constants, **42/42** state variables, **77/77** functions & solvers) across **23** crucial driving & system services (**23/23** active, **23/23** at 100%), plus **94/94** stock `events.py` definitions and **26** supervised Android NDK threads (vehicle-specific CAN hooks intentionally blank `SafetyMode::NoOutput`). Complete symbol-by-symbol specification: [`BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md) · Summary & benchmarks: [`PORT_PROGRESS.md`](PORT_PROGRESS.md) · Independent gap audit: [`STOCK_GAP_AUDIT.md`](STOCK_GAP_AUDIT.md). Regenerate via `python3 android_native/tools/generate_progress_map.py`.</sub>

[Stock vs. Android service status](MANAGER_INVENTORY.md) · [Symbol dump](MANAGER_SYMBOLS.tsv)

## Driver monitoring

`camerad` can capture the rear road camera and front driver camera concurrently. The native
`dmonitoringmodeld` worker runs the stock ONNX model on front-camera YUV frames, and
`dmonitoringd` consumes fresh results. It falls back to passive monitoring if the model stream
expires. If a concurrent session fails, the app retries with the road camera alone.
The front frames are used in memory for inference.

A parked bench run on the POCO X6 5G measured approximately 10 Hz of driver inference with a
640×480 front stream while the 1280×960 rear stream ran at approximately 30 Hz. Driver monitoring
runs on-road or during driver view. The bench run exercised capture and inference alongside the
road camera. It did not exercise the on-road driving model or encoder.

## Panda GPS and device statistics

`pigeond` manages the Grey Panda’s UART GPS on-road and sends raw UBX to `ubloxd`.
It configures and checks the receiver, retries failed startup, and powers it down when the
service stops. The existing Android location input can supply fixes when it is enabled and the Panda
source has no recent fix. The `dp_no_gps_ctrl` setting disables both receiver workers.

`statsd` records Android device and service health metrics in `files/stats/` using InfluxDB
line protocol. It writes a window every 60 seconds, when the on-road state changes, and at
a graceful service stop. The data stays on the phone.

The host test exercises receiver setup, fragmented UBX packets, backup shutdown, and stats file
generation.

```bash
cmake -G Ninja -S android_native -B /tmp/lp-pigeon-stats-host
cmake --build /tmp/lp-pigeon-stats-host --target test_pigeon_stats
/tmp/lp-pigeon-stats-host/test_pigeon_stats "$(mktemp -d)"
```

## Native crash reports

On launch, the app copies its native crash records from Android’s process exit history into
`files/tombstones/<timestamp>-<pid>/`. Each report contains `report.json`. Android 12 and
later can also supply `tombstone.pb` when the system still has the trace. Reports stay in the
app’s private storage. The collector retains the 16 newest reports and caps each trace at 8 MiB.

For a debug build, inspect saved reports over ADB.

```bash
adb shell run-as com.legacypilot.nativeapp ls files/tombstones
```

## Route logging

`loggerd`, `logcatd`, and `encoderd` start on-road when `dp_logging` is enabled. Android writes
uncompressed `rlog` and decimated `qlog` files under the app's `files/routes` directory. Segments
target 60 seconds, use stock cereal route and segment sentinels, and can be opened with the stock log
reader. The recorder covers the mapped CAN, vehicle and controls state, camera metadata, model
trajectories, planner, calibration, clock, device and manager events. `logcatd` adds logs from
the app's own process using Android's [binary logcat stream](https://android.googlesource.com/platform/system/logging/+/refs/heads/main/logcat/logcat.cpp).

`encoderd` sends the road-camera frames through a hardware HEVC encoder on a dedicated EGL
surface. The route writer stores `fcamera.hevc` and adds `roadEncodeIdx` to both rlog and qlog.
Video segments start at a keyframe with the decoder parameter sets. After a lost packet or
encoder restart, recording resumes at the next keyframe in a new segment.
[Android MediaCodec](https://developer.android.com/reference/android/media/MediaCodec)

`logmessaged` collects the app's native diagnostics on- and off-road. It keeps normal Android
logcat output available, persists INFO and higher in rotating `files/log/swaglog.*` JSON files,
and sends `logMessage` to rlog. ERROR and higher also appear as `errorLogMessage` in both rlog and qlog.

The app uploads closed `qlog` and `rlog` segments while off-road when `files/connect-killer-url`
contains the Connect Killer base URL. It registers a device key in Android Keystore, compresses
logs to bzip2 for transport, and keeps per-server upload receipts. Uploads retry while the app is
running. The local files remain uncompressed, and road video stays on the phone. For a debug
installation, configure the server with:

```bash
printf '%s\n' http://100.96.45.27:3111 | adb shell -T "run-as com.legacypilot.nativeapp sh -c 'cat > files/connect-killer-url'"
```

The port still needs complete topic and field coverage, driver and wide-road video, and low-bitrate
`qcamera.ts`. The build downloads a pinned Cap’n Proto release and builds the host schema compiler
and Android runtime from it. [Cap’n Proto build tools](https://capnproto.org/install.html)

Run the host route log test from the repository root with Python `pycapnp` available.

```bash
cmake -S android_native -B /tmp/lp-route-host -DLP_BUILD_LOGGER_TEST=ON
cmake --build /tmp/lp-route-host --target test_route_logger
python3 android_native/tests/run_route_logger_test.py /tmp/lp-route-host/test_route_logger
```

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
