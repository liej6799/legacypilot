#!/usr/bin/env bash
set -euo pipefail

# On-device ADB benchmark & comparison helper:
# Installs the native Android C++23 APK, grants CAMERA permission once,
# launches the app, and captures 15 seconds of LP_BENCH telemetry (FPS, E2E latency,
# preprocess ms, inference ms, GL draw ms, CPU%, RSS).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APK_PATH="${1:-$SCRIPT_DIR/../app/app/build/outputs/apk/release/app-release-unsigned.apk}"
if [ ! -f "$APK_PATH" ]; then
  APK_PATH="$SCRIPT_DIR/../app/app/build/outputs/apk/debug/app-debug.apk"
fi

PKG="com.legacypilot.nativeapp"
ACT="$PKG/.MainActivity"

echo "Checking ADB devices..."
if ! adb get-state >/dev/null 2>&1; then
  echo "ERROR: No ADB device connected. Connect your Android phone via USB or 'adb connect <ip>:5555' and re-run."
  exit 1
fi

echo "Installing APK: $APK_PATH"
adb install -r "$APK_PATH"
adb shell pm grant "$PKG" android.permission.CAMERA || true
adb logcat -c
adb shell am force-stop "$PKG" || true
adb shell am start -n "$ACT"

echo "Collecting 15 seconds of native 20 Hz telemetry..."
sleep 15

echo "--- Native Android C++23 Benchmark Telemetry (LP_BENCH) ---"
adb logcat -d -s LP_PIPE LP_CAM LP_GL | grep -E "LP_BENCH|DrivingEngine ready|Zero-copy|Opening back camera" || true

echo "--- Process CPU & Memory Footprint ---"
adb shell "pid=\$(pidof $PKG); [ -n \"\$pid\" ] && top -b -n 1 -p \"\$pid\" && dumpsys meminfo \"\$pid\" | head -n 25" || true
