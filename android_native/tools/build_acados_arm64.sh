#!/usr/bin/env bash
set -euo pipefail
# Cross-compile static ACADOS v0.2.2 (8af9b0ad) + HPIPM + BLASFEO for Android NDK arm64-v8a
NDK_DIR="${ANDROID_NDK_HOME:-/opt/android-sdk/ndk/28.2.13676358}"
OUT_DIR="$(cd "$(dirname "$0")/.." && pwd)/third_party/acados_arm64/lib"
SRC_DIR="/tmp/acados_arm64_src"

if [ ! -d "$SRC_DIR" ]; then
  git clone --quiet https://github.com/acados/acados.git "$SRC_DIR"
fi
cd "$SRC_DIR"
git checkout --quiet 8af9b0ad180940ef611884574a0b27a43504311d
git submodule update --depth=1 --recursive --init

rm -rf build_arm64 && mkdir -p build_arm64 && cd build_arm64
cmake -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$NDK_DIR/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a \
  -DANDROID_PLATFORM=android-29 \
  -DBUILD_SHARED_LIBS=OFF \
  -DACADOS_WITH_QPOASES=OFF \
  -DBLASFEO_TARGET=GENERIC \
  -DHPIPM_TARGET=GENERIC \
  -DACADOS_EXAMPLES=OFF \
  -DACADOS_UNIT_TESTS=OFF \
  -DCMAKE_C_FLAGS="-fPIC -O3" \
  -DCMAKE_CXX_FLAGS="-fPIC -O3" ..
ninja install
mkdir -p "$OUT_DIR"
cp "$SRC_DIR"/lib/*.a "$OUT_DIR/"
ls -lh "$OUT_DIR"
