#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$DIR"

export PYTHONPATH="$DIR${PYTHONPATH:+:$PYTHONPATH}"
export OCL_ICD_VENDORS="${OCL_ICD_VENDORS:-/opt/mali/icd}"
export PASSIVE="${PASSIVE:-1}"
export BLOCK="${BLOCK:-ui,soundd,manage_athenad,uploader,deleter}"

# Ensure headless binaries are built
if [ ! -x "$DIR/selfdrive/camerad/camerad" ] || [ ! -x "$DIR/selfdrive/legacy_modeld/_modeld" ]; then
  echo "Building legacypilot headless targets..."
  scons -j"$(nproc)" --no-test
fi

# Ensure Mali-G610 FP16 OpenCL thneed model exists for legacy_modeld
if [ ! -f "$DIR/selfdrive/legacy_modeld/models/supercombo.thneed" ]; then
  echo "Compiling legacy_modeld supercombo.thneed for Mali-G610..."
  "$DIR/scripts/compile_thneed_mali.sh" "$DIR/selfdrive/legacy_modeld/models/supercombo.onnx"
fi

# Keep MT6895 Mali-G610 out of 304 MHz idle OPP so modeld holds locked 20 Hz
GPU_OPP="${INFINIX_GPU_OPP:-15}"
if [ "$GPU_OPP" != "-1" ] && [ -w /proc/gpufreqv2/fix_target_opp_index ]; then
  echo "$GPU_OPP" > /proc/gpufreqv2/fix_target_opp_index 2>/dev/null || true
  trap 'echo -1 > /proc/gpufreqv2/fix_target_opp_index 2>/dev/null || true' EXIT INT TERM
fi

python3 "$DIR/selfdrive/manager/manager.py"
