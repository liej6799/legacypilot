#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ONNX_PATH="${1:-$DIR/selfdrive/legacy_modeld/models/supercombo.onnx}"
OUT_PATH="${2:-${ONNX_PATH%.onnx}.thneed}"

export OCL_ICD_VENDORS="${OCL_ICD_VENDORS:-/opt/mali/icd}"
if [ -f /opt/mali/libmali-g29p1-cl.so ]; then
  export LD_PRELOAD="/opt/mali/libmali-g29p1-cl.so${LD_PRELOAD:+:$LD_PRELOAD}"
fi

cd "$DIR/tinygrad_repo"
NATIVE_EXPLOG=1 VALIDHACKS=1 OPTLOCAL=1 IMAGE=2 GPU=1 FLOAT16=1 ENABLE_METHOD_CACHE=1 PYOPENCL_NO_CACHE=1 \
  python3 openpilot/compile.py "$ONNX_PATH" "$OUT_PATH"
