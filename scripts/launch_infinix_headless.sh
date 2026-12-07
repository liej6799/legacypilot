#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$DIR"

export PYTHONPATH="$DIR${PYTHONPATH:+:$PYTHONPATH}"
export OCL_ICD_VENDORS="${OCL_ICD_VENDORS:-/opt/mali/icd}"
export PASSIVE="${PASSIVE:-1}"
export BLOCK="${BLOCK:-ui,soundd,manage_athenad,uploader,deleter}"

# Ensure prebuilt marker exists so manager does not rebuild if already compiled
if [ ! -x "$DIR/selfdrive/camerad/camerad" ]; then
  echo "Building legacypilot headless targets..."
  scons -j"$(nproc)" --no-test
fi

exec python3 "$DIR/selfdrive/manager/manager.py"
