#!/usr/bin/env python3
"""
Sustained on-device 20 Hz camera-to-UI stress test via ADB.
Monitors FPS stability, E2E latency, GPU preprocess/inference/GL timings,
dropped frames, CPU%, memory leak check (PSS/Native/EGL), and battery temperature.
"""

import argparse
import re
import subprocess
import sys
import time
import numpy as np

PKG = "com.legacypilot.nativeapp"
ACT = f"{PKG}/.MainActivity"

BENCH_RE = re.compile(
    r"LP_BENCH fps=([0-9.]+) e2e_ms=([0-9.]+) pre_ms=([0-9.]+) inf_ms=([0-9.]+) gl_ms=([0-9.]+) "
    r"cam=(\d+x\d+) mode=(\S+) drop=(\d+)"
)


def adb(cmd: str) -> str:
  r = subprocess.run(["adb", "shell", cmd], capture_output=True, text=True)
  return r.stdout.strip()


def get_battery_temp_c() -> float:
  out = adb("dumpsys battery | grep temperature:")
  m = re.search(r"temperature:\s*(\d+)", out)
  return int(m.group(1)) / 10.0 if m else float("nan")


def get_proc_stats(pid: str):
  cpu = float("nan")
  pss_mb = float("nan")
  native_mb = float("nan")
  dalvik_mb = float("nan")

  top_out = adb(f"top -b -n 1 -p {pid}")
  for line in top_out.splitlines():
    if pid in line and PKG[:12] in line:
      parts = line.split()
      # Find %CPU token (typically around index 8 on Toybox top)
      for idx, tok in enumerate(parts):
        if tok in ("S", "R", "D") and idx + 1 < len(parts):
          try:
            cpu = float(parts[idx + 1])
          except ValueError:
            pass
          break

  mem_out = adb(f"dumpsys meminfo {pid} | grep -E 'Native Heap|Dalvik Heap|TOTAL   '")
  for line in mem_out.splitlines():
    s = line.strip()
    if s.startswith("Native Heap"):
      pss_mb_tmp = s.split()
      if len(pss_mb_tmp) >= 3:
        native_mb = int(pss_mb_tmp[2]) / 1024.0
    elif s.startswith("Dalvik Heap"):
      toks = s.split()
      if len(toks) >= 3:
        dalvik_mb = int(toks[2]) / 1024.0
    elif s.startswith("TOTAL"):
      toks = s.split()
      if len(toks) >= 2 and toks[1].isdigit():
        pss_mb = int(toks[1]) / 1024.0
  return cpu, pss_mb, native_mb, dalvik_mb


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--duration", type=int, default=60, help="Stress test duration in seconds")
  args = parser.parse_args()

  print(f"=== Starting {args.duration}s Live Camera-to-UI Stress Test on {adb('getprop ro.product.model')} ===")
  subprocess.run(["adb", "logcat", "-c"], check=True)
  adb(f"input keyevent KEYCODE_WAKEUP; am force-stop {PKG}; am start -n {ACT}")
  time.sleep(3)

  pid = adb(f"pidof {PKG}")
  if not pid:
    print("ERROR: App process not running!")
    sys.exit(1)
  print(f"App PID: {pid}")

  samples = []
  t_start = time.monotonic()
  next_sys_sample = 0.0

  while True:
    elapsed = time.monotonic() - t_start
    if elapsed >= args.duration:
      break
    if elapsed >= next_sys_sample:
      temp_c = get_battery_temp_c()
      cpu, pss, nat, dal = get_proc_stats(pid)
      samples.append((elapsed, temp_c, cpu, pss, nat, dal))
      print(f"  [t={elapsed:5.1f}s] temp={temp_c:.1f}C cpu={cpu:5.1f}% pss={pss:.1f}MB native={nat:.1f}MB dalvik={dal:.1f}MB")
      next_sys_sample += 10.0
    time.sleep(1.0)

  # Final sample
  temp_c = get_battery_temp_c()
  cpu, pss, nat, dal = get_proc_stats(pid)
  samples.append((args.duration, temp_c, cpu, pss, nat, dal))

  log = subprocess.run(["adb", "logcat", "-d", "-s", "LP_PIPE"], capture_output=True, text=True).stdout
  rows = []
  for line in log.splitlines():
    m = BENCH_RE.search(line)
    if m:
      rows.append({
          "fps": float(m.group(1)),
          "e2e_ms": float(m.group(2)),
          "pre_ms": float(m.group(3)),
          "inf_ms": float(m.group(4)),
          "gl_ms": float(m.group(5)),
          "cam": m.group(6),
          "mode": m.group(7),
          "drop": int(m.group(8)),
      })

  if len(rows) < 5:
    print(f"ERROR: Too few LP_BENCH lines collected ({len(rows)})")
    sys.exit(1)

  # Exclude first 2 warmup seconds
  steady = rows[2:]
  fps = np.array([r["fps"] for r in steady])
  e2e = np.array([r["e2e_ms"] for r in steady])
  pre = np.array([r["pre_ms"] for r in steady])
  inf = np.array([r["inf_ms"] for r in steady])
  gl = np.array([r["gl_ms"] for r in steady])
  drop_start = steady[0]["drop"]
  drop_end = steady[-1]["drop"]
  steady_drops = drop_end - drop_start

  # Split first half vs second half to detect any thermal throttling drift
  mid = len(steady) // 2
  fps_h1, fps_h2 = float(np.mean(fps[:mid])), float(np.mean(fps[mid:]))
  inf_h1, inf_h2 = float(np.mean(inf[:mid])), float(np.mean(inf[mid:]))

  print("\n" + "=" * 78)
  print(f"STRESS TEST SUMMARY ({len(steady)}s steady-state, ~{int(np.sum(fps))} live frames)")
  print("=" * 78)
  print(f"  Camera / Mode       : {steady[0]['cam']} | {steady[0]['mode']}")
  print(f"  FPS (steady)        : mean={fps.mean():.2f}, median={np.median(fps):.2f}, min={fps.min():.2f}, p5={np.percentile(fps, 5):.2f}, max={fps.max():.2f}, std={fps.std():.2f}")
  print(f"  FPS 1st vs 2nd half : {fps_h1:.2f} Hz -> {fps_h2:.2f} Hz (drift={fps_h2 - fps_h1:+.2f} Hz)")
  print(f"  Seconds >= 19.5 Hz  : {int(np.sum(fps >= 19.5))}/{len(fps)} ({100.0 * np.mean(fps >= 19.5):.1f}%)")
  print(f"  Seconds < 19.0 Hz   : {int(np.sum(fps < 19.0))}/{len(fps)}")
  print(f"  Steady Frame Drops  : {steady_drops} (drop counter {drop_start} -> {drop_end})")
  print(f"  E2E Latency (ms)    : mean={e2e.mean():.2f}, p95={np.percentile(e2e, 95):.2f}, max={e2e.max():.2f}")
  print(f"  Preprocess (ms)     : mean={pre.mean():.2f}, p95={np.percentile(pre, 95):.2f}")
  print(f"  GPU Inference (ms)  : mean={inf.mean():.2f}, p95={np.percentile(inf, 95):.2f}, max={inf.max():.2f} (1st half {inf_h1:.2f} -> 2nd half {inf_h2:.2f})")
  print(f"  GLES3 Draw (ms)     : mean={gl.mean():.2f}, p95={np.percentile(gl, 95):.2f}")
  print(f"  Thermal (Battery)   : {samples[0][1]:.1f}C -> {samples[-1][1]:.1f}C (delta={samples[-1][1] - samples[0][1]:+.1f}C)")
  print(f"  Memory PSS          : {samples[0][3]:.1f}MB -> {samples[-1][3]:.1f}MB (delta={samples[-1][3] - samples[0][3]:+.1f}MB)")
  print(f"  Native Heap         : {samples[0][4]:.1f}MB -> {samples[-1][4]:.1f}MB | Dalvik: {samples[0][5]:.1f}MB -> {samples[-1][5]:.1f}MB")
  print("=" * 78)


if __name__ == "__main__":
  main()
