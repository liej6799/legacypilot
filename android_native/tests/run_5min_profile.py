#!/usr/bin/env python3
"""
5-Minute (300s) Live Hardware & Leak Profiler for LegacyPilot Native Android App.
Monitors on real connected ADB device:
  - Pipeline FPS, E2E latency, GPU preprocess/inference/GLES timings, dropped frames
  - Per-thread CPU utilization (/proc/<pid>/stat & /proc/<pid>/task/*/stat)
  - GPU utilization & frequency (kgsl sysfs if readable + GPU busy ratio from timings)
  - Memory leak tracking (dumpsys meminfo: Total PSS, Native Heap, Graphics, GL, EGL,
    plus /proc/<pid>/status VmRSS, Threads, FD count + linear regression slope)
  - Thermal / battery temperature & current
"""

import json
import re
import subprocess
import sys
import time
from pathlib import Path

ADB_SERIAL = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.32:43009"
DURATION_S = int(sys.argv[2]) if len(sys.argv) > 2 else 300
PKG = "com.legacypilot.nativeapp"
OUT_JSON = Path("/tmp/lp_5min_profile.json")


def adb(cmd: str, timeout: int = 10) -> str:
  p = subprocess.run(
      ["adb", "-s", ADB_SERIAL, "shell", cmd],
      capture_output=True, text=True, timeout=timeout,
  )
  return p.stdout


def get_pid() -> str:
  out = adb(f"pidof {PKG}").strip()
  return out.split()[0] if out else ""


def parse_meminfo(txt: str) -> dict:
  d = {}
  patterns = {
      "total_pss_kb": r"TOTAL PSS:\s+(\d+)",
      "total_rss_kb": r"TOTAL RSS:\s+(\d+)",
      "native_heap_pss_kb": r"Native Heap\s+(\d+)",
      "native_heap_alloc_kb": r"Native Heap\s+\d+\s+\d+\s+\d+\s+\d+\s+\d+\s+\d+\s+(\d+)",
      "graphics_pss_kb": r"Graphics\s+(\d+)",
      "gl_mtrack_pss_kb": r"GL mtrack\s+(\d+)",
      "egl_mtrack_pss_kb": r"EGL mtrack\s+(\d+)",
      "dalvik_pss_kb": r"Dalvik Heap\s+(\d+)",
  }
  for k, pat in patterns.items():
    m = re.search(pat, txt)
    if m:
      d[k] = int(m.group(1))
  return d


def parse_proc_threads(pid: str) -> dict:
  # Single shell call to get process total ticks + per-thread ticks + VmRSS + Threads + FD count
  cmd = (
      f"cat /proc/uptime; echo '---STAT---'; cat /proc/{pid}/stat 2>/dev/null; "
      f"echo '---STATUS---'; grep -E '^(VmRSS|Threads|FDSize):' /proc/{pid}/status 2>/dev/null; "
      f"echo '---FDS---'; ls /proc/{pid}/fd 2>/dev/null | wc -l; "
      f"echo '---TASKS---'; for t in /proc/{pid}/task/*/stat; do cat \"$t\" 2>/dev/null; done; "
      f"echo '---GPU---'; cat /sys/class/kgsl/kgsl-3d0/gpubusy 2>/dev/null; "
      f"echo '---GPUCLK---'; cat /sys/class/kgsl/kgsl-3d0/gpuclk 2>/dev/null"
  )
  out = adb(cmd)
  res = {"uptime_s": 0.0, "proc_ticks": 0, "threads": {}, "vm_rss_kb": 0, "num_threads": 0, "fd_count": 0}
  sections = {}
  cur = "UPTIME"
  sections[cur] = []
  for line in out.splitlines():
    m = re.match(r"^---([A-Z]+)---$", line.strip())
    if m:
      cur = m.group(1)
      sections[cur] = []
    else:
      sections.setdefault(cur, []).append(line)

  if sections.get("UPTIME"):
    try:
      res["uptime_s"] = float(sections["UPTIME"][0].split()[0])
    except Exception:
      pass

  def parse_stat_line(ln: str):
    lp = ln.find("(")
    rp = ln.rfind(")")
    if lp < 0 or rp < 0:
      return None
    tid = ln[:lp].strip()
    name = ln[lp + 1 : rp]
    rest = ln[rp + 2 :].split()
    if len(rest) < 13:
      return None
    utime = int(rest[11])
    stime = int(rest[12])
    return tid, name, utime, stime

  for ln in sections.get("STAT", []):
    p = parse_stat_line(ln)
    if p:
      res["proc_ticks"] = p[2] + p[3]

  for ln in sections.get("STATUS", []):
    if ln.startswith("VmRSS:"):
      m = re.search(r"(\d+)", ln)
      if m:
        res["vm_rss_kb"] = int(m.group(1))
    elif ln.startswith("Threads:"):
      m = re.search(r"(\d+)", ln)
      if m:
        res["num_threads"] = int(m.group(1))

  if sections.get("FDS"):
    try:
      res["fd_count"] = int(sections["FDS"][0].strip())
    except Exception:
      pass

  for ln in sections.get("TASKS", []):
    p = parse_stat_line(ln)
    if p:
      tid, name, ut, st = p
      res["threads"][f"{name}({tid})"] = ut + st

  if sections.get("GPU"):
    res["gpu_busy_raw"] = " ".join(sections["GPU"]).strip()
  if sections.get("GPUCLK"):
    res["gpu_clk_raw"] = " ".join(sections["GPUCLK"]).strip()

  return res


def parse_battery(txt: str) -> dict:
  d = {}
  for k, pat in [("temp_c", r"temperature:\s*(\d+)"), ("level", r"level:\s*(\d+)"), ("voltage_mv", r"voltage:\s*(\d+)")]:
    m = re.search(pat, txt)
    if m:
      val = int(m.group(1))
      d[k] = val / 10.0 if k == "temp_c" else val
  return d


def linear_slope(xs, ys) -> float:
  n = len(xs)
  if n < 2:
    return 0.0
  mx = sum(xs) / n
  my = sum(ys) / n
  num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
  den = sum((x - mx) ** 2 for x in xs)
  return num / den if den > 1e-9 else 0.0


def main():
  # Ensure screen stays awake and app is on OnroadWindow
  adb("input keyevent KEYCODE_WAKEUP && wm dismiss-keyguard")
  pid = get_pid()
  if not pid:
    print("App not running, starting MainActivity...")
    adb(f"am start -n {PKG}/.MainActivity")
    time.sleep(4)
    pid = get_pid()
  print(f"Starting {DURATION_S}s live hardware profile on {ADB_SERIAL}, PID={pid}")
  sys.stdout.flush()

  # Clear logcat for clean LP_BENCH capture
  subprocess.run(["adb", "-s", ADB_SERIAL, "logcat", "-c"], check=False)

  t_start = time.monotonic()
  samples = []
  prev_proc = None
  clk_tck = 100.0  # Linux USER_HZ on Android arm64

  while True:
    elapsed = time.monotonic() - t_start
    if elapsed >= DURATION_S:
      break

    cur_pid = get_pid()
    if cur_pid != pid:
      print(f"WARNING: PID changed from {pid} to {cur_pid} at t={elapsed:.1f}s!")
      pid = cur_pid
      if not pid:
        break

    proc = parse_proc_threads(pid)
    mem = parse_meminfo(adb(f"dumpsys meminfo {PKG}"))
    bat = parse_battery(adb("dumpsys battery"))

    cpu_total_pct = None
    thread_cpu = {}
    if prev_proc is not None:
      dt = proc["uptime_s"] - prev_proc["uptime_s"]
      if dt > 0.1:
        cpu_total_pct = 100.0 * (proc["proc_ticks"] - prev_proc["proc_ticks"]) / (dt * clk_tck)
        for tname, ticks in proc["threads"].items():
          prev_t = prev_proc["threads"].get(tname, ticks)
          pct = 100.0 * (ticks - prev_t) / (dt * clk_tck)
          if pct >= 0.3:
            thread_cpu[tname] = round(pct, 2)
    prev_proc = proc

    sample = {
        "t_s": round(elapsed, 1),
        "cpu_pct_1core": round(cpu_total_pct, 2) if cpu_total_pct is not None else None,
        "thread_cpu": thread_cpu,
        "mem": mem,
        "vm_rss_kb": proc["vm_rss_kb"],
        "num_threads": proc["num_threads"],
        "fd_count": proc["fd_count"],
        "battery": bat,
        "gpu_busy_raw": proc.get("gpu_busy_raw", ""),
        "gpu_clk_raw": proc.get("gpu_clk_raw", ""),
    }
    samples.append(sample)

    if len(samples) % 6 == 1:
      print(
          f"  t={elapsed:5.1f}s | CPU={sample['cpu_pct_1core']}% | "
          f"PSS={mem.get('total_pss_kb', 0)/1024:.1f}MB Nat={mem.get('native_heap_pss_kb', 0)/1024:.1f}MB "
          f"Gfx={mem.get('graphics_pss_kb', 0)/1024:.1f}MB | thr={proc['num_threads']} fd={proc['fd_count']} | "
          f"temp={bat.get('temp_c', 0):.1f}C"
      )
      sys.stdout.flush()

    # Sleep until next 5s mark
    next_t = (int(elapsed // 5) + 1) * 5.0
    sleep_s = min(next_t - (time.monotonic() - t_start), DURATION_S - (time.monotonic() - t_start))
    if sleep_s > 0.1:
      time.sleep(sleep_s)

  # Collect all LP_BENCH lines from the 5-minute run
  log_out = subprocess.run(
      ["adb", "-s", ADB_SERIAL, "logcat", "-d", "-s", "LP_PIPE"],
      capture_output=True, text=True,
  ).stdout
  bench_re = re.compile(
      r"LP_BENCH fps=([\d.]+) e2e_ms=([\d.]+) pre_ms=([\d.]+) inf_ms=([\d.]+) gl_ms=([\d.]+) cam=(\S+) mode=(\S+) drop=(\d+)"
  )
  benches = []
  for ln in log_out.splitlines():
    m = bench_re.search(ln)
    if m:
      benches.append({
          "fps": float(m.group(1)),
          "e2e_ms": float(m.group(2)),
          "pre_ms": float(m.group(3)),
          "inf_ms": float(m.group(4)),
          "gl_ms": float(m.group(5)),
          "cam": m.group(6),
          "mode": m.group(7),
          "drop": int(m.group(8)),
      })

  # Compute summary statistics (excluding first 2 warmup samples for leak regression)
  steady_s = samples[2:] if len(samples) > 4 else samples
  ts_min = [s["t_s"] / 60.0 for s in steady_s]
  pss_mb = [s["mem"].get("total_pss_kb", 0) / 1024.0 for s in steady_s]
  nat_mb = [s["mem"].get("native_heap_pss_kb", 0) / 1024.0 for s in steady_s]
  gfx_mb = [s["mem"].get("graphics_pss_kb", 0) / 1024.0 for s in steady_s]
  rss_mb = [s["vm_rss_kb"] / 1024.0 for s in steady_s]
  cpus = [s["cpu_pct_1core"] for s in steady_s if s["cpu_pct_1core"] is not None]

  # Aggregate average CPU per thread name (stripping TID so worker names group cleanly)
  thr_acc = {}
  thr_cnt = len(cpus) or 1
  for s in steady_s:
    if s["cpu_pct_1core"] is None:
      continue
    for k, v in s["thread_cpu"].items():
      base = re.sub(r"\(\d+\)$", "", k)
      thr_acc[base] = thr_acc.get(base, 0.0) + v
  top_threads = sorted([(k, round(v / thr_cnt, 2)) for k, v in thr_acc.items()], key=lambda x: -x[1])[:12]

  steady_b = benches[2:] if len(benches) > 5 else benches
  def avg(arr, key):
    return round(sum(x[key] for x in arr) / len(arr), 2) if arr else 0.0

  fps_vals = [x["fps"] for x in steady_b]
  half = len(steady_b) // 2
  summary = {
      "duration_s": DURATION_S,
      "samples_count": len(samples),
      "bench_seconds": len(benches),
      "fps_mean": avg(steady_b, "fps"),
      "fps_min": round(min(fps_vals), 2) if fps_vals else 0.0,
      "fps_first_half": avg(steady_b[:half], "fps") if half else 0.0,
      "fps_second_half": avg(steady_b[half:], "fps") if half else 0.0,
      "e2e_ms_mean": avg(steady_b, "e2e_ms"),
      "pre_ms_mean": avg(steady_b, "pre_ms"),
      "inf_ms_mean": avg(steady_b, "inf_ms"),
      "gl_ms_mean": avg(steady_b, "gl_ms"),
      "gpu_duty_cycle_pct": round(100.0 * (avg(steady_b, "pre_ms") + avg(steady_b, "inf_ms") + avg(steady_b, "gl_ms")) / 50.0, 1),
      "drops_start": benches[0]["drop"] if benches else 0,
      "drops_end": benches[-1]["drop"] if benches else 0,
      "cpu_1core_mean_pct": round(sum(cpus) / len(cpus), 2) if cpus else 0.0,
      "cpu_8core_norm_pct": round((sum(cpus) / len(cpus)) / 8.0, 2) if cpus else 0.0,
      "top_threads_pct_1core": top_threads,
      "pss_start_mb": round(pss_mb[0], 2) if pss_mb else 0.0,
      "pss_end_mb": round(pss_mb[-1], 2) if pss_mb else 0.0,
      "pss_slope_mb_per_min": round(linear_slope(ts_min, pss_mb), 4),
      "native_heap_start_mb": round(nat_mb[0], 2) if nat_mb else 0.0,
      "native_heap_end_mb": round(nat_mb[-1], 2) if nat_mb else 0.0,
      "native_heap_slope_mb_per_min": round(linear_slope(ts_min, nat_mb), 4),
      "graphics_start_mb": round(gfx_mb[0], 2) if gfx_mb else 0.0,
      "graphics_end_mb": round(gfx_mb[-1], 2) if gfx_mb else 0.0,
      "rss_start_mb": round(rss_mb[0], 2) if rss_mb else 0.0,
      "rss_end_mb": round(rss_mb[-1], 2) if rss_mb else 0.0,
      "threads_start": steady_s[0]["num_threads"] if steady_s else 0,
      "threads_end": steady_s[-1]["num_threads"] if steady_s else 0,
      "fds_start": steady_s[0]["fd_count"] if steady_s else 0,
      "fds_end": steady_s[-1]["fd_count"] if steady_s else 0,
      "temp_start_c": samples[0]["battery"].get("temp_c", 0) if samples else 0,
      "temp_end_c": samples[-1]["battery"].get("temp_c", 0) if samples else 0,
  }

  OUT_JSON.write_text(json.dumps({"summary": summary, "samples": samples, "benches": benches}, indent=2))
  print("\n=== 5-MINUTE PROFILE SUMMARY ===")
  print(json.dumps(summary, indent=2))


if __name__ == "__main__":
  main()
