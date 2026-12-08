#!/usr/bin/env python3
"""
Low-overhead HTTP + Server-Sent Events (SSE) bridge for streaming legacypilot
managerd (managerState) + camera/GPU model/Panda telemetry and controlling
openpilot start/stop/restart from the Android control app.

Optimized for minimal CPU usage:
  - Sleeps completely (~0% CPU) when no UI client is connected.
  - Polls cereal sockets at 1 Hz with conflate=True (non-blocking drain of
    latest frame only, avoiding 20-40 Hz Python Cap'n Proto deserialization).
  - Caches manager.py PID and thermal zone paths to avoid scanning /proc.
  - Supports incremental byte-offset log fetching (/api/logs?offset=N).
"""

import collections
import json
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlparse

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

import cereal.messaging as messaging

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = int(os.environ.get("LEGACYPILOT_BRIDGE_PORT", "8765"))
CTRL_DIR = Path(os.environ.get("LEGACYPILOT_CTRL_DIR", "/run/legacypilot-ctrl"))
HAL_CMD_FILE = CTRL_DIR / "hal_cmd"
HAL_ACK_FILE = CTRL_DIR / "hal_ack"
UI_CMD_FILE = CTRL_DIR / "ui_cmd"
UI_ACK_FILE = CTRL_DIR / "ui_ack"
MANAGER_LOG_FILE = Path(os.environ.get("LEGACYPILOT_MANAGER_LOG", "/tmp/legacypilot-manager.log"))
GPU_OPP_PATH = Path("/proc/gpufreqv2/fix_target_opp_index")

MAX_LOG_LINES = 1000
MAX_LOG_BYTES = 262144
MAX_LINE_CHARS = 1024
POLL_INTERVAL_S = 1.0
ACTIVE_GRACE_S = 12.0

LEGACYPILOT_PROC_PATTERNS = (
  "selfdrive/manager/manager.py",
  "scripts/launch_infinix_headless.sh",
  "selfdrive.",
)
LEGACYPILOT_EXACT_NAMES = {
  "camerad",
  "_modeld",
  "_dmonitoringmodeld",
  "boardd",
  "loggerd",
  "proclogd",
  "clocksd",
  "sensord",
  "ubloxd",
  "locationd",
  "modeld",
}


def _read_proc_cmdline(pid: int) -> str:
  try:
    with open(f"/proc/{pid}/cmdline", "rb") as f:
      raw = f.read()
    return raw.replace(b"\x00", b" ").decode("utf-8", errors="ignore").strip()
  except OSError:
    return ""


def _read_proc_ppid(pid: int) -> int:
  try:
    with open(f"/proc/{pid}/stat", "r") as f:
      data = f.read()
    rparen = data.rfind(")")
    if rparen == -1:
      return 0
    return int(data[rparen + 2 :].split()[1])
  except Exception:
    return 0


def _proc_in_repo(pid: int) -> bool:
  repo_prefix = str(REPO_ROOT)
  for link in ("exe", "cwd"):
    try:
      if os.readlink(f"/proc/{pid}/{link}").startswith(repo_prefix):
        return True
    except OSError:
      pass
  return False


def _is_manager_pid_alive(pid: Optional[int]) -> bool:
  if not pid or pid <= 1:
    return False
  try:
    os.kill(pid, 0)
  except OSError:
    return False
  cmd = _read_proc_cmdline(pid)
  return "selfdrive/manager/manager.py" in cmd and "manager_bridge.py" not in cmd


def _scan_manager_pids() -> List[int]:
  my_pid = os.getpid()
  pids: List[int] = []
  try:
    entries = os.listdir("/proc")
  except OSError:
    return pids
  for entry in entries:
    if not entry.isdigit():
      continue
    pid = int(entry)
    if pid == my_pid:
      continue
    cmd = _read_proc_cmdline(pid)
    if "selfdrive/manager/manager.py" in cmd and "manager_bridge.py" not in cmd:
      if str(REPO_ROOT) in cmd or _proc_in_repo(pid):
        pids.append(pid)
  return pids


def _find_legacypilot_pids() -> List[Tuple[int, str]]:
  """Used only during stop() to reliably clean up manager + all child services."""
  my_pid = os.getpid()
  children_by_ppid: Dict[int, List[int]] = collections.defaultdict(list)
  cmds: Dict[int, str] = {}
  all_pids: List[int] = []

  try:
    entries = os.listdir("/proc")
  except OSError:
    return []

  for entry in entries:
    if not entry.isdigit():
      continue
    pid = int(entry)
    if pid == my_pid:
      continue
    cmd = _read_proc_cmdline(pid)
    if not cmd or "manager_bridge.py" in cmd:
      continue
    all_pids.append(pid)
    cmds[pid] = cmd
    ppid = _read_proc_ppid(pid)
    if ppid > 0:
      children_by_ppid[ppid].append(pid)

  matched: Dict[int, str] = {}
  queue: Deque[int] = collections.deque()
  for pid in all_pids:
    cmd = cmds[pid]
    first_tok = cmd.split()[0] if cmd else ""
    in_repo = (str(REPO_ROOT) in cmd) or _proc_in_repo(pid)
    if in_repo and (
      any(p in cmd for p in LEGACYPILOT_PROC_PATTERNS)
      or os.path.basename(first_tok) in LEGACYPILOT_EXACT_NAMES
    ):
      matched[pid] = cmd
      queue.append(pid)

  while queue:
    cur = queue.popleft()
    for child in children_by_ppid.get(cur, []):
      if child not in matched and child != my_pid:
        matched[child] = cmds.get(child, "")
        queue.append(child)

  return list(matched.items())


def _read_gpu_opp() -> Optional[int]:
  try:
    text = GPU_OPP_PATH.read_text().strip()
    if "disabled" in text.lower():
      return -1
    for token in reversed(text.replace(":", " ").replace("=", " ").split()):
      try:
        return int(token)
      except ValueError:
        continue
  except OSError:
    pass
  return None


def _write_gpu_opp(opp: int) -> None:
  try:
    if GPU_OPP_PATH.exists():
      GPU_OPP_PATH.write_text(f"{opp}\n")
  except OSError:
    pass


def _discover_thermal_paths() -> List[str]:
  paths: List[str] = []
  try:
    for entry in os.listdir("/sys/class/thermal"):
      if not entry.startswith("thermal_zone"):
        continue
      tpath = f"/sys/class/thermal/{entry}/temp"
      try:
        raw = int(Path(tpath).read_text().strip())
        c = raw / 1000.0 if abs(raw) > 200 else float(raw)
        if 15.0 <= c <= 125.0:
          paths.append(tpath)
      except Exception:
        continue
  except Exception:
    pass
  return paths


THERMAL_TEMP_PATHS: List[str] = _discover_thermal_paths()


def _read_local_system_stats() -> Dict[str, Any]:
  mem_pct = 0
  max_temp_c = 0.0
  free_pct = 0.0
  try:
    mem_total = 0
    mem_avail = 0
    with open("/proc/meminfo", "r") as f:
      for line in f:
        if line.startswith("MemTotal:"):
          mem_total = int(line.split()[1])
        elif line.startswith("MemAvailable:"):
          mem_avail = int(line.split()[1])
          break
    if mem_total > 0:
      mem_pct = int(round((1.0 - (mem_avail / float(mem_total))) * 100.0))
  except Exception:
    pass
  try:
    st = os.statvfs("/")
    if st.f_blocks > 0:
      free_pct = round((st.f_bavail / float(st.f_blocks)) * 100.0, 1)
  except Exception:
    pass
  for tpath in THERMAL_TEMP_PATHS:
    try:
      with open(tpath, "r") as f:
        raw = int(f.read().strip())
      c = raw / 1000.0 if abs(raw) > 200 else float(raw)
      if 15.0 <= c <= 125.0 and c > max_temp_c:
        max_temp_c = c
    except Exception:
      continue
  return {
    "memoryUsagePercent": mem_pct,
    "maxTempC": round(max_temp_c, 1),
    "freeSpacePercent": free_pct,
  }


def _request_host_cmd(cmd_file: Path, ack_file: Path, action: str, timeout_s: float = 2.5) -> bool:
  try:
    CTRL_DIR.mkdir(parents=True, exist_ok=True)
    prev_ack = ack_file.read_text().strip() if ack_file.exists() else ""
    req_id = f"{action}:{int(time.time() * 1000)}"
    cmd_file.write_text(req_id + "\n")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
      if ack_file.exists():
        cur_ack = ack_file.read_text().strip()
        if cur_ack == req_id or (cur_ack and cur_ack != prev_ack and cur_ack.startswith(action)):
          return True
      if not cmd_file.exists():
        return True
      time.sleep(0.1)
  except OSError:
    return False
  return False


def _request_host_hal(action: str, timeout_s: float = 2.5) -> bool:
  return _request_host_cmd(HAL_CMD_FILE, HAL_ACK_FILE, action, timeout_s=timeout_s)


def _request_native_ui(action: str, timeout_s: float = 3.5) -> bool:
  return _request_host_cmd(UI_CMD_FILE, UI_ACK_FILE, action, timeout_s=timeout_s)


def _get_log_meta(path: Path) -> Tuple[str, int]:
  try:
    st = path.stat()
    return f"{st.st_mtime_ns}:{st.st_size}", int(st.st_size)
  except OSError:
    return "0:0", 0


def _read_logs_incremental(
  path: Path,
  offset: Optional[int],
  limit: int = MAX_LOG_LINES,
) -> Dict[str, Any]:
  limit = max(1, min(int(limit), MAX_LOG_LINES))
  version, size = _get_log_meta(path)
  if size == 0:
    return {
      "version": version,
      "reset": offset is None or offset > 0,
      "nextOffset": 0,
      "limit": limit,
      "count": 0,
      "lines": [],
    }

  try:
    with path.open("rb") as f:
      if offset is not None and 0 <= offset <= size and (size - offset) <= MAX_LOG_BYTES:
        # Incremental delta read (usually a few hundred bytes)
        reset = False
        f.seek(offset, os.SEEK_SET)
        raw = f.read(size - offset)
        # Only advance nextOffset through the last newline so partial lines wait for next read
        last_nl = raw.rfind(b"\n")
        if last_nl == -1:
          return {
            "version": version,
            "reset": False,
            "nextOffset": offset,
            "limit": limit,
            "count": 0,
            "lines": [],
          }
        next_offset = offset + last_nl + 1
        data = raw[: last_nl + 1].decode("utf-8", errors="replace")
        raw_lines = data.splitlines()
      else:
        # Full tail read (initial connect or after log rotation/restart)
        reset = True
        start_pos = max(0, size - MAX_LOG_BYTES)
        f.seek(start_pos, os.SEEK_SET)
        raw = f.read(size - start_pos)
        last_nl = raw.rfind(b"\n")
        if last_nl != -1:
          next_offset = start_pos + last_nl + 1
          data = raw[: last_nl + 1].decode("utf-8", errors="replace")
        else:
          next_offset = size
          data = raw.decode("utf-8", errors="replace")
        raw_lines = data.splitlines()
        if start_pos > 0 and len(raw_lines) > 1:
          raw_lines = raw_lines[1:]
  except OSError:
    return {
      "version": "0:0",
      "reset": True,
      "nextOffset": 0,
      "limit": limit,
      "count": 0,
      "lines": [],
    }

  lines: List[str] = []
  for ln in raw_lines:
    s = ln.rstrip()
    if not s:
      continue
    if len(s) > MAX_LINE_CHARS:
      s = s[: MAX_LINE_CHARS - 3] + "..."
    lines.append(s)
  if len(lines) > limit:
    lines = lines[-limit:]

  return {
    "version": version,
    "reset": reset,
    "nextOffset": next_offset,
    "limit": limit,
    "count": len(lines),
    "lines": lines,
  }


class FrameRateTracker:
  """Tracks exact Hz from monotonic frameId deltas over a sliding window."""

  def __init__(self, window_s: float = 3.0):
    self.window_s = window_s
    self.samples: Deque[Tuple[float, int]] = collections.deque()

  def record(self, now: float, frame_id: int) -> None:
    if self.samples and frame_id < self.samples[-1][1]:
      self.samples.clear()
    if not self.samples or frame_id != self.samples[-1][1]:
      self.samples.append((now, frame_id))
    cutoff = now - self.window_s
    while len(self.samples) > 2 and self.samples[0][0] < cutoff:
      self.samples.popleft()

  def fps(self, now: float) -> float:
    if len(self.samples) < 2:
      return 0.0
    if now - self.samples[-1][0] > 3.0:
      return 0.0
    t0, f0 = self.samples[0]
    t1, f1 = self.samples[-1]
    dt = t1 - t0
    if dt <= 0.1 or f1 <= f0:
      return 0.0
    return round((f1 - f0) / dt, 1)

  def clear(self) -> None:
    self.samples.clear()


class OpenpilotBridge:
  def __init__(self) -> None:
    self._state_lock = threading.Lock()
    self._action_lock = threading.Lock()
    self._cond = threading.Condition()
    self._wakeup_cond = threading.Condition()
    self._stop_event = threading.Event()

    self._active_sse_clients: int = 0
    self._last_http_demand_mono: float = 0.0

    self._proc: Optional[subprocess.Popen] = None
    self._cached_manager_pid: Optional[int] = None
    self._log_fp = None
    self._action_state: Optional[str] = None
    self._last_action_msg: str = "Ready"
    self._bench_mode: bool = True
    self._configured_gpu_opp: int = int(os.environ.get("INFINIX_GPU_OPP", "10"))
    self._seq: int = 0

    self._cam_fps = FrameRateTracker()
    self._model_fps = FrameRateTracker()

    self._snapshot: Dict[str, Any] = {
      "seq": 0,
      "timestampMs": int(time.time() * 1000),
      "state": "STOPPED",
      "openpilotRunning": False,
      "managerPid": None,
      "managerOnline": False,
      "managerLastSeenMs": None,
      "started": False,
      "benchMode": self._bench_mode,
      "gpuOpp": self._configured_gpu_opp,
      "gpuOppCurrent": _read_gpu_opp(),
      "lastAction": self._last_action_msg,
      "activeCount": 0,
      "totalCount": 0,
      "services": [],
      "camera": {"online": False, "fps": 0.0, "frameId": 0, "procTimeMs": 0.0},
      "model": {
        "online": False,
        "fps": 0.0,
        "frameId": 0,
        "execTimeMs": 0.0,
        "gpuExecTimeMs": 0.0,
        "frameDropPerc": 0.0,
      },
      "panda": {
        "online": False,
        "count": 0,
        "type": "unknown",
        "voltageMv": 0,
        "uptimeS": 0,
        "faults": [],
        "txOverflow": 0,
        "rxOverflow": 0,
        "safetyModel": "silent",
        "ignitionLine": False,
        "ignitionCan": False,
        "heartbeatLost": False,
      },
      "system": {"memoryUsagePercent": 0, "maxTempC": 0.0, "freeSpacePercent": 0.0},
      "logVersion": "0:0",
      "logSize": 0,
    }

    self._telemetry_thread = threading.Thread(
      target=self._telemetry_loop, name="cereal-telemetry", daemon=True
    )

  def start_background(self) -> None:
    self._telemetry_thread.start()

  def shutdown(self) -> None:
    self._stop_event.set()
    with self._wakeup_cond:
      self._wakeup_cond.notify_all()
    with self._cond:
      self._cond.notify_all()

  def register_sse_client(self) -> None:
    with self._wakeup_cond:
      self._active_sse_clients += 1
      self._last_http_demand_mono = time.monotonic()
      self._wakeup_cond.notify_all()

  def unregister_sse_client(self) -> None:
    with self._wakeup_cond:
      self._active_sse_clients = max(0, self._active_sse_clients - 1)

  def touch_http_demand(self) -> None:
    with self._wakeup_cond:
      self._last_http_demand_mono = time.monotonic()
      self._wakeup_cond.notify_all()

  def _has_demand(self, now: float) -> bool:
    return self._active_sse_clients > 0 or (now - self._last_http_demand_mono) < ACTIVE_GRACE_S

  def _notify(self) -> None:
    with self._cond:
      self._cond.notify_all()

  def get_snapshot(self) -> Dict[str, Any]:
    with self._state_lock:
      return dict(self._snapshot)

  def wait_for_update(self, last_seq: int, timeout_s: float = 2.0) -> Dict[str, Any]:
    with self._cond:
      self._cond.wait_for(
        lambda: self._stop_event.is_set() or self._seq > last_seq,
        timeout=timeout_s,
      )
    return self.get_snapshot()

  def _set_action_status(self, action_state: Optional[str], message: str) -> None:
    with self._state_lock:
      self._action_state = action_state
      self._last_action_msg = message
      self._snapshot["lastAction"] = message
      if action_state is not None:
        self._snapshot["state"] = action_state
      self._seq += 1
      self._snapshot["seq"] = self._seq
      self._snapshot["timestampMs"] = int(time.time() * 1000)
    self._notify()

  def _telemetry_loop(self) -> None:
    # Lazy-open SubMaster sockets with conflate=True so idle bridge uses ~0% CPU
    socks: Optional[Dict[str, Any]] = None
    topics = ("managerState", "deviceState", "pandaStates", "roadCameraState", "modelV2")

    last_manager_mono = 0.0
    last_cam_mono = 0.0
    last_model_mono = 0.0
    last_panda_mono = 0.0
    last_dev_mono = 0.0
    last_proc_scan = 0.0
    last_sys_read = 0.0

    cached_services: List[Dict[str, Any]] = []
    cached_started = False
    cached_system = _read_local_system_stats()
    cached_gpu_opp = _read_gpu_opp()
    cached_cam = {"online": False, "fps": 0.0, "frameId": 0, "procTimeMs": 0.0}
    cached_model = {
      "online": False,
      "fps": 0.0,
      "frameId": 0,
      "execTimeMs": 0.0,
      "gpuExecTimeMs": 0.0,
      "frameDropPerc": 0.0,
    }
    cached_panda = {
      "online": False,
      "count": 0,
      "type": "unknown",
      "voltageMv": 0,
      "uptimeS": 0,
      "faults": [],
      "txOverflow": 0,
      "rxOverflow": 0,
      "safetyModel": "silent",
      "ignitionLine": False,
      "ignitionCan": False,
      "heartbeatLost": False,
    }

    while not self._stop_event.is_set():
      now = time.monotonic()

      # Sleep completely (~0% CPU) when no UI client is connected
      if not self._has_demand(now):
        with self._wakeup_cond:
          self._wakeup_cond.wait_for(
            lambda: self._stop_event.is_set() or self._has_demand(time.monotonic()),
            timeout=5.0,
          )
        continue

      if socks is None:
        socks = {t: messaging.sub_sock(t, conflate=True) for t in topics}

      # Non-blocking read of ONLY the 1 latest message per topic (conflate=True)
      msg_mgr = messaging.recv_one_or_none(socks["managerState"])
      if msg_mgr is not None:
        last_manager_mono = now
        parsed: List[Dict[str, Any]] = []
        for p in msg_mgr.managerState.processes:
          parsed.append(
            {
              "name": str(p.name),
              "pid": int(p.pid),
              "running": bool(p.running),
              "shouldBeRunning": bool(p.shouldBeRunning),
              "exitCode": int(p.exitCode),
            }
          )
        parsed.sort(key=lambda x: (not x["running"], not x["shouldBeRunning"], x["name"]))
        cached_services = parsed

      msg_cam = messaging.recv_one_or_none(socks["roadCameraState"])
      if msg_cam is not None:
        last_cam_mono = now
        rc = msg_cam.roadCameraState
        fid = int(rc.frameId)
        self._cam_fps.record(now, fid)
        cached_cam = {
          "online": True,
          "fps": self._cam_fps.fps(now),
          "frameId": fid,
          "procTimeMs": round(float(rc.processingTime) * 1000.0, 2),
        }

      msg_mod = messaging.recv_one_or_none(socks["modelV2"])
      if msg_mod is not None:
        last_model_mono = now
        m = msg_mod.modelV2
        fid = int(m.frameId)
        self._model_fps.record(now, fid)
        cached_model = {
          "online": True,
          "fps": self._model_fps.fps(now),
          "frameId": fid,
          "execTimeMs": round(float(m.modelExecutionTime) * 1000.0, 2),
          "gpuExecTimeMs": round(float(m.gpuExecutionTime) * 1000.0, 2),
          "frameDropPerc": round(float(m.frameDropPerc), 2),
        }

      msg_pan = messaging.recv_one_or_none(socks["pandaStates"])
      if msg_pan is not None:
        last_panda_mono = now
        ps_list = list(msg_pan.pandaStates)
        if ps_list:
          ps = ps_list[0]
          ptype = str(ps.pandaType)
          cached_panda = {
            "online": ptype != "unknown",
            "count": len(ps_list),
            "type": ptype,
            "voltageMv": int(ps.voltage),
            "uptimeS": int(ps.uptime),
            "faults": [str(f) for f in ps.faults],
            "txOverflow": int(ps.txBufferOverflow),
            "rxOverflow": int(ps.rxBufferOverflow),
            "safetyModel": str(ps.safetyModel),
            "ignitionLine": bool(ps.ignitionLine),
            "ignitionCan": bool(ps.ignitionCan),
            "heartbeatLost": bool(ps.heartbeatLost),
          }
        else:
          cached_panda["online"] = False
          cached_panda["count"] = 0

      msg_dev = messaging.recv_one_or_none(socks["deviceState"])
      if msg_dev is not None:
        last_dev_mono = now
        ds = msg_dev.deviceState
        cached_started = bool(ds.started)
        cached_system = {
          "memoryUsagePercent": int(ds.memoryUsagePercent),
          "maxTempC": round(float(ds.maxTempC), 1),
          "freeSpacePercent": round(float(ds.freeSpacePercent), 1),
        }

      # O(1) cached manager PID check; only scan /proc at most once every 5s when missing
      if self._proc is not None and self._proc.poll() is not None:
        self._proc = None
      if not _is_manager_pid_alive(self._cached_manager_pid):
        self._cached_manager_pid = None
        if now - last_proc_scan >= 5.0:
          last_proc_scan = now
          pids = _scan_manager_pids()
          self._cached_manager_pid = pids[0] if pids else None

      # Refresh system RAM/temp + GPU OPP every 3 seconds (cached thermal paths)
      if now - last_sys_read >= 3.0:
        last_sys_read = now
        cached_gpu_opp = _read_gpu_opp()
        if not ((now - last_dev_mono) < 5.0 and last_dev_mono > 0):
          cached_system = _read_local_system_stats()

      log_ver, log_size = _get_log_meta(MANAGER_LOG_FILE)

      manager_online = (now - last_manager_mono) < 4.5 and last_manager_mono > 0
      cam_online = (now - last_cam_mono) < 3.5 and last_cam_mono > 0
      model_online = (now - last_model_mono) < 3.5 and last_model_mono > 0
      panda_online = (now - last_panda_mono) < 4.5 and last_panda_mono > 0 and cached_panda.get("type") != "unknown"
      dev_online = (now - last_dev_mono) < 5.0 and last_dev_mono > 0
      openpilot_running = (self._cached_manager_pid is not None) or manager_online

      if not cam_online:
        cached_cam = {**cached_cam, "online": False, "fps": 0.0}
      else:
        cached_cam = {**cached_cam, "fps": self._cam_fps.fps(now)}

      if not model_online:
        cached_model = {**cached_model, "online": False, "fps": 0.0}
      else:
        cached_model = {**cached_model, "fps": self._model_fps.fps(now)}

      if not panda_online:
        cached_panda = {**cached_panda, "online": False}

      if not openpilot_running and not manager_online:
        cached_services = [{**s, "running": False, "pid": 0} for s in cached_services]
        cached_started = False
        self._cam_fps.clear()
        self._model_fps.clear()

      with self._state_lock:
        if self._action_state in ("STARTING", "STOPPING"):
          derived_state = self._action_state
        elif openpilot_running:
          derived_state = "RUNNING"
        else:
          derived_state = "STOPPED"

        active_count = sum(1 for s in cached_services if s["running"])
        self._seq += 1
        self._snapshot = {
          "seq": self._seq,
          "timestampMs": int(time.time() * 1000),
          "state": derived_state,
          "openpilotRunning": openpilot_running,
          "managerPid": self._cached_manager_pid,
          "managerOnline": manager_online,
          "managerLastSeenMs": int((now - last_manager_mono) * 1000) if last_manager_mono > 0 else None,
          "started": cached_started if dev_online else (openpilot_running and self._bench_mode),
          "benchMode": self._bench_mode,
          "gpuOpp": self._configured_gpu_opp,
          "gpuOppCurrent": cached_gpu_opp,
          "lastAction": self._last_action_msg,
          "activeCount": active_count,
          "totalCount": len(cached_services),
          "services": list(cached_services),
          "camera": dict(cached_cam),
          "model": dict(cached_model),
          "panda": dict(cached_panda),
          "system": dict(cached_system),
          "logVersion": log_ver,
          "logSize": log_size,
        }
      self._notify()

      # Sleep 1.0s between ticks (interruptible on shutdown)
      self._stop_event.wait(POLL_INTERVAL_S)

  def start_openpilot(
    self, bench_mode: Optional[bool] = None, gpu_opp: Optional[int] = None
  ) -> Dict[str, Any]:
    self.touch_http_demand()
    with self._action_lock:
      if bench_mode is not None:
        self._bench_mode = bool(bench_mode)
      if gpu_opp is not None:
        self._configured_gpu_opp = int(gpu_opp)

      existing = _scan_manager_pids()
      if existing:
        self._cached_manager_pid = existing[0]
        self._set_action_status(None, f"Already running (manager PID {existing[0]})")
        return {"ok": True, "alreadyRunning": True, "status": self.get_snapshot()}

      self._set_action_status("STARTING", "Stopping Android camera HAL & starting legacypilot...")
      _request_host_hal("stop", timeout_s=2.5)

      env = os.environ.copy()
      env["PYTHONPATH"] = str(REPO_ROOT)
      env["OCL_ICD_VENDORS"] = env.get("OCL_ICD_VENDORS", "/opt/mali/icd")
      env["PASSIVE"] = "1"
      env["BLOCK"] = env.get("BLOCK", "ui,soundd,manage_athenad,uploader,deleter")
      env["INFINIX_GPU_OPP"] = str(self._configured_gpu_opp)
      if self._bench_mode:
        env["STARTED"] = "1"
      else:
        env.pop("STARTED", None)

      try:
        if self._log_fp is not None:
          try:
            self._log_fp.close()
          except Exception:
            pass
        self._log_fp = open(MANAGER_LOG_FILE, "w", buffering=1)
        self._log_fp.write(
          f"[{time.strftime('%H:%M:%S')}] Starting legacypilot "
          f"(benchMode={self._bench_mode}, gpuOpp={self._configured_gpu_opp})\n"
        )
        self._proc = subprocess.Popen(
          ["bash", str(REPO_ROOT / "scripts" / "launch_infinix_headless.sh")],
          cwd=str(REPO_ROOT),
          env=env,
          stdin=subprocess.DEVNULL,
          stdout=self._log_fp,
          stderr=subprocess.STDOUT,
          start_new_session=True,
        )
      except Exception as e:
        self._set_action_status(None, f"Failed to start: {e}")
        return {"ok": False, "error": str(e), "status": self.get_snapshot()}

      deadline = time.monotonic() + 8.0
      started_pid = None
      while time.monotonic() < deadline:
        pids = _scan_manager_pids()
        if pids:
          started_pid = pids[0]
          break
        if self._proc is not None and self._proc.poll() is not None:
          break
        time.sleep(0.25)

      if started_pid is not None:
        self._cached_manager_pid = started_pid
        self._set_action_status(
          None,
          f"Started legacypilot (PID {started_pid}, bench={'ON' if self._bench_mode else 'OFF'}, OPP={self._configured_gpu_opp})",
        )
        return {"ok": True, "managerPid": started_pid, "status": self.get_snapshot()}

      rc = self._proc.poll() if self._proc is not None else None
      self._set_action_status(None, f"Launch finished early (exit={rc}); check logs")
      return {"ok": False, "error": f"manager.py did not stay up (exit={rc})", "status": self.get_snapshot()}

  def stop_openpilot(self, restore_camera_hal: bool = True) -> Dict[str, Any]:
    self.touch_http_demand()
    with self._action_lock:
      self._set_action_status("STOPPING", "Stopping legacypilot manager & services...")

      if self._proc is not None and self._proc.poll() is None:
        try:
          os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
        except OSError:
          pass

      for pid in _scan_manager_pids():
        try:
          os.kill(pid, signal.SIGINT)
        except OSError:
          pass

      deadline = time.monotonic() + 6.0
      while time.monotonic() < deadline:
        if not _find_legacypilot_pids():
          break
        time.sleep(0.3)

      remaining = _find_legacypilot_pids()
      if remaining:
        for pid, _ in remaining:
          try:
            os.kill(pid, signal.SIGTERM)
          except OSError:
            pass
        time.sleep(1.5)

      remaining = _find_legacypilot_pids()
      if remaining:
        for pid, _ in remaining:
          try:
            os.kill(pid, signal.SIGKILL)
          except OSError:
            pass
        time.sleep(0.3)

      if self._proc is not None:
        try:
          self._proc.wait(timeout=1.0)
        except Exception:
          pass
        self._proc = None

      self._cached_manager_pid = None
      _write_gpu_opp(-1)
      if restore_camera_hal:
        _request_host_hal("start", timeout_s=2.0)

      self._set_action_status(None, "Stopped legacypilot (GPU DVFS restored)")
      return {"ok": True, "status": self.get_snapshot()}

  def restart_openpilot(
    self, bench_mode: Optional[bool] = None, gpu_opp: Optional[int] = None
  ) -> Dict[str, Any]:
    self.stop_openpilot(restore_camera_hal=False)
    time.sleep(0.5)
    return self.start_openpilot(bench_mode=bench_mode, gpu_opp=gpu_opp)


BRIDGE = OpenpilotBridge()

INDEX_HTML = """<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>LegacyPilot Control Bridge</title>
  <style>
    body { font-family: system-ui, sans-serif; background: #0f141a; color: #e6edf3; margin: 16px; }
    button { padding: 10px 16px; margin-right: 8px; border: 0; border-radius: 8px; font-weight: 600; cursor: pointer; }
    .start { background: #238636; color: #fff; }
    .stop { background: #da3633; color: #fff; }
    .restart { background: #d29922; color: #000; }
    pre { background: #161b22; padding: 12px; border-radius: 8px; overflow-x: auto; font-size: 12px; }
  </style>
</head>
<body>
  <h2>LegacyPilot Manager Bridge</h2>
  <div>
    <button class="start" onclick="post('/api/start',{benchMode:true,gpuOpp:10})">START</button>
    <button class="stop" onclick="post('/api/stop',{})">STOP</button>
    <button class="restart" onclick="post('/api/restart',{benchMode:true,gpuOpp:10})">RESTART</button>
  </div>
  <pre id="out">Connecting to /api/stream...</pre>
  <script>
    async function post(url, body) {
      await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
    }
    const es = new EventSource('/api/stream');
    es.onmessage = (e) => {
      document.getElementById('out').textContent = JSON.stringify(JSON.parse(e.data), null, 2);
    };
  </script>
</body>
</html>
"""


class BridgeHTTPHandler(BaseHTTPRequestHandler):
  protocol_version = "HTTP/1.1"

  def log_message(self, format: str, *args: Any) -> None:
    pass

  def _send_json(self, code: int, payload: Dict[str, Any]) -> None:
    body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    self.send_response(code)
    self.send_header("Content-Type", "application/json")
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    self.send_header("Access-Control-Allow-Origin", "*")
    self.end_headers()
    self.wfile.write(body)

  def _read_json_body(self) -> Dict[str, Any]:
    length = int(self.headers.get("Content-Length", "0") or "0")
    if length <= 0:
      return {}
    raw = self.rfile.read(min(length, 65536))
    try:
      return json.loads(raw.decode("utf-8"))
    except Exception:
      return {}

  def do_OPTIONS(self) -> None:
    self.send_response(204)
    self.send_header("Access-Control-Allow-Origin", "*")
    self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
    self.send_header("Access-Control-Allow-Headers", "Content-Type")
    self.send_header("Content-Length", "0")
    self.end_headers()

  def do_GET(self) -> None:
    parsed_url = urlparse(self.path)
    path = parsed_url.path
    if path == "/" or path == "/index.html":
      body = INDEX_HTML.encode("utf-8")
      self.send_response(200)
      self.send_header("Content-Type", "text/html; charset=utf-8")
      self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)
      return

    if path == "/api/health":
      self._send_json(200, {"ok": True, "pid": os.getpid()})
      return

    if path == "/api/status":
      BRIDGE.touch_http_demand()
      self._send_json(200, BRIDGE.get_snapshot())
      return

    if path == "/api/logs":
      qs = parse_qs(parsed_url.query)
      try:
        limit = int(qs.get("limit", [str(MAX_LOG_LINES)])[0])
      except ValueError:
        limit = MAX_LOG_LINES
      offset: Optional[int] = None
      if "offset" in qs:
        try:
          val = int(qs["offset"][0])
          if val >= 0:
            offset = val
        except ValueError:
          offset = None
      self._send_json(200, _read_logs_incremental(MANAGER_LOG_FILE, offset=offset, limit=limit))
      return

    if path == "/api/stream":
      self.send_response(200)
      self.send_header("Content-Type", "text/event-stream; charset=utf-8")
      self.send_header("Cache-Control", "no-cache")
      self.send_header("Connection", "keep-alive")
      self.send_header("X-Accel-Buffering", "no")
      self.send_header("Access-Control-Allow-Origin", "*")
      self.end_headers()

      BRIDGE.register_sse_client()
      last_seq = -1
      try:
        while not BRIDGE._stop_event.is_set():
          snap = BRIDGE.wait_for_update(last_seq, timeout_s=2.0)
          cur_seq = snap.get("seq", last_seq)
          if cur_seq == last_seq:
            continue
          last_seq = cur_seq
          line = f"data: {json.dumps(snap, separators=(',', ':'))}\n\n".encode("utf-8")
          self.wfile.write(line)
          self.wfile.flush()
      except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
        pass
      finally:
        BRIDGE.unregister_sse_client()
      return

    self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})

  def do_POST(self) -> None:
    path = urlparse(self.path).path
    body = self._read_json_body()

    if path == "/api/start":
      result = BRIDGE.start_openpilot(bench_mode=body.get("benchMode"), gpu_opp=body.get("gpuOpp"))
      self._send_json(200 if result.get("ok") else 500, result)
      return

    if path == "/api/stop":
      result = BRIDGE.stop_openpilot(restore_camera_hal=bool(body.get("restoreCameraHal", True)))
      self._send_json(200, result)
      return

    if path == "/api/restart":
      result = BRIDGE.restart_openpilot(bench_mode=body.get("benchMode"), gpu_opp=body.get("gpuOpp"))
      self._send_json(200 if result.get("ok") else 500, result)
      return

    if path == "/api/native_ui/start":
      ok = _request_native_ui("start", timeout_s=4.0)
      self._send_json(200 if ok else 500, {"ok": ok, "action": "start"})
      return

    if path == "/api/native_ui/stop":
      ok = _request_native_ui("stop", timeout_s=3.0)
      self._send_json(200 if ok else 500, {"ok": ok, "action": "stop"})
      return

    self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
  allow_reuse_address = True
  daemon_threads = True


def main() -> None:
  BRIDGE.start_background()
  server = ReusableThreadingHTTPServer((DEFAULT_HOST, DEFAULT_PORT), BridgeHTTPHandler)

  def _handle_sig(_signum: int, _frame: Any) -> None:
    BRIDGE.shutdown()
    threading.Thread(target=server.shutdown, daemon=True).start()

  signal.signal(signal.SIGINT, _handle_sig)
  signal.signal(signal.SIGTERM, _handle_sig)

  print(f"LegacyPilot manager_bridge listening on http://{DEFAULT_HOST}:{DEFAULT_PORT}", flush=True)
  try:
    server.serve_forever()
  finally:
    BRIDGE.shutdown()
    server.server_close()


if __name__ == "__main__":
  main()
