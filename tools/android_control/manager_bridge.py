#!/usr/bin/env python3
"""
HTTP + Server-Sent Events (SSE) bridge for streaming legacypilot managerd
(managerState) + live camera/GPU model/Panda telemetry and controlling
openpilot start/stop/restart from the Android control app.

Intended to run inside infinix-lxc-legacypilot in the host init PID namespace
(started by /data/adb/service.d/infinix-lxc-legacypilot-sshd.sh) on port 8765.
"""

import collections
import json
import os
import re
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
MANAGER_LOG_FILE = Path(os.environ.get("LEGACYPILOT_MANAGER_LOG", "/tmp/legacypilot-manager.log"))
GPU_OPP_PATH = Path("/proc/gpufreqv2/fix_target_opp_index")

# Process command substrings / exact names owned by legacypilot for reliable stop/cleanup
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
    fields = data[rparen + 2 :].split()
    return int(fields[1])  # ppid
  except Exception:
    return 0


def _proc_in_repo(pid: int) -> bool:
  repo_prefix = str(REPO_ROOT)
  for link in ("exe", "cwd"):
    try:
      target = os.readlink(f"/proc/{pid}/{link}")
      if target.startswith(repo_prefix):
        return True
    except OSError:
      pass
  return False


def _find_manager_pids() -> List[int]:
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
      if _proc_in_repo(pid) or str(REPO_ROOT) in cmd:
        pids.append(pid)
  return pids


def _find_legacypilot_pids() -> List[Tuple[int, str]]:
  """Find all running legacypilot manager + managed service PIDs (never touching other containers)."""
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
  # 1) Seed with manager.py and any process clearly inside REPO_ROOT matching our patterns
  queue: Deque[int] = collections.deque()
  for pid in all_pids:
    cmd = cmds[pid]
    first_tok = cmd.split()[0] if cmd else ""
    in_repo = _proc_in_repo(pid) or (str(REPO_ROOT) in cmd)
    if in_repo and (
      any(p in cmd for p in LEGACYPILOT_PROC_PATTERNS)
      or os.path.basename(first_tok) in LEGACYPILOT_EXACT_NAMES
    ):
      matched[pid] = cmd
      queue.append(pid)

  # 2) Include all descendants of matched manager/launcher processes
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
  try:
    for entry in os.listdir("/sys/class/thermal"):
      if not entry.startswith("thermal_zone"):
        continue
      tpath = f"/sys/class/thermal/{entry}/temp"
      try:
        raw = int(Path(tpath).read_text().strip())
        c = raw / 1000.0 if abs(raw) > 200 else float(raw)
        if 15.0 <= c <= 125.0 and c > max_temp_c:
          max_temp_c = c
      except Exception:
        continue
  except Exception:
    pass
  return {
    "memoryUsagePercent": mem_pct,
    "maxTempC": round(max_temp_c, 1),
    "freeSpacePercent": free_pct,
  }


def _write_gpu_opp(opp: int) -> None:
  try:
    if GPU_OPP_PATH.exists():
      GPU_OPP_PATH.write_text(f"{opp}\n")
  except OSError:
    pass


def _request_host_hal(action: str, timeout_s: float = 2.5) -> bool:
  """Ask the Android host watchdog script to stop or start camerahalserver."""
  try:
    CTRL_DIR.mkdir(parents=True, exist_ok=True)
    prev_ack = HAL_ACK_FILE.read_text().strip() if HAL_ACK_FILE.exists() else ""
    req_id = f"{action}:{int(time.time() * 1000)}"
    HAL_CMD_FILE.write_text(req_id + "\n")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
      if HAL_ACK_FILE.exists():
        cur_ack = HAL_ACK_FILE.read_text().strip()
        if cur_ack == req_id or (cur_ack and cur_ack != prev_ack and cur_ack.startswith(action)):
          return True
      if not HAL_CMD_FILE.exists():
        return True
      time.sleep(0.1)
  except OSError:
    return False
  return False


MAX_LOG_LINES = 1000
MAX_LOG_BYTES = 262144
MAX_LINE_CHARS = 400
ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


def _get_log_version(path: Path) -> str:
  try:
    st = path.stat()
    return f"{st.st_mtime_ns}:{st.st_size}"
  except OSError:
    return "0:0"


def _tail_file(
  path: Path,
  max_lines: int = MAX_LOG_LINES,
  max_bytes: int = MAX_LOG_BYTES,
  max_line_chars: int = MAX_LINE_CHARS,
) -> List[str]:
  max_lines = max(1, min(int(max_lines), MAX_LOG_LINES))
  try:
    if not path.exists():
      return []
    with path.open("rb") as f:
      f.seek(0, os.SEEK_END)
      size = f.tell()
      f.seek(max(0, size - max_bytes), os.SEEK_SET)
      data = f.read().decode("utf-8", errors="replace")
    raw_lines = data.splitlines()
    # If we started mid-file, drop the potentially partial first line
    if size > max_bytes and len(raw_lines) > 1:
      raw_lines = raw_lines[1:]
    lines: List[str] = []
    for ln in raw_lines:
      s = ANSI_ESCAPE_RE.sub("", ln).rstrip()
      if not s:
        continue
      if len(s) > max_line_chars:
        s = s[: max_line_chars - 3] + "..."
      lines.append(s)
    return lines[-max_lines:]
  except OSError:
    return []


class FrameRateTracker:
  """Tracks exact Hz from monotonic frameId deltas over a sliding window."""

  def __init__(self, window_s: float = 2.0):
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
    if now - self.samples[-1][0] > 2.0:
      return 0.0
    t0, f0 = self.samples[0]
    t1, f1 = self.samples[-1]
    dt = t1 - t0
    if dt <= 0.05 or f1 <= f0:
      return 0.0
    return round((f1 - f0) / dt, 1)

  def clear(self) -> None:
    self.samples.clear()


class OpenpilotBridge:
  def __init__(self) -> None:
    self._state_lock = threading.Lock()
    self._action_lock = threading.Lock()
    self._cond = threading.Condition()
    self._stop_event = threading.Event()

    self._proc: Optional[subprocess.Popen] = None
    self._log_fp = None
    self._action_state: Optional[str] = None  # "STARTING" | "STOPPING" | None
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
      "camera": {
        "online": False,
        "fps": 0.0,
        "frameId": 0,
        "procTimeMs": 0.0,
      },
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
      "system": {
        "memoryUsagePercent": 0,
        "maxTempC": 0.0,
        "freeSpacePercent": 0.0,
      },
      "logVersion": "0:0",
      "logs": [],
    }

    self._telemetry_thread = threading.Thread(
      target=self._telemetry_loop, name="cereal-telemetry", daemon=True
    )

  def start_background(self) -> None:
    self._telemetry_thread.start()

  def shutdown(self) -> None:
    self._stop_event.set()
    with self._cond:
      self._cond.notify_all()

  def _notify(self) -> None:
    with self._cond:
      self._cond.notify_all()

  def get_snapshot(self) -> Dict[str, Any]:
    with self._state_lock:
      return dict(self._snapshot)

  def wait_for_update(self, last_seq: int, timeout_s: float = 0.5) -> Dict[str, Any]:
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
    sm = messaging.SubMaster(
      ["managerState", "deviceState", "pandaStates", "roadCameraState", "modelV2"]
    )
    last_manager_mono = 0.0
    last_cam_mono = 0.0
    last_model_mono = 0.0
    last_panda_mono = 0.0
    last_dev_mono = 0.0
    last_proc_check = 0.0
    last_log_check = 0.0

    manager_pids: List[int] = []
    cached_logs: List[str] = []
    cached_log_version: str = "0:0"
    cached_services: List[Dict[str, Any]] = []
    cached_started = False
    cached_system = {"memoryUsagePercent": 0, "maxTempC": 0.0, "freeSpacePercent": 0.0}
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
    last_publish_mono = 0.0

    while not self._stop_event.is_set():
      try:
        sm.update(50)
      except Exception:
        time.sleep(0.2)
        continue

      now = time.monotonic()
      important_change = False

      if sm.updated["managerState"]:
        last_manager_mono = now
        important_change = True
        raw_procs = sm["managerState"].processes
        parsed: List[Dict[str, Any]] = []
        for p in raw_procs:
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

      if sm.updated["roadCameraState"]:
        last_cam_mono = now
        rc = sm["roadCameraState"]
        fid = int(rc.frameId)
        self._cam_fps.record(now, fid)
        cached_cam = {
          "online": True,
          "fps": self._cam_fps.fps(now),
          "frameId": fid,
          "procTimeMs": round(float(rc.processingTime) * 1000.0, 2),
        }

      if sm.updated["modelV2"]:
        last_model_mono = now
        m = sm["modelV2"]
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

      if sm.updated["pandaStates"]:
        last_panda_mono = now
        ps_list = list(sm["pandaStates"])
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

      if sm.updated["deviceState"]:
        last_dev_mono = now
        ds = sm["deviceState"]
        cached_started = bool(ds.started)
        cached_system = {
          "memoryUsagePercent": int(ds.memoryUsagePercent),
          "maxTempC": round(float(ds.maxTempC), 1),
          "freeSpacePercent": round(float(ds.freeSpacePercent), 1),
        }

      # Check OS process state & log tail at ~2 Hz
      if now - last_proc_check >= 0.5:
        last_proc_check = now
        if self._proc is not None and self._proc.poll() is not None:
          self._proc = None
        manager_pids = _find_manager_pids()

      if now - last_log_check >= 1.0:
        last_log_check = now
        cached_log_version = _get_log_version(MANAGER_LOG_FILE)
        cached_logs = _tail_file(MANAGER_LOG_FILE, max_lines=20, max_bytes=16384)
        if not ((now - last_dev_mono) < 4.0 and last_dev_mono > 0):
          cached_system = _read_local_system_stats()

      manager_online = (now - last_manager_mono) < 3.5 and last_manager_mono > 0
      cam_online = (now - last_cam_mono) < 2.5 and last_cam_mono > 0
      model_online = (now - last_model_mono) < 2.5 and last_model_mono > 0
      panda_online = (now - last_panda_mono) < 3.5 and last_panda_mono > 0 and cached_panda.get("type") != "unknown"
      dev_online = (now - last_dev_mono) < 4.0 and last_dev_mono > 0

      openpilot_running = bool(manager_pids) or manager_online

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
        # Clear stale running flags when managerd is stopped
        cached_services = [
          {**s, "running": False, "pid": 0}
          for s in cached_services
        ]
        cached_started = False
        self._cam_fps.clear()
        self._model_fps.clear()

      if important_change or (now - last_publish_mono) >= 0.45:
        last_publish_mono = now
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
            "managerPid": manager_pids[0] if manager_pids else None,
            "managerOnline": manager_online,
            "managerLastSeenMs": int((now - last_manager_mono) * 1000) if last_manager_mono > 0 else None,
            "started": cached_started if dev_online else (openpilot_running and self._bench_mode),
            "benchMode": self._bench_mode,
            "gpuOpp": self._configured_gpu_opp,
            "gpuOppCurrent": _read_gpu_opp(),
            "lastAction": self._last_action_msg,
            "activeCount": active_count,
            "totalCount": len(cached_services),
            "services": list(cached_services),
            "camera": dict(cached_cam),
            "model": dict(cached_model),
            "panda": dict(cached_panda),
            "system": dict(cached_system),
            "logVersion": cached_log_version,
            "logs": list(cached_logs),
          }
        self._notify()

  def start_openpilot(
    self, bench_mode: Optional[bool] = None, gpu_opp: Optional[int] = None
  ) -> Dict[str, Any]:
    with self._action_lock:
      if bench_mode is not None:
        self._bench_mode = bool(bench_mode)
      if gpu_opp is not None:
        self._configured_gpu_opp = int(gpu_opp)

      existing = _find_manager_pids()
      if existing:
        self._set_action_status(None, f"Already running (manager PID {existing[0]})")
        return {"ok": True, "alreadyRunning": True, "status": self.get_snapshot()}

      self._set_action_status("STARTING", "Stopping Android camera HAL & starting legacypilot...")

      # Stop Android camerahalserver so camsv_camerad can claim MTK CAMSV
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

      # Wait briefly for manager.py to appear
      deadline = time.monotonic() + 8.0
      started_pid = None
      while time.monotonic() < deadline:
        pids = _find_manager_pids()
        if pids:
          started_pid = pids[0]
          break
        if self._proc is not None and self._proc.poll() is not None:
          break
        time.sleep(0.2)

      if started_pid is not None:
        self._set_action_status(
          None,
          f"Started legacypilot (PID {started_pid}, bench={'ON' if self._bench_mode else 'OFF'}, OPP={self._configured_gpu_opp})",
        )
        return {"ok": True, "managerPid": started_pid, "status": self.get_snapshot()}

      rc = self._proc.poll() if self._proc is not None else None
      self._set_action_status(None, f"Launch finished early (exit={rc}); check logs")
      return {"ok": False, "error": f"manager.py did not stay up (exit={rc})", "status": self.get_snapshot()}

  def stop_openpilot(self, restore_camera_hal: bool = True) -> Dict[str, Any]:
    with self._action_lock:
      self._set_action_status("STOPPING", "Stopping legacypilot manager & services...")

      # 1) Send SIGINT to our process group and any running manager.py so manager shuts down cleanly
      if self._proc is not None and self._proc.poll() is None:
        try:
          os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
        except OSError:
          pass

      for pid in _find_manager_pids():
        try:
          os.kill(pid, signal.SIGINT)
        except OSError:
          pass

      # 2) Wait up to 6s for graceful shutdown
      deadline = time.monotonic() + 6.0
      while time.monotonic() < deadline:
        remaining = _find_legacypilot_pids()
        if not remaining:
          break
        time.sleep(0.25)

      # 3) SIGTERM any stragglers
      remaining = _find_legacypilot_pids()
      if remaining:
        for pid, _ in remaining:
          try:
            os.kill(pid, signal.SIGTERM)
          except OSError:
            pass
        time.sleep(1.5)

      # 4) SIGKILL anything still stuck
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

      # 5) Restore Mali GPU DVFS so device idles cool
      _write_gpu_opp(-1)

      # 6) Restore Android camerahalserver if requested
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
    # Keep bridge log clean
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
    path = urlparse(self.path).path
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
      self._send_json(200, BRIDGE.get_snapshot())
      return

    if path == "/api/logs":
      qs = parse_qs(urlparse(self.path).query)
      try:
        limit = int(qs.get("limit", [str(MAX_LOG_LINES)])[0])
      except ValueError:
        limit = MAX_LOG_LINES
      limit = max(1, min(limit, MAX_LOG_LINES))
      lines = _tail_file(MANAGER_LOG_FILE, max_lines=limit)
      self._send_json(
        200,
        {
          "version": _get_log_version(MANAGER_LOG_FILE),
          "limit": limit,
          "count": len(lines),
          "lines": lines,
        },
      )
      return

    if path == "/api/stream":
      self.send_response(200)
      self.send_header("Content-Type", "text/event-stream; charset=utf-8")
      self.send_header("Cache-Control", "no-cache")
      self.send_header("Connection", "keep-alive")
      self.send_header("X-Accel-Buffering", "no")
      self.send_header("Access-Control-Allow-Origin", "*")
      self.end_headers()

      last_seq = -1
      try:
        while not BRIDGE._stop_event.is_set():
          snap = BRIDGE.get_snapshot() if last_seq == -1 else BRIDGE.wait_for_update(last_seq, timeout_s=1.0)
          last_seq = snap.get("seq", last_seq)
          line = f"data: {json.dumps(snap, separators=(',', ':'))}\n\n".encode("utf-8")
          self.wfile.write(line)
          self.wfile.flush()
      except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
        pass
      return

    self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})

  def do_POST(self) -> None:
    path = urlparse(self.path).path
    body = self._read_json_body()

    if path == "/api/start":
      bench = body.get("benchMode")
      gpu_opp = body.get("gpuOpp")
      result = BRIDGE.start_openpilot(bench_mode=bench, gpu_opp=gpu_opp)
      self._send_json(200 if result.get("ok") else 500, result)
      return

    if path == "/api/stop":
      restore_hal = body.get("restoreCameraHal", True)
      result = BRIDGE.stop_openpilot(restore_camera_hal=bool(restore_hal))
      self._send_json(200, result)
      return

    if path == "/api/restart":
      bench = body.get("benchMode")
      gpu_opp = body.get("gpuOpp")
      result = BRIDGE.restart_openpilot(bench_mode=bench, gpu_opp=gpu_opp)
      self._send_json(200 if result.get("ok") else 500, result)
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
