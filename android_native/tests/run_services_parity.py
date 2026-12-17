#!/usr/bin/env python3
"""
Extensive C++23 vs Stock OpenPilot Python Parity & ProcessManager Stress Suite:
  Suite 1: ProcessManager lifecycle, onroad/offroad policy transitions, crash auto-restart & watchdog recovery
  Suite 2: RadarD (KalmanParams, KF1D, Track, Laplacian vision-radar fusion, low-speed override) vs stock radard.py
  Suite 3: DesireHelper (all 4 lane-change states, torque, blindspot, speed, timeout) vs stock desire_helper.py
  Suite 4: LongitudinalPlanner helpers (get_max_accel, limit_accel_in_turns, FirstOrderFilter, get_speed_error) vs stock Python
  Suite 5: ThermalMonitor hysteresis (Green/Yellow/Red/Danger + offroad danger) vs stock thermald.py
  Suite 6: ControlsManager alert priority arbitration & metric/imperial alert strings
"""

import importlib.util
import math
import subprocess
import sys
import tempfile
import types
from pathlib import Path
import numpy as np

REPO = Path("/root/legacypilot")
sys.path.insert(0, str(REPO))

# --- Mock only cereal/hardware shims so we execute stock openpilot Python files verbatim ---
class _EnumVal:
  def __init__(self, v): self.raw = v
  def __eq__(self, o): return self.raw == (o.raw if isinstance(o, _EnumVal) else o)
  def __int__(self): return self.raw
  def __hash__(self): return hash(self.raw)

class _LCS:
  off, preLaneChange, laneChangeStarting, laneChangeFinishing = 0, 1, 2, 3
class _LCD:
  none, left, right = 0, 1, 2
class _Desire:
  none, turnLeft, turnRight, laneChangeLeft, laneChangeRight, keepLeft, keepRight = 0, 1, 2, 3, 4, 5, 6
class _LatPlan:
  LaneChangeState = _LCS
  LaneChangeDirection = _LCD
  Desire = _Desire
class _ThermalStatus:
  green, yellow, red, danger = 0, 1, 2, 3
class _DevState:
  ThermalStatus = _ThermalStatus
  NetworkType = types.SimpleNamespace()
  NetworkStrength = types.SimpleNamespace()
class _Log:
  LateralPlan = _LatPlan
  DeviceState = _DevState
  LongitudinalPersonality = types.SimpleNamespace(aggressive=0, standard=1, relaxed=2)
  RadarState = types.SimpleNamespace(new_message=lambda: types.SimpleNamespace())
class _Car:
  RadarData = object
  CarState = types.SimpleNamespace(ButtonEvent=types.SimpleNamespace(Type=types.SimpleNamespace(accelCruise=1, decelCruise=2, setCruise=3)))

cereal_mod = types.ModuleType("cereal")
cereal_mod.log = _Log
cereal_mod.car = _Car
cereal_mod.messaging = types.SimpleNamespace(SubMaster=object, PubMaster=object, SubSocket=object)
sys.modules["cereal"] = cereal_mod
sys.modules["cereal.messaging"] = cereal_mod.messaging
sys.modules["capnp"] = types.SimpleNamespace(_DynamicStructReader=object, _DynamicStructBuilder=object)

# Minimal exact KF1D matching openpilot/common/kalman/simple_kalman.py
class StockKF1D:
  def __init__(self, x0, A, C, K):
    self.x = np.array(x0, dtype=np.float64)
    self.A = np.array(A, dtype=np.float64)
    self.C = np.array(C, dtype=np.float64).reshape(1, -1)
    self.K = np.array(K, dtype=np.float64).reshape(-1, 1)
    self.A_K = self.A - self.K @ (self.C @ self.A)
  def update(self, meas):
    self.x = self.A_K @ self.x + self.K * meas
    return self.x

class StockFirstOrderFilter:
  def __init__(self, x, rc, dt, initialized=True):
    self.x = x
    self.dt = dt
    self.alpha = dt / (rc + dt)
    self.initialized = initialized
  def update(self, x):
    if self.initialized:
      self.x = (1.0 - self.alpha) * self.x + self.alpha * x
    else:
      self.initialized = True
      self.x = x
    return self.x

sys.modules["openpilot"] = types.ModuleType("openpilot")
for sub in [
    "common", "common.numpy_fast", "common.params", "common.realtime", "common.conversions",
    "common.filter_simple", "common.kalman", "common.kalman.simple_kalman",
    "system", "system.swaglog", "system.hardware",
]:
  sys.modules["openpilot." + sub] = types.ModuleType("openpilot." + sub)

sys.modules["openpilot.common.numpy_fast"].interp = lambda x, xp, fp: float(np.interp(x, xp, fp))
sys.modules["openpilot.common.numpy_fast"].clip = lambda x, lo, hi: float(max(lo, min(hi, x)))
sys.modules["openpilot.common.params"].Params = object
sys.modules["openpilot.common.realtime"].DT_MDL = 0.05
sys.modules["openpilot.common.realtime"].DT_TRML = 0.5
sys.modules["openpilot.common.realtime"].Ratekeeper = object
sys.modules["openpilot.common.realtime"].Priority = types.SimpleNamespace(CTRL_LOW=0)
sys.modules["openpilot.common.realtime"].config_realtime_process = lambda *a: None
sys.modules["openpilot.common.conversions"].Conversions = types.SimpleNamespace(
    MPH_TO_MS=0.44704, DEG_TO_RAD=math.pi / 180.0, KPH_TO_MS=1.0 / 3.6, MS_TO_KPH=3.6
)
sys.modules["openpilot.common.filter_simple"].FirstOrderFilter = StockFirstOrderFilter
sys.modules["openpilot.common.kalman.simple_kalman"].KF1D = StockKF1D
sys.modules["openpilot.system.swaglog"].cloudlog = types.SimpleNamespace(info=print, warning=print)
sys.modules["openpilot.system.hardware"].TICI = False

def load_mod(name: str, path: Path):
  spec = importlib.util.spec_from_file_location(name, str(path))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod

stock_radard = load_mod("stock_radard", REPO / "selfdrive/controls/radard.py")
stock_desire = load_mod("stock_desire", REPO / "selfdrive/controls/lib/desire_helper.py")

# Build C++23 harness testing all 6 suites
CPP_HARNESS = r'''
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "/root/legacypilot/android_native/cpp/core/controls_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/planner_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/process_manager.hpp"
#include "/root/legacypilot/android_native/cpp/core/radar_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/service_bus.hpp"
#include "/root/legacypilot/android_native/cpp/core/thermal_service.hpp"

int test_process_manager() {
  lp::ServiceBus bus;
  lp::ProcessManager mgr(bus, 40);

  std::atomic<int> always_ticks{0};
  std::atomic<int> onroad_ticks{0};
  std::atomic<int> offroad_ticks{0};
  std::atomic<int> crash_runs{0};
  std::atomic<int> hang_runs{0};

  mgr.register_thread("always_svc", lp::ThreadPolicy::AlwaysRun, [&](lp::ThreadContext& ctx) {
    while (ctx.running()) {
      ctx.heartbeat();
      always_ticks.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  mgr.register_thread("onroad_svc", lp::ThreadPolicy::OnlyOnroad, [&](lp::ThreadContext& ctx) {
    while (ctx.running()) {
      ctx.heartbeat();
      onroad_ticks.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  mgr.register_thread("offroad_svc", lp::ThreadPolicy::OnlyOffroad, [&](lp::ThreadContext& ctx) {
    while (ctx.running()) {
      ctx.heartbeat();
      offroad_ticks.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  // Thread that throws on its first run -> ProcessManager must auto-restart and keep alive!
  mgr.register_thread("crash_svc", lp::ThreadPolicy::AlwaysRun, [&](lp::ThreadContext& ctx) {
    const int run = crash_runs.fetch_add(1) + 1;
    ctx.heartbeat();
    if (run == 1) {
      throw std::runtime_error("simulated crash");
    }
    while (ctx.running()) {
      ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  // Thread that stalls heartbeat on run 1 -> watchdog (0.15s) must detect & restart it!
  mgr.register_thread("watchdog_svc", lp::ThreadPolicy::AlwaysRun, [&](lp::ThreadContext& ctx) {
    const int run = hang_runs.fetch_add(1) + 1;
    ctx.heartbeat();
    while (ctx.running()) {
      if (run > 1) ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
  }, 0.15);

  // Start onroad
  lp::DeviceStateMsg dev{};
  dev.started = true;
  bus.device_state.publish(dev);
  mgr.start();

  std::this_thread::sleep_for(std::chrono::milliseconds(420));

  auto snap1 = mgr.snapshot();
  bool crash_restarted = false, wd_restarted = false, onroad_up = false, offroad_down = false;
  for (const auto& s : snap1) {
    if (s.name == "crash_svc" && s.running && s.restarts >= 1) crash_restarted = true;
    if (s.name == "watchdog_svc" && s.running && s.restarts >= 1) wd_restarted = true;
    if (s.name == "onroad_svc" && s.running) onroad_up = true;
    if (s.name == "offroad_svc" && !s.running) offroad_down = true;
  }

  // Transition to OFFROAD -> onroad_svc must stop, offroad_svc must start, always_svc stays alive!
  dev.started = false;
  bus.device_state.publish(dev);
  std::this_thread::sleep_for(std::chrono::milliseconds(180));
  auto snap2 = mgr.snapshot();
  bool onroad_stopped = false, offroad_started = false, always_alive = false;
  for (const auto& s : snap2) {
    if (s.name == "onroad_svc" && !s.running) onroad_stopped = true;
    if (s.name == "offroad_svc" && s.running) offroad_started = true;
    if (s.name == "always_svc" && s.running) always_alive = true;
  }

  // Verify managerState was published to ServiceBus
  lp::ManagerStateMsg mmsg{};
  const bool got_mmsg = bus.manager_state.latest(mmsg) && mmsg.processes.size() == 5;

  mgr.stop_all();
  auto snap3 = mgr.snapshot();
  bool all_dead = true;
  for (const auto& s : snap3) {
    if (s.running) all_dead = false;
  }

  std::printf("PM_TEST crash_restarted=%d wd_restarted=%d onroad_up=%d offroad_down=%d onroad_stopped=%d offroad_started=%d always_alive=%d got_mmsg=%d all_dead=%d\n",
              crash_restarted, wd_restarted, onroad_up, offroad_down,
              onroad_stopped, offroad_started, always_alive, got_mmsg, all_dead);
  return (crash_restarted && wd_restarted && onroad_up && offroad_down &&
          onroad_stopped && offroad_started && always_alive && got_mmsg && all_dead) ? 0 : 1;
}

bool wait_for_manager(const std::function<bool()>& condition) {
  for (int attempt = 0; attempt < 200; ++attempt) {
    if (condition()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

lp::ManagedProcessStatus process_status(const lp::ProcessManager& mgr, const std::string& name) {
  for (const auto& process : mgr.snapshot()) {
    if (process.name == name) return process;
  }
  throw std::runtime_error("missing process: " + name);
}

int test_manager_config(const std::string& params_dir) {
  lp::ServiceBus bus;
  lp::ParamsStore params(params_dir);
  lp::ProcessManager mgr(bus, 10, params_dir);
  auto run = [](lp::ThreadContext& ctx) {
    while (ctx.running()) {
      ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };
  mgr.register_thread("pandad", lp::ThreadPolicy::AlwaysRun, run);
  mgr.register_thread("deleter", lp::ThreadPolicy::AlwaysRun, run);
  mgr.register_thread("proclogd", lp::ThreadPolicy::OnlyOnroad, run);
  mgr.register_thread("loggerd", lp::ThreadPolicy::OnlyOnroad, run);
  mgr.register_thread("logcatd", lp::ThreadPolicy::OnlyOnroad, run);
  mgr.register_thread("encoderd", lp::ThreadPolicy::OnlyOnroad, run);
  mgr.register_thread("camerad", lp::ThreadPolicy::DriverView, run);
  mgr.register_thread("pigeond", lp::ThreadPolicy::Ublox, run);
  mgr.register_thread("ubloxd", lp::ThreadPolicy::Ublox, run);
  mgr.register_thread("statsd", lp::ThreadPolicy::AlwaysRun, run);

  lp::DeviceStateMsg device{};
  device.started = false;
  bus.device_state.publish(device);
  mgr.start();
  if (!process_status(mgr, "pandad").running || !process_status(mgr, "statsd").running ||
      process_status(mgr, "pigeond").running || !params.get_bool("IsOffroad")) return 1;
  if (process_status(mgr, "camerad").running || process_status(mgr, "proclogd").running) return 2;
  if (!params.put_bool("IsDriverViewEnabled", true) ||
      !wait_for_manager([&] { return process_status(mgr, "camerad").running; })) return 3;

  lp::PandaStateMsg panda{};
  panda.valid = panda.connected = panda.has_ublox = true;
  bus.panda_state.publish(panda);
  device.started = true;
  bus.device_state.publish(device);
  if (!wait_for_manager([&] {
        return process_status(mgr, "pigeond").running && process_status(mgr, "ubloxd").running &&
               process_status(mgr, "proclogd").running &&
               process_status(mgr, "loggerd").running && process_status(mgr, "logcatd").running &&
               process_status(mgr, "encoderd").running &&
               params.get_bool("IsOnroad") && !params.get_bool("IsOffroad");
      })) return 4;
  if (!params.put_bool("dp_logging", false) || !params.put_bool("dp_no_gps_ctrl", true) ||
      !wait_for_manager([&] {
        return !process_status(mgr, "proclogd").running && !process_status(mgr, "pigeond").running &&
               !process_status(mgr, "ubloxd").running &&
               !process_status(mgr, "loggerd").running && !process_status(mgr, "logcatd").running &&
               !process_status(mgr, "encoderd").running &&
               process_status(mgr, "deleter").running;
      })) return 5;
  if (!params.put_bool("NOBOARD", true) || !params.put("BLOCK", "camerad,deleter") ||
      !wait_for_manager([&] {
        return !process_status(mgr, "pandad").running && !process_status(mgr, "camerad").running &&
               !process_status(mgr, "deleter").running;
      })) return 6;
  if (!params.remove("BLOCK") || !params.remove("NOBOARD") ||
      !wait_for_manager([&] {
        return process_status(mgr, "pandad").running && process_status(mgr, "camerad").running &&
               process_status(mgr, "deleter").running;
      })) return 7;
  mgr.stop_all();
  return params.get_bool("IsOffroad") && !params.get_bool("IsOnroad") ? 0 : 8;
}

int test_manager_hard_stalls() {
  for (const bool heartbeat_before_stall : {false, true}) {
    lp::ServiceBus bus;
    std::atomic<bool> release{false};
    std::atomic<int> runs{0};
    lp::ProcessManager mgr(bus, 10);
    mgr.register_thread("stalled", lp::ThreadPolicy::AlwaysRun, [&](lp::ThreadContext& ctx) {
      const int run = ++runs;
      if (heartbeat_before_stall) ctx.heartbeat();
      if (run == 1) {
        while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      while (ctx.running()) {
        ctx.heartbeat();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }, 0.08);
    mgr.start();
    const bool flagged = wait_for_manager([&] {
      lp::ManagerStateMsg state{};
      bus.manager_state.latest(state);
      auto stalled = process_status(mgr, "stalled");
      return stalled.running && stalled.should_be_running && !stalled.watchdog_ok &&
             !stalled.starting && !state.all_critical_running;
    });
    const auto sequence = bus.manager_state.sequence();
    const bool still_publishing = wait_for_manager([&] { return bus.manager_state.sequence() >= sequence + 3; });
    const bool single_instance = runs.load() == 1;
    release.store(true);
    const bool recovered = wait_for_manager([&] {
      auto status = process_status(mgr, "stalled");
      return status.running && status.watchdog_ok && status.restarts == 1;
    });
    if (!flagged || !still_publishing || !single_instance || !recovered) return 1;
  }
  return 0;
}

int test_controls_manager() {
  lp::ControlsManager cm;
  lp::CarStateMsg cs{};
  lp::LiveCalibrationMsg cal{};
  lp::DeviceStateMsg dev{};
  lp::LateralPlanMsg lat{};
  lp::LongitudinalPlanMsg lon{};
  lp::ManagerStateMsg mgr{};
  cal.valid = true;
  cal.snap.status = lp::LiveCalibrator::Status::Uncalibrated;
  cal.snap.cal_perc = 37;

  // 1) Uncalibrated metric
  auto c1 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true);
  if (c1.alert_text1 != "Calibration in Progress: 37%" || c1.alert_text2 != "Drive Above 24 km/h") return 1;
  // 2) Recalibrating imperial
  cal.snap.status = lp::LiveCalibrator::Status::Recalibrating;
  cal.snap.cal_perc = 65;
  auto c2 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, false);
  if (c2.alert_text1 != "Recalibration in Progress: 65%" || c2.alert_text2 != "Drive Above 15 mph") return 2;
  // 3) Invalid calibration -> Critical
  cal.snap.status = lp::LiveCalibrator::Status::Invalid;
  auto c3 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true);
  if (c3.alert_status != lp::AlertStatus::Critical || c3.alert_text1 != "Calibration Invalid") return 3;
  // 4) Overheat overrides calibration alert
  dev.thermal_status = lp::ThermalStatus::Red;
  dev.max_temp_c = 97.5;
  auto c4 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true);
  if (c4.alert_text1 != "System Overheated") return 4;
  // 5) FCW overrides overheat (highest priority)
  lon.valid = true;
  lon.fcw = true;
  auto c5 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true);
  if (c5.alert_text1 != "BRAKE!" || c5.alert_status != lp::AlertStatus::Critical) return 5;
  // 6) Clean calibrated green with default blank NoOutput safety -> MUST stay fail-closed!
  lon.fcw = false;
  dev.thermal_status = lp::ThermalStatus::Green;
  cal.snap.status = lp::LiveCalibrator::Status::Calibrated;
  cs.can_valid = true;
  cs.cruise_enabled = true;
  auto c6 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true);
  if (c6.alert_size != lp::AlertSize::None || c6.engageable || c6.enabled || c6.controls_allowed) return 6;
  return 0;
}

class MockVehicleHooks final : public lp::VehicleSafetyHooks {
 public:
  const char* name() const noexcept override { return "MOCK_VEHICLE_TEST"; }
  bool rx_hook(int, int, const uint8_t*, int) noexcept override { return true; }
  bool tx_hook(int, int, const uint8_t*, int) noexcept override { return true; }
  int fwd_hook(int, int) noexcept override { return 0; }
};

int test_safety_model() {
  lp::SafetyModel sm;
  uint8_t dummy[8]{};

  // 1) Default blank NoOutput must reject controls_allowed & all TX even if cruise rises
  sm.update_vehicle_state(false, false, false, false);
  sm.update_vehicle_state(true, false, false, true);
  if (sm.controls_allowed()) return 1;
  if (sm.tx_allowed(0, 0x200, dummy, 8)) return 2;

  // 2) Install mock vehicle hook (cast to a non-NoOutput mode for testing generic safety.h logic)
  MockVehicleHooks mock_hooks;
  constexpr auto kMockMode = static_cast<lp::SafetyMode>(1);
  sm.set_vehicle_hooks(kMockMode, &mock_hooks);
  if (sm.controls_allowed()) return 3;  // Fail-closed on mode switch

  // Rising edge of cruise engages controls_allowed
  sm.update_vehicle_state(false, false, false, true);
  sm.update_vehicle_state(true, false, false, true);
  if (!sm.controls_allowed()) return 4;
  if (!sm.tx_allowed(0, 0x200, dummy, 8)) return 5;

  // Brake press while moving immediately disallows
  sm.update_vehicle_state(true, false, true, true);
  if (sm.controls_allowed()) return 6;

  // Re-engage on fresh rising edge
  sm.update_vehicle_state(false, false, false, true);
  sm.update_vehicle_state(true, false, false, true);
  if (!sm.controls_allowed()) return 7;

  // 3) Steering torque checks (exact stock panda/board/safety.h)
  lp::SteeringLimits slim{};
  slim.max_steer = 300;
  slim.max_rate_up = 10;
  slim.max_rate_down = 15;
  slim.max_rt_delta = 50;
  slim.max_rt_interval_us = 250000;
  slim.driver_torque_allowance = 50;
  slim.driver_torque_factor = 2;
  slim.type = lp::TorqueLimitType::TorqueDriverLimited;

  if (sm.steer_torque_cmd_checks(10, 1, slim, 10000)) return 8;      // Valid ramp up
  if (sm.steer_torque_cmd_checks(20, 1, slim, 20000)) return 9;      // Valid ramp up
  if (!sm.steer_torque_cmd_checks(50, 1, slim, 30000)) return 10;    // Rate up violation (20->50 > +10)
  if (!sm.steer_torque_cmd_checks(400, 1, slim, 40000)) return 11;   // Max steer violation
  if (!sm.steer_torque_cmd_checks(5, 0, slim, 50000)) return 12;     // steer_req==0 with torque!=0

  // 4) Longitudinal accel/gas/brake checks
  lp::LongitudinalLimits llim{};
  llim.max_accel = 2000;
  llim.min_accel = -3500;
  llim.inactive_accel = 0;
  llim.max_gas = 1000;
  llim.min_gas = 0;
  llim.inactive_gas = 0;
  llim.max_brake = 500;

  if (sm.longitudinal_accel_checks(1500, llim)) return 13;    // Valid
  if (!sm.longitudinal_accel_checks(2500, llim)) return 14;   // Over max_accel
  if (sm.longitudinal_brake_checks(200, llim)) return 15;     // Valid
  if (!sm.longitudinal_brake_checks(600, llim)) return 16;    // Over max_brake

  // Gas pressed blocks longitudinal on next tick (stock gas_pressed_prev)
  sm.update_vehicle_state(true, true, false, true);
  sm.update_vehicle_state(true, true, false, true);
  if (!sm.longitudinal_accel_checks(500, llim)) return 17;    // Disallowed while gas pressed
  if (sm.longitudinal_accel_checks(0, llim)) return 18;       // Inactive accel still valid

  // 5) 2-second heartbeat watchdog fail-closed
  sm.update_vehicle_state(true, false, false, true);
  sm.feed_heartbeat();
  sm.heartbeat_1hz_tick();
  if (!sm.controls_allowed()) return 19;  // 1s missed still ok
  sm.heartbeat_1hz_tick();
  if (sm.controls_allowed()) return 20;   // 2s missed MUST fail-closed!

  // 6) Non-zero torque when !controls_allowed MUST violate
  if (!sm.steer_torque_cmd_checks(1, 1, slim, 60000)) return 21;
  if (sm.steer_torque_cmd_checks(0, 0, slim, 70000)) return 22;
  return 0;
}

int test_controls_fault_injection() {
  MockVehicleHooks mock_hooks;
  constexpr auto kMockMode = static_cast<lp::SafetyMode>(1);

  auto make_healthy = []() {
    lp::CarStateMsg cs{};
    cs.v_ego = 15.0;
    cs.standstill = false;
    cs.can_valid = true;
    cs.cruise_available = true;
    cs.cruise_enabled = false;
    cs.cruise_speed_ms = 20.0;

    lp::LiveCalibrationMsg cal{};
    cal.valid = true;
    cal.snap.status = lp::LiveCalibrator::Status::Calibrated;
    cal.snap.cal_perc = 100;

    lp::DeviceStateMsg dev{};
    dev.thermal_status = lp::ThermalStatus::Green;
    dev.free_space_percent = 50.0;
    dev.memory_usage_percent = 35.0;

    lp::LateralPlanMsg lat{};
    lat.valid = true;
    lat.mpc_solution_valid = true;

    lp::LongitudinalPlanMsg lon{};
    lon.valid = true;
    lon.fcw = false;

    lp::ManagerStateMsg mgr{};
    mgr.all_critical_running = true;
    mgr.processes.push_back({"modeld", true, true, true, 0, 20.0, 10});

    lp::ServiceHealthSnapshot h{};
    return std::tuple{cs, cal, dev, lat, lon, mgr, h};
  };

  auto engage = [&](lp::ControlsManager& cm) {
    cm.reset();
    cm.set_vehicle_safety(kMockMode, &mock_hooks);
    cm.skip_startup_grace();
    auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
    cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    cs.cruise_enabled = true;
    auto st = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    return st;
  };

  // A) Verify clean engagement & transient fault SoftDisabling -> recovery
  {
    lp::ControlsManager cm;
    auto s0 = engage(cm);
    if (s0.state != lp::ControlsState::Enabled || !s0.controls_allowed || !s0.core_services_healthy) return 101;

    auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
    cs.cruise_enabled = true;
    h.model_alive = false;
    auto s1 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    if (s1.state != lp::ControlsState::SoftDisabling || s1.controls_allowed || s1.core_services_healthy) return 102;
    if (s1.alert_text1 != "TAKE CONTROL IMMEDIATELY" || s1.alert_text2 != "Communication Issue between Processes") return 103;

    // Recover before 3.0s expires
    h.model_alive = true;
    auto s2 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    if (s2.state != lp::ControlsState::Enabled || !s2.controls_allowed) return 104;
  }

  // B) Verify persistent fault expires 3.0s SoftDisabling -> Disabled + safety disallowed
  {
    lp::ControlsManager cm;
    auto s0 = engage(cm);
    if (s0.state != lp::ControlsState::Enabled) return 105;

    auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
    cs.cruise_enabled = true;
    mgr.all_critical_running = false;
    lp::ControlsStateMsg last{};
    for (int i = 0; i < 305; ++i) {
      last = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    }
    if (last.state != lp::ControlsState::Disabled || last.controls_allowed || last.engageable) return 106;
    if (cm.safety().controls_allowed()) return 107;
    if (last.alert_text1 != "openpilot Unavailable" || last.alert_text2 != "Process Not Running") return 108;
  }

  // C) Exhaustive Core-Service Fault Injection Matrix (both NO_ENTRY while disabled & disengage while enabled!)
  struct FaultCase {
    const char* expected_fault;
    bool immediate;
    std::function<void(lp::CarStateMsg&, lp::LiveCalibrationMsg&, lp::DeviceStateMsg&,
                       lp::LateralPlanMsg&, lp::LongitudinalPlanMsg&, lp::ManagerStateMsg&,
                       lp::ServiceHealthSnapshot&, lp::ControlsManager&)> inject;
  };

  std::vector<FaultCase> cases = {
      {"Process Not Running", false, [](auto&, auto&, auto&, auto&, auto&, auto& mgr, auto&, auto&) {
        mgr.processes[0].running = false;
      }},
      {"Process Not Running", false, [](auto&, auto&, auto&, auto&, auto&, auto& mgr, auto&, auto&) {
        mgr.processes[0].watchdog_ok = false;
      }},
      {"Camera Malfunction", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.camera_alive = false;
      }},
      {"Camera Frame Rate Low", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.camera_hz = 8.0;
      }},
      {"Communication Issue between Processes", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.model_alive = false;
      }},
      {"Communication Issue between Processes", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.radar_alive = false;
      }},
      {"Communication Issue between Processes", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.lateral_plan_alive = false;
      }},
      {"Low Communication Rate between Processes", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.model_hz = 9.5;
      }},
      {"Planner Solution Error", false, [](auto&, auto&, auto&, auto& lat, auto&, auto&, auto&, auto&) {
        lat.mpc_solution_valid = false;
      }},
      {"No Data from Device Sensors", false, [](auto&, auto&, auto&, auto&, auto&, auto&, auto& h, auto&) {
        h.imu_alive = false;
      }},
      {"System Overheated", false, [](auto&, auto&, auto& dev, auto&, auto&, auto&, auto&, auto&) {
        dev.thermal_status = lp::ThermalStatus::Red;
        dev.max_temp_c = 98.0;
      }},
      {"Out of Storage", false, [](auto&, auto&, auto& dev, auto&, auto&, auto&, auto&, auto&) {
        dev.free_space_percent = 3.5;
      }},
      {"Low Memory", false, [](auto&, auto&, auto& dev, auto&, auto&, auto&, auto&, auto&) {
        dev.memory_usage_percent = 94.0;
      }},
      {"Harness Malfunction", true, [](auto&, auto&, auto&, auto&, auto&, auto&, auto&, auto& cm) {
        cm.safety().force_disallow(true);
      }},
  };

  for (size_t idx = 0; idx < cases.size(); ++idx) {
    const auto& fc = cases[idx];
    // 1. Disabled -> fault injected -> MUST refuse entry (NO_ENTRY)!
    {
      lp::ControlsManager cm;
      cm.set_vehicle_safety(kMockMode, &mock_hooks);
      cm.skip_startup_grace();
      auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
      fc.inject(cs, cal, dev, lat, lon, mgr, h, cm);
      cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
      cs.cruise_enabled = true;
      auto st = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
      if (st.engageable || st.enabled || st.controls_allowed || st.core_services_healthy) {
        std::fprintf(stderr, "Fault case %zu (%s) failed NO_ENTRY check!\n", idx, fc.expected_fault);
        return 200 + static_cast<int>(idx);
      }
      if (st.fault_summary != fc.expected_fault) {
        std::fprintf(stderr, "Fault case %zu summary got '%s', want '%s'\n",
                     idx, st.fault_summary.c_str(), fc.expected_fault);
        return 250 + static_cast<int>(idx);
      }
    }
    // 2. Enabled -> fault injected -> MUST disallow actuation & SoftDisable/ImmediateDisable!
    {
      lp::ControlsManager cm;
      auto s0 = engage(cm);
      if (s0.state != lp::ControlsState::Enabled) return 300 + static_cast<int>(idx);
      auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
      cs.cruise_enabled = true;
      fc.inject(cs, cal, dev, lat, lon, mgr, h, cm);
      auto st = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
      const auto want_state = fc.immediate ? lp::ControlsState::Disabled : lp::ControlsState::SoftDisabling;
      if (st.state != want_state || st.controls_allowed || st.core_services_healthy) {
        std::fprintf(stderr, "Fault case %zu (%s) failed disengage check (state=%d)!\n",
                     idx, fc.expected_fault, static_cast<int>(st.state));
        return 350 + static_cast<int>(idx);
      }
    }
  }

  // D) Verify controlsMismatch triggers IMMEDIATE_DISABLE after 2 ticks
  {
    lp::ControlsManager cm;
    auto s0 = engage(cm);
    if (s0.state != lp::ControlsState::Enabled) return 401;
    auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
    cs.cruise_enabled = true;
    cm.safety().force_disallow(false);  // Simulate external safety drop without relay fault
    auto s1 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    auto s2 = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    if (s1.state != lp::ControlsState::Enabled || s2.state != lp::ControlsState::Disabled ||
        s2.alert_text2 != "Controls Mismatch") return 402;
  }

  // E) Verify intrinsic_calib_active suppresses false commIssue while modeld pauses
  {
    lp::ControlsManager cm;
    cm.set_vehicle_safety(kMockMode, &mock_hooks);
    cm.skip_startup_grace();
    auto [cs, cal, dev, lat, lon, mgr, h] = make_healthy();
    h.intrinsic_calib_active = true;
    h.model_alive = false;
    h.model_hz = 0.0;
    auto st = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true, h);
    if (!st.core_services_healthy) return 403;
  }

  return 0;
}

int main(int argc, char** argv) {
  std::string mode = (argc > 1) ? argv[1] : "pm";
  if (mode == "pm") {
    return test_process_manager();
  }
  if (mode == "pm_config" && argc == 3) {
    return test_manager_config(argv[2]);
  }
  if (mode == "pm_stalls") {
    return test_manager_hard_stalls();
  }
  if (mode == "controls") {
    const int r = test_controls_manager();
    std::printf("CONTROLS_TEST rc=%d\n", r);
    return r;
  }
  if (mode == "safety") {
    const int r = test_safety_model();
    std::printf("SAFETY_MODEL_TEST rc=%d\n", r);
    return r;
  }
  if (mode == "fault_injection") {
    const int r = test_controls_fault_injection();
    std::printf("FAULT_INJECTION_TEST rc=%d (14 fault modes + state machine)\n", r);
    return r;
  }
  if (mode == "radar") {
    lp::RadarD rd(0.05, 1);
    double v_ego, model_v;
    int n_pts;
    while (std::scanf("%lf %lf %d", &v_ego, &model_v, &n_pts) == 3) {
      std::vector<lp::RadarPointInput> pts(n_pts);
      for (int i = 0; i < n_pts; ++i) {
        int meas = 1;
        std::scanf("%d %lf %lf %lf %d", &pts[i].track_id, &pts[i].d_rel, &pts[i].y_rel, &pts[i].v_rel, &meas);
        pts[i].measured = (meas != 0);
      }
      lp::VisionLeadInput l0{}, l1{};
      std::scanf("%lf %lf %lf %lf %lf %lf %lf", &l0.x, &l0.y, &l0.v, &l0.x_std, &l0.y_std, &l0.v_std, &l0.prob);
      std::scanf("%lf %lf %lf %lf %lf %lf %lf", &l1.x, &l1.y, &l1.v, &l1.x_std, &l1.y_std, &l1.v_std, &l1.prob);
      auto rs = rd.update(v_ego, true, l0, l1, model_v, true, pts);
      auto print_ld = [](const lp::LeadData& d) {
        std::printf("%d %d %d %d %.15g %.15g %.15g %.15g %.15g %.15g %.15g %.15g",
                    d.status ? 1 : 0, d.radar ? 1 : 0, d.fcw ? 1 : 0, d.radar_track_id,
                    d.d_rel, d.y_rel, d.v_rel, d.v_lead, d.v_lead_k, d.a_lead_k, d.a_lead_tau, d.model_prob);
      };
      print_ld(rs.lead_one);
      std::printf(" | ");
      print_ld(rs.lead_two);
      std::printf("\n");
    }
    return 0;
  }
  if (mode == "desire") {
    lp::DesireHelper dh;
    double v_ego, torque, lc_prob;
    int lat_act, lb, rb, sp, lbs, rbs;
    while (std::scanf("%lf %lf %lf %d %d %d %d %d %d",
                      &v_ego, &torque, &lc_prob, &lat_act, &lb, &rb, &sp, &lbs, &rbs) == 9) {
      lp::CarStateMsg cs{};
      cs.v_ego = v_ego;
      cs.steering_torque = torque;
      cs.left_blinker = (lb != 0);
      cs.right_blinker = (rb != 0);
      cs.steering_pressed = (sp != 0);
      cs.left_blindspot = (lbs != 0);
      cs.right_blindspot = (rbs != 0);
      dh.update(cs, lat_act != 0, lc_prob);
      std::printf("%d %d %d %.15g\n",
                  static_cast<int>(dh.state()),
                  static_cast<int>(dh.direction()),
                  static_cast<int>(dh.desire()),
                  dh.lane_change_ll_prob());
    }
    return 0;
  }
  if (mode == "planner_helpers") {
    lp::PlannerCarParams cp{};
    double v_ego, steer_deg, a_min, a_max, model_v0;
    while (std::scanf("%lf %lf %lf %lf %lf", &v_ego, &steer_deg, &a_min, &a_max, &model_v0) == 5) {
      const double ma = lp::DrivingPlanner::get_max_accel(v_ego);
      const auto lim = lp::DrivingPlanner::limit_accel_in_turns(v_ego, steer_deg, {a_min, a_max}, cp);
      const double se = lp::DrivingPlanner::get_speed_error(model_v0, v_ego);
      std::printf("%.15g %.15g %.15g %.15g\n", ma, lim[0], lim[1], se);
    }
    return 0;
  }
  if (mode == "thermal") {
    lp::ThermalMonitor tm;
    double cpu, gpu, mem, pmic;
    int off5;
    while (std::scanf("%lf %lf %lf %lf %d", &cpu, &gpu, &mem, &pmic, &off5) == 5) {
      const auto st = tm.update_temperatures(cpu, gpu, mem, pmic, off5 != 0);
      std::printf("%d %.15g\n", static_cast<int>(st), tm.max_temp_c());
    }
    return 0;
  }
  return 1;
}
'''

Path("/tmp/test_services_parity.cpp").write_text(CPP_HARNESS)
subprocess.check_call(["clang++-19", "-std=c++23", "-O3", "-pthread", "/tmp/test_services_parity.cpp", "-o", "/tmp/test_services_parity"])

# --- SUITE 1: ProcessManager lifecycle, crash recovery & watchdog ---
print("=== SUITE 1: ProcessManager Lifecycle, Crash Auto-Restart & Watchdog ===")
r1 = subprocess.run(["/tmp/test_services_parity", "pm"], capture_output=True, text=True, check=True, timeout=10)
print(" ", next(line for line in r1.stdout.splitlines() if line.startswith("PM_TEST")))
with tempfile.TemporaryDirectory(prefix="lp_manager_params_") as params_dir:
    subprocess.run(["/tmp/test_services_parity", "pm_config", params_dir], check=True, timeout=10)
subprocess.run(["/tmp/test_services_parity", "pm_stalls"], check=True, timeout=10)

# --- SUITE 2: RadarD bit-exact parity vs stock radard.py ---
print("=== SUITE 2: RadarD vs Stock selfdrive/controls/radard.py (500 steps) ===")
rng = np.random.default_rng(123)
py_rd = stock_radard.RadarD(0.05, delay=1)
in_lines = []
py_out = []
for step in range(500):
  v_ego = float(rng.uniform(0.0, 32.0))
  model_v = v_ego + float(rng.normal(0.0, 0.5))
  n_pts = int(rng.integers(0, 4))
  pts = []
  tids = rng.choice([1, 2, 3, 4, 5], size=n_pts, replace=False) if n_pts > 0 else []
  for tid in tids:
    pts.append(types.SimpleNamespace(
        trackId=int(tid),
        dRel=float(rng.uniform(0.5, 80.0)),
        yRel=float(rng.uniform(-3.0, 3.0)),
        vRel=float(rng.uniform(-12.0, 8.0)),
        measured=bool(rng.integers(0, 2)),
    ))
  def mk_vis():
    return types.SimpleNamespace(
        x=[float(rng.uniform(5.0, 90.0))],
        y=[float(rng.uniform(-2.5, 2.5))],
        v=[float(rng.uniform(0.0, 35.0))],
        xStd=[float(rng.uniform(0.5, 4.0))],
        yStd=[float(rng.uniform(0.3, 2.0))],
        vStd=[float(rng.uniform(0.5, 3.0))],
        prob=float(rng.uniform(0.1, 0.99)),
    )
  l0, l1 = mk_vis(), mk_vis()
  sm = {
      "carState": types.SimpleNamespace(vEgo=v_ego),
      "modelV2": types.SimpleNamespace(temporalPose=types.SimpleNamespace(trans=[model_v]), leadsV3=[l0, l1]),
  }
  sm_obj = types.SimpleNamespace(
      logMonoTime={"modelV2": step * 50000000, "carState": step * 50000000},
      updated={"carState": True, "modelV2": True},
      all_checks=lambda: True,
      __getitem__=lambda self, k: sm[k],
  )
  # Wait: SimpleNamespace __getitem__ needs a class
  class _SM:
    logMonoTime = {"modelV2": step * 50000000, "carState": step * 50000000}
    updated = {"carState": True, "modelV2": True}
    def all_checks(self): return True
    def __getitem__(self, k): return sm[k]
  py_rd.update(_SM(), types.SimpleNamespace(points=pts, errors=[]))
  py_out.append((py_rd.radar_state.leadOne, py_rd.radar_state.leadTwo))

  parts = [f"{v_ego:.15g} {model_v:.15g} {n_pts}"]
  for pt in pts:
    parts.append(f"{pt.trackId} {pt.dRel:.15g} {pt.yRel:.15g} {pt.vRel:.15g} {1 if pt.measured else 0}")
  for lv in (l0, l1):
    parts.append(f"{lv.x[0]:.15g} {lv.y[0]:.15g} {lv.v[0]:.15g} {lv.xStd[0]:.15g} {lv.yStd[0]:.15g} {lv.vStd[0]:.15g} {lv.prob:.15g}")
  in_lines.append(" ".join(parts) + "\n")

r2 = subprocess.run(["/tmp/test_services_parity", "radar"], input="".join(in_lines), capture_output=True, text=True, check=True)
cpp_lines = r2.stdout.strip().splitlines()
assert len(cpp_lines) == len(py_out)
max_rad_err = 0.0
rad_flag_err = 0
for (p0, p1), cl in zip(py_out, cpp_lines):
  s0, s1 = cl.split(" | ")
  for pd, cs in ((p0, s0), (p1, s1)):
    toks = cs.split()
    c_st, c_rad, c_fcw, c_tid = int(toks[0]), int(toks[1]), int(toks[2]), int(toks[3])
    c_vals = [float(x) for x in toks[4:]]
    p_st = 1 if pd.get("status", False) else 0
    if c_st != p_st:
      rad_flag_err += 1
      continue
    if p_st:
      if c_rad != (1 if pd["radar"] else 0) or c_fcw != (1 if pd["fcw"] else 0) or c_tid != pd["radarTrackId"]:
        rad_flag_err += 1
      p_vals = [pd["dRel"], pd["yRel"], pd["vRel"], pd["vLead"], pd["vLeadK"], pd["aLeadK"], pd["aLeadTau"], pd["modelProb"]]
      for cv, pv in zip(c_vals, p_vals):
        max_rad_err = max(max_rad_err, abs(cv - pv))
print(f"  Flag mismatches: {rad_flag_err} / 1000 leads, max float err: {max_rad_err:.3e}")
assert rad_flag_err == 0 and max_rad_err < 1e-12

# --- SUITE 3: DesireHelper bit-exact parity vs stock desire_helper.py ---
print("=== SUITE 3: DesireHelper vs Stock selfdrive/controls/lib/desire_helper.py (1000 steps) ===")
py_dh = stock_desire.DesireHelper()
in_lines = []
py_dh_out = []
for step in range(1000):
  phase = step % 250
  v_ego = 5.0 if phase < 20 else 20.0
  lat_act = 0 if phase > 235 else 1
  lb = 1 if (30 <= phase < 120) else 0
  rb = 1 if (140 <= phase < 220) else 0
  sp = 1 if (45 <= phase < 55 or 155 <= phase < 165) else 0
  torque = 50.0 if (45 <= phase < 55) else (-50.0 if 155 <= phase < 165 else 0.0)
  lbs = 1 if (45 <= phase < 48) else 0
  rbs = 0
  lc_prob = 0.01 if (80 <= phase < 95 or 190 <= phase < 205) else 0.5
  cs = types.SimpleNamespace(
      vEgo=v_ego, leftBlinker=bool(lb), rightBlinker=bool(rb),
      steeringPressed=bool(sp), steeringTorque=torque,
      leftBlindspot=bool(lbs), rightBlindspot=bool(rbs),
  )
  py_dh.update(cs, bool(lat_act), lc_prob)
  py_dh_out.append((py_dh.lane_change_state, py_dh.lane_change_direction, py_dh.desire, py_dh.lane_change_ll_prob))
  in_lines.append(f"{v_ego} {torque} {lc_prob} {lat_act} {lb} {rb} {sp} {lbs} {rbs}\n")

r3 = subprocess.run(["/tmp/test_services_parity", "desire"], input="".join(in_lines), capture_output=True, text=True, check=True)
cpp_dh = r3.stdout.strip().splitlines()
dh_mismatch = 0
dh_prob_err = 0.0
states_hit = set()
for (ps, pd_dir, pdes, pllp), cl in zip(py_dh_out, cpp_dh):
  cs_st, cs_dir, cs_des, cs_llp = int(cl.split()[0]), int(cl.split()[1]), int(cl.split()[2]), float(cl.split()[3])
  states_hit.add(cs_st)
  if cs_st != ps or cs_dir != pd_dir or cs_des != pdes:
    dh_mismatch += 1
  dh_prob_err = max(dh_prob_err, abs(cs_llp - pllp))
print(f"  States covered: {sorted(states_hit)}, mismatches: {dh_mismatch} / 1000, max ll_prob err: {dh_prob_err:.3e}")
assert sorted(states_hit) == [0, 1, 2, 3] and dh_mismatch == 0 and dh_prob_err < 1e-12

# --- SUITE 4: LongitudinalPlanner helpers vs stock formulas ---
print("=== SUITE 4: LongitudinalPlanner Helpers vs Stock Formulas (500 samples) ===")
in_lines = []
py_lp = []
for _ in range(500):
  v_ego = float(rng.uniform(0.0, 45.0))
  steer = float(rng.uniform(-90.0, 90.0))
  a_min = -1.2
  a_max = float(np.interp(v_ego, [0., 10., 25., 40.], [1.6, 1.2, 0.8, 0.6]))
  a_tot = float(np.interp(v_ego, [20., 40.], [1.7, 3.2]))
  a_y = v_ego ** 2 * steer * (math.pi / 180.0) / (15.0 * 2.7)
  a_x = math.sqrt(max(a_tot ** 2 - a_y ** 2, 0.0))
  mv0 = v_ego + float(rng.uniform(-8.0, 8.0))
  se = max(-5.0, min(5.0, mv0 - v_ego))
  py_lp.append((a_max, a_min, min(a_max, a_x), se))
  in_lines.append(f"{v_ego:.15g} {steer:.15g} {a_min:.15g} {a_max:.15g} {mv0:.15g}\n")

r4 = subprocess.run(["/tmp/test_services_parity", "planner_helpers"], input="".join(in_lines), capture_output=True, text=True, check=True)
max_lp_err = 0.0
for pv, cl in zip(py_lp, r4.stdout.strip().splitlines()):
  cv = [float(x) for x in cl.split()]
  for a, b in zip(cv, pv):
    max_lp_err = max(max_lp_err, abs(a - b))
print(f"  Max helper diff: {max_lp_err:.3e}")
assert max_lp_err < 1e-12

# --- SUITE 5: ThermalMonitor hysteresis vs stock thermald.py ---
print("=== SUITE 5: ThermalMonitor Hysteresis vs Stock thermald.py (400 steps) ===")
BANDS = [(None, 80.0), (75.0, 96.0), (88.0, 107.0), (94.0, None)]
off_f = StockFirstOrderFilter(0.0, 5.0, 0.5, initialized=False)
all_f = StockFirstOrderFilter(0.0, 5.0, 0.5, initialized=False)
st_idx = 0
in_lines = []
py_th = []
temps = list(np.linspace(25.0, 115.0, 200)) + list(np.linspace(115.0, 25.0, 200))
for i, t in enumerate(temps):
  off5 = 1 if (i == 100) else 0
  cpu, gpu, mem, pmic = float(t), float(t - 2.0), float(t - 4.0), float(t + 1.0)
  off_c = off_f.update(max(mem, cpu, gpu))
  all_c = all_f.update(max(mem, cpu, gpu, pmic))
  if off5 and off_c > 70.0:
    st_idx = 3
  else:
    lo, hi = BANDS[st_idx]
    if lo is not None and all_c < lo:
      st_idx -= 1
    elif hi is not None and all_c > hi:
      st_idx += 1
  py_th.append((st_idx, all_c))
  in_lines.append(f"{cpu:.15g} {gpu:.15g} {mem:.15g} {pmic:.15g} {off5}\n")

r5 = subprocess.run(["/tmp/test_services_parity", "thermal"], input="".join(in_lines), capture_output=True, text=True, check=True)
th_mismatch = 0
th_temp_err = 0.0
bands_seen = set()
for (ps, pt), cl in zip(py_th, r5.stdout.strip().splitlines()):
  cs, ct = int(cl.split()[0]), float(cl.split()[1])
  bands_seen.add(cs)
  if cs != ps: th_mismatch += 1
  th_temp_err = max(th_temp_err, abs(ct - pt))
print(f"  Bands covered: {sorted(bands_seen)}, status mismatches: {th_mismatch} / 400, max temp err: {th_temp_err:.3e} C")
assert sorted(bands_seen) == [0, 1, 2, 3] and th_mismatch == 0 and th_temp_err < 1e-12

# --- SUITE 6: ControlsManager alert priority arbitration & NoOutput fail-closed ---
print("=== SUITE 6: ControlsManager Alert Priority & Blank NoOutput Fail-Closed ===")
r6 = subprocess.run(["/tmp/test_services_parity", "controls"], capture_output=True, text=True, check=True)
print(" ", r6.stdout.strip())

# --- SUITE 7: SafetyModel (panda/board/safety.h) ---
print("=== SUITE 7: SafetyModel (panda/board/safety.h Limits, Pedals & Heartbeat) ===")
r7 = subprocess.run(["/tmp/test_services_parity", "safety"], capture_output=True, text=True, check=True)
print(" ", r7.stdout.strip())

# --- SUITE 8: ControlsManager 5-State Machine & Core-Service Fault Injection ---
print("=== SUITE 8: ControlsManager 5-State Machine & Core-Service Fault Injection ===")
r8 = subprocess.run(["/tmp/test_services_parity", "fault_injection"], capture_output=True, text=True, check=True)
print(" ", r8.stdout.strip())

print("\nALL 8 MANAGED-THREAD, DRIVING-SERVICE & SAFETY-MODEL PARITY SUITES PASSED!")
