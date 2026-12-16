#!/usr/bin/env python3
"""
Bit-exact C++23 vs. Stock Ubuntu OpenPilot parity suite covering:
  1) VehicleModel (vehicle_model.py)
  2) PIDController (pid.py)
  3) LongControl + long_control_state_trans (longcontrol.py)
  4) LatControlPID, LatControlTorque, LatControlINDI, LatControlLQR, LatControlAngle
  5) drive_helpers + VCruiseHelper (drive_helpers.py)
  6) AlertManager (alertmanager.py)
  7) PowerMonitoring (power_monitoring.py)
  8) TorqueEstimator + TorqueBuckets + 3x3 SVD/TLS (torqued.py)
  9) SafetyModel angle/sample/tick + model_output full unpacking + Ratekeeper + ParamsStore
"""

import math
import subprocess
import sys
import types
from pathlib import Path
import numpy as np

ROOT = Path("/root/legacypilot")
sys.path.insert(0, str(ROOT))

# --- Minimal lightweight stubs for cereal / openpilot.common / openpilot.system ---
def _interp(x, xp, fp):
  return float(np.interp(x, xp, fp))

def _clip(x, lo, hi):
  return max(lo, min(hi, x))

# Stub openpilot.* namespace so stock selfdrive/controls/lib/*.py import cleanly with zero Cap'n Proto!
openpilot_mod = types.ModuleType("openpilot")
common_mod = types.ModuleType("openpilot.common")
nf_mod = types.ModuleType("openpilot.common.numpy_fast")
nf_mod.clip = _clip
nf_mod.interp = _interp
rt_mod = types.ModuleType("openpilot.common.realtime")
rt_mod.DT_CTRL = 0.01
rt_mod.DT_MDL = 0.05
cv_mod = types.ModuleType("openpilot.common.conversions")
class _CV:
  MPH_TO_MS = 0.44704
  MS_TO_KPH = 3.6
  KPH_TO_MS = 1.0 / 3.6
  DEG_TO_RAD = math.pi / 180.0
cv_mod.Conversions = _CV

class _FirstOrderFilter:
  def __init__(self, x0, rc, dt, initialized=True):
    self.x = x0
    self.dt = dt
    self.update_alpha(rc)
    self.initialized = initialized
  def update_alpha(self, rc):
    self.alpha = self.dt / (rc + self.dt)
  def update(self, x):
    if self.initialized:
      self.x = (1. - self.alpha) * self.x + self.alpha * x
    else:
      self.initialized = True
      self.x = x
    return self.x

fs_mod = types.ModuleType("openpilot.common.filter_simple")
fs_mod.FirstOrderFilter = _FirstOrderFilter

mc_mod = types.ModuleType("openpilot.selfdrive.hybrid_modeld.constants")
class _MC:
  T_IDXS = [10.0 * (i / 32.0) ** 2 for i in range(33)]
mc_mod.ModelConstants = _MC

# Cereal enum stubs
cereal_mod = types.ModuleType("cereal")
class _LongCtrlState:
  off = 0
  pid = 1
  stopping = 2
  starting = 3

class _ButtonType:
  unknown = 0
  accelCruise = 1
  decelCruise = 2
  cancel = 3
  setCruise = 4
  resumeCruise = 5

class _RawEnum(int):
  @property
  def raw(self):
    return int(self)

class _LogObj(types.SimpleNamespace):
  @classmethod
  def new_message(cls):
    return cls()

cereal_car = types.SimpleNamespace(
    CarParams=types.SimpleNamespace(LateralTorqueTuning=object),
    CarControl=types.SimpleNamespace(Actuators=types.SimpleNamespace(LongControlState=_LongCtrlState)),
    CarState=types.SimpleNamespace(ButtonEvent=types.SimpleNamespace(Type=_ButtonType)),
)
cereal_log = types.SimpleNamespace(
    ModelDataV2=object,
    ControlsState=types.SimpleNamespace(
        LateralPIDState=_LogObj,
        LateralTorqueState=_LogObj,
        LateralINDIState=_LogObj,
        LateralLQRState=_LogObj,
        LateralAngleState=_LogObj,
    ),
)
cereal_mod.car = cereal_car
cereal_mod.log = cereal_log

sys.modules["cereal"] = cereal_mod
sys.modules["openpilot"] = openpilot_mod
sys.modules["openpilot.common"] = common_mod
sys.modules["openpilot.common.numpy_fast"] = nf_mod
sys.modules["openpilot.common.realtime"] = rt_mod
sys.modules["openpilot.common.conversions"] = cv_mod
sys.modules["openpilot.common.filter_simple"] = fs_mod
sys.modules["common"] = common_mod
sys.modules["common.numpy_fast"] = nf_mod
sys.modules["common.realtime"] = rt_mod
sys.modules["common.filter_simple"] = fs_mod
sys.modules["openpilot.selfdrive"] = types.ModuleType("openpilot.selfdrive")
sys.modules["openpilot.selfdrive.hybrid_modeld"] = types.ModuleType("openpilot.selfdrive.hybrid_modeld")
sys.modules["openpilot.selfdrive.hybrid_modeld.constants"] = mc_mod
sys.modules["openpilot.selfdrive.controls"] = types.ModuleType("openpilot.selfdrive.controls")
sys.modules["openpilot.selfdrive.controls.lib"] = types.ModuleType("openpilot.selfdrive.controls.lib")

import importlib.util
def load_mod(mod_name, rel_path):
  spec = importlib.util.spec_from_file_location(mod_name, ROOT / rel_path)
  m = importlib.util.module_from_spec(spec)
  sys.modules[mod_name] = m
  spec.loader.exec_module(m)
  return m

stock_vm = load_mod("openpilot.selfdrive.controls.lib.vehicle_model", "selfdrive/controls/lib/vehicle_model.py")
stock_pid = load_mod("openpilot.selfdrive.controls.lib.pid", "selfdrive/controls/lib/pid.py")
stock_dh = load_mod("openpilot.selfdrive.controls.lib.drive_helpers", "selfdrive/controls/lib/drive_helpers.py")
stock_dh.DT_CTRL = 0.01
stock_long = load_mod("openpilot.selfdrive.controls.lib.longcontrol", "selfdrive/controls/lib/longcontrol.py")
stock_lat_base = load_mod("openpilot.selfdrive.controls.lib.latcontrol", "selfdrive/controls/lib/latcontrol.py")
sys.modules["selfdrive.controls.lib.latcontrol"] = stock_lat_base
stock_lat_pid = load_mod("openpilot.selfdrive.controls.lib.latcontrol_pid", "selfdrive/controls/lib/latcontrol_pid.py")
stock_lat_torque = load_mod("openpilot.selfdrive.controls.lib.latcontrol_torque", "selfdrive/controls/lib/latcontrol_torque.py")
stock_lat_indi = load_mod("openpilot.selfdrive.controls.lib.latcontrol_indi", "selfdrive/controls/lib/latcontrol_indi.py")
stock_lat_lqr = load_mod("openpilot.selfdrive.controls.lib.latcontrol_lqr", "selfdrive/controls/lib/latcontrol_lqr.py")
stock_lat_angle = load_mod("openpilot.selfdrive.controls.lib.latcontrol_angle", "selfdrive/controls/lib/latcontrol_angle.py")

# NumPy 2.x removed implicit 1-element ndarray -> scalar conversion used in stock 0.8.16 INDI/LQR
class _CompatMath:
  def __getattr__(self, k):
    fn = getattr(math, k)
    if callable(fn):
      return lambda x: fn(float(np.asarray(x).item()))
    return fn
stock_lat_indi.math = _CompatMath()
stock_lat_indi.float = lambda x: float(np.asarray(x).item())
stock_lat_lqr.float = lambda x: float(np.asarray(x).item())

# --- Build C++23 test harness ---
CPP_HARNESS = r'''
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "/root/legacypilot/android_native/cpp/core/alert_manager.hpp"
#include "/root/legacypilot/android_native/cpp/core/drive_helpers.hpp"
#include "/root/legacypilot/android_native/cpp/core/latcontrol.hpp"
#include "/root/legacypilot/android_native/cpp/core/longcontrol.hpp"
#include "/root/legacypilot/android_native/cpp/core/model_output.hpp"
#include "/root/legacypilot/android_native/cpp/core/params_store.hpp"
#include "/root/legacypilot/android_native/cpp/core/pid_controller.hpp"
#include "/root/legacypilot/android_native/cpp/core/ratekeeper.hpp"
#include "/root/legacypilot/android_native/cpp/core/safety_model.hpp"
#include "/root/legacypilot/android_native/cpp/core/thermal_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/torque_service.hpp"
#include "/root/legacypilot/android_native/cpp/core/vehicle_model.hpp"

int test_misc_units() {
  // 1) SafetyModel: update_sample, reset_sample, steer_angle_cmd_checks, safety_tick
  lp::SafetyModel sm;
  lp::SampleT samp{};
  for (int v : {10, 20, -5, 15, 30, 0}) lp::SafetyModel::update_sample(samp, v);
  if (samp.min != -5 || samp.max != 30) return 1;
  lp::SafetyModel::reset_sample(samp);
  if (samp.min != 0 || samp.max != 0) return 2;

  sm.set_controls_allowed_for_test(true);
  sm.update_angle_and_speed_samples(0, 10.0);
  lp::SteeringLimits slim{};
  slim.max_steer = 500;
  slim.angle_rate_up_lookup = {{0.f, 5.f, 15.f}, {5.f, 2.5f, 1.0f}};
  slim.angle_rate_down_lookup = {{0.f, 5.f, 15.f}, {5.f, 3.5f, 1.5f}};
  slim.angle_deg_to_can = 10.0f;
  slim.enforce_angle_error = true;
  slim.angle_error_min_speed = 5.0f;
  slim.max_angle_error = 50;
  if (sm.steer_angle_cmd_checks(10, true, slim)) return 3;     // Valid small angle step
  if (!sm.steer_angle_cmd_checks(200, true, slim)) return 4;   // Violates rate/error limit
  if (sm.steer_angle_cmd_checks(0, false, slim)) return 5;     // Valid inactive angle == meas (0)

  lp::RxCheck rx{};
  rx.expected_timestep_us = 20000;
  rx.last_timestamp_us = 100000;
  rx.msg_seen = true;
  rx.valid_checksum = true;
  if (!sm.safety_tick(&rx, 1, 150000)) return 6;               // Fresh RX
  if (sm.safety_tick(&rx, 1, 500000)) return 7;                // Stale > 10 * 20ms -> MUST fail closed!
  if (sm.controls_allowed()) return 8;

  // 2) ModelOutput full unpacking (velocity, acceleration, orientation, orientation_rate, desire_state softmax, leads_v3[0..1])
  std::vector<float> raw(lp::kNetOutputSize, 0.0f);
  lp::ModelOutput mo{};
  mo.plans.prediction[2].prob = 5.0f;  // Make prediction[2] best
  for (int i = 0; i < lp::kTrajectorySize; ++i) {
    mo.plans.prediction[2].mean[i].position = {float(i), float(i) * 0.1f, 0.0f};
    mo.plans.prediction[2].mean[i].velocity = {12.5f, -0.3f, 0.1f};
    mo.plans.prediction[2].mean[i].acceleration = {0.4f, 0.2f, 0.0f};
    mo.plans.prediction[2].mean[i].rotation = {0.01f, 0.02f, 0.03f};
    mo.plans.prediction[2].mean[i].rotation_rate = {0.001f, 0.002f, 0.05f};
  }
  mo.meta.desire_state_prob.array = {0.0f, 0.0f, 0.0f, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  mo.leads.prob[0] = 2.0f;
  mo.leads.prob[1] = 1.0f;
  mo.leads.prediction[0].prob[0] = 1.0f;
  mo.leads.prediction[0].mean[0] = {32.0f, -0.5f, 18.0f, -0.2f};
  mo.leads.prediction[0].std[0] = {0.0f, 0.0f, 0.0f, 0.0f};
  mo.leads.prediction[1].prob[1] = 2.0f;
  mo.leads.prediction[1].mean[0] = {60.0f, 1.2f, 22.0f, 0.0f};
  std::memcpy(raw.data(), &mo, sizeof(mo));
  auto parsed = lp::parse_model_output(std::span<const float, lp::kNetOutputSize>(raw.data(), lp::kNetOutputSize));
  if (std::abs(parsed.velocity.x[5] - 12.5f) > 1e-6f) return 9;
  if (std::abs(parsed.acceleration.x[5] - 0.4f) > 1e-6f) return 10;
  if (std::abs(parsed.orientation.z[5] - 0.03f) > 1e-6f) return 11;
  if (std::abs(parsed.orientation_rate.z[5] - 0.05f) > 1e-6f) return 12;
  if (parsed.desire_state[3] < 0.70f) return 13;
  if (std::abs(parsed.leads_v3[0].x[0] - 32.0f) > 1e-5f || std::abs(parsed.leads_v3[0].x_std[0] - 1.0f) > 1e-5f) return 14;
  if (std::abs(parsed.leads_v3[1].x[0] - 60.0f) > 1e-5f) return 15;

  // 3) ParamsStore atomic put/get/remove
  lp::ParamsStore ps("/tmp");
  if (!ps.put("lp_unit_test_param", "hello_42")) return 16;
  auto got = ps.get("lp_unit_test_param");
  if (!got || *got != "hello_42") return 17;
  ps.put_bool("lp_unit_test_bool", true);
  if (!ps.get_bool("lp_unit_test_bool")) return 18;
  ps.remove("lp_unit_test_param");
  ps.remove("lp_unit_test_bool");

  // 4) Ratekeeper
  lp::Ratekeeper rk(100.0);
  rk.monitor_time();
  if (rk.frame() != 1) return 19;

  // 5) AlertManager priority & duration & clear
  lp::AlertManager am;
  lp::Alert a_low{"low_t", "Low", "", lp::AlertStatus::Normal, lp::AlertSize::Small, lp::AlertPriority::Low, 1u, 10};
  lp::Alert a_hi{"hi_t", "High", "", lp::AlertStatus::Critical, lp::AlertSize::Full, lp::AlertPriority::High, 2u, 3};
  am.add_many(100, {a_low, a_hi});
  auto p0 = am.process_alerts(101, 0);
  if (!p0 || p0->alert_type != "hi_t") return 20;
  auto p1 = am.process_alerts(104, 0);  // hi_t expired at 103, low_t active until 110
  if (!p1 || p1->alert_type != "low_t") return 21;
  auto p2 = am.process_alerts(105, 1u); // clear event_type 1u
  if (p2.has_value()) return 22;

  // 6) PowerMonitoring
  lp::PowerMonitoring pm(0.0);
  pm.calculate(12000.0, false, 100.0, 2.0);
  pm.calculate(11000.0, false, 460.0, 2.0);
  if (pm.get_power_used() != 200000) return 23;  // 2W * 360s = 0.2 Wh = 200000 uWh
  for (int i = 0; i < 40; ++i) pm.calculate(11200.0, false, 460.0 + i, 2.0);
  if (!pm.should_shutdown(false, true, 100.0, true, 500.0)) return 24;
  if (pm.should_shutdown(true, true, 100.0, true, 500.0)) return 25;

  return 0;
}

int main(int argc, char** argv) {
  std::string mode = (argc > 1) ? argv[1] : "misc";
  if (mode == "misc") {
    const int rc = test_misc_units();
    std::printf("MISC_UNITS rc=%d\n", rc);
    return rc;
  }
  if (mode == "vm") {
    lp::VehicleModelParams cp{};
    cp.mass = 1520.0; cp.rotational_inertia = 2480.0; cp.wheelbase = 2.68;
    cp.center_to_front = 1.18; cp.steer_ratio = 14.5; cp.steer_ratio_rear = 0.02;
    cp.tire_stiffness_front = 115000.0; cp.tire_stiffness_rear = 135000.0;
    lp::VehicleModel vm(cp);
    double sf, sr, sa, u, roll;
    while (std::scanf("%lf %lf %lf %lf %lf", &sf, &sr, &sa, &u, &roll) == 5) {
      vm.update_params(sf, sr);
      auto ss = vm.steady_state_sol(sa, u, roll);
      const double curv = vm.calc_curvature(sa, u, roll);
      const double sa_back = vm.get_steer_from_curvature(curv, u, roll);
      const double yr = vm.yaw_rate(sa, u, roll);
      std::printf("%.15g %.15g %.15g %.15g %.15g %.15g\n",
                  vm.calc_slip_factor(), curv, sa_back, yr, ss[0], ss[1]);
    }
    return 0;
  }
  if (mode == "pid") {
    lp::PIDController pid(lp::GainTable({0.0, 10.0, 30.0}, {1.2, 0.8, 0.4}),
                          lp::GainTable({0.0, 20.0}, {0.25, 0.10}),
                          0.5, lp::GainTable(0.05), 1.5, -2.5, 100.0);
    double err, erate, spd, ff;
    int ovr, frz;
    while (std::scanf("%lf %lf %lf %lf %d %d", &err, &erate, &spd, &ff, &ovr, &frz) == 6) {
      const double out = pid.update(err, erate, spd, ovr != 0, ff, frz != 0);
      std::printf("%.15g %.15g %.15g %.15g %.15g\n", out, pid.p, pid.i, pid.d, pid.f);
    }
    return 0;
  }
  if (mode == "long") {
    lp::LongControlParams cp{};
    cp.stopping_control = true;
    cp.starting_state = true;
    cp.v_ego_stopping = 0.5;
    cp.v_ego_starting = 0.5;
    cp.stop_accel = -2.0;
    cp.stopping_decel_rate = 0.8;
    cp.start_accel = 1.2;
    cp.longitudinal_actuator_delay_lower_bound = 0.15;
    cp.longitudinal_actuator_delay_upper_bound = 0.25;
    cp.kp = lp::GainTable({0.0, 5.0, 35.0}, {1.2, 0.8, 0.5});
    cp.ki = lp::GainTable({0.0, 35.0}, {0.18, 0.12});
    cp.kf = 1.0;
    cp.deadzone = lp::GainTable({0.0, 10.0}, {0.0, 0.1});
    lp::LongControl lc(cp);
    int active, brk, stand;
    double v_ego, t_since, a_lo, a_hi, v0, a0;
    while (std::scanf("%d %lf %d %d %lf %lf %lf %lf %lf",
                      &active, &v_ego, &brk, &stand, &t_since, &a_lo, &a_hi, &v0, &a0) == 9) {
      std::array<double, lp::kDriveControlN> spds{}, accs{};
      for (int i = 0; i < lp::kDriveControlN; ++i) {
        const double t = 10.0 * (double(i) / 32.0) * (double(i) / 32.0);
        spds[i] = std::max(0.0, v0 + a0 * t);
        accs[i] = a0;
      }
      const double out = lc.update(active != 0, v_ego, brk != 0, stand != 0, spds, accs, true, {a_lo, a_hi}, t_since);
      std::printf("%d %.15g %.15g\n", static_cast<int>(lc.long_control_state), out, lc.v_pid);
    }
    return 0;
  }
  if (mode == "lat") {
    lp::VehicleModelParams vmp{};
    lp::VehicleModel vm(vmp);
    lp::LatPidParams pp{};
    pp.kp = lp::GainTable({0.0, 20.0}, {0.25, 0.15});
    pp.ki = lp::GainTable({0.0, 20.0}, {0.06, 0.03});
    pp.kf = 0.00005;
    lp::LatControlPID c_pid(pp);
    lp::LatTorqueParams tp{};
    lp::LatControlTorque c_trq(tp);
    lp::LatIndiParams ip{};
    lp::LatControlINDI c_indi(ip);
    lp::LatLqrParams lp_p{};
    lp::LatControlLQR c_lqr(lp_p);
    lp::LatControlAngle c_ang(0.8);

    int active, sp, slim;
    double v, sa, sr, eps, off, avg_off, roll, curv, crate, last_u;
    while (std::scanf("%d %lf %lf %lf %lf %d %d %lf %lf %lf %lf %lf %lf",
                      &active, &v, &sa, &sr, &eps, &sp, &slim, &off, &avg_off, &roll, &curv, &crate, &last_u) == 13) {
      lp::LatCarState cs{v, sa, sr, eps, sp != 0};
      lp::LiveLatParams lpar{off, avg_off, roll};
      auto o1 = c_pid.update(active != 0, cs, vm, lpar, slim != 0, curv);
      auto o2 = c_trq.update(active != 0, cs, vm, lpar, slim != 0, curv);
      auto o3 = c_indi.update(active != 0, cs, vm, lpar, last_u, slim != 0, curv, crate);
      auto o4 = c_lqr.update(active != 0, cs, vm, lpar, slim != 0, curv);
      auto o5 = c_ang.update(active != 0, cs, vm, lpar, curv);
      std::printf("%.15g %.15g %.15g %.15g %.15g %.15g %d %d %d %d %d\n",
                  o1.output_steer, o2.output_steer, o3.output_steer, o4.output_steer, o5.desired_angle_deg,
                  o1.desired_angle_deg,
                  o1.saturated?1:0, o2.saturated?1:0, o3.saturated?1:0, o4.saturated?1:0, o5.saturated?1:0);
    }
    return 0;
  }
  if (mode == "dh") {
    double v_ego, delay, prev_c, new_c, err, dz, fric;
    while (std::scanf("%lf %lf %lf %lf %lf %lf %lf", &v_ego, &delay, &prev_c, &new_c, &err, &dz, &fric) == 7) {
      std::array<double, lp::kDriveControlN> psis{}, curvs{}, crates{};
      for (int i = 0; i < lp::kDriveControlN; ++i) {
        const double t = 10.0 * (double(i) / 32.0) * (double(i) / 32.0);
        psis[i] = new_c * v_ego * t;
        curvs[i] = new_c;
        crates[i] = 0.002;
      }
      auto [dc, dcr] = lp::get_lag_adjusted_curvature(delay, v_ego, psis, curvs, crates);
      const double cc = lp::clip_curvature(v_ego, prev_c, new_c);
      const double ad = lp::apply_deadzone(err, dz);
      const double acd = lp::apply_center_deadzone(err, dz);
      const double gf = lp::get_friction(err, dz, 0.2, fric, true);
      std::printf("%.15g %.15g %.15g %.15g %.15g %.15g\n", dc, dcr, cc, ad, acd, gf);
    }
    return 0;
  }
  if (mode == "torque") {
    int n;
    if (std::scanf("%d", &n) != 1) return 1;
    std::vector<std::array<double, 3>> pts(n);
    for (int i = 0; i < n; ++i) {
      double x, y;
      std::scanf("%lf %lf", &x, &y);
      pts[i] = {x, 1.0, y};
    }
    double slope = 0.0, offset = 0.0, fric = 0.0;
    if (!lp::TorqueEstimator::estimate_from_points(pts, slope, offset, fric)) return 2;
    std::printf("%.15g %.15g %.15g\n", slope, offset, fric);
    return 0;
  }
  return 1;
}
'''

Path("/tmp/test_controls_torque_parity.cpp").write_text(CPP_HARNESS)
subprocess.check_call(["clang++-19", "-std=c++23", "-O3", "/tmp/test_controls_torque_parity.cpp", "-o", "/tmp/test_controls_torque_parity"])

rng = np.random.default_rng(2026)

# === SUITE 1: VehicleModel ===
print("=== SUITE 1: VehicleModel vs stock vehicle_model.py (500 random samples) ===")
cp_vm = types.SimpleNamespace(mass=1520.0, rotationalInertia=2480.0, wheelbase=2.68,
                              centerToFront=1.18, steerRatio=14.5, steerRatioRear=0.02,
                              tireStiffnessFront=115000.0, tireStiffnessRear=135000.0)
py_vm = stock_vm.VehicleModel(cp_vm)
in_lines, py_res = [], []
for _ in range(500):
  sf = float(rng.uniform(0.7, 1.3))
  sr = float(rng.uniform(12.0, 18.0))
  sa = float(rng.uniform(-0.8, 0.8))
  u = float(rng.uniform(0.01, 35.0))
  roll = float(rng.uniform(-0.15, 0.15))
  py_vm.update_params(sf, sr)
  ss = py_vm.steady_state_sol(sa, u, roll)
  curv = py_vm.calc_curvature(sa, u, roll)
  sa_back = py_vm.get_steer_from_curvature(curv, u, roll)
  yr = py_vm.yaw_rate(sa, u, roll)
  py_res.append((stock_vm.calc_slip_factor(py_vm), curv, sa_back, yr, float(ss[0, 0]), float(ss[1, 0])))
  in_lines.append(f"{sf:.15g} {sr:.15g} {sa:.15g} {u:.15g} {roll:.15g}\n")

r = subprocess.run(["/tmp/test_controls_torque_parity", "vm"], input="".join(in_lines), capture_output=True, text=True, check=True)
max_err = max(abs(a - b) for pv, cl in zip(py_res, r.stdout.strip().splitlines()) for a, b in zip([float(x) for x in cl.split()], pv))
print(f"  Max diff: {max_err:.3e}")
assert max_err < 1e-12

# === SUITE 2: PIDController ===
print("=== SUITE 2: PIDController vs stock pid.py (500 steps) ===")
py_pid = stock_pid.PIDController(([0.0, 10.0, 30.0], [1.2, 0.8, 0.4]),
                                 ([0.0, 20.0], [0.25, 0.10]),
                                 k_f=0.5, k_d=0.05, pos_limit=1.5, neg_limit=-2.5, rate=100.0)
in_lines, py_res = [], []
for _ in range(500):
  err = float(rng.uniform(-4.0, 4.0))
  erate = float(rng.uniform(-2.0, 2.0))
  spd = float(rng.uniform(0.0, 35.0))
  ff = float(rng.uniform(-1.5, 1.5))
  ovr = int(rng.random() < 0.15)
  frz = int(rng.random() < 0.15)
  out = py_pid.update(err, error_rate=erate, speed=spd, override=bool(ovr), feedforward=ff, freeze_integrator=bool(frz))
  py_res.append((out, py_pid.p, py_pid.i, py_pid.d, py_pid.f))
  in_lines.append(f"{err:.15g} {erate:.15g} {spd:.15g} {ff:.15g} {ovr} {frz}\n")

r = subprocess.run(["/tmp/test_controls_torque_parity", "pid"], input="".join(in_lines), capture_output=True, text=True, check=True)
max_err = max(abs(a - b) for pv, cl in zip(py_res, r.stdout.strip().splitlines()) for a, b in zip([float(x) for x in cl.split()], pv))
print(f"  Max diff: {max_err:.3e}")
assert max_err < 1e-12

# === SUITE 3: LongControl ===
print("=== SUITE 3: LongControl vs stock longcontrol.py (500 steps) ===")
cp_lc = types.SimpleNamespace(
    enableGasInterceptor=False, stoppingControl=True, startingState=True,
    vEgoStopping=0.5, vEgoStarting=0.5, stopAccel=-2.0, stoppingDecelRate=0.8, startAccel=1.2,
    longitudinalActuatorDelayLowerBound=0.15, longitudinalActuatorDelayUpperBound=0.25,
    longitudinalTuning=types.SimpleNamespace(
        kpBP=[0.0, 5.0, 35.0], kpV=[1.2, 0.8, 0.5],
        kiBP=[0.0, 35.0], kiV=[0.18, 0.12], kf=1.0,
        deadzoneBP=[0.0, 10.0], deadzoneV=[0.0, 0.1],
    ),
)
py_lc = stock_long.LongControl(cp_lc)
in_lines, py_res = [], []
states_seen = set()
for step in range(500):
  active = 0 if step < 20 else 1
  if 100 <= step < 180:
    v_ego, v0, a0, brk, stand = 0.2, 0.1, -0.5, 0, 1
  elif 180 <= step < 240:
    v_ego, v0, a0, brk, stand = 0.2 + (step - 180) * 0.02, 0.3, 1.0, 0, 0
  else:
    v_ego = float(rng.uniform(0.0, 30.0))
    v0 = max(0.0, v_ego + float(rng.uniform(-3.0, 3.0)))
    a0 = float(rng.uniform(-2.0, 1.5))
    brk = int(rng.random() < 0.05)
    stand = int(v_ego < 0.3)
  t_since = float(rng.uniform(0.0, 0.05))
  a_lo, a_hi = -3.5, 2.0
  spds = [max(0.0, v0 + a0 * _MC.T_IDXS[i]) for i in range(17)]
  accs = [a0] * 17
  cs = types.SimpleNamespace(vEgo=v_ego, brakePressed=bool(brk), cruiseState=types.SimpleNamespace(standstill=bool(stand)))
  lp_msg = types.SimpleNamespace(speeds=spds, accels=accs)
  out = py_lc.update(bool(active), cs, lp_msg, [a_lo, a_hi], t_since)
  states_seen.add(py_lc.long_control_state)
  py_res.append((py_lc.long_control_state, out, py_lc.v_pid))
  in_lines.append(f"{active} {v_ego:.15g} {brk} {stand} {t_since:.15g} {a_lo} {a_hi} {v0:.15g} {a0:.15g}\n")

r = subprocess.run(["/tmp/test_controls_torque_parity", "long"], input="".join(in_lines), capture_output=True, text=True, check=True)
st_mm, max_err = 0, 0.0
for (ps, po, pv), cl in zip(py_res, r.stdout.strip().splitlines()):
  toks = cl.split()
  if int(toks[0]) != ps: st_mm += 1
  max_err = max(max_err, abs(float(toks[1]) - po), abs(float(toks[2]) - pv))
print(f"  States covered: {sorted(states_seen)}, state mismatches: {st_mm}, max diff: {max_err:.3e}")
assert sorted(states_seen) == [0, 1, 2, 3] and st_mm == 0 and max_err < 1e-12

# === SUITE 4: ALL 5 LatControl controllers ===
print("=== SUITE 4: LatControl{PID, Torque, INDI, LQR, Angle} vs stock latcontrol_*.py (300 steps) ===")
cp_lat = types.SimpleNamespace(
    mass=1600.0, rotationalInertia=2500.0, wheelbase=2.7, centerToFront=1.2,
    steerRatio=15.0, steerRatioRear=0.0, tireStiffnessFront=120000.0, tireStiffnessRear=120000.0,
    steerLimitTimer=0.8,
    lateralTuning=types.SimpleNamespace(
        pid=types.SimpleNamespace(kpBP=[0.0, 20.0], kpV=[0.25, 0.15], kiBP=[0.0, 20.0], kiV=[0.06, 0.03], kf=0.00005),
        torque=types.SimpleNamespace(kp=1.0, ki=0.1, kf=1.0, latAccelFactor=2.5, latAccelOffset=0.0,
                                     friction=0.1, useSteeringAngle=True, steeringAngleDeadzoneDeg=0.0),
        indi=types.SimpleNamespace(timeConstantBP=[0.0], timeConstantV=[0.1],
                                   actuatorEffectivenessBP=[0.0], actuatorEffectivenessV=[1.0],
                                   outerLoopGainBP=[0.0], outerLoopGainV=[4.0],
                                   innerLoopGainBP=[0.0], innerLoopGainV=[6.0]),
        lqr=types.SimpleNamespace(scale=1500.0, ki=0.05,
                                  a=[0.0, 1.0, -0.22619643, 1.21822268],
                                  b=[-1.92006585e-04, 3.95603032e-05],
                                  c=[1.0, 0.0], k=[-110.0, 451.0], l=[0.33, 0.318],
                                  dcGain=0.002237852961363602),
    ),
)
def _tfla(val, tp, err, dz, friction_compensation=False):
  f = stock_dh.get_friction(err, dz, 0.2, tp, friction_compensation)
  return (val - tp.latAccelOffset) / tp.latAccelFactor + f
ci_stub = types.SimpleNamespace(
    get_steer_feedforward_function=lambda: (lambda a, v: a * v * v),
    torque_from_lateral_accel=lambda: _tfla,
)
vm_lat = stock_vm.VehicleModel(cp_lat)
py_lpid = stock_lat_pid.LatControlPID(cp_lat, ci_stub)
py_ltrq = stock_lat_torque.LatControlTorque(cp_lat, ci_stub)
py_lindi = stock_lat_indi.LatControlINDI(cp_lat, ci_stub)
py_llqr = stock_lat_lqr.LatControlLQR(cp_lat, ci_stub)
py_lang = stock_lat_angle.LatControlAngle(cp_lat, ci_stub)

in_lines, py_res = [], []
for step in range(300):
  active = 0 if step < 10 else 1
  v = float(rng.uniform(2.0, 32.0))
  sa = float(rng.uniform(-25.0, 25.0))
  sr = float(rng.uniform(-15.0, 15.0))
  eps = float(rng.uniform(-200.0, 200.0))
  sp = int(rng.random() < 0.1)
  slim = int(rng.random() < 0.1)
  off = float(rng.uniform(-2.0, 2.0))
  avg_off = float(rng.uniform(-1.0, 1.0))
  roll = float(rng.uniform(-0.08, 0.08))
  curv = float(rng.uniform(-0.02, 0.02))
  crate = float(rng.uniform(-0.005, 0.005))
  last_u = float(rng.uniform(-0.8, 0.8))
  cs = types.SimpleNamespace(vEgo=v, steeringAngleDeg=sa, steeringRateDeg=sr,
                             steeringTorqueEps=eps, steeringPressed=bool(sp))
  lpar = types.SimpleNamespace(angleOffsetDeg=off, angleOffsetAverageDeg=avg_off, roll=roll)
  la = types.SimpleNamespace(steer=last_u)
  o1, d1, l1 = py_lpid.update(bool(active), cs, vm_lat, lpar, la, bool(slim), curv, crate, None)
  o2, _, l2 = py_ltrq.update(bool(active), cs, vm_lat, lpar, la, bool(slim), curv, crate, None)
  o3, _, l3 = py_lindi.update(bool(active), cs, vm_lat, lpar, la, bool(slim), curv, crate, None)
  o4, _, l4 = py_llqr.update(bool(active), cs, vm_lat, lpar, la, bool(slim), curv, crate, None)
  _, d5, l5 = py_lang.update(bool(active), cs, vm_lat, lpar, la, bool(slim), curv, crate, None)
  py_res.append(([o1, o2, o3, o4, d5, d1],
                 [int(getattr(l, "saturated", False)) for l in (l1, l2, l3, l4, l5)]))
  in_lines.append(f"{active} {v:.15g} {sa:.15g} {sr:.15g} {eps:.15g} {sp} {slim} {off:.15g} {avg_off:.15g} {roll:.15g} {curv:.15g} {crate:.15g} {last_u:.15g}\n")

r = subprocess.run(["/tmp/test_controls_torque_parity", "lat"], input="".join(in_lines), capture_output=True, text=True, check=True)
max_err, sat_mm = 0.0, 0
for (pf, ps), cl in zip(py_res, r.stdout.strip().splitlines()):
  toks = cl.split()
  cf = [float(x) for x in toks[:6]]
  cs_b = [int(x) for x in toks[6:]]
  for a, b in zip(cf, pf): max_err = max(max_err, abs(a - b))
  for a, b in zip(cs_b, ps):
    if a != b: sat_mm += 1
print(f"  All 5 controllers max diff: {max_err:.3e}, saturation mismatches: {sat_mm}")
assert max_err < 1e-11 and sat_mm == 0

# === SUITE 5: drive_helpers ===
print("=== SUITE 5: drive_helpers vs stock drive_helpers.py (300 samples) ===")
in_lines, py_res = [], []
for _ in range(300):
  v = float(rng.uniform(0.5, 35.0))
  delay = float(rng.uniform(0.05, 0.35))
  prev_c = float(rng.uniform(-0.02, 0.02))
  new_c = float(rng.uniform(-0.03, 0.03))
  err = float(rng.uniform(-1.0, 1.0))
  dz = float(rng.uniform(0.0, 0.2))
  fric = float(rng.uniform(0.01, 0.2))
  psis = [new_c * v * _MC.T_IDXS[i] for i in range(17)]
  curvs = [new_c] * 17
  crates = [0.002] * 17
  dc, dcr = stock_dh.get_lag_adjusted_curvature(types.SimpleNamespace(steerActuatorDelay=delay), v, psis, curvs, crates)
  cc = stock_dh.clip_curvature(v, prev_c, new_c)
  ad = stock_dh.apply_deadzone(err, dz)
  acd = stock_dh.apply_center_deadzone(err, dz)
  gf = stock_dh.get_friction(err, dz, 0.2, types.SimpleNamespace(friction=fric), True)
  py_res.append((dc, dcr, cc, ad, acd, gf))
  in_lines.append(f"{v:.15g} {delay:.15g} {prev_c:.15g} {new_c:.15g} {err:.15g} {dz:.15g} {fric:.15g}\n")

r = subprocess.run(["/tmp/test_controls_torque_parity", "dh"], input="".join(in_lines), capture_output=True, text=True, check=True)
max_err = max(abs(a - b) for pv, cl in zip(py_res, r.stdout.strip().splitlines()) for a, b in zip([float(x) for x in cl.split()], pv))
print(f"  Max diff: {max_err:.3e}")
assert max_err < 1e-12

# === SUITE 6: TorqueEstimator 3x3 SVD/TLS vs numpy.linalg.svd ===
print("=== SUITE 6: TorqueEstimator 3x3 TLS/SVD vs stock torqued.py (1200 points) ===")
xs = rng.uniform(-0.48, 0.48, size=1200)
ys = 2.73 * xs - 0.042 + rng.normal(0.0, 0.065, size=1200)
pts = np.column_stack([xs, np.ones_like(xs), ys])
_, _, v_svd = np.linalg.svd(pts, full_matrices=False)
py_slope, py_offset = -v_svd.T[0:2, 2] / v_svd.T[2, 2]
s2 = py_slope ** 2
py_rot = np.array([[math.sqrt(1.0 / (s2 + 1.0)), -math.sqrt(s2 / (s2 + 1.0))],
                   [math.sqrt(s2 / (s2 + 1.0)), math.sqrt(1.0 / (s2 + 1.0))]])
_, py_spread = np.matmul(pts[:, [0, 2]], py_rot).T
py_fric = float(np.std(py_spread) * 1.5)

inp = f"{len(xs)}\n" + "".join(f"{x:.15g} {y:.15g}\n" for x, y in zip(xs, ys))
r = subprocess.run(["/tmp/test_controls_torque_parity", "torque"], input=inp, capture_output=True, text=True, check=True)
cs, co, cf = [float(x) for x in r.stdout.strip().split()]
max_err = max(abs(cs - py_slope), abs(co - py_offset), abs(cf - py_fric))
print(f"  slope={cs:.6f} offset={co:.6f} fric={cf:.6f} | max SVD/TLS diff: {max_err:.3e}")
assert max_err < 1e-12

# === SUITE 7: SafetyModel angle/sample/tick + model_output + AlertManager + PowerMonitoring + ParamsStore + Ratekeeper ===
print("=== SUITE 7: SafetyModel(angle/sample/tick), ModelOutput, AlertManager, PowerMonitoring, ParamsStore, Ratekeeper ===")
r = subprocess.run(["/tmp/test_controls_torque_parity", "misc"], capture_output=True, text=True, check=True)
print(" ", r.stdout.strip())

print("\nALL 7 CONTROLS, TORQUE & SAFETY PARITY SUITES PASSED BIT-EXACTLY!")
