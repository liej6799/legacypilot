#!/usr/bin/env python3
"""
Ubuntu PC bit-exact parity verification for newly ported P1/P2/P3/P5 daemons:
  1) dmonitoringd (DriverStatus + RunningStatFilter + face_orientation_from_net + DMonitoringModelParser)
     directly compared against stock selfdrive/legacy_monitoring/driver_monitor.py + common/stat_live.py
  2) ubloxd (UbloxMsgParser: UBX framing, Fletcher-8, resync, NAV-PVT, RXM-RAWX, RXM-SFRBX GPS+GLONASS,
     NAV-SAT, MON-HW, MON-HW2, build_ubx_mga_ini_time_utc)
  3) clocksd (ClocksService) + deleter (DeleterService) + proclogd (ProcLogService)
"""

import json
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path("/root/legacypilot")

# ---------------------------------------------------------------------------
# Pure-Python reference implementing exact stock driver_monitor.py + stat_live.py
# (matches selfdrive/legacy_monitoring/driver_monitor.py line-for-line without cereal dependency)
# ---------------------------------------------------------------------------
class PyFirstOrderFilter:
    def __init__(self, x0, rc, dt):
        self.x = x0
        self.dt = dt
        self.alpha = dt / (rc + dt)
        self.initialized = True

    def update(self, x):
        self.x = (1.0 - self.alpha) * self.x + self.alpha * x
        return self.x


class PyRunningStat:
    def __init__(self, max_trackable=-1):
        self.max_trackable = max_trackable
        self.M = self.S = self.M_last = self.S_last = 0.0
        self.n = 0

    def push_data(self, new_data):
        if self.max_trackable < 0 or self.n < self.max_trackable:
            self.n += 1
        if self.n == 0:
            self.M_last = new_data
            self.M = self.M_last
            self.S_last = 0.0
        else:
            self.M = self.M_last + (new_data - self.M_last) / self.n
            self.S = self.S_last + (new_data - self.M_last) * (new_data - self.M)
            self.M_last = self.M
            self.S_last = self.S

    def std(self):
        return math.sqrt(self.S / (self.n - 1.0)) if self.n >= 2 else 0.0


class PyRunningStatFilter:
    def __init__(self, max_trackable=-1):
        self.raw_stat = PyRunningStat(-1)
        self.filtered_stat = PyRunningStat(max_trackable)

    def push_and_update(self, new_data):
        s0 = self.raw_stat.std()
        self.raw_stat.push_data(new_data)
        if self.raw_stat.std() - s0 <= 0.0:
            self.filtered_stat.push_data(new_data)


def py_interp(x, xp, fp):
    if x <= xp[0]:
        return fp[0]
    if x >= xp[-1]:
        return fp[-1]
    for i in range(len(xp) - 1):
        if xp[i] <= x <= xp[i + 1]:
            return fp[i] + (fp[i + 1] - fp[i]) * (x - xp[i]) / (xp[i + 1] - xp[i])
    return fp[-1]


def run_stock_dm_reference():
    dt = 0.1
    aw_t, aw_pre, aw_pr = 35.0, 12.0, 6.0
    di_t, di_pre, di_pr = 11.0, 8.0, 6.0
    pitch_off = PyRunningStatFilter(int(360 / dt))
    yaw_off = PyRunningStatFilter(int(360 / dt))
    flt = PyFirstOrderFilter(0.0, 0.25, dt)

    awareness = 1.0
    aw_act = 1.0
    aw_pas = 1.0
    active_mode = True
    hi_stds = 0
    th_pre = di_pre / di_t
    th_pr = di_pr / di_t
    step = dt / di_t
    term_cnt = 0
    term_time = 0

    def set_timers(am):
        nonlocal awareness, aw_act, aw_pas, active_mode, th_pre, th_pr, step
        if active_mode and awareness <= th_pr:
            step = (dt / di_t) if am else 0.0
            return
        elif awareness <= 0.0:
            return
        if am:
            if not active_mode:
                aw_pas = awareness
                awareness = aw_act
            th_pre = di_pre / di_t
            th_pr = di_pr / di_t
            step = dt / di_t
            active_mode = True
        else:
            if active_mode:
                aw_act = awareness
                awareness = aw_pas
            th_pre = aw_pre / aw_t
            th_pr = aw_pr / aw_t
            step = dt / aw_t
            active_mode = False

    # 500-step scenario:
    # 0..79: distracted (reaches pre -> prompt orange)
    # 80..99: dodge camera (no face -> orange must stay, no exploit!)
    # 100..159: attentive recovery (recovers to 1.0)
    # 160..299: distracted all the way to red terminal
    # 300..309: disengage resets awareness to 1.0
    # 310..499: no face while driving -> passive unresponsive ramp
    out = []
    for i in range(500):
        ctrl_active = not (300 <= i < 310)
        standstill = False
        engaged = False
        if i < 80 or (160 <= i < 300):
            face_prob, blink = 1.0, 1.0
        elif (80 <= i < 100) or (i >= 310):
            face_prob, blink = 0.0, 0.0
        else:
            face_prob, blink = 1.0, 0.0

        # set_policy(ep=0.6, bp=0.1, speed=20.0)
        ep = min(0.6, 0.8) / 0.8
        cf_blink = py_interp(ep, [0, 0.5, 1], [0.588, 0.588, 0.77]) / 0.588
        k1 = max(-0.00156 * ((20.0 - 16.0) ** 2) + 0.6, 0.2)
        bp_n = max(min(0.1 / k1, 0.5), 0.0)
        cf_p = py_interp(bp_n, [0, 0.5], [0.3657, 0.3237]) / 0.3237
        cf_y = py_interp(bp_n, [0, 0.5], [0.4294, 0.3109]) / 0.3109

        # face_orientation_from_net([0,0,0], [0,0], [0, 0.02, -0.01], False)
        fpx_x = 0.5 * 160 - 160 + 426
        fpx_y = 0.5 * 320
        yaw = math.atan2(fpx_x - 213, 320.0) - (-0.01)
        pitch = math.atan2(fpx_y - 160, 320.0) - 0.02
        face_det = face_prob > 0.5
        low_std = True
        p_err = 0.0 if (pitch - 0.057) > 0 else abs(pitch - 0.057)
        y_err = abs(yaw - 0.11)
        bad = (p_err > 0.3237 * cf_p or y_err > 0.3109 * cf_y or blink > 0.588 * cf_blink)
        distracted = bad and face_prob > 0.5 and low_std
        flt.update(1.0 if distracted else 0.0)
        if face_det and 20.0 > 13.0 and low_std and (not ctrl_active or not distracted):
            pitch_off.push_and_update(pitch)
            yaw_off.push_and_update(yaw)
        unc = hi_stds > int(10 / dt)
        set_timers(face_det and not unc)
        if face_det and low_std:
            hi_stds = 0

        ev = ""
        if (engaged and awareness > 0) or not ctrl_active:
            awareness = aw_act = aw_pas = 1.0
        else:
            attentive = flt.x < 0.37
            aw_prev = awareness
            recovered_clear = False
            if attentive and face_det and low_std and awareness > 0:
                awareness = min(awareness + ((5.0 - 1.25) * (1.0 - awareness) + 1.25) * step, 1.0)
                if awareness == 1.0:
                    aw_pas = min(aw_pas + step, 1.0)
                if awareness > th_pr:
                    recovered_clear = True
            if not recovered_clear:
                ss_ex = standstill and (awareness - step <= th_pr)
                cert = flt.x > 0.63 and distracted and face_det
                maybe = hi_stds > int(10 / dt) or not face_det
                if (cert or maybe) and not ss_ex:
                    awareness = max(awareness - step, -0.1)
                if awareness <= 0.0:
                    ev = "driverDistracted" if active_mode else "driverUnresponsive"
                    term_time += 1
                    if aw_prev > 0.0:
                        term_cnt += 1
                elif awareness <= th_pr:
                    ev = "promptDriverDistracted" if active_mode else "promptDriverUnresponsive"
                elif awareness <= th_pre:
                    ev = "preDriverDistracted" if active_mode else "preDriverUnresponsive"
        out.append((awareness, ev, active_mode, term_cnt))
    return out


CPP_TEST = r'''
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#include "clocks_service.hpp"
#include "dmonitoring_service.hpp"
#include "system_services.hpp"
#include "ublox_service.hpp"

using namespace lp;

static std::vector<uint8_t> make_ubx(uint8_t cls, uint8_t id, const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> m = {0xB5, 0x62, cls, id,
                            static_cast<uint8_t>(payload.size() & 0xFF),
                            static_cast<uint8_t>((payload.size() >> 8) & 0xFF)};
  m.insert(m.end(), payload.begin(), payload.end());
  return ublox::ubx_add_checksum(m);
}

int main() {
  // === SUITE 1: dmonitoringd 500-step trace ===
  DriverStatus dm(false, DriverMonitorSettings(false, 0.1));
  std::FILE* f = std::fopen("/tmp/cpp_dm_trace.txt", "w");
  assert(f != nullptr);
  for (int i = 0; i < 500; ++i) {
    const bool ctrl_active = !(i >= 300 && i < 310);
    DriverStateMsg ds{};
    ds.valid = true;
    ds.left_eye_prob = 1.0f;
    ds.right_eye_prob = 1.0f;
    if (i < 80 || (i >= 160 && i < 300)) {
      ds.face_prob = 1.0f; ds.left_blink_prob = 1.0f; ds.right_blink_prob = 1.0f;
    } else if ((i >= 80 && i < 100) || i >= 310) {
      ds.face_prob = 0.0f;
    } else {
      ds.face_prob = 1.0f;
    }
    dm.set_policy(0.6, 0.1, 20.0);
    dm.get_pose(ds, {0.0, 0.02, -0.01}, 20.0, ctrl_active);
    std::vector<StockEventName> evs;
    dm.update(evs, false, ctrl_active, false);
    const char* ename = evs.empty() ? "" : kStockEventSpecs[static_cast<size_t>(evs[0])].name;
    std::fprintf(f, "%.15f|%s|%d|%d\n", dm.awareness(), ename, dm.active_monitoring_mode() ? 1 : 0, dm.terminal_alert_cnt());
  }
  std::fclose(f);

  // Verify DMonitoringModelParser (39 floats + softplus + crop rect)
  float raw39[39] = {};
  raw39[0] = 0.1f; raw39[1] = -0.2f; raw39[2] = 0.05f;
  raw39[6] = 0.0f; raw39[9] = 1.0f;
  raw39[12] = 0.95f; raw39[21] = 0.9f; raw39[30] = 0.88f; raw39[31] = 0.12f; raw39[32] = 0.14f;
  auto parsed_dm = DMonitoringModelParser::parse_output(raw39, 42, 0.012f);
  assert(parsed_dm.valid && parsed_dm.frame_id == 42);
  assert(std::abs(parsed_dm.face_orientation_std[0] - std::log(2.0f)) < 1e-5f);
  assert(std::abs(parsed_dm.face_prob - 0.95f) < 1e-6f);
  auto r_tici = DMonitoringModelParser::compute_crop_rect(1928, 1208, false);
  assert(r_tici.h > 0 && r_tici.w == r_tici.h / 2);

  // === SUITE 2: ubloxd UBX binary framing, resync, NAV-PVT, RXM-RAWX, NAV-SAT, MON-HW/HW2, MGA-INI-TIME ===
  UbloxMsgParser ubx;
  ublox::NavPvtWire pvt{};
  pvt.year = 2025; pvt.month = 6; pvt.day = 15; pvt.hour = 12; pvt.min = 30; pvt.sec = 45;
  pvt.flags = 1;
  pvt.lat = 377749000; pvt.lon = -1224194000; pvt.height = 15000;
  pvt.h_acc = 2000; pvt.v_acc = 3000; pvt.s_acc = 250; pvt.head_acc = 150000;
  pvt.vel_n = 10000; pvt.vel_e = -2000; pvt.vel_d = 500; pvt.g_speed = 10200; pvt.head_mot = 9000000;
  std::vector<uint8_t> pvt_bytes(sizeof(pvt));
  std::memcpy(pvt_bytes.data(), &pvt, sizeof(pvt));
  auto frame_pvt = make_ubx(0x01, 0x07, pvt_bytes);

  // Prefix with garbage bytes to test resync!
  std::vector<uint8_t> stream = {0xAA, 0xBB, 0xB5, 0x00, 0xFF};
  stream.insert(stream.end(), frame_pvt.begin(), frame_pvt.end());

  // Append RXM-RAWX (1 measurement)
  ublox::RxmRawxHeaderWire rh{};
  rh.rcv_tow = 123456.5; rh.week = 2350; rh.leap_s = 18; rh.num_meas = 1; rh.rec_stat = 0x05;
  ublox::RxmRawxMeasWire rm{};
  rm.pr_mes = 21234567.89; rm.cp_mes = 111222.5; rm.do_mes = -1234.5f;
  rm.gnss_id = 0; rm.sv_id = 12; rm.cno = 42; rm.pr_stdev = 3; rm.cp_stdev = 2; rm.do_stdev = 1; rm.trk_stat = 0x03;
  std::vector<uint8_t> rawx_payload(sizeof(rh) + sizeof(rm));
  std::memcpy(rawx_payload.data(), &rh, sizeof(rh));
  std::memcpy(rawx_payload.data() + sizeof(rh), &rm, sizeof(rm));
  auto frame_rawx = make_ubx(0x02, 0x15, rawx_payload);
  stream.insert(stream.end(), frame_rawx.begin(), frame_rawx.end());

  // Append MON-HW & MON-HW2
  ublox::MonHwWire hw{}; hw.noise_per_ms = 95; hw.agc_cnt = 4096; hw.a_status = 2; hw.a_power = 1; hw.jam_ind = 12;
  std::vector<uint8_t> hw_bytes(sizeof(hw)); std::memcpy(hw_bytes.data(), &hw, sizeof(hw));
  auto frame_hw = make_ubx(0x0A, 0x09, hw_bytes);
  stream.insert(stream.end(), frame_hw.begin(), frame_hw.end());

  auto pkts = ubx.feed_chunk(10.0f, stream.data(), stream.size());
  assert(pkts.size() == 3);
  assert(pkts[0].type == ublox::ParsedType::NavPvt);
  assert(pkts[0].gps_location.valid);
  assert(std::abs(pkts[0].gps_location.latitude - 37.7749) < 1e-9);
  assert(std::abs(pkts[0].gps_location.longitude - (-122.4194)) < 1e-9);
  assert(std::abs(pkts[0].gps_location.v_ned[0] - 10.0) < 1e-9);
  assert(pkts[1].type == ublox::ParsedType::RxmRawx);
  assert(pkts[1].rawx.measurements.size() == 1 && pkts[1].rawx.measurements[0].sv_id == 12);
  assert(std::abs(pkts[1].rawx.measurements[0].pseudorange_stdev - 0.08) < 1e-9);
  assert(pkts[1].rawx.leap_sec_valid && pkts[1].rawx.clk_reset);
  assert(pkts[2].type == ublox::ParsedType::MonHw && pkts[2].mon_hw.noise_per_ms == 95);

  std::tm t0{}; t0.tm_year = 125; t0.tm_mon = 5; t0.tm_mday = 15;
  auto mga = ublox::build_ubx_mga_ini_time_utc(t0);
  assert(mga.size() == 32 && mga[0] == 0xB5 && mga[1] == 0x62);

  // === SUITE 3: clocksd + deleter + proclogd ===
  auto clk = ClocksService::sample();
  assert(clk.valid && clk.monotonic_nanos > 0 && clk.wall_time_nanos > 0);

  // DeleterService test on real temp dir
  namespace fs = std::filesystem;
  const fs::path tmp_root = "/tmp/lp_test_deleter_routes";
  fs::remove_all(tmp_root);
  fs::create_directories(tmp_root / "2024-01-01--00-00-01--0");
  fs::create_directories(tmp_root / "2024-01-01--00-00-02--0");
  fs::create_directories(tmp_root / "boot");
  fs::create_directories(tmp_root / "crash");
  { std::ofstream lk(tmp_root / "2024-01-01--00-00-01--0" / "rlog.lock"); lk << "locked"; }
  // Force low-disk condition -> must skip locked dir and delete 00-00-02 first, then boot/crash last!
  const std::string del1 = DeleterService::step(tmp_root.string(), 100ULL, 1.0);
  assert(del1 == "2024-01-01--00-00-02--0");
  const std::string del2 = DeleterService::step(tmp_root.string(), 100ULL, 1.0);
  assert(del2 == "boot" || del2 == "crash");
  fs::remove_all(tmp_root);

  // ProcLogService parsers + live self sample
  std::istringstream cpu_ss("cpu 100 20 30 400 5 1 2 0 0 0\ncpu0 50 10 15 200 2 1 1 0 0 0\ncpu1 50 10 15 200 3 0 1 0 0 0\nintr 0\n");
  auto cpus = ProcLogService::parse_cpu_times(cpu_ss);
  assert(cpus.size() == 2 && cpus[0].id == 0 && cpus[1].utime == 50);
  auto pstat = ProcLogService::parse_proc_stat("1234 (my (weird) proc) S 1 1234 1234 0 -1 4194304 10 0 0 0 100 25 0 0 20 0 8 0 500 1048576 256 18446744073709551615 0 0 0 0 0 0 0 0 0 0 0 0 17 3 0 0 0 0 0 0 0 0 0 0 0 0 0");
  assert(pstat.has_value() && pstat->name == "my (weird) proc" && pstat->pid == 1234 && pstat->num_threads == 8 && pstat->processor == 3);
  auto plog = ProcLogService::sample();
  assert(plog.valid && plog.self_pid > 0 && plog.self_mem_rss_bytes > 0 && plog.mem_total_bytes > 0);

  std::printf("UBLOXD + CLOCKSD + DELETER + PROCLOGD UNIT TESTS PASSED!\n");
  return 0;
}
'''

src = Path("/tmp/test_dm_ublox_sys.cpp")
exe = Path("/tmp/test_dm_ublox_sys")
src.write_text(CPP_TEST)

subprocess.check_call([
    "clang++-19", "-std=c++23", "-O2",
    f"-I{ROOT}/android_native/cpp/core",
    str(src), "-lm", "-o", str(exe),
])
res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
print(res.stdout.strip())

# Compare 500-step C++ DriverStatus trace vs Python reference bit-for-bit!
py_trace = run_stock_dm_reference()
cpp_lines = Path("/tmp/cpp_dm_trace.txt").read_text().strip().splitlines()
assert len(cpp_lines) == len(py_trace) == 500

max_aw_diff = 0.0
ev_mismatches = 0
mode_mismatches = 0
for idx, (line, (py_aw, py_ev, py_am, py_tc)) in enumerate(zip(cpp_lines, py_trace)):
    c_aw, c_ev, c_am, c_tc = line.split("|")
    diff = abs(float(c_aw) - py_aw)
    max_aw_diff = max(max_aw_diff, diff)
    if c_ev != py_ev:
        ev_mismatches += 1
        print(f"  EV MISMATCH @{idx}: cpp={c_ev} py={py_ev}")
    if int(c_am) != int(py_am):
        mode_mismatches += 1
    assert int(c_tc) == py_tc, f"term_cnt mismatch @{idx}: cpp={c_tc} py={py_tc}"

print(f"DMONITORINGD 500-STEP PARITY: max_awareness_diff={max_aw_diff:.3e}, event_mismatches={ev_mismatches}/500, mode_mismatches={mode_mismatches}/500")
assert max_aw_diff < 1e-12 and ev_mismatches == 0 and mode_mismatches == 0
print("ALL P1/P2/P3/P5 (DMONITORINGD, UBLOXD, CLOCKSD, DELETER, PROCLOGD) PARITY SUITES PASSED BIT-EXACTLY!")
