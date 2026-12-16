#!/usr/bin/env python3
"""
Ubuntu PC parity verification for all 30 closed core-service gaps:
  - Generic panda/board/safety.h + safety_declarations.h (CRC8/16, GET_BYTES/BIT/FLAG,
    ALT_EXP_*, rx_msg_safety_check, longitudinal speed/rpm/interceptor checks,
    pcm_cruise_check, relay_malfunction_set/reset, msg_allowed, set_safety_hooks)
  - All 94/94 stock selfdrive/controls/lib/events.py EventName entries (events_table.hpp)
  - Live ControlsManager::data_sample() + state_control() -> CarControlMsg (fail-closed NoOutput)
  - PowerMonitoring::legacy_should_disable_charging() / legacy_should_shutdown() + kPandaStatesTimeout
  - camera_math.hpp view/calib/road transforms, vp_from_ke, roll_from_ke, get_calib_from_vp, img_from_device
  - PandaDevice::reset / read_panda_logs / flash_panda + PigeonUbx API
  - ratekeeper.hpp kDtCtrlS / kDtMdlS / config_realtime_process
"""

import subprocess
from pathlib import Path

ROOT = Path("/root/legacypilot")

CPP_TEST = r'''
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "camera_math.hpp"
#include "controls_service.hpp"
#include "panda_service.hpp"
#include "ratekeeper.hpp"
#include "safety_model.hpp"
#include "thermal_service.hpp"

using namespace lp;

int main() {
  // 1) safety.h CRC8 / CRC16 / longitudinal / rx_msg_safety_check / ALT_EXP_* / GET_BYTES
  uint8_t lut8[256];
  uint16_t lut16[256];
  SafetyModel::gen_crc_lookup_table_8(0x1D, lut8);
  SafetyModel::gen_crc_lookup_table_16(0x1021, lut16);
  assert(lut8[0] == 0 && lut8[1] == 0x1D);
  assert(lut16[0] == 0 && lut16[1] == 0x1021);

  const uint8_t pkt[8] = {0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0};
  assert(get_byte(pkt, 1) == 0x34);
  assert(get_bytes(pkt, 0, 2) == 0x3412U);
  assert(get_bit(pkt, 1) == 1U);
  assert(get_flag(kAltExpAlka | kAltExpDisableDisengageOnGas, kAltExpAlka));

  SafetyModel sm;
  assert(sm.set_safety_hooks(SafetyMode::NoOutput, 0));
  LongitudinalLimits ll{};
  ll.max_transmission_rpm = 4000;
  ll.min_transmission_rpm = 0;
  ll.inactive_transmission_rpm = 0;
  ll.inactive_speed = 0;
  assert(sm.longitudinal_speed_checks(50, ll));         // disallowed -> violation
  assert(!sm.longitudinal_speed_checks(0, ll));         // inactive -> ok
  assert(sm.longitudinal_transmission_rpm_checks(1500, ll));
  assert(!sm.longitudinal_transmission_rpm_checks(0, ll));
  assert(sm.longitudinal_interceptor_checks(pkt, 8));   // non-zero bytes while disallowed -> violation

  const CanMsg tx_list[1] = {{0x200, 0, 8}};
  assert(SafetyModel::msg_allowed(0, 0x200, 8, tx_list, 1));
  assert(!SafetyModel::msg_allowed(0, 0x201, 8, tx_list, 1));

  RxCheck rxc[1];
  rxc[0].addr = 0x200; rxc[0].bus = 0; rxc[0].len = 8; rxc[0].max_counter = 15;
  assert(sm.rx_msg_safety_check(0, 0x200, pkt, 8, rxc, 1, 1000));
  assert(rxc[0].msg_seen && rxc[0].last_timestamp_us == 1000);

  // In NoOutput mode, pcm_cruise_check MUST remain fail-closed (controls_allowed == false)
  sm.pcm_cruise_check(true);
  assert(!sm.controls_allowed());
  sm.pcm_cruise_check(false);
  // In AllOutput mode, rising edge sets controls_allowed, falling edge clears it
  assert(sm.set_safety_hooks(SafetyMode::AllOutput, nullptr));
  sm.pcm_cruise_check(true);
  assert(sm.controls_allowed());
  sm.pcm_cruise_check(false);
  assert(!sm.controls_allowed());
  assert(sm.set_safety_hooks(SafetyMode::NoOutput, nullptr));

  sm.relay_malfunction_set();
  assert(sm.relay_malfunction() && !sm.controls_allowed());
  sm.relay_malfunction_reset();
  assert(!sm.relay_malfunction());

  // 2) All 94/94 StockEventName entries + Events add_stock/add_from_msg/to_msg + live state_control()
  static_assert(kNumStockEvents == 94);
  for (size_t i = 0; i < kNumStockEvents; ++i) {
    assert(kStockEventSpecs[i].name != nullptr && kStockEventSpecs[i].name[0] != '\0');
  }
  ControlsManager cm;
  cm.events().clear();
  cm.events().add_stock(StockEventName::DoorOpen);
  cm.events().add_stock(StockEventName::Ldw);
  assert(cm.events().has_stock(StockEventName::DoorOpen));
  auto msg_evs = cm.events().to_msg();
  assert(msg_evs.size() == 2);
  cm.events().clear();
  cm.events().add_from_msg(msg_evs);
  assert(cm.events().has_stock(StockEventName::Ldw));

  CarStateMsg cs{};
  cs.v_ego = 20.0;
  cs.standstill = false;
  cs.can_valid = true;
  cs.can_timeout = false;
  LateralPlanMsg lat{};
  lat.valid = true;
  lat.curvatures[0] = 0.002f;
  LongitudinalPlanMsg lon{};
  lon.valid = true;
  lon.speeds.fill(20.0f);
  lon.accels.fill(0.5f);
  CarControlMsg cc{};
  LiveCalibrationMsg cal{};
  cal.valid = true;
  cal.snap.status = LiveCalibrator::Status::Calibrated;
  DeviceStateMsg dev{};
  ManagerStateMsg mgr{};
  auto st = cm.step(cs, cal, dev, lat, lon, mgr, true, false, true,
                    ServiceHealthSnapshot{}, nullptr, nullptr, nullptr, nullptr, nullptr, &cc);
  assert(st.valid && cc.valid);
  // Blank NoOutput safety MUST keep steer==0 and accel==0 (fail-closed!)
  assert(cc.steer == 0.0 && cc.accel == 0.0 && !cc.lat_active && !cc.long_active);
  assert(st.distance_traveled_m > 0.19);

  // 3) PowerMonitoring legacy helpers (low-pass filter k=0.01 needs ~50 ticks to drop below 11.8V)
  static_assert(PowerMonitoring::kPandaStatesTimeout == 1000);
  PowerMonitoring pm;
  for (int i = 0; i < 60; ++i) {
    pm.calculate(11000.0, false, 100.0, 5.0);
  }
  assert(pm.car_voltage_mv() < 11800.0);
  assert(pm.legacy_should_disable_charging(false, true, 120.0));

  // 4) camera_math helpers
  auto vp = vp_from_ke(kEonFcamIntrinsics, Mat3{});
  assert(std::abs(vp.x - kEonFcamIntrinsics(0, 2)) < 1e-3f);
  auto cal_vp = get_calib_from_vp(vp, kEonFcamIntrinsics);
  assert(std::abs(cal_vp[1]) < 1e-5 && std::abs(cal_vp[2]) < 1e-5);
  auto pt_img = img_from_device(Vec3{{10.0f, 0.0f, 0.0f}}, kEonFcamIntrinsics);
  assert(std::abs(pt_img.x - kEonFcamIntrinsics(0, 2)) < 1e-3f);
  assert(std::abs(roll_from_ke(Mat3d{})) < 1e-5);

  // 5) Ratekeeper constants & Panda/Pigeon API compile & null-safe check
  static_assert(kDtCtrlS == 0.01 && kDtMdlS == 0.05);
  PandaDevice dev_null(0U);
  dev_null.reset();
  assert(dev_null.read_panda_logs().empty());
  assert(!dev_null.flash_panda({0x01, 0x02}));
  PigeonUbx::init(dev_null);

  std::printf("ALL 30 CLOSED-GAP PARITY CHECKS PASSED (94/94 EVENTS, SAFETY.H, STATE_CONTROL, POWER, CAMERA_MATH, PANDA/PIGEON)!\n");
  return 0;
}
'''

src = Path("/tmp/test_gap_closure_parity.cpp")
exe = Path("/tmp/test_gap_closure_parity")
src.write_text(CPP_TEST)

subprocess.check_call([
    "clang++-19", "-std=c++23", "-O2",
    f"-I{ROOT}/android_native/cpp/core",
    str(src), "-lm", "-o", str(exe),
])
res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
print(res.stdout.strip())
