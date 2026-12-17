#!/usr/bin/env python3
"""
Independent ground-truth gap scanner: compares stock openpilot source files
(selfdrive/, common/, panda/board/) directly against android_native/cpp/**
WITHOUT reading generate_progress_map.py or BIT_PERFECT_SPEC.md.

Run: python3 android_native/tools/scan_stock_gaps.py
"""

import re

from dump_manager_inventory import APP_MANAGED, CONFIG, MERGED, ROOT, android_registrations, commented_processes, stock_processes

ANDROID_CPP = ROOT / "android_native" / "cpp"
PIPE_TXT = (ANDROID_CPP / "android" / "pipeline.cpp").read_text(errors="ignore")
UI_TXT = (ANDROID_CPP / "android" / "stock_ui.cpp").read_text(errors="ignore")

PORT_TXT = ""
for p in sorted(ANDROID_CPP.rglob("*")):
    if p.is_file() and p.suffix in (".hpp", ".cpp", ".h", ".c") and "generated/" not in str(p):
        PORT_TXT += p.read_text(errors="ignore") + "\n"


def check_processes():
    names = {row[0] for row in stock_processes((ROOT / CONFIG).read_text(encoding="utf-8"))}
    android = android_registrations()
    direct = names & android.keys()
    merged = {name for name, host in MERGED.items() if name in names and host in android}
    app_managed = {name for name, (source, _) in APP_MANAGED.items() if name in names and (ROOT / source).is_file()}
    have = sorted(direct | merged | app_managed)
    miss = sorted(names - set(have))
    print(f"[PROCESSES] {len(have)}/{len(names)} registered stock entries represented "
          f"({len(direct)} direct, {len(merged)} merged, {len(app_managed)} app-managed, {len(miss)} without a service)")
    print(f"  - Remaining: {', '.join(miss)}")
    print(f"  - Commented-out stock declarations: {len(list(commented_processes()))}")
    extra = sorted(android.keys() - names)
    if extra:
        print(f"  - Android threads outside the stock registry: {', '.join(extra)}")
    return have, miss


def check_events():
    ev_py = (ROOT / "selfdrive/controls/lib/events.py").read_text()
    stock_events = sorted(set(re.findall(r"EventName\.([a-zA-Z0-9_]+):", ev_py)))
    ev_tbl = (ANDROID_CPP / "core" / "events_table.hpp").read_text()
    port_evs = {m.group(1).lower() for m in re.finditer(r'\{\s*"([A-Za-z0-9_]+)"', ev_tbl)}
    have = [e for e in stock_events if e.lower() in port_evs]
    miss = [e for e in stock_events if e.lower() not in port_evs]
    print(f"[EVENTS]    {len(have)}/{len(stock_events)} stock EventName definitions in events_table.hpp ({len(miss)} missing)")
    return have, miss


def check_core_gaps():
    checks = [
        ("controlsd", "Controls::state_control() live wiring (VM/LoC/LaC/VCruise -> Actuators)", "state_control" in PORT_TXT),
        ("controlsd", "Controls::data_sample() (CAN -> CarInterface -> CarState)", "data_sample" in PORT_TXT),
        ("controlsd", "Controls LDW event trigger (is_ldw_enabled + kLdw)", "is_ldw_enabled" in PORT_TXT),
        ("controlsd", "Controls::{distance_traveled, cruise_mismatch_counter, last_blinker_frame, last_steering_pressed_frame}", "distance_traveled" in PORT_TXT),
        ("controlsd", "Events/Alert::{audible_alert, visual_alert, alert_rate}", "audible_alert" in PORT_TXT),
        ("safety_model", "safety.h::longitudinal_speed_checks()", "longitudinal_speed_checks" in PORT_TXT),
        ("safety_model", "safety.h::longitudinal_transmission_rpm_checks()", "longitudinal_transmission_rpm_checks" in PORT_TXT),
        ("safety_model", "safety.h::longitudinal_interceptor_checks()", "longitudinal_interceptor_checks" in PORT_TXT),
        ("safety_model", "safety.h::pcm_cruise_check()", "pcm_cruise_check" in PORT_TXT),
        ("safety_model", "safety.h::{rx_msg_safety_check, get_addr_check_index, update_addr_timestamp, update_counter, is_msg_valid, msg_allowed}", "rx_msg_safety_check" in PORT_TXT),
        ("safety_model", "safety.h::{gen_crc_lookup_table_8, gen_crc_lookup_table_16}", "gen_crc_lookup_table" in PORT_TXT),
        ("safety_model", "safety.h::{relay_malfunction_set, relay_malfunction_reset, safety_tx_lin_hook}", "relay_malfunction_set" in PORT_TXT),
        ("safety_model", "safety_declarations.h::{ALT_EXP_*, GET_BYTE, GET_BYTES, GET_BIT, GET_FLAG}", "ALT_EXP_" in PORT_TXT or "kAltExp" in PORT_TXT),
        ("pandad", "pandad.py::{flash_panda, PandaDFU recovery}", "flash_panda" in PORT_TXT),
        ("pandad", "pandad.py::read_panda_logs()", "read_panda_logs" in PORT_TXT),
        ("pigeond", "Managed Panda GPS serial capture and UBX ACK handling",
         "thread_pigeond" in PIPE_TXT and "bus_.ublox_raw.publish" in PIPE_TXT and "wait_for_reply" in PORT_TXT),
        ("pandad", "boardd.cc::peripheral_control_tick() wired live inside thread_pandad", "peripheral_control_tick" in PIPE_TXT),
        ("pandad", "boardd.cc::apply_safety_config() (safety_setter_thread) wired live inside thread_pandad", "apply_safety_config" in PIPE_TXT),
        ("pandad", "Multi-Panda USB attachment (bus_offset 0, 4, ...)", "bus_offset_ =" in PORT_TXT and "vector<std::unique_ptr<PandaDaemon>>" in PIPE_TXT),
        ("locationd", "locationd.cc::handle_gnss() (laikad GnssMeasurements ECEF)", "handle_gnss" in PORT_TXT),
        ("locationd", "locationd.cc::{observation_timings_invalid_reset, critical_services_valid, configure_gnss_source}", "observation_timings_invalid_reset" in PORT_TXT),
        ("locationd", "Live Android GNSS/Location producer feeding ServiceBus::gps_location", "gps_location.publish" in PIPE_TXT),
        ("thermald", "PowerMonitoring wired live inside thread_thermald", "PowerMonitoring" in PIPE_TXT),
        ("thermald", "OffroadAlertTracker wired live inside thread_thermald", "OffroadAlertTracker" in PIPE_TXT),
        ("thermald", "power_monitoring.py::{legacy_should_disable_charging, legacy_should_shutdown}", "legacy_should_shutdown" in PORT_TXT),
        ("common", "realtime.py::{set_core_affinity, set_realtime_priority (SCHED_FIFO), config_realtime_process}", "sched_setaffinity" in PORT_TXT),
        ("common", "camera.py::{get_view_frame_from_road_frame, vp_from_ke, roll_from_ke, denormalize, img_from_device}", "vp_from_ke" in PORT_TXT),
        ("ui", "soundd audible alert engine (AAudio/Oboe chimes & warnings)", "AAudio" in PORT_TXT or "soundd" in PORT_TXT),
        ("ui", "OffroadAlert cards rendered on HomeOffroad from ParamsStore", "Offroad_TemperatureTooHigh" in UI_TXT),
        ("ui", "Driver Monitoring HUD face indicator driven by dmonitoringd", "dmonitoring" in UI_TXT.lower()),
        ("vehicle_can", "opendbc C++ CANParser / CANPacker + selfdrive/car/* (intentionally blank)", "CANParser" in PORT_TXT),
    ]
    miss = [c for c in checks if not c[2]]
    print(f"[CORE GAPS] {len(checks) - len(miss)}/{len(checks)} deep-audit items wired ({len(miss)} genuine gaps remaining)")
    for svc, desc, ok in checks:
        if not ok:
            print(f"  - [{svc:12s}] {desc}")
    return checks


if __name__ == "__main__":
    check_processes()
    check_events()
    check_core_gaps()
