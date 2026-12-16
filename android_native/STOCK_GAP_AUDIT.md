# Stock OpenPilot vs. Native Android C++23 — Independent Gap Audit

> Generated from an independent Python AST + C/C++ source scan directly against stock `selfdrive/`, `common/`, and `panda/board/` (verifiable anytime via `python3 android_native/tools/scan_stock_gaps.py`).
>
> **Purpose**: [`BIT_PERFECT_SPEC.md`](BIT_PERFECT_SPEC.md) tracks every bit-exact MACRO, STATE variable, and FUNCTION across the 18 ported core driving services. **This file tracks the entire stock openpilot daemon matrix, every core-service gap that was audited & closed (`30/30`), all `94/94` stock `events.py` entries, and the remaining optional/DM/recording/cloud daemons + intentionally blank vehicle layer**, so nothing is hidden or dropped.

---

## 1. Whole Stock Daemons (`selfdrive/manager/process_config.py`: `15 / 44` Ported, `29` Not Ported)

**Ported (`15` stock entries → `14` supervised Android threads + `managerd`, live verified on POCO X6 5G + BLACK_PANDA with `rst:0`)**:
`thermald`, `pandad` + `boardd`, `sensord`, `camerad`, `modeld`, `calibrationd`, `locationd`, `paramsd`, `torqued`, `radard`, `plannerd`, `controlsd`, **`soundd` (native AAudio)**, `ui`.

### Remaining Unported Optional / Platform Daemons (29)

| Priority | Stock Process | Type | Stock Path | Purpose / Notes |
|---|---|---|---|---|
| **P1 (Driver Monitoring)** | `dmonitoringmodeld` | Native | `selfdrive/hybrid_modeld` | Front-camera Driver Monitoring neural network |
| **P1 (Driver Monitoring)** | `dmonitoringd` | Python | `selfdrive/legacy_monitoring/dmonitoringd.py` | Driver awareness / distracted / unresponsive state machine (`DriverMonitoringStateMsg` bus channel & UI face icon already wired) |
| **P2 (GNSS/Timing)** | `ubloxd` | Native | `system/ubloxd` | Raw UBX GNSS packet decoder (`ubloxRaw` → `gpsLocationExternal`) |
| **P2 (GNSS/Timing)** | `pigeond` | Python | `system/sensord/pigeond.py` | Standalone u-blox daemon (`PigeonUbx` serial helper already wired inside `pandad`) |
| **P2 (GNSS/Timing)** | `laikad` | Python | `selfdrive/locationd/laikad.py` | Ephemeris / RTK GNSS positioning (`handle_gnss()` + `GnssMeasurementsMsg` bus channel already wired in `locationd`) |
| **P2 (GNSS/Timing)** | `rawgpsd` | Python | `system/sensord/rawgps/rawgpsd.py` | Qualcomm modem raw GNSS (replaced on Android by one-time `LocationManager` GPS callback) |
| **P2 (GNSS/Timing)** | `clocksd` | Native | `system/clocksd` | Monotonic ↔ wall-clock sync (`clocks` topic) |
| **P3 (Recording)** | `loggerd` | Native | `selfdrive/loggerd` | Drive route recording (`rlog` / `qlog`) |
| **P3 (Recording)** | `encoderd` | Native | `system/loggerd` | Hardware H.265 road/driver video encoder |
| **P3 (Recording)** | `stream_encoderd` | Native | `system/loggerd` | WebRTC/live-stream video encoder |
| **P3 (Recording)** | `deleter` | Python | `selfdrive/loggerd/deleter.py` | Old route storage cleanup when disk fills |
| **P3 (Recording)** | `uploader` | Python | `selfdrive/loggerd/uploader.py` | Route upload to server |
| **P4 (Navigation)** | `navd` | Python | `selfdrive/navd/navd.py` | Turn-by-turn navigation routing |
| **P4 (Navigation)** | `mapsd` | Native | `selfdrive/navd` | On-screen navigation map renderer |
| **P4 (Navigation)** | `navmodeld` | Native | `selfdrive/modeld` | Navigation vision model |
| **P5 (Cloud/Diag)** | `manage_athenad` | Daemon | `selfdrive/athena/manage_athenad.py` | Comma Connect remote API |
| **P5 (Cloud/Diag)** | `updated` | Python | `selfdrive/updated.py` | Git/OTA updater |
| **P5 (Cloud/Diag)** | `tombstoned` | Python | `selfdrive/tombstoned.py` | Native crash tombstone uploader |
| **P5 (Cloud/Diag)** | `statsd` | Python | `selfdrive/statsd.py` | Telemetry metrics aggregator |
| **P5 (Cloud/Diag)** | `logmessaged` | Python | `system/logmessaged.py` | Cloudlog ZMQ log collector |
| **P5 (Cloud/Diag)** | `logcatd` | Native | `system/logcatd` | Android logcat recorder |
| **P5 (Cloud/Diag)** | `proclogd` | Native | `system/proclogd` | Per-process CPU/RAM profiler |
| **P5 (Cloud/Diag)** | `timezoned` | Python | `system/timezoned.py` | GPS timezone updater |
| **P5 (Cloud/Diag)** | `micd` | Python | `system/micd.py` | Cabin microphone sound-pressure monitor |
| **N/A (Platform)** | `androidd`, `shutdownd`, `rtshield`, `bridge`, `webjoystick` | Mixed | EON / PC / Body tools | Legacy EON/C2 hardware daemons or PC simulation tools (replaced by Android OS) |

---

## 2. Core-Service Deep Audit Gaps (`30 / 30` Non-Vehicle Gaps Closed & Wired Live)

> Verified automatically by `python3 android_native/tools/scan_stock_gaps.py` (`30/31` core gaps wired — the only remaining item is the intentionally blank `vehicle_can` layer) and `python3 android_native/tests/run_gap_closure_parity.py`.

| Service | Audited Stock Item | Stock Source | Status | Ported & Wired Location |
|---|---|---|---|---|
| **`controlsd`** | `Controls::state_control()` live loop (`VM`, `LoC`, `LaC`, `VCruiseHelper` → `CarControlMsg`) | `selfdrive/controls/controlsd.py:530` | 🟢 Closed & Live | `controls_service.hpp`, `pipeline.cpp::thread_controlsd` → `bus_.car_control` |
| **`controlsd`** | `Controls::data_sample()` (`can_rx` → `CarStateMsg` hook ready for vehicle CAN) | `selfdrive/controls/controlsd.py:417` | 🟢 Closed & Live | `controls_service.hpp::data_sample()`, `pipeline.cpp::thread_controlsd` |
| **`controlsd`** | Lane Departure Warning (`is_ldw_enabled_` + `StockEventName::Ldw` trigger) | `selfdrive/controls/controlsd.py:725` | 🟢 Closed & Live | `controls_service.hpp` |
| **`controlsd`** | State tracking (`distance_traveled_m_`, `cruise_mismatch_counter_`, `last_blinker_frame_`, `last_steering_pressed_frame_`, `disengage_on_accelerator_`, `recalibrating_seen_`, `joystick_mode_`) | `selfdrive/controls/controlsd.py:175-190` | 🟢 Closed & Live | `controls_service.hpp` |
| **`controlsd`** | `Events`/`Alert` fields: `audible_alert`, `visual_alert`, `alert_rate`, `Events::add_from_msg`, `Events::to_msg` | `selfdrive/controls/lib/events.py` | 🟢 Closed & Live | `service_bus.hpp`, `alert_manager.hpp`, `controls_service.hpp` |
| **`controlsd`** | All **`94 / 94` stock `EventName` entries** (exact ET flags, text, priority, visual/audible alerts, duration, creation delay) | `selfdrive/controls/lib/events.py` | 🟢 Closed (`94/94`) | `events_table.hpp` (auto-generated by `generate_events_hpp.py`) |
| **`safety_model`** | `longitudinal_speed_checks()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `longitudinal_transmission_rpm_checks()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `longitudinal_interceptor_checks()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `pcm_cruise_check()` (fail-closed in `NoOutput`/`Silent`) | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `rx_msg_safety_check()`, `get_addr_check_index()`, `update_addr_timestamp()`, `update_counter()`, `is_msg_valid()`, `msg_allowed()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `gen_crc_lookup_table_8()`, `gen_crc_lookup_table_16()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `relay_malfunction_set()`, `relay_malfunction_reset()`, `safety_rx_hook()`, `safety_tx_hook()`, `safety_tx_lin_hook()`, `safety_fwd_hook()`, `set_safety_hooks()` | `panda/board/safety.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`safety_model`** | `ALT_EXP_*` flags (`kAltExp*`) & `get_byte`/`get_bytes`/`get_bit`/`get_flag` | `panda/board/safety_declarations.h` | 🟢 Closed & Tested | `safety_model.hpp` (`run_gap_closure_parity.py`) |
| **`pandad`** | `flash_panda()` + `PandaDevice::reset()` USB firmware flashing & bootstub recovery | `selfdrive/boardd/pandad.py:70-107` | 🟢 Closed & Tested | `panda_service.hpp` (`run_gap_closure_parity.py`) |
| **`pandad`** | `read_panda_logs()` (persistent Panda crash/event log readout) | `selfdrive/boardd/pandad.py:27-68` | 🟢 Closed & Tested | `panda_service.hpp` (`run_gap_closure_parity.py`) |
| **`pandad`** | `PigeonUbx::{init, send_serial, send_with_ack, wait_for_ack, wait_for_backup_restore_status, receive_serial}` wired in `thread_pandad` | `selfdrive/boardd/{boardd.cc, pigeon.cc}` | 🟢 Closed & Live | `panda_service.hpp`, `pipeline.cpp::thread_pandad` |
| **`pandad`** | `peripheral_control_tick()` live call inside `thread_pandad` | `selfdrive/boardd/boardd.cc:591` | 🟢 Closed & Live | `pipeline.cpp::thread_pandad` |
| **`pandad`** | `apply_safety_config()` (`safety_setter_thread`) live call inside `thread_pandad` | `selfdrive/boardd/boardd.cc:121` | 🟢 Closed & Live | `pipeline.cpp::thread_pandad` |
| **`pandad`** | Multi-Panda USB support (`std::vector<std::unique_ptr<PandaDaemon>>`, `bus_offset = 0, 4, ...`) | `selfdrive/boardd/boardd.cc:38-55` | 🟢 Closed & Live | `pipeline.hpp`, `pipeline.cpp::thread_pandad` |
| **`pandad`** | `PandaSpiHandle` (`spi.cc`) | `selfdrive/boardd/spi.cc` | ⚪ N/A on USB Android | Comma 3/3X SOM SPI only (Android uses USB `PandaUsbFdHandle`) |
| **`locationd`** | `Localizer::handle_gnss()` (`laikad` `GnssMeasurementsMsg` ECEF) | `selfdrive/locationd/locationd.cc:407` | 🟢 Closed & Live | `location_service.hpp`, `pipeline.cpp::thread_locationd` (`run_location_and_params_parity.py`) |
| **`locationd`** | `observation_timings_invalid_reset()`, `critical_services_valid()`, `configure_gnss_source()` | `selfdrive/locationd/locationd.cc` | 🟢 Closed & Tested | `location_service.hpp` (`run_location_and_params_parity.py`) |
| **`locationd`** | Live Android `LocationManager` GPS producer feeding `ServiceBus::gps_location` → `localizer.handle_gps()` | Android `LocationManager` | 🟢 Closed & Live | `MainActivity.kt` → `jni_bridge.cpp` → `pipeline.cpp::on_gps_location()` |
| **`thermald`** | `PowerMonitoring` live tick inside `thread_thermald` | `selfdrive/thermald/thermald.py` | 🟢 Closed & Live | `pipeline.cpp::thread_thermald` |
| **`thermald`** | `OffroadAlertTracker` + `ParamsStore` live tick inside `thread_thermald` | `selfdrive/thermald/thermald.py` | 🟢 Closed & Live | `pipeline.cpp::thread_thermald` |
| **`thermald`** | `PowerMonitoring::{legacy_should_disable_charging, legacy_should_shutdown}` + `kPandaStatesTimeout = 1000` | `selfdrive/thermald/{thermald.py, power_monitoring.py}` | 🟢 Closed & Tested | `thermal_service.hpp` (`run_gap_closure_parity.py`) |
| **`common`** | `set_core_affinity()`, `set_realtime_priority(SCHED_FIFO)`, `config_realtime_process()`, `kDtCtrlS`, `kDtMdlS` | `common/realtime.py` | 🟢 Closed & Tested | `ratekeeper.hpp` |
| **`common`** | Extra camera/view helpers (`get_view_frame_from_calib_frame`, `get_view_frame_from_road_frame`, `vp_from_ke`, `roll_from_ke`, `denormalize`, `get_calib_from_vp`, `img_from_device`) | `common/transformations/camera.py` | 🟢 Closed & Tested | `camera_math.hpp` (`run_gap_closure_parity.py`) |
| **`soundd` / `ui`** | Native Android AAudio `soundd` (14th managed thread playing stock openpilot audible chimes & warnings from `ControlsStateMsg::audible_alert`) | `selfdrive/ui/soundd` | 🟢 Closed & Live | `sound_ndk.{hpp,cpp}`, `pipeline.cpp::thread_soundd` (verified `19.9 Hz`, `rst:0` on POCO X6 5G) |
| **`ui`** | `OffroadAlert` banners rendered on `HomeOffroad` + live `DriverMonitoringStateMsg` face icon state | `selfdrive/ui/qt/{offroad, onroad.cc}` | 🟢 Closed & Live | `stock_ui.{hpp,cpp}`, `pipeline.cpp` |

---

## 3. Stock `events.py` Coverage (`94 / 94` Events Ported — 100%, `0` Missing)

Every single one of the **94** stock `EventName` definitions in `selfdrive/controls/lib/events.py` is extracted directly from stock Python into [`android_native/cpp/core/events_table.hpp`](cpp/core/events_table.hpp) (via [`android_native/tools/generate_events_hpp.py`](tools/generate_events_hpp.py)) with exact:
- `ET` event-type bitmasks (`ENABLE`, `PRE_ENABLE`, `OVERRIDE_LATERAL`, `OVERRIDE_LONGITUDINAL`, `NO_ENTRY`, `WARNING`, `USER_DISABLE`, `SOFT_DISABLE`, `IMMEDIATE_DISABLE`, `PERMANENT`)
- Alert text (`alert_text_1`, `alert_text_2`), `AlertStatus`, `AlertSize`, `AlertPriority`
- `VisualAlert`, `AudibleAlert` (routed directly to native AAudio `soundd`), `duration_frames`, `creation_delay_frames`, and `alert_rate`

---

## 4. Vehicle & CAN Layer (Intentionally Left Blank For Now)

- `opendbc/can/{parser.cc, packer.cc, dbc.cc}` — Pure C++ DBC parser/packer (ready to compile directly with NDK once vehicle support begins)
- `selfdrive/car/*` — `CarInterface`, `CarState`, `CarController`, `RadarInterface`, `fingerprinting` (`get_car()`), and OEM `panda/board/safety/safety_*.h` hooks (currently blank `SafetyMode::NoOutput`, fail-closed).
