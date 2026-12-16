# Stock OpenPilot vs. Native Android C++23 — Independent Gap Audit

> Generated from an independent Python AST + C/C++ source scan directly against stock `selfdrive/`, `common/`, and `panda/board/` (verifiable anytime via `python3 android_native/tools/scan_stock_gaps.py`).
>
> **Purpose**: `BIT_PERFECT_SPEC.md` tracks the 163 symbols already implemented and parity-tested across the 17 core driving services. **This file tracks EVERY stock openpilot daemon, function, event, variable, and runtime wiring item that is STILL MISSING or NOT YET WIRED LIVE**, so nothing is hidden or forgotten.

---

## 1. Whole Stock Daemons (`selfdrive/manager/process_config.py`: `14 / 44` Ported, `30` Missing)

**Ported (14 entries → 13 supervised Android threads + `managerd`)**:
`thermald`, `pandad` + `boardd`, `sensord`, `camerad`, `modeld`, `calibrationd`, `locationd`, `paramsd`, `torqued`, `radard`, `plannerd`, `controlsd`, `ui`.

### Missing Stock Daemons (30)

| Priority | Stock Process | Type | Stock Path | Purpose / Notes |
|---|---|---|---|---|
| **P1 (Safety/Driving)** | `dmonitoringmodeld` | Native | `selfdrive/hybrid_modeld` | Front-camera Driver Monitoring neural network |
| **P1 (Safety/Driving)** | `dmonitoringd` | Python | `selfdrive/legacy_monitoring/dmonitoringd.py` | Driver awareness / distracted / unresponsive state machine |
| **P1 (Safety/Driving)** | `soundd` | Native | `selfdrive/ui/soundd` | Audible alerts (chimes, prompts, critical warning beeps via Android AAudio/Oboe) |
| **P2 (GNSS/Timing)** | `ubloxd` | Native | `system/ubloxd` | Raw UBX GNSS packet decoder (`ubloxRaw` → `gpsLocationExternal`) |
| **P2 (GNSS/Timing)** | `pigeond` | Python | `system/sensord/pigeond.py` | u-blox GPS module init/serial daemon |
| **P2 (GNSS/Timing)** | `laikad` | Python | `selfdrive/locationd/laikad.py` | Ephemeris / RTK GNSS positioning (`gnssMeasurements`) |
| **P2 (GNSS/Timing)** | `rawgpsd` | Python | `system/sensord/rawgps/rawgpsd.py` | Qualcomm modem raw GNSS |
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

## 2. Genuine Missing or Unwired Functions Inside the 17 Ported Services (31 Items)

> Several components below are **ported & parity-tested as headers** (e.g., `LongControl`, `LatControl*`, `PowerMonitoring`, `OffroadAlertTracker`, `apply_safety_config`, `peripheral_control_tick`, `handle_gps`), **but are NOT YET WIRED LIVE** in `pipeline.cpp` or are missing remaining stock methods. Both kinds of gap are listed explicitly below.

| Service | Missing / Unwired Item | Stock Source | Status |
|---|---|---|---|
| **`controlsd`** | `Controls::state_control()` live loop (instantiating `VM`, `LoC`, `LaC`, `VCruiseHelper` → `CarControl::Actuators`) | `selfdrive/controls/controlsd.py:530` | 🟡 Headers ported; **not wired live** in `thread_controlsd` |
| **`controlsd`** | `Controls::data_sample()` (`can_rx` → `CarInterface::update()` → `CarState` + `CarEvents`) | `selfdrive/controls/controlsd.py:417` | ⚪ Waiting on vehicle/CAN layer |
| **`controlsd`** | Lane Departure Warning (`is_ldw_enabled` + `EventName.ldw` trigger) | `selfdrive/controls/controlsd.py:725` | ⚪ Not ported |
| **`controlsd`** | State tracking: `distance_traveled`, `cruise_mismatch_counter`, `last_blinker_frame`, `last_steering_pressed_frame`, `disengage_on_accelerator`, `recalibrating_seen`, `joystick_mode` | `selfdrive/controls/controlsd.py:175-190` | ⚪ Not ported |
| **`controlsd`** | `Events`/`Alert` fields: `audible_alert`, `visual_alert`, `alert_rate`, `Events::add_from_msg`, `Events::to_msg` | `selfdrive/controls/lib/events.py` | ⚪ Not ported |
| **`controlsd`** | **65 remaining `EventName` entries** out of 94 in `events.py` (see Section 3) | `selfdrive/controls/lib/events.py` | 🟡 `29 / 94` ported |
| **`safety_model`** | `longitudinal_speed_checks()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `longitudinal_transmission_rpm_checks()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `longitudinal_interceptor_checks()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `pcm_cruise_check()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `rx_msg_safety_check()`, `get_addr_check_index()`, `update_addr_timestamp()`, `update_counter()`, `is_msg_valid()`, `msg_allowed()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `gen_crc_lookup_table_8()`, `gen_crc_lookup_table_16()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `relay_malfunction_set()`, `relay_malfunction_reset()`, `safety_tx_lin_hook()` | `panda/board/safety.h` | ⚪ Not ported |
| **`safety_model`** | `ALT_EXP_*` flags (`DISABLE_DISENGAGE_ON_GAS`, `DISABLE_STOCK_AEB`, `RAISE_LONGITUDINAL_LIMITS_TO_ISO_MAX`, `ALLOW_AEB`, `ALKA`) & `GET_BYTE`/`GET_BYTES`/`GET_BIT`/`GET_FLAG` macros | `panda/board/safety_declarations.h` | ⚪ Not ported |
| **`pandad`** | `flash_panda()` + `PandaDFU` USB firmware flashing & bootstub recovery | `selfdrive/boardd/pandad.py:70-107` | ⚪ Not ported |
| **`pandad`** | `read_panda_logs()` (persistent Panda crash/event log readout) | `selfdrive/boardd/pandad.py:27-68` | ⚪ Not ported |
| **`pandad`** | `pigeon_thread()` + `Pigeon::{init, send_with_ack, wait_for_ack}` live GPS serial reader | `selfdrive/boardd/{boardd.cc, pigeon.cc}` | 🟡 `PigeonUbx` helper exists; **no live thread** |
| **`pandad`** | `peripheral_control_tick()` live call inside `thread_pandad` | `selfdrive/boardd/boardd.cc:591` | 🟡 Implemented; **not called live** in `pipeline.cpp` |
| **`pandad`** | `apply_safety_config()` (`safety_setter_thread`) live call inside `thread_pandad` | `selfdrive/boardd/boardd.cc:121` | 🟡 Implemented; **not called live** in `pipeline.cpp` |
| **`pandad`** | Multi-Panda USB support (`bus_offset = 0, 4, ...` for 2+ simultaneous Pandas) | `selfdrive/boardd/boardd.cc:38-55` | 🟡 Single Panda active in `MainActivity.kt` / `pipeline.cpp` |
| **`pandad`** | `PandaSpiHandle` (`spi.cc`) | `selfdrive/boardd/spi.cc` | ⚪ N/A on USB Android phones (comma 3/3X SOM only) |
| **`locationd`** | `Localizer::handle_gnss()` (`laikad` `GnssMeasurements` ECEF) | `selfdrive/locationd/locationd.cc:407` | ⚪ Not ported (`handle_gps` IS ported) |
| **`locationd`** | `observation_timings_invalid_reset()`, `critical_services_valid()`, `configure_gnss_source()` | `selfdrive/locationd/locationd.cc` | ⚪ Not ported |
| **`locationd`** | Live Android GNSS/Location producer feeding `ServiceBus::gps_location` | Android `LocationManager` / `pigeon_thread` | ⚪ Not wired yet (`locationd` runs fake-GPS fallback) |
| **`thermald`** | `PowerMonitoring` live tick inside `thread_thermald` | `selfdrive/thermald/thermald.py` | 🟡 Implemented & tested; **not wired live** in `pipeline.cpp` |
| **`thermald`** | `OffroadAlertTracker` live tick inside `thread_thermald` | `selfdrive/thermald/thermald.py` | 🟡 Implemented & tested; **not wired live** in `pipeline.cpp` |
| **`thermald`** | `PowerMonitoring::{legacy_should_disable_charging, legacy_should_shutdown}` + `PANDA_STATES_TIMEOUT` auto-offroad | `selfdrive/thermald/{thermald.py, power_monitoring.py}` | ⚪ Not ported |
| **`common`** | `set_core_affinity()`, `set_realtime_priority(SCHED_FIFO)`, `config_realtime_process()` | `common/realtime.py` | 🟡 Using `setpriority()` nice values instead |
| **`common`** | Extra camera/view helpers (`get_view_frame_from_road_frame`, `vp_from_ke`, `roll_from_ke`, `denormalize`, `img_from_device`) | `common/transformations/camera.py` | ⚪ Not ported |
| **`ui`** | Audible alerts (`soundd` via Android AAudio/Oboe) | `selfdrive/ui/soundd` | ⚪ Not ported |
| **`ui`** | `OffroadAlert` banners rendered on `HomeOffroad` + live `drawDriverState` DM indicator | `selfdrive/ui/qt/{offroad, onroad.cc}` | ⚪ Not ported |

---

## 3. Stock `events.py` Coverage (`29 / 94` Events Implemented, `65` Remaining)

**Implemented (29)**:
`processNotRunning`, `cameraMalfunction`, `cameraFrameRate`, `commIssue`, `commIssueAvgFreq`, `plannerError`, `sensorDataInvalid`, `overheat`, `outOfSpace`, `lowMemory`, `calibrationInvalid`, `calibrationIncomplete`, `calibrationRecalibrating`, `controlsMismatch`, `relayMalfunction`, `canError`, `canBusMissing`, `usbError`, `fcw`, `pedalPressed`, `buttonEnable`, `posenetInvalid`, `deviceFalling`, `vehicleModelInvalid`, `laneChangeBlocked`, `preLaneChangeLeft`, `preLaneChangeRight`, `laneChange`, plus `steerOverride`/`gasOverride`.

**Remaining 65 stock `EventName` entries (mostly vehicle/DM/cruise/speed alerts)**:
- **Vehicle & Gear / Doors / Brakes (14)**: `doorOpen`, `seatbeltNotLatched`, `reverseGear`, `wrongGear`, `parkBrake`, `brakeHold`, `espDisabled`, `accFaulted`, `lowSpeedLockout`, `stockAeb`, `stockFcw`, `vehicleSensorsInvalid`, `wrongCarMode`, `wrongCruiseMode`
- **Steering & Speed Limits (10)**: `steerUnavailable`, `steerSaturated`, `steerTempUnavailable`, `steerTempUnavailableSilent`, `steerTimeLimit`, `belowEngageSpeed`, `belowSteerSpeed`, `speedTooHigh`, `speedTooLow`, `ldw`
- **Cruise / PCM / Engagement (9)**: `pcmEnable`, `pcmDisable`, `buttonCancel`, `cruiseDisabled`, `cruiseMismatch`, `gasPressedOverride`, `preEnableStandstill`, `resumeBlocked`, `resumeRequired`
- **Driver Monitoring (7)**: `preDriverDistracted`, `promptDriverDistracted`, `driverDistracted`, `preDriverUnresponsive`, `promptDriverUnresponsive`, `driverUnresponsive`, `tooDistracted`
- **Startup & Fingerprinting (7)**: `startupMaster`, `startupNoCar`, `startupNoControl`, `startupNoFw`, `carUnrecognized`, `dashcamMode`, `controlsInitializing`
- **System / Sensors / Hardware (23)**: `controlsdLagging`, `modeldLagging`, `radarFault`, `roadCameraError`, `wideRoadCameraError`, `driverCameraError`, `noGps`, `gpsMalfunction`, `localizerMalfunction`, `fanMalfunction`, `highCpuUsage`, `lowBattery`, `soundsUnavailable`, `invalidLkasSetting`, `lkasDisabled`, `joystickDebug`, `manualRestart`, etc.

---

## 4. Vehicle & CAN Layer (Intentionally Left Blank For Now)

- `opendbc/can/{parser.cc, packer.cc, dbc.cc}` — Pure C++ DBC parser/packer (ready to compile directly with NDK once vehicle support begins)
- `selfdrive/car/*` — `CarInterface`, `CarState`, `CarController`, `RadarInterface`, `fingerprinting` (`get_car()`), and OEM `panda/board/safety/safety_*.h` hooks (currently blank `SafetyMode::NoOutput`).
