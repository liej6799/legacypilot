#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "alert_manager.hpp"
#include "drive_helpers.hpp"
#include "latcontrol.hpp"
#include "longcontrol.hpp"
#include "safety_model.hpp"
#include "service_bus.hpp"
#include "vehicle_model.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Stock selfdrive/controls/lib/events.py Event Types (ET) & Event Bitmask
// ---------------------------------------------------------------------------
namespace et {
inline constexpr uint32_t kEnable = 1u << 0;
inline constexpr uint32_t kPreEnable = 1u << 1;
inline constexpr uint32_t kOverrideLateral = 1u << 2;
inline constexpr uint32_t kOverrideLongitudinal = 1u << 3;
inline constexpr uint32_t kNoEntry = 1u << 4;
inline constexpr uint32_t kSoftDisable = 1u << 5;
inline constexpr uint32_t kImmediateDisable = 1u << 6;
inline constexpr uint32_t kUserDisable = 1u << 7;
inline constexpr uint32_t kPermanent = 1u << 8;
inline constexpr uint32_t kWarning = 1u << 9;
}  // namespace et

namespace ctrl_ev {
inline constexpr uint32_t kProcessNotRunning = 1u << 0;
inline constexpr uint32_t kCameraMalfunction = 1u << 1;
inline constexpr uint32_t kCameraFrameRate = 1u << 2;
inline constexpr uint32_t kCommIssue = 1u << 3;
inline constexpr uint32_t kCommIssueAvgFreq = 1u << 4;
inline constexpr uint32_t kPlannerError = 1u << 5;
inline constexpr uint32_t kSensorDataInvalid = 1u << 6;
inline constexpr uint32_t kOverheat = 1u << 7;
inline constexpr uint32_t kOutOfSpace = 1u << 8;
inline constexpr uint32_t kLowMemory = 1u << 9;
inline constexpr uint32_t kCalibrationInvalid = 1u << 10;
inline constexpr uint32_t kCalibrationIncomplete = 1u << 11;
inline constexpr uint32_t kCalibrationRecalibrating = 1u << 12;
inline constexpr uint32_t kControlsMismatch = 1u << 13;
inline constexpr uint32_t kRelayMalfunction = 1u << 14;
inline constexpr uint32_t kNoVehicleSupport = 1u << 15;
inline constexpr uint32_t kCanError = 1u << 16;
inline constexpr uint32_t kFcw = 1u << 17;
inline constexpr uint32_t kPedalPressed = 1u << 18;
inline constexpr uint32_t kSteerOverride = 1u << 19;
inline constexpr uint32_t kGasOverride = 1u << 20;
inline constexpr uint32_t kButtonEnable = 1u << 21;
inline constexpr uint32_t kOpenpilotDisabled = 1u << 22;
inline constexpr uint32_t kCanBusMissing = 1u << 23;
inline constexpr uint32_t kUsbError = 1u << 24;
inline constexpr uint32_t kPosenetInvalid = 1u << 25;
inline constexpr uint32_t kDeviceFalling = 1u << 26;
inline constexpr uint32_t kVehicleModelInvalid = 1u << 27;
inline constexpr uint32_t kLaneChangeBlocked = 1u << 28;
inline constexpr uint32_t kPreLaneChangeLeft = 1u << 29;
inline constexpr uint32_t kPreLaneChangeRight = 1u << 30;
inline constexpr uint32_t kLaneChange = 1u << 31;

inline constexpr uint32_t kCoreServiceFaultMask =
    kProcessNotRunning | kCameraMalfunction | kCameraFrameRate |
    kCommIssue | kCommIssueAvgFreq | kPlannerError | kSensorDataInvalid |
    kOverheat | kOutOfSpace | kLowMemory | kRelayMalfunction | kUsbError;
}  // namespace ctrl_ev

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/events.py::Events
// Tracks active event flags, event type masks, creation_delay timing, and
// produces stock Alert objects for AlertManager arbitration.
// ---------------------------------------------------------------------------
class Events {
 public:
  struct AlertContext {
    ControlsState state = ControlsState::Disabled;
    bool core_services_healthy = true;
    const LiveCalibrationMsg* calib = nullptr;
    const DeviceStateMsg* dev = nullptr;
    bool is_metric = true;
    const char* primary_fault = "OK";
    int64_t frame = 0;
  };

  void clear() noexcept {
    events_mask_ = 0;
    types_mask_ = 0;
    entries_.clear();
  }

  void add(uint32_t ev_bit, uint32_t et_mask) {
    events_mask_ |= ev_bit;
    types_mask_ |= et_mask;
    entries_.push_back({ev_bit, et_mask});
  }

  bool contains(uint32_t et_bit) const noexcept { return (types_mask_ & et_bit) != 0; }
  bool has_event(uint32_t ev_bit) const noexcept { return (events_mask_ & ev_bit) != 0; }
  uint32_t events_mask() const noexcept { return events_mask_; }
  uint32_t types_mask() const noexcept { return types_mask_; }
  size_t count() const noexcept { return entries_.size(); }

  // Updates per-event persistence start frames (for exact stock creation_delay = 1.0 s)
  void update_creation_timers(int64_t frame) {
    for (auto it = first_seen_frame_.begin(); it != first_seen_frame_.end();) {
      if ((events_mask_ & it->first) == 0) {
        it = first_seen_frame_.erase(it);
      } else {
        ++it;
      }
    }
    for (const auto& e : entries_) {
      if (first_seen_frame_.find(e.ev) == first_seen_frame_.end()) {
        first_seen_frame_[e.ev] = frame;
      }
    }
  }

  int64_t event_age_frames(uint32_t ev_bit, int64_t frame) const noexcept {
    auto it = first_seen_frame_.find(ev_bit);
    if (it == first_seen_frame_.end()) return 0;
    return frame - it->second;
  }

  // Exact port of stock Events::create_alerts(event_types, callback_args)
  std::vector<Alert> create_alerts(uint32_t requested_event_types, const AlertContext& ctx) const {
    std::vector<Alert> out;
    auto push_alert = [&](const char* type, std::string t1, std::string t2,
                          AlertStatus st, AlertSize sz, AlertPriority prio,
                          uint32_t et_bit, int64_t dur_frames = 20) {
      out.push_back(Alert{type, std::move(t1), std::move(t2), st, sz, prio, et_bit, dur_frames});
    };

    // 1) Forward Collision Warning (Priority::Highest)
    if (has_event(ctrl_ev::kFcw) && (requested_event_types & (et::kPermanent | et::kWarning))) {
      push_alert("fcw", "BRAKE!", "Risk of Collision",
                 AlertStatus::Critical, AlertSize::Mid, AlertPriority::Highest, et::kPermanent, 20);
    }

    // 2) Relay Malfunction (CRITICAL FULL on ImmediateDisable, Permanent Mid otherwise)
    if (has_event(ctrl_ev::kRelayMalfunction)) {
      if (requested_event_types & et::kImmediateDisable) {
        push_alert("relayMalfunction/immediateDisable", "TAKE CONTROL IMMEDIATELY",
                   "Harness Malfunction", AlertStatus::Critical, AlertSize::Full,
                   AlertPriority::Highest, et::kImmediateDisable, 300);
      } else if (requested_event_types & et::kPermanent) {
        push_alert("relayMalfunction/permanent", "TAKE CONTROL IMMEDIATELY",
                   "Harness Malfunction", AlertStatus::Critical, AlertSize::Full,
                   AlertPriority::Highest, et::kPermanent, 20);
      }
    }

    // 3) Controls Mismatch (CRITICAL FULL — includes Panda safetyModel/safetyParam/RxChecks mismatch!)
    if (has_event(ctrl_ev::kControlsMismatch)) {
      if (requested_event_types & (et::kImmediateDisable | et::kPermanent | et::kNoEntry)) {
        push_alert("controlsMismatch", "TAKE CONTROL IMMEDIATELY", "Controls Mismatch",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest,
                   et::kImmediateDisable, 300);
      }
    }

    // 4) Overheat (CRITICAL MID)
    if (has_event(ctrl_ev::kOverheat) && ctx.dev) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "Device Temperature %.1f C", ctx.dev->max_temp_c);
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("overheat/softDisable", "TAKE CONTROL IMMEDIATELY", "System Overheated",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("overheat/permanent", "System Overheated", buf,
                   AlertStatus::Critical, AlertSize::Mid, AlertPriority::High, et::kPermanent, 20);
      }
    }

    // 5) USB Error (Panda USB comms broken — stock events.py:852)
    if (has_event(ctrl_ev::kUsbError)) {
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("usbError/softDisable", "TAKE CONTROL IMMEDIATELY", "USB Error: Reboot Your Device",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("usbError/permanent", "USB Error: Reboot Your Device", "",
                   AlertStatus::Normal, AlertSize::Small, AlertPriority::Mid, et::kPermanent, 20);
      }
    }

    // 6) Core Service Faults (SoftDisabling -> CRITICAL FULL; Disabled -> openpilot Unavailable)
    if (!ctx.core_services_healthy && !has_event(ctrl_ev::kOverheat) && !has_event(ctrl_ev::kUsbError)) {
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("coreFault/softDisable", "TAKE CONTROL IMMEDIATELY", ctx.primary_fault,
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("coreFault/noEntry", "openpilot Unavailable", ctx.primary_fault,
                   AlertStatus::Normal, AlertSize::Mid, AlertPriority::Mid, et::kNoEntry, 20);
      }
    }

    // 7) Calibration Invalid (CRITICAL MID — stock events.py:716)
    if (has_event(ctrl_ev::kCalibrationInvalid) && (requested_event_types & et::kPermanent)) {
      push_alert("calibrationInvalid", "Calibration Invalid", "Remount Device & Recalibrate",
                 AlertStatus::Critical, AlertSize::Mid, AlertPriority::Mid, et::kPermanent, 20);
    }

    // 8) CAN Bus Missing / CAN Error (stock events.py:862-880: Priority.LOW = 2, creation_delay = 1.0 s!)
    //    Overrides Calibration Incomplete (Priority.LOWEST = 0) after 1.0 s (100 ticks) when no car is connected!
    if (has_event(ctrl_ev::kCanBusMissing) && (requested_event_types & et::kPermanent)) {
      if (event_age_frames(ctrl_ev::kCanBusMissing, ctx.frame) >= 100) {
        push_alert("canBusMissing/permanent", "CAN Error: Check Connections",
                   "CAN Bus Disconnected: No Car Detected",
                   AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, et::kPermanent, 100);
      }
    } else if (has_event(ctrl_ev::kCanError) && (requested_event_types & et::kPermanent)) {
      if (event_age_frames(ctrl_ev::kCanError, ctx.frame) >= 100) {
        push_alert("canError/permanent", "CAN Error: Check Connections", "",
                   AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, et::kPermanent, 100);
      }
    }

    // 9) Lane change alerts (stock events.py)
    if (has_event(ctrl_ev::kLaneChangeBlocked) && (requested_event_types & et::kWarning)) {
      push_alert("laneChangeBlocked", "Car Detected in Blindspot", "",
                 AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Low, et::kWarning, 10);
    } else if (has_event(ctrl_ev::kPreLaneChangeLeft) && (requested_event_types & et::kWarning)) {
      push_alert("preLaneChangeLeft", "Steer Left to Start Lane Change Once Safe", "",
                 AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, et::kWarning, 10);
    } else if (has_event(ctrl_ev::kPreLaneChangeRight) && (requested_event_types & et::kWarning)) {
      push_alert("preLaneChangeRight", "Steer Right to Start Lane Change Once Safe", "",
                 AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, et::kWarning, 10);
    } else if (has_event(ctrl_ev::kLaneChange) && (requested_event_types & et::kWarning)) {
      push_alert("laneChange", "Changing Lanes", "",
                 AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, et::kWarning, 10);
    }

    // 10) Calibration / Recalibration Incomplete (Priority.LOWEST = 0 — stock events.py:244-250)
    if (ctx.calib && ctx.calib->valid &&
        (has_event(ctrl_ev::kCalibrationIncomplete) || has_event(ctrl_ev::kCalibrationRecalibrating)) &&
        (requested_event_types & et::kPermanent)) {
      const char* first = (ctx.calib->snap.status == LiveCalibrator::Status::Recalibrating)
                              ? "Recalibration"
                              : "Calibration";
      char t1[64], t2[64];
      std::snprintf(t1, sizeof(t1), "%s in Progress: %d%%", first, ctx.calib->snap.cal_perc);
      std::snprintf(t2, sizeof(t2), "Drive Above %s", ctx.is_metric ? "24 km/h" : "15 mph");
      push_alert("calibrationIncomplete", t1, t2,
                 AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lowest, et::kPermanent, 20);
    }

    return out;
  }

 private:
  struct Entry {
    uint32_t ev = 0;
    uint32_t et = 0;
  };
  uint32_t events_mask_ = 0;
  uint32_t types_mask_ = 0;
  std::vector<Entry> entries_;
  std::unordered_map<uint32_t, int64_t> first_seen_frame_;
};

// ---------------------------------------------------------------------------
// C++23 port of stock selfdrive/controls/controlsd.py + events.py + SafetyModel
// Enforces fail-closed core-service supervision AND Panda/CAN safety checks:
//  - Panda safetyModel / safetyParam / alternativeExperience / safetyRxChecksInvalid
//  - Panda relayMalfunction fault bit, USB error, CAN timeout / CAN error
//  - Exact stock AlertManager + Events creation_delay & priority arbitration
//  - Full closed-loop VehicleModel + LongControl + LatControl ready when enabled
// ---------------------------------------------------------------------------
class ControlsManager {
 public:
  static constexpr double kDtCtrl = 0.01;          // 100 Hz
  static constexpr int kSoftDisableTicks = 300;    // 3.0 s (stock SOFT_DISABLE_TIME = 3)
  static constexpr int kStartupGraceTicks = 500;   // 5.0 s (stock controlsd.py:345)
  static constexpr double kMinCoreFreqHz = 14.0;   // 0.7 * 20 Hz
  static constexpr double kMinFreeSpacePct = 7.0;  // stock controlsd.py:373
  static constexpr double kMaxMemoryPct = 90.0;    // stock controlsd.py:375
  static constexpr double kLdwMinSpeed = 31.0 * 0.44704;  // stock LDW_MIN_SPEED = 31 mph
  static constexpr double kLaneDepartureThreshold = 0.1;  // stock LANE_DEPARTURE_THRESHOLD
  static constexpr uint32_t kFaultRelayMalfunctionBit = 1u << 0;

  ControlsManager() { reset(); }

  void reset() noexcept {
    safety_.reset();  // Defaults to SafetyMode::NoOutput (Blank Vehicle)
    alert_mgr_.reset();
    events_.clear();
    state_ = ControlsState::Disabled;
    soft_disable_timer_ = 0;
    frame_ = 0;
    mismatch_counter_ = 0;
    can_rcv_timeout_counter_ = 0;
    can_rcv_cum_timeout_counter_ = 0;
    heartbeat_tick_accum_ = 0;
    prev_cruise_enabled_ = false;
    expected_safety_param_ = 0;
    expected_alt_experience_ = 0;
  }

  void set_vehicle_safety(SafetyMode mode, VehicleSafetyHooks* hooks = nullptr,
                          uint16_t safety_param = 0, uint16_t alt_exp = 0) noexcept {
    safety_.set_vehicle_hooks(mode, hooks);
    expected_safety_param_ = safety_param;
    expected_alt_experience_ = alt_exp;
    state_ = ControlsState::Disabled;
    soft_disable_timer_ = 0;
  }

  void skip_startup_grace() noexcept { frame_ = kStartupGraceTicks; }

  SafetyModel& safety() noexcept { return safety_; }
  const SafetyModel& safety() const noexcept { return safety_; }
  AlertManager& alert_manager() noexcept { return alert_mgr_; }
  Events& events() noexcept { return events_; }
  ControlsState state() const noexcept { return state_; }
  int soft_disable_timer_ticks() const noexcept { return soft_disable_timer_; }
  uint64_t can_error_counter() const noexcept { return can_rcv_cum_timeout_counter_; }

  ControlsStateMsg step(const CarStateMsg& cs,
                        const LiveCalibrationMsg& calib,
                        const DeviceStateMsg& dev,
                        const LateralPlanMsg& lat,
                        const LongitudinalPlanMsg& lon,
                        const ManagerStateMsg& mgr,
                        bool openpilot_enabled,
                        bool experimental_mode,
                        bool is_metric,
                        const ServiceHealthSnapshot& health = ServiceHealthSnapshot{},
                        const PandaStateMsg* panda_state = nullptr,
                        const LiveLocationKalmanMsg* loc = nullptr,
                        const LiveParametersMsg* live_params = nullptr) {
    ++frame_;
    const bool startup_done = (frame_ >= kStartupGraceTicks);

    // 1) Update SafetyModel vehicle pedal / cruise state (stock generic_rx_checks)
    safety_.update_vehicle_state(cs.cruise_enabled, cs.gas_pressed, cs.brake_pressed, !cs.standstill);

    // 2) Collect all active events & event type flags (exact stock controlsd.py::update_events)
    events_.clear();
    auto add_event = [&](uint32_t ev, uint32_t types) {
      events_.add(ev, types);
    };

    if (!openpilot_enabled) {
      add_event(ctrl_ev::kOpenpilotDisabled, et::kNoEntry | et::kImmediateDisable);
    }

    // Vehicle support intentionally blank -> SafetyMode::NoOutput / Silent refuses actuation
    if (safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
      add_event(ctrl_ev::kNoVehicleSupport, et::kNoEntry | et::kSoftDisable);
    }

    // Stock controlsd.py:323-337 — Panda safety & hardware fault verification!
    bool panda_safety_mismatch = false;
    if (panda_state != nullptr && panda_state->connected) {
      const uint8_t p_mode = panda_state->safety_model;
      const bool mode_is_ignored =
          (p_mode == static_cast<uint8_t>(SafetyMode::Silent) ||
           p_mode == static_cast<uint8_t>(SafetyMode::NoOutput));

      if (safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
        // When blank/unconfigured, Panda MUST be in SILENT or NO_OUTPUT (stock IGNORED_SAFETY_MODES)
        panda_safety_mismatch = !mode_is_ignored;
      } else {
        panda_safety_mismatch =
            (p_mode != static_cast<uint8_t>(safety_.mode())) ||
            (panda_state->safety_param != expected_safety_param_) ||
            (panda_state->alternative_experience != expected_alt_experience_);
      }

      if (panda_safety_mismatch || panda_state->safety_rx_checks_invalid) {
        add_event(ctrl_ev::kControlsMismatch, et::kNoEntry | et::kImmediateDisable);
      }
      if ((panda_state->faults_mask & kFaultRelayMalfunctionBit) != 0U) {
        add_event(ctrl_ev::kRelayMalfunction, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      }
      if (!panda_state->valid || !panda_state->comms_healthy || panda_state->bootstub) {
        add_event(ctrl_ev::kUsbError, et::kNoEntry | et::kSoftDisable | et::kPermanent);
      }
    }

    // Stock controlsd.py:361-368 — CAN Bus Missing & CAN Error checks!
    if (cs.can_timeout) {
      ++can_rcv_timeout_counter_;
      ++can_rcv_cum_timeout_counter_;
      if (cs.panda_connected || (panda_state && panda_state->connected)) {
        add_event(ctrl_ev::kCanBusMissing, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      } else if (!cs.can_valid) {
        add_event(ctrl_ev::kCanError, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      }
    } else if (!cs.can_valid) {
      can_rcv_timeout_counter_ = 0;
      add_event(ctrl_ev::kCanError, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
    } else {
      can_rcv_timeout_counter_ = 0;
    }

    // Core managed thread check (stock controlsd.py:343-349 processNotRunning)
    bool any_proc_down = !mgr.all_critical_running;
    if (!any_proc_down) {
      for (const auto& p : mgr.processes) {
        if (p.should_be_running && (!p.running || !p.watchdog_ok)) {
          any_proc_down = true;
          break;
        }
      }
    }
    if (startup_done && any_proc_down) {
      add_event(ctrl_ev::kProcessNotRunning, et::kNoEntry | et::kSoftDisable);
    }

    // Core service liveness & frequency checks (stock controlsd.py:350-388)
    if (startup_done) {
      if (!health.camera_alive) {
        add_event(ctrl_ev::kCameraMalfunction, et::kNoEntry | et::kSoftDisable);
      } else if (health.camera_hz > 0.0 && health.camera_hz < kMinCoreFreqHz) {
        add_event(ctrl_ev::kCameraFrameRate, et::kNoEntry | et::kSoftDisable);
      }

      if (!health.intrinsic_calib_active) {
        const bool core_alive = health.model_alive && health.calibration_alive &&
                                health.radar_alive && health.lateral_plan_alive &&
                                health.longitudinal_plan_alive && health.device_state_alive;
        if (!core_alive) {
          add_event(ctrl_ev::kCommIssue, et::kNoEntry | et::kSoftDisable);
        } else {
          const bool freq_bad = (health.model_hz < kMinCoreFreqHz) ||
                                (health.radar_hz < kMinCoreFreqHz) ||
                                (health.lateral_plan_hz < kMinCoreFreqHz) ||
                                (health.longitudinal_plan_hz < kMinCoreFreqHz);
          if (freq_bad) {
            add_event(ctrl_ev::kCommIssueAvgFreq, et::kNoEntry | et::kSoftDisable);
          }
        }
        if (lat.valid && !lat.mpc_solution_valid) {
          add_event(ctrl_ev::kPlannerError, et::kNoEntry | et::kSoftDisable);
        }
      }

      if (!health.imu_alive) {
        add_event(ctrl_ev::kSensorDataInvalid, et::kNoEntry | et::kSoftDisable);
      }

      // Stock controlsd.py:390-401 — locationd & paramsd checks
      if (loc != nullptr && loc->valid) {
        if (!loc->posenet_ok) {
          add_event(ctrl_ev::kPosenetInvalid, et::kNoEntry | et::kSoftDisable);
        }
        if (!loc->device_stable) {
          add_event(ctrl_ev::kDeviceFalling, et::kNoEntry | et::kSoftDisable);
        }
        if (!loc->sensors_ok && !(live_params && live_params->sensor_valid)) {
          add_event(ctrl_ev::kSensorDataInvalid, et::kNoEntry | et::kSoftDisable);
        }
      }
      if (live_params != nullptr && !live_params->valid && cs.can_valid) {
        add_event(ctrl_ev::kVehicleModelInvalid, et::kNoEntry | et::kSoftDisable);
      }
    }

    // Device health checks (stock controlsd.py:371-378)
    if (dev.thermal_status >= ThermalStatus::Red) {
      add_event(ctrl_ev::kOverheat, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }
    if (dev.free_space_percent < kMinFreeSpacePct) {
      add_event(ctrl_ev::kOutOfSpace, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }
    if (dev.memory_usage_percent > kMaxMemoryPct) {
      add_event(ctrl_ev::kLowMemory, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }

    // Calibration checks (stock controlsd.py:296-307)
    if (calib.valid) {
      if (calib.snap.status == LiveCalibrator::Status::Invalid) {
        add_event(ctrl_ev::kCalibrationInvalid, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      } else if (calib.snap.status == LiveCalibrator::Status::Recalibrating) {
        add_event(ctrl_ev::kCalibrationRecalibrating, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      } else if (calib.snap.status != LiveCalibrator::Status::Calibrated) {
        add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      }
    } else if (startup_done) {
      add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
    }

    // Lane change alerts (stock controlsd.py:309-321)
    if (lat.valid) {
      if (lat.lane_change_state == LaneChangeState::PreLaneChange) {
        if ((cs.left_blindspot && lat.lane_change_direction == LaneChangeDirection::Left) ||
            (cs.right_blindspot && lat.lane_change_direction == LaneChangeDirection::Right)) {
          add_event(ctrl_ev::kLaneChangeBlocked, et::kWarning);
        } else if (lat.lane_change_direction == LaneChangeDirection::Left) {
          add_event(ctrl_ev::kPreLaneChangeLeft, et::kWarning);
        } else if (lat.lane_change_direction == LaneChangeDirection::Right) {
          add_event(ctrl_ev::kPreLaneChangeRight, et::kWarning);
        }
      } else if (lat.lane_change_state == LaneChangeState::LaneChangeStarting ||
                 lat.lane_change_state == LaneChangeState::LaneChangeFinishing) {
        add_event(ctrl_ev::kLaneChange, et::kWarning);
      }
    }

    // Forward collision warning
    if (lon.valid && lon.fcw) {
      add_event(ctrl_ev::kFcw, et::kPermanent | et::kWarning);
    }

    // Local software SafetyModel relay malfunction check
    if (safety_.relay_malfunction()) {
      add_event(ctrl_ev::kRelayMalfunction, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
    }

    const bool core_services_healthy = ((events_.events_mask() & ctrl_ev::kCoreServiceFaultMask) == 0);

    // 1 Hz SafetyModel heartbeat watchdog: only feed heartbeat when core services are healthy!
    if (++heartbeat_tick_accum_ >= 100) {
      heartbeat_tick_accum_ = 0;
      if (core_services_healthy) {
        safety_.feed_heartbeat();
      } else {
        safety_.heartbeat_1hz_tick();
      }
    }

    if (!core_services_healthy && state_ == ControlsState::Disabled) {
      safety_.force_disallow();
    }

    // Driver pedal & cruise enable events
    if (cs.brake_pressed) {
      add_event(ctrl_ev::kPedalPressed, et::kNoEntry | et::kUserDisable);
    }
    if (cs.steering_pressed) {
      add_event(ctrl_ev::kSteerOverride, et::kOverrideLateral);
    }
    if (cs.gas_pressed) {
      add_event(ctrl_ev::kGasOverride, et::kOverrideLongitudinal);
    }
    if (cs.cruise_enabled && !prev_cruise_enabled_) {
      add_event(ctrl_ev::kButtonEnable, et::kEnable);
    }
    prev_cruise_enabled_ = cs.cruise_enabled;

    // Hardware + software controls_allowed agreement check (stock controlsd.py:474-483)
    const bool was_enabled = (state_ != ControlsState::Disabled);
    const bool hw_controls_allowed =
        (panda_state && panda_state->connected)
            ? (panda_state->controls_allowed && safety_.controls_allowed())
            : safety_.controls_allowed();
    if (was_enabled && !hw_controls_allowed) {
      ++mismatch_counter_;
      if (mismatch_counter_ >= 2 && state_ != ControlsState::SoftDisabling) {
        add_event(ctrl_ev::kControlsMismatch, et::kImmediateDisable);
      }
    } else {
      mismatch_counter_ = 0;
    }

    // 3) Exact stock 5-state machine transition (controlsd.py:451-530)
    const bool enabled_now = (state_ != ControlsState::Disabled);
    const bool can_enable = !events_.contains(et::kNoEntry);

    if (enabled_now) {
      if (events_.contains(et::kUserDisable) || events_.contains(et::kImmediateDisable)) {
        state_ = ControlsState::Disabled;
        soft_disable_timer_ = 0;
        safety_.force_disallow();
      } else if (state_ == ControlsState::Enabled) {
        if (events_.contains(et::kSoftDisable)) {
          state_ = ControlsState::SoftDisabling;
          soft_disable_timer_ = kSoftDisableTicks;
        } else if (events_.contains(et::kOverrideLateral) || events_.contains(et::kOverrideLongitudinal)) {
          state_ = ControlsState::Overriding;
        }
      } else if (state_ == ControlsState::SoftDisabling) {
        if (!events_.contains(et::kSoftDisable)) {
          state_ = ControlsState::Enabled;
          soft_disable_timer_ = 0;
        } else if (soft_disable_timer_ > 0) {
          --soft_disable_timer_;
        } else {
          state_ = ControlsState::Disabled;
          safety_.force_disallow();
        }
      } else if (state_ == ControlsState::Overriding) {
        if (events_.contains(et::kSoftDisable)) {
          state_ = ControlsState::SoftDisabling;
          soft_disable_timer_ = kSoftDisableTicks;
        } else if (!events_.contains(et::kOverrideLateral) && !events_.contains(et::kOverrideLongitudinal)) {
          state_ = ControlsState::Enabled;
        }
      } else if (state_ == ControlsState::PreEnabled) {
        if (!events_.contains(et::kPreEnable)) {
          state_ = ControlsState::Enabled;
        }
      }
    } else {
      if (events_.contains(et::kEnable) && can_enable) {
        if (events_.contains(et::kPreEnable)) {
          state_ = ControlsState::PreEnabled;
        } else {
          state_ = ControlsState::Enabled;
        }
      }
    }

    // 4) Build ControlsStateMsg
    ControlsStateMsg out{};
    out.state = state_;
    out.enabled = (state_ != ControlsState::Disabled);
    out.active = (state_ == ControlsState::Enabled ||
                  state_ == ControlsState::SoftDisabling ||
                  state_ == ControlsState::Overriding);
    out.engageable = can_enable;
    out.controls_allowed = hw_controls_allowed && core_services_healthy && (state_ != ControlsState::Disabled);
    out.core_services_healthy = core_services_healthy;
    out.panda_safety_mismatch = panda_safety_mismatch;
    out.active_events_mask = events_.events_mask();
    out.can_error_counter = can_rcv_cum_timeout_counter_;
    out.soft_disable_timer_s = static_cast<double>(soft_disable_timer_) * kDtCtrl;
    out.experimental_mode = experimental_mode;
    out.v_cruise_kph = cs.cruise_available ? (cs.cruise_speed_ms * 3.6) : 255.0;
    out.curvature = lat.valid ? static_cast<double>(lat.curvatures[0]) : 0.0;
    out.safety_mode_name = safety_.vehicle_hook_name();
    out.fault_summary = primary_core_fault_name(events_.events_mask());
    out.valid = true;

    // 5) Exact stock Events::create_alerts + AlertManager::process_alerts arbitration!
    const int64_t f_now = static_cast<int64_t>(frame_);
    events_.update_creation_timers(f_now);

    uint32_t req_et = et::kPermanent | et::kWarning | et::kNoEntry;
    if (state_ == ControlsState::SoftDisabling) req_et |= et::kSoftDisable;
    if (events_.contains(et::kImmediateDisable)) req_et |= et::kImmediateDisable;

    Events::AlertContext actx{};
    actx.state = state_;
    actx.core_services_healthy = core_services_healthy;
    actx.calib = &calib;
    actx.dev = &dev;
    actx.is_metric = is_metric;
    actx.primary_fault = out.fault_summary.c_str();
    actx.frame = f_now;

    // Clear stale alerts cleanly when their underlying events resolve
    alert_mgr_.reset();
    auto alerts = events_.create_alerts(req_et, actx);
    alert_mgr_.add_many(f_now, alerts);
    if (auto active_alert = alert_mgr_.process_alerts(f_now, 0u)) {
      out.alert_status = active_alert->alert_status;
      out.alert_size = active_alert->alert_size;
      out.alert_text1 = active_alert->alert_text_1;
      out.alert_text2 = active_alert->alert_text_2;
    } else {
      out.alert_status = AlertStatus::Normal;
      out.alert_size = AlertSize::None;
    }
    return out;
  }

 private:
  static const char* primary_core_fault_name(uint32_t ev) noexcept {
    if (ev & ctrl_ev::kRelayMalfunction) return "Harness Malfunction";
    if (ev & ctrl_ev::kUsbError) return "USB Error: Reboot Your Device";
    if (ev & ctrl_ev::kProcessNotRunning) return "Process Not Running";
    if (ev & ctrl_ev::kCameraMalfunction) return "Camera Malfunction";
    if (ev & ctrl_ev::kCameraFrameRate) return "Camera Frame Rate Low";
    if (ev & ctrl_ev::kCommIssue) return "Communication Issue between Processes";
    if (ev & ctrl_ev::kCommIssueAvgFreq) return "Low Communication Rate between Processes";
    if (ev & ctrl_ev::kPlannerError) return "Planner Solution Error";
    if (ev & ctrl_ev::kSensorDataInvalid) return "No Data from Device Sensors";
    if (ev & ctrl_ev::kOverheat) return "System Overheated";
    if (ev & ctrl_ev::kOutOfSpace) return "Out of Storage";
    if (ev & ctrl_ev::kLowMemory) return "Low Memory";
    return "OK";
  }

  SafetyModel safety_{};
  AlertManager alert_mgr_{};
  Events events_{};
  ControlsState state_ = ControlsState::Disabled;
  int soft_disable_timer_ = 0;
  uint64_t frame_ = 0;
  int mismatch_counter_ = 0;
  int can_rcv_timeout_counter_ = 0;
  uint64_t can_rcv_cum_timeout_counter_ = 0;
  int heartbeat_tick_accum_ = 0;
  bool prev_cruise_enabled_ = false;
  uint16_t expected_safety_param_ = 0;
  uint16_t expected_alt_experience_ = 0;
};

}  // namespace lp
