#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>

#include "alert_manager.hpp"
#include "safety_model.hpp"
#include "service_bus.hpp"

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

inline constexpr uint32_t kCoreServiceFaultMask =
    kProcessNotRunning | kCameraMalfunction | kCameraFrameRate |
    kCommIssue | kCommIssueAvgFreq | kPlannerError | kSensorDataInvalid |
    kOverheat | kOutOfSpace | kLowMemory | kRelayMalfunction;
}  // namespace ctrl_ev

// ---------------------------------------------------------------------------
// C++23 port of stock selfdrive/controls/controlsd.py + events.py + SafetyModel
// Enforces fail-closed core-service supervision: if ANY core service breaks,
// stalls, drops below min Hz, or fails safety checks, openpilot refuses to run
// (NO_ENTRY) and immediately disengages active sessions (SOFT/IMMEDIATE_DISABLE)
// while forcing SafetyModel::controls_allowed = false!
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

  ControlsManager() { reset(); }

  void reset() noexcept {
    safety_.reset();  // Defaults to SafetyMode::NoOutput (Blank Vehicle)
    alert_mgr_.reset();
    state_ = ControlsState::Disabled;
    soft_disable_timer_ = 0;
    frame_ = 0;
    mismatch_counter_ = 0;
    heartbeat_tick_accum_ = 0;
    prev_cruise_enabled_ = false;
  }

  // Optional hook setter for future vehicle ports or unit tests (defaults to blank NoOutput)
  void set_vehicle_safety(SafetyMode mode, VehicleSafetyHooks* hooks = nullptr) noexcept {
    safety_.set_vehicle_hooks(mode, hooks);
    state_ = ControlsState::Disabled;
    soft_disable_timer_ = 0;
  }

  void skip_startup_grace() noexcept { frame_ = kStartupGraceTicks; }

  SafetyModel& safety() noexcept { return safety_; }
  const SafetyModel& safety() const noexcept { return safety_; }
  AlertManager& alert_manager() noexcept { return alert_mgr_; }
  ControlsState state() const noexcept { return state_; }
  int soft_disable_timer_ticks() const noexcept { return soft_disable_timer_; }

  ControlsStateMsg step(const CarStateMsg& cs,
                        const LiveCalibrationMsg& calib,
                        const DeviceStateMsg& dev,
                        const LateralPlanMsg& lat,
                        const LongitudinalPlanMsg& lon,
                        const ManagerStateMsg& mgr,
                        bool openpilot_enabled,
                        bool experimental_mode,
                        bool is_metric,
                        const ServiceHealthSnapshot& health = ServiceHealthSnapshot{}) {
    ++frame_;
    const bool startup_done = (frame_ >= kStartupGraceTicks);

    // 1) Update SafetyModel vehicle pedal / cruise state (stock generic_rx_checks)
    safety_.update_vehicle_state(cs.cruise_enabled, cs.gas_pressed, cs.brake_pressed, !cs.standstill);

    // 2) Collect all active events & event type flags (exact stock controlsd.py::update_events)
    uint32_t events = 0;
    uint32_t event_types = 0;
    auto add_event = [&](uint32_t ev, uint32_t types) {
      events |= ev;
      event_types |= types;
    };

    if (!openpilot_enabled) {
      add_event(ctrl_ev::kOpenpilotDisabled, et::kNoEntry | et::kImmediateDisable);
    }

    // Vehicle support intentionally blank -> SafetyMode::NoOutput / Silent refuses actuation
    if (safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
      add_event(ctrl_ev::kNoVehicleSupport, et::kNoEntry | et::kSoftDisable);
    }
    if (!cs.can_valid) {
      add_event(ctrl_ev::kCanError, et::kNoEntry | et::kImmediateDisable);
    }

    // Core managed thread check (stock controlsd.py:349 processNotRunning)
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

    // Core service liveness & frequency checks (stock controlsd.py:353-369)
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
    }

    // Device health checks (stock controlsd.py:371-378)
    if (dev.thermal_status >= ThermalStatus::Red) {
      add_event(ctrl_ev::kOverheat, et::kNoEntry | et::kSoftDisable);
    }
    if (dev.free_space_percent < kMinFreeSpacePct) {
      add_event(ctrl_ev::kOutOfSpace, et::kNoEntry | et::kSoftDisable);
    }
    if (dev.memory_usage_percent > kMaxMemoryPct) {
      add_event(ctrl_ev::kLowMemory, et::kNoEntry | et::kSoftDisable);
    }

    // Calibration checks (stock controlsd.py:380-387)
    if (calib.valid) {
      if (calib.snap.status == LiveCalibrator::Status::Invalid) {
        add_event(ctrl_ev::kCalibrationInvalid, et::kNoEntry | et::kImmediateDisable);
      } else if (calib.snap.status == LiveCalibrator::Status::Recalibrating) {
        add_event(ctrl_ev::kCalibrationRecalibrating, et::kNoEntry | et::kImmediateDisable);
      } else if (calib.snap.status != LiveCalibrator::Status::Calibrated) {
        add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable);
      }
    } else if (startup_done) {
      add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable);
    }

    // Forward collision warning
    if (lon.valid && lon.fcw) {
      add_event(ctrl_ev::kFcw, et::kPermanent | et::kWarning);
    }

    // Safety relay malfunction & controls mismatch (stock controlsd.py:397-405)
    if (safety_.relay_malfunction()) {
      add_event(ctrl_ev::kRelayMalfunction, et::kNoEntry | et::kImmediateDisable);
    }

    const bool core_services_healthy = ((events & ctrl_ev::kCoreServiceFaultMask) == 0);

    // 1 Hz SafetyModel heartbeat watchdog: only feed heartbeat when core services are healthy!
    if (++heartbeat_tick_accum_ >= 100) {
      heartbeat_tick_accum_ = 0;
      if (core_services_healthy) {
        safety_.feed_heartbeat();
      } else {
        safety_.heartbeat_1hz_tick();
      }
    }

    // Fail-closed gate: when Disabled or on immediate-disable fault, force safety_ disallow immediately.
    // While in SoftDisabling, actuation is gated off via out.controls_allowed below AND the 1 Hz
    // SafetyModel heartbeat is withheld so Panda/SafetyModel also times out in 2s if fault persists!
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

    const bool was_enabled = (state_ != ControlsState::Disabled);
    if (was_enabled && !safety_.controls_allowed()) {
      ++mismatch_counter_;
      if (mismatch_counter_ >= 2 && state_ != ControlsState::SoftDisabling) {
        add_event(ctrl_ev::kControlsMismatch, et::kImmediateDisable);
      }
    } else {
      mismatch_counter_ = 0;
    }

    // 3) Exact stock 5-state machine transition (controlsd.py:451-530)
    const bool enabled_now = (state_ != ControlsState::Disabled);
    const bool can_enable = ((event_types & et::kNoEntry) == 0);

    if (enabled_now) {
      if ((event_types & et::kUserDisable) || (event_types & et::kImmediateDisable)) {
        state_ = ControlsState::Disabled;
        soft_disable_timer_ = 0;
        safety_.force_disallow();
      } else if (state_ == ControlsState::Enabled) {
        if (event_types & et::kSoftDisable) {
          state_ = ControlsState::SoftDisabling;
          soft_disable_timer_ = kSoftDisableTicks;
        } else if ((event_types & et::kOverrideLateral) || (event_types & et::kOverrideLongitudinal)) {
          state_ = ControlsState::Overriding;
        }
      } else if (state_ == ControlsState::SoftDisabling) {
        if ((event_types & et::kSoftDisable) == 0) {
          state_ = ControlsState::Enabled;
          soft_disable_timer_ = 0;
        } else if (soft_disable_timer_ > 0) {
          --soft_disable_timer_;
        } else {
          state_ = ControlsState::Disabled;
          safety_.force_disallow();
        }
      } else if (state_ == ControlsState::Overriding) {
        if (event_types & et::kSoftDisable) {
          state_ = ControlsState::SoftDisabling;
          soft_disable_timer_ = kSoftDisableTicks;
        } else if (((event_types & et::kOverrideLateral) == 0) &&
                   ((event_types & et::kOverrideLongitudinal) == 0)) {
          state_ = ControlsState::Enabled;
        }
      } else if (state_ == ControlsState::PreEnabled) {
        if ((event_types & et::kPreEnable) == 0) {
          state_ = ControlsState::Enabled;
        }
      }
    } else {
      // Currently Disabled
      if ((event_types & et::kEnable) && can_enable) {
        if (event_types & et::kPreEnable) {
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
    out.controls_allowed = safety_.controls_allowed() && core_services_healthy && (state_ != ControlsState::Disabled);
    out.core_services_healthy = core_services_healthy;
    out.active_events_mask = events;
    out.soft_disable_timer_s = static_cast<double>(soft_disable_timer_) * kDtCtrl;
    out.experimental_mode = experimental_mode;
    out.v_cruise_kph = cs.cruise_available ? (cs.cruise_speed_ms * 3.6) : 255.0;
    out.curvature = lat.valid ? static_cast<double>(lat.curvatures[0]) : 0.0;
    out.safety_mode_name = safety_.vehicle_hook_name();
    out.fault_summary = primary_core_fault_name(events);
    out.valid = true;

    // 5) Exact stock alert priority arbitration (highest priority wins)
    // Priority 1: Forward Collision Warning (CRITICAL, MID)
    if (events & ctrl_ev::kFcw) {
      out.alert_status = AlertStatus::Critical;
      out.alert_size = AlertSize::Mid;
      out.alert_text1 = "BRAKE!";
      out.alert_text2 = "Risk of Collision";
      return out;
    }

    // Priority 2: Safety Relay Malfunction / Controls Mismatch (CRITICAL, FULL)
    if (events & ctrl_ev::kRelayMalfunction) {
      out.alert_status = AlertStatus::Critical;
      out.alert_size = AlertSize::Full;
      out.alert_text1 = "TAKE CONTROL IMMEDIATELY";
      out.alert_text2 = "Harness Malfunction";
      return out;
    }
    if (events & ctrl_ev::kControlsMismatch) {
      out.alert_status = AlertStatus::Critical;
      out.alert_size = AlertSize::Full;
      out.alert_text1 = "TAKE CONTROL IMMEDIATELY";
      out.alert_text2 = "Controls Mismatch";
      return out;
    }

    // Priority 3: Core Service Break / Thermal / Memory / Disk Failure (fail-closed!)
    if (!core_services_healthy) {
      if (state_ == ControlsState::SoftDisabling) {
        out.alert_status = AlertStatus::Critical;
        out.alert_size = AlertSize::Full;
        out.alert_text1 = "TAKE CONTROL IMMEDIATELY";
        out.alert_text2 = out.fault_summary;
        return out;
      }
      if (events & ctrl_ev::kOverheat) {
        out.alert_status = AlertStatus::Critical;
        out.alert_size = AlertSize::Mid;
        out.alert_text1 = "System Overheated";
        char buf[64];
        std::snprintf(buf, sizeof(buf), "Device Temperature %.1f C", dev.max_temp_c);
        out.alert_text2 = buf;
        return out;
      }
      // Stock NoEntryAlert for broken core service when disabled
      out.alert_status = AlertStatus::Normal;
      out.alert_size = AlertSize::Mid;
      out.alert_text1 = "openpilot Unavailable";
      out.alert_text2 = out.fault_summary;
      return out;
    }

    // Priority 4: Calibration Invalid (CRITICAL, MID — stock events.py:716)
    if (events & ctrl_ev::kCalibrationInvalid) {
      out.alert_status = AlertStatus::Critical;
      out.alert_size = AlertSize::Mid;
      out.alert_text1 = "Calibration Invalid";
      out.alert_text2 = "Remount Device & Recalibrate";
      return out;
    }

    // Priority 5: Calibration / Recalibration Incomplete (NORMAL, MID — stock events.py:244-250)
    if (calib.valid && (events & (ctrl_ev::kCalibrationIncomplete | ctrl_ev::kCalibrationRecalibrating))) {
      out.alert_status = AlertStatus::Normal;
      out.alert_size = AlertSize::Mid;
      const char* first = (calib.snap.status == LiveCalibrator::Status::Recalibrating)
                              ? "Recalibration"
                              : "Calibration";
      char t1[64], t2[64];
      std::snprintf(t1, sizeof(t1), "%s in Progress: %d%%", first, calib.snap.cal_perc);
      std::snprintf(t2, sizeof(t2), "Drive Above %s", is_metric ? "24 km/h" : "15 mph");
      out.alert_text1 = t1;
      out.alert_text2 = t2;
      return out;
    }

    out.alert_status = AlertStatus::Normal;
    out.alert_size = AlertSize::None;
    return out;
  }

 private:
  static const char* primary_core_fault_name(uint32_t ev) noexcept {
    if (ev & ctrl_ev::kRelayMalfunction) return "Harness Malfunction";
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
  ControlsState state_ = ControlsState::Disabled;
  int soft_disable_timer_ = 0;
  uint64_t frame_ = 0;
  int mismatch_counter_ = 0;
  int heartbeat_tick_accum_ = 0;
  bool prev_cruise_enabled_ = false;
};

}  // namespace lp
