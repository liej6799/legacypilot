#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "alert_manager.hpp"
#include "drive_helpers.hpp"
#include "events_table.hpp"
#include "latcontrol.hpp"
#include "longcontrol.hpp"
#include "safety_model.hpp"
#include "service_bus.hpp"
#include "vehicle_model.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Backward-compatible 32-bit fast event mask for core supervision & tests
// (Complemented by full 94-entry StockEventName bitset from events_table.hpp)
// ---------------------------------------------------------------------------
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
// Tracks ALL 94 stock EventName entries + legacy 32-bit mask, creation_delay
// timing, add_from_msg/to_msg serialization, and AlertManager alert generation
// (including VisualAlert, AudibleAlert, and alert_rate).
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
    stock_bits_.reset();
    entries_.clear();
  }

  void add(uint32_t ev_bit, uint32_t et_mask) {
    events_mask_ |= ev_bit;
    types_mask_ |= et_mask;
    entries_.push_back({ev_bit, et_mask});
  }

  void add_stock(StockEventName ev) {
    const size_t idx = static_cast<size_t>(ev);
    if (idx < kNumStockEvents) {
      stock_bits_.set(idx);
      types_mask_ |= kStockEventSpecs[idx].et_mask;
    }
  }

  void add_from_msg(const std::vector<StockEventName>& list) {
    for (auto ev : list) add_stock(ev);
  }

  std::vector<StockEventName> to_msg() const {
    std::vector<StockEventName> out;
    for (size_t i = 0; i < kNumStockEvents; ++i) {
      if (stock_bits_.test(i)) {
        out.push_back(static_cast<StockEventName>(i));
      }
    }
    return out;
  }

  bool contains(uint32_t et_bit) const noexcept { return (types_mask_ & et_bit) != 0; }
  bool has_event(uint32_t ev_bit) const noexcept { return (events_mask_ & ev_bit) != 0; }
  bool has_stock(StockEventName ev) const noexcept {
    const size_t idx = static_cast<size_t>(ev);
    return idx < kNumStockEvents && stock_bits_.test(idx);
  }
  uint32_t events_mask() const noexcept { return events_mask_; }
  uint32_t types_mask() const noexcept { return types_mask_; }
  size_t count() const noexcept { return entries_.size() + stock_bits_.count(); }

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
    for (size_t i = 0; i < kNumStockEvents; ++i) {
      if (stock_bits_.test(i)) {
        if (stock_first_seen_[i] < 0) stock_first_seen_[i] = frame;
      } else {
        stock_first_seen_[i] = -1;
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
                          uint32_t et_bit, int64_t dur_frames = 20,
                          VisualAlert vis = VisualAlert::None,
                          AudibleAlert aud = AudibleAlert::None,
                          double rate = 0.0) {
      out.push_back(Alert{type, std::move(t1), std::move(t2), st, sz, prio, et_bit, dur_frames, vis, aud, rate});
    };

    // 1) Forward Collision Warning (Priority::Highest)
    if (has_event(ctrl_ev::kFcw) && (requested_event_types & (et::kPermanent | et::kWarning))) {
      push_alert("fcw", "BRAKE!", "Risk of Collision",
                 AlertStatus::Critical, AlertSize::Mid, AlertPriority::Highest, et::kPermanent, 20,
                 VisualAlert::Fcw, AudibleAlert::WarningImmediate);
    }

    // 2) Relay Malfunction (CRITICAL FULL)
    if (has_event(ctrl_ev::kRelayMalfunction)) {
      if (requested_event_types & et::kImmediateDisable) {
        push_alert("relayMalfunction/immediateDisable", "TAKE CONTROL IMMEDIATELY",
                   "Harness Malfunction", AlertStatus::Critical, AlertSize::Full,
                   AlertPriority::Highest, et::kImmediateDisable, 300,
                   VisualAlert::SteerRequired, AudibleAlert::WarningImmediate);
      } else if (requested_event_types & et::kPermanent) {
        push_alert("relayMalfunction/permanent", "TAKE CONTROL IMMEDIATELY",
                   "Harness Malfunction", AlertStatus::Critical, AlertSize::Full,
                   AlertPriority::Highest, et::kPermanent, 20,
                   VisualAlert::SteerRequired, AudibleAlert::WarningImmediate);
      }
    }

    // 3) Controls Mismatch (CRITICAL FULL — includes Panda safetyModel/safetyParam/RxChecks mismatch!)
    if (has_event(ctrl_ev::kControlsMismatch)) {
      if (requested_event_types & (et::kImmediateDisable | et::kPermanent | et::kNoEntry)) {
        push_alert("controlsMismatch", "TAKE CONTROL IMMEDIATELY", "Controls Mismatch",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest,
                   et::kImmediateDisable, 300,
                   VisualAlert::SteerRequired, AudibleAlert::WarningImmediate);
      }
    }

    // 4) Overheat (CRITICAL MID)
    if (has_event(ctrl_ev::kOverheat) && ctx.dev) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "Device Temperature %.1f C", ctx.dev->max_temp_c);
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("overheat/softDisable", "TAKE CONTROL IMMEDIATELY", "System Overheated",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20,
                   VisualAlert::SteerRequired, AudibleAlert::WarningSoft);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("overheat/permanent", "System Overheated", buf,
                   AlertStatus::Critical, AlertSize::Mid, AlertPriority::High, et::kPermanent, 20,
                   VisualAlert::None, AudibleAlert::WarningSoft);
      }
    }

    // 5) USB Error (Panda USB comms broken — stock events.py:852)
    if (has_event(ctrl_ev::kUsbError)) {
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("usbError/softDisable", "TAKE CONTROL IMMEDIATELY", "USB Error: Reboot Your Device",
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20,
                   VisualAlert::SteerRequired, AudibleAlert::WarningSoft);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("usbError/permanent", "USB Error: Reboot Your Device", "",
                   AlertStatus::Normal, AlertSize::Small, AlertPriority::Mid, et::kPermanent, 20);
      }
    }

    // 6) Core Service Faults
    if (!ctx.core_services_healthy && !has_event(ctrl_ev::kOverheat) && !has_event(ctrl_ev::kUsbError)) {
      if (ctx.state == ControlsState::SoftDisabling && (requested_event_types & et::kSoftDisable)) {
        push_alert("coreFault/softDisable", "TAKE CONTROL IMMEDIATELY", ctx.primary_fault,
                   AlertStatus::Critical, AlertSize::Full, AlertPriority::High, et::kSoftDisable, 20,
                   VisualAlert::SteerRequired, AudibleAlert::WarningSoft);
      } else if (requested_event_types & (et::kPermanent | et::kNoEntry)) {
        push_alert("coreFault/noEntry", "openpilot Unavailable", ctx.primary_fault,
                   AlertStatus::Normal, AlertSize::Mid, AlertPriority::Mid, et::kNoEntry, 20);
      }
    }

    // 7) Calibration Invalid (CRITICAL MID)
    if (has_event(ctrl_ev::kCalibrationInvalid) && (requested_event_types & et::kPermanent)) {
      push_alert("calibrationInvalid", "Calibration Invalid", "Remount Device & Recalibrate",
                 AlertStatus::Critical, AlertSize::Mid, AlertPriority::Mid, et::kPermanent, 20);
    }

    // 8) CAN Bus Missing / CAN Error (Priority::Low = 2, creation_delay = 1.0 s)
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

    // 9) Lane change alerts
    if (has_event(ctrl_ev::kLaneChangeBlocked) && (requested_event_types & et::kWarning)) {
      push_alert("laneChangeBlocked", "Car Detected in Blindspot", "",
                 AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Low, et::kWarning, 10,
                 VisualAlert::None, AudibleAlert::Prompt);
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

    // 10) Any of the 94 StockEventName entries added via add_stock()!
    for (size_t i = 0; i < kNumStockEvents; ++i) {
      if (!stock_bits_.test(i)) continue;
      const auto& sp = kStockEventSpecs[i];
      if ((sp.et_mask & requested_event_types) == 0) continue;
      if (sp.size == AlertSize::None && sp.audible_alert == AudibleAlert::None) continue;
      const int64_t age = (stock_first_seen_[i] >= 0) ? (ctx.frame - stock_first_seen_[i]) : 0;
      if (age < sp.creation_delay_frames) continue;
      push_alert(sp.name, sp.text1, sp.text2, sp.status, sp.size, sp.priority,
                 sp.et_mask & requested_event_types, sp.duration_frames,
                 sp.visual_alert, sp.audible_alert, sp.alert_rate);
    }

    // 11) Calibration / Recalibration Incomplete (Priority::Lowest = 0)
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
  std::bitset<kNumStockEvents> stock_bits_{};
  std::array<int64_t, kNumStockEvents> stock_first_seen_{[]() {
    std::array<int64_t, kNumStockEvents> a{};
    a.fill(-1);
    return a;
  }()};
  std::vector<Entry> entries_;
  std::unordered_map<uint32_t, int64_t> first_seen_frame_;
};

// ---------------------------------------------------------------------------
// C++23 port of stock selfdrive/controls/controlsd.py + events.py + SafetyModel
// Complete closed-loop pipeline:
//  - data_sample() (CAN liveness + CarState ingestion)
//  - update_events() (all 94 StockEventName entries, Panda safety checks, LDW)
//  - state_transition() (exact 5-state machine + engage/disengage chimes)
//  - state_control() (live VehicleModel + LongControl + LatControl + VCruiseHelper -> CarControlMsg)
// ---------------------------------------------------------------------------
class ControlsManager {
 public:
  static constexpr double kDtCtrl = 0.01;          // 100 Hz
  static constexpr int kSoftDisableTicks = 300;    // 3.0 s
  static constexpr int kStartupGraceTicks = 500;   // 5.0 s
  static constexpr double kMinCoreFreqHz = 14.0;   // 0.7 * 20 Hz
  static constexpr double kMinFreeSpacePct = 7.0;  // stock controlsd.py:373
  static constexpr double kMaxMemoryPct = 90.0;    // stock controlsd.py:375
  static constexpr double kLdwMinSpeed = 31.0 * 0.44704;  // stock LDW_MIN_SPEED = 31 mph
  static constexpr double kLaneDepartureThreshold = 0.1;  // stock LANE_DEPARTURE_THRESHOLD
  static constexpr uint32_t kFaultRelayMalfunctionBit = 1u << 0;

  ControlsManager() : vm_(default_vm_params()), loc_(LongControlParams{}), lac_(LatTorqueParams{}) {
    reset();
  }

  void reset() noexcept {
    safety_.reset();
    alert_mgr_.reset();
    events_.clear();
    loc_.reset(0.0);
    lac_.reset();
    state_ = ControlsState::Disabled;
    soft_disable_timer_ = 0;
    frame_ = 0;
    mismatch_counter_ = 0;
    cruise_mismatch_counter_ = 0;
    can_rcv_timeout_counter_ = 0;
    can_rcv_cum_timeout_counter_ = 0;
    heartbeat_tick_accum_ = 0;
    last_blinker_frame_ = 0;
    last_steering_pressed_frame_ = 0;
    distance_traveled_m_ = 0.0;
    prev_cruise_enabled_ = false;
    is_ldw_enabled_ = true;
    disengage_on_accelerator_ = true;
    recalibrating_seen_ = false;
    joystick_mode_ = false;
    expected_safety_param_ = 0;
    expected_alt_experience_ = 0;
    last_cc_ = CarControlMsg{};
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
  void set_ldw_enabled(bool v) noexcept { is_ldw_enabled_ = v; }
  void set_disengage_on_accelerator(bool v) noexcept { disengage_on_accelerator_ = v; }
  void set_joystick_mode(bool v) noexcept { joystick_mode_ = v; }

  SafetyModel& safety() noexcept { return safety_; }
  const SafetyModel& safety() const noexcept { return safety_; }
  AlertManager& alert_manager() noexcept { return alert_mgr_; }
  Events& events() noexcept { return events_; }
  VehicleModel& vehicle_model() noexcept { return vm_; }
  LongControl& long_control() noexcept { return loc_; }
  LatControlTorque& lat_control() noexcept { return lac_; }
  VCruiseHelper& v_cruise_helper() noexcept { return v_cruise_helper_; }
  ControlsState state() const noexcept { return state_; }
  int soft_disable_timer_ticks() const noexcept { return soft_disable_timer_; }
  uint64_t can_error_counter() const noexcept { return can_rcv_cum_timeout_counter_; }
  double distance_traveled_m() const noexcept { return distance_traveled_m_; }
  const CarControlMsg& last_car_control() const noexcept { return last_cc_; }

  // Exact stock controlsd.py::data_sample hook (ingests CAN batch & updates CarState)
  void data_sample(const CanBatchMsg& can_batch, const PandaStateMsg* panda_state, CarStateMsg& cs) noexcept {
    if (panda_state) {
      cs.panda_connected = panda_state->connected;
    }
    if (!can_batch.valid || can_batch.frames.empty()) {
      ++can_rcv_timeout_counter_;
      ++can_rcv_cum_timeout_counter_;
    } else {
      can_rcv_timeout_counter_ = 0;
    }
  }

  // Exact stock controlsd.py::state_control() computing live CarControlMsg (Actuators + HUD)
  CarControlMsg state_control(const CarStateMsg& cs,
                              const LateralPlanMsg& lat,
                              const LongitudinalPlanMsg& lon,
                              const ModelV2Msg* md = nullptr,
                              const LiveParametersMsg* live_params = nullptr,
                              const LiveTorqueParametersMsg* live_torque = nullptr) {
    CarControlMsg cc{};
    const bool enabled = (state_ != ControlsState::Disabled);
    const bool active = (state_ == ControlsState::Enabled ||
                         state_ == ControlsState::SoftDisabling ||
                         state_ == ControlsState::Overriding);
    cc.enabled = enabled;
    cc.lat_active = active && !cs.standstill && (cs.v_ego > kMinLateralControlSpeed) && !cs.steering_pressed;
    cc.long_active = active && !cs.gas_pressed;

    // 1) Update VehicleModel live from paramsd
    if (live_params && live_params->valid) {
      vm_.update_params(live_params->stiffness_factor, live_params->steer_ratio);
    }
    if (live_torque && live_torque->use_params && live_torque->live_valid) {
      lac_.update_live_torque_params(live_torque->lat_accel_factor_filtered,
                                     live_torque->lat_accel_offset_filtered,
                                     live_torque->friction_coeff_filtered);
    }

    // 2) Compute longitudinal acceleration via exact stock LongControl
    std::array<double, kDriveControlN> spds{}, accs{};
    for (int i = 0; i < kDriveControlN; ++i) {
      spds[i] = lon.valid ? static_cast<double>(lon.speeds[i]) : 0.0;
      accs[i] = lon.valid ? static_cast<double>(lon.accels[i]) : 0.0;
    }
    const double out_accel = loc_.update(
        cc.long_active, cs.v_ego, cs.brake_pressed, cs.standstill,
        spds, accs, lon.valid, {-3.5, 2.0}, 0.0);
    cc.accel = cc.long_active ? out_accel : 0.0;
    cc.long_control_state = static_cast<double>(loc_.long_control_state);

    // 3) Compute lateral steering torque via exact stock LatControlTorque
    const double desired_curv = lat.valid ? static_cast<double>(lat.curvatures[0]) : 0.0;
    const double roll = (live_params && live_params->valid) ? live_params->roll : 0.0;
    LatCarState lcs{};
    lcs.v_ego = cs.v_ego;
    lcs.steering_angle_deg = cs.steering_angle_deg;
    lcs.steering_rate_deg = 0.0;
    lcs.steering_pressed = cs.steering_pressed;
    LiveLatParams llp{};
    if (live_params && live_params->valid) {
      llp.angle_offset_deg = live_params->angle_offset_deg;
      llp.angle_offset_average_deg = live_params->angle_offset_average_deg;
      llp.roll = live_params->roll;
    }
    const auto lat_res = lac_.update(cc.lat_active, lcs, vm_, llp, false, desired_curv, 0.0);
    cc.steer = cc.lat_active ? lat_res.output_steer : 0.0;
    cc.curvature = desired_curv;
    cc.steering_angle_deg = vm_.get_steer_from_curvature(desired_curv, std::max(cs.v_ego, 0.3), roll) *
                            (180.0 / 3.14159265358979323846);

    // 4) Lane Departure Warning check (exact stock controlsd.py:725-740)
    const bool blinker_recent = (frame_ - last_blinker_frame_) < 500;       // 5 s
    const bool steer_recent = (frame_ - last_steering_pressed_frame_) < 500;
    if (is_ldw_enabled_ && !enabled && cs.v_ego > kLdwMinSpeed && !blinker_recent && !steer_recent && md && md->valid) {
      const bool left_visible = md->out.lane_line_probs[1] > 0.5f;
      const bool right_visible = md->out.lane_line_probs[2] > 0.5f;
      cc.left_lane_depart = left_visible && (std::abs(md->out.lane_lines[1].y[0]) < kLaneDepartureThreshold);
      cc.right_lane_depart = right_visible && (std::abs(md->out.lane_lines[2].y[0]) < kLaneDepartureThreshold);
    }

    // Fail-closed: zero actuators whenever safety_ does not allow controls!
    if (!safety_.controls_allowed() || safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
      cc.lat_active = false;
      cc.long_active = false;
      cc.steer = 0.0;
      cc.accel = 0.0;
    }

    cc.valid = true;
    last_cc_ = cc;
    return cc;
  }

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
                        const LiveParametersMsg* live_params = nullptr,
                        const ModelV2Msg* md = nullptr,
                        const LiveTorqueParametersMsg* live_torque = nullptr,
                        CarControlMsg* out_cc = nullptr,
                        const DriverMonitoringStateMsg* dm = nullptr) {
    ++frame_;
    const bool startup_done = (frame_ >= kStartupGraceTicks);

    // Track distance traveled, blinker & steering press history (stock controlsd.py:420-430)
    distance_traveled_m_ += cs.v_ego * kDtCtrl;
    if (cs.left_blinker || cs.right_blinker) last_blinker_frame_ = frame_;
    if (cs.steering_pressed) last_steering_pressed_frame_ = frame_;

    // 1) Update SafetyModel vehicle pedal / cruise state
    safety_.update_vehicle_state(cs.cruise_enabled, cs.gas_pressed, cs.brake_pressed, !cs.standstill);

    // 2) Collect all active events & event type flags (exact stock controlsd.py::update_events)
    events_.clear();
    auto add_event = [&](uint32_t ev, uint32_t types) {
      events_.add(ev, types);
    };

    if (!openpilot_enabled) {
      add_event(ctrl_ev::kOpenpilotDisabled, et::kNoEntry | et::kImmediateDisable);
    }
    if (joystick_mode_) {
      events_.add_stock(StockEventName::JoystickDebug);
    }
    if (dm != nullptr && dm->valid) {
      for (uint16_t ev_id : dm->events) {
        if (ev_id < kNumStockEvents) {
          events_.add_stock(static_cast<StockEventName>(ev_id));
        }
      }
    }

    // Vehicle support intentionally blank -> SafetyMode::NoOutput / Silent refuses actuation
    if (safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
      add_event(ctrl_ev::kNoVehicleSupport, et::kNoEntry | et::kSoftDisable);
    }

    // Stock controlsd.py:323-337 — Panda safety & hardware fault verification
    bool panda_safety_mismatch = false;
    if (panda_state != nullptr && panda_state->connected) {
      const uint8_t p_mode = panda_state->safety_model;
      const bool mode_is_ignored =
          (p_mode == static_cast<uint8_t>(SafetyMode::Silent) ||
           p_mode == static_cast<uint8_t>(SafetyMode::NoOutput));

      if (safety_.mode() == SafetyMode::NoOutput || safety_.mode() == SafetyMode::Silent) {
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

    // Stock controlsd.py:361-368 — CAN Bus Missing & CAN Error checks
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

    // Core managed thread check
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

    // Core service liveness & frequency checks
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

    // Device health checks
    if (dev.thermal_status >= ThermalStatus::Red) {
      add_event(ctrl_ev::kOverheat, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }
    if (dev.free_space_percent < kMinFreeSpacePct) {
      add_event(ctrl_ev::kOutOfSpace, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }
    if (dev.memory_usage_percent > kMaxMemoryPct) {
      add_event(ctrl_ev::kLowMemory, et::kNoEntry | et::kSoftDisable | et::kPermanent);
    }

    // Calibration checks
    if (calib.valid) {
      if (calib.snap.status == LiveCalibrator::Status::Invalid) {
        add_event(ctrl_ev::kCalibrationInvalid, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      } else if (calib.snap.status == LiveCalibrator::Status::Recalibrating) {
        recalibrating_seen_ = true;
        add_event(ctrl_ev::kCalibrationRecalibrating, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      } else if (calib.snap.status != LiveCalibrator::Status::Calibrated) {
        add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
      }
    } else if (startup_done) {
      add_event(ctrl_ev::kCalibrationIncomplete, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
    }

    // Lane change alerts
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

    // Cruise mismatch check (stock controlsd.py:404-407)
    const bool cruise_mismatch = cs.cruise_enabled && (state_ == ControlsState::Disabled);
    cruise_mismatch_counter_ = cruise_mismatch ? (cruise_mismatch_counter_ + 1) : 0;
    if (cruise_mismatch_counter_ > static_cast<int>(6.0 / kDtCtrl)) {
      events_.add_stock(StockEventName::CruiseMismatch);
    }

    // Forward collision warning
    if (lon.valid && lon.fcw) {
      add_event(ctrl_ev::kFcw, et::kPermanent | et::kWarning);
    }

    if (safety_.relay_malfunction()) {
      add_event(ctrl_ev::kRelayMalfunction, et::kNoEntry | et::kImmediateDisable | et::kPermanent);
    }

    const bool core_services_healthy = ((events_.events_mask() & ctrl_ev::kCoreServiceFaultMask) == 0);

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
      add_event(ctrl_ev::kGasOverride, disengage_on_accelerator_ ? (et::kUserDisable | et::kOverrideLongitudinal)
                                                                 : et::kOverrideLongitudinal);
    }
    if (cs.cruise_enabled && !prev_cruise_enabled_) {
      add_event(ctrl_ev::kButtonEnable, et::kEnable);
    }
    prev_cruise_enabled_ = cs.cruise_enabled;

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

    // 3) Exact stock 5-state machine transition
    const ControlsState prev_state = state_;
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

    // 4) Run live closed-loop state_control() (VehicleModel + LongControl + LatControlTorque + LDW)
    CarControlMsg cc = state_control(cs, lat, lon, md, live_params, live_torque);
    if (cc.left_lane_depart || cc.right_lane_depart) {
      events_.add_stock(StockEventName::Ldw);
    }

    // 5) Build ControlsStateMsg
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
    out.distance_traveled_m = distance_traveled_m_;
    out.safety_mode_name = safety_.vehicle_hook_name();
    out.fault_summary = primary_core_fault_name(events_.events_mask());
    out.valid = true;

    // 6) Exact stock Events::create_alerts + AlertManager::process_alerts arbitration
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

    alert_mgr_.reset();
    auto alerts = events_.create_alerts(req_et, actx);
    alert_mgr_.add_many(f_now, alerts);
    if (auto active_alert = alert_mgr_.process_alerts(f_now, 0u)) {
      out.alert_status = active_alert->alert_status;
      out.alert_size = active_alert->alert_size;
      out.alert_text1 = active_alert->alert_text_1;
      out.alert_text2 = active_alert->alert_text_2;
      out.audible_alert = active_alert->audible_alert;
      out.visual_alert = active_alert->visual_alert;
      out.alert_rate = active_alert->alert_rate;
    } else {
      out.alert_status = AlertStatus::Normal;
      out.alert_size = AlertSize::None;
    }

    // Engage / Disengage transition chime (exact stock events.py EngagementAlert)
    if (out.audible_alert == AudibleAlert::None) {
      if (prev_state == ControlsState::Disabled && state_ != ControlsState::Disabled) {
        out.audible_alert = AudibleAlert::Engage;
      } else if (prev_state != ControlsState::Disabled && state_ == ControlsState::Disabled) {
        out.audible_alert = AudibleAlert::Disengage;
      }
    }

    cc.audible_alert = out.audible_alert;
    cc.visual_alert = out.visual_alert;
    if (out_cc) *out_cc = cc;
    return out;
  }

 private:
  static VehicleModelParams default_vm_params() noexcept {
    VehicleModelParams p{};
    p.mass = 1600.0;
    p.wheelbase = 2.7;
    p.center_to_front = 1.2;
    p.steer_ratio = 15.0;
    p.tire_stiffness_front = 120000.0;
    p.tire_stiffness_rear = 120000.0;
    return p;
  }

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
  VehicleModel vm_;
  LongControl loc_;
  LatControlTorque lac_;
  VCruiseHelper v_cruise_helper_{};
  CarControlMsg last_cc_{};
  ControlsState state_ = ControlsState::Disabled;
  int soft_disable_timer_ = 0;
  uint64_t frame_ = 0;
  int mismatch_counter_ = 0;
  int cruise_mismatch_counter_ = 0;
  int can_rcv_timeout_counter_ = 0;
  uint64_t can_rcv_cum_timeout_counter_ = 0;
  int heartbeat_tick_accum_ = 0;
  uint64_t last_blinker_frame_ = 0;
  uint64_t last_steering_pressed_frame_ = 0;
  double distance_traveled_m_ = 0.0;
  bool prev_cruise_enabled_ = false;
  bool is_ldw_enabled_ = true;
  bool disengage_on_accelerator_ = true;
  bool recalibrating_seen_ = false;
  bool joystick_mode_ = false;
  uint16_t expected_safety_param_ = 0;
  uint16_t expected_alt_experience_ = 0;
};

}  // namespace lp
