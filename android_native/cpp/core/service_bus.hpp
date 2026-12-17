#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <ctime>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "camera_math.hpp"
#include "live_calibration.hpp"
#include "model_output.hpp"

namespace lp {

inline int64_t monotonic_time_ns() noexcept {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

// ---------------------------------------------------------------------------
// Stock cereal message equivalents (zero-copy typed structs, ZERO Cap'n Proto/Python overhead)
// ---------------------------------------------------------------------------

enum class ThermalStatus : int {
  Green = 0,
  Yellow = 1,
  Red = 2,
  Danger = 3,
};

enum class AlertStatus : int {
  Normal = 0,
  UserPrompt = 1,
  Critical = 2,
};

enum class AlertSize : int {
  None = 0,
  Small = 1,
  Mid = 2,
  Full = 3,
};

enum class AudibleAlert : uint8_t {
  None = 0,
  Engage = 1,
  Disengage = 2,
  Refuse = 3,
  WarningSoft = 4,
  WarningImmediate = 5,
  Prompt = 6,
  PromptRepeat = 7,
  PromptSingle = 8,
};

enum class VisualAlert : uint8_t {
  None = 0,
  Fcw = 1,
  SteerRequired = 2,
  BrakePressed = 3,
  WrongGear = 4,
  SeatbeltUnlatched = 5,
  SpeedTooHigh = 6,
  Ldw = 7,
  Prompt = 8,
  PromptRepeat = 9,
};

enum class LaneChangeState : int {
  Off = 0,
  PreLaneChange = 1,
  LaneChangeStarting = 2,
  LaneChangeFinishing = 3,
};

enum class LaneChangeDirection : int {
  None = 0,
  Left = 1,
  Right = 2,
};

enum class Desire : int {
  None = 0,
  TurnLeft = 1,
  TurnRight = 2,
  LaneChangeLeft = 3,
  LaneChangeRight = 4,
  KeepLeft = 5,
  KeepRight = 6,
};

enum class LongitudinalPersonality : int {
  Aggressive = 0,
  Standard = 1,
  Relaxed = 2,
};

enum class ControlsState : int {
  Disabled = 0,
  PreEnabled = 1,
  Enabled = 2,
  SoftDisabling = 3,
  Overriding = 4,
};

inline constexpr const char* controls_state_name(ControlsState s) noexcept {
  switch (s) {
    case ControlsState::Disabled: return "DISABLED";
    case ControlsState::PreEnabled: return "PRE_ENABLED";
    case ControlsState::Enabled: return "ENABLED";
    case ControlsState::SoftDisabling: return "SOFT_DISABLING";
    case ControlsState::Overriding: return "OVERRIDING";
  }
  return "DISABLED";
}

struct RoadCameraStateMsg {
  uint64_t frame_id = 0;
  int64_t timestamp_eof_ns = 0;
  int width = 0;
  int height = 0;
  int actual_fps = 20;
  uint64_t dropped_frames = 0;
  Mat3 intrinsics = kEonFcamIntrinsics;
};

struct ModelV2Msg {
  uint64_t frame_id = 0;
  int64_t timestamp_eof_ns = 0;
  double preprocess_ms = 0.0;
  double inference_ms = 0.0;
  ParsedDrivingOutput out{};
  const char* zero_copy_mode = "ZC-EGL-IMG-CL";
  bool valid = false;
};

struct CameraOdometryMsg {
  uint64_t frame_id = 0;
  int64_t timestamp_eof_ns = 0;
  Vec3d trans{};
  Vec3d rot{};
  Vec3d trans_std{};
  Vec3d rot_std{};
  bool valid = false;
};

struct LiveCalibrationMsg {
  LiveCalibrator::Snapshot snap{};
  bool valid = false;
};

struct CarStateMsg {
  double v_ego = 0.0;
  double a_ego = 0.0;
  double steering_angle_deg = 0.0;
  double steering_torque = 0.0;
  bool steering_pressed = false;
  bool left_blinker = false;
  bool right_blinker = false;
  bool left_blindspot = false;
  bool right_blindspot = false;
  bool standstill = true;
  bool gas_pressed = false;
  bool brake_pressed = false;
  bool cruise_available = false;
  bool cruise_enabled = false;
  double cruise_speed_ms = 0.0;
  bool panda_connected = false;
  bool can_valid = false;
  bool can_timeout = true;
};

struct LeadData {
  double d_rel = 0.0;
  double y_rel = 0.0;
  double v_rel = 0.0;
  double v_lead = 0.0;
  double v_lead_k = 0.0;
  double a_lead_k = 0.0;
  double a_lead_tau = 1.5;
  double model_prob = 0.0;
  bool status = false;
  bool fcw = false;
  bool radar = false;
  int radar_track_id = -1;
};

struct RadarStateMsg {
  int64_t md_mono_time_ns = 0;
  int64_t car_state_mono_time_ns = 0;
  LeadData lead_one{};
  LeadData lead_two{};
  bool valid = false;
};

inline constexpr int kControlN = 17;

struct LateralPlanMsg {
  int64_t model_mono_time_ns = 0;
  std::array<float, kTrajectorySize> d_path_points{};
  std::array<float, kControlN> psis{};
  std::array<float, kControlN> curvatures{};
  std::array<float, kControlN> curvature_rates{};
  Desire desire = Desire::None;
  LaneChangeState lane_change_state = LaneChangeState::Off;
  LaneChangeDirection lane_change_direction = LaneChangeDirection::None;
  bool mpc_solution_valid = false;
  double solver_exec_time_s = 0.0;
  bool valid = false;
};

struct LongitudinalPlanMsg {
  int64_t model_mono_time_ns = 0;
  std::array<float, kControlN> speeds{};
  std::array<float, kControlN> accels{};
  std::array<float, kControlN> jerks{};
  bool has_lead = false;
  bool fcw = false;
  LongitudinalPersonality personality = LongitudinalPersonality::Standard;
  double solver_exec_time_s = 0.0;
  const char* source = "cruise";  // "cruise", "lead0", "e2e"
  bool valid = false;
};

struct UiPlanMsg {
  uint64_t frame_id = 0;
  std::array<float, kTrajectorySize> pos_x{};
  std::array<float, kTrajectorySize> pos_y{};
  std::array<float, kTrajectorySize> pos_z{};
  std::array<float, kTrajectorySize> accel{};
  bool valid = false;
};

struct ControlsStateMsg {
  ControlsState state = ControlsState::Disabled;
  bool enabled = false;
  bool active = false;
  bool engageable = false;
  bool controls_allowed = false;
  bool core_services_healthy = true;
  bool experimental_mode = false;
  bool force_decel = false;
  bool panda_safety_mismatch = false;
  uint32_t active_events_mask = 0;
  uint64_t can_error_counter = 0;
  double soft_disable_timer_s = 0.0;
  double v_cruise_kph = 255.0;  // V_CRUISE_UNSET
  double curvature = 0.0;
  AlertStatus alert_status = AlertStatus::Normal;
  AlertSize alert_size = AlertSize::None;
  AudibleAlert audible_alert = AudibleAlert::None;
  VisualAlert visual_alert = VisualAlert::None;
  double alert_rate = 0.0;
  std::string alert_text1;
  std::string alert_text2;
  double distance_traveled_m = 0.0;
  std::string safety_mode_name = "NO_OUTPUT (Blank Vehicle)";
  std::string fault_summary = "OK";
  bool valid = false;
};

struct CarControlMsg {
  bool enabled = false;
  bool lat_active = false;
  bool long_active = false;
  double steer = 0.0;
  double steering_angle_deg = 0.0;
  double curvature = 0.0;
  double accel = 0.0;
  double long_control_state = 0.0;
  bool left_lane_depart = false;
  bool right_lane_depart = false;
  AudibleAlert audible_alert = AudibleAlert::None;
  VisualAlert visual_alert = VisualAlert::None;
  bool valid = false;
};

struct GnssMeasurementsMsg {
  int64_t meas_time_ns = 0;
  std::array<double, 3> pos_ecef{0.0, 0.0, 0.0};
  std::array<double, 3> pos_ecef_std{100.0, 100.0, 100.0};
  bool pos_valid = false;
  std::array<double, 3> vel_ecef{0.0, 0.0, 0.0};
  std::array<double, 3> vel_ecef_std{10.0, 10.0, 10.0};
  bool vel_valid = false;
};

struct DriverStateMsg {
  uint32_t frame_id = 0;
  int64_t frame_mono_time_ns = 0;
  bool is_rhd = false;
  float model_execution_time = 0.0f;
  float dsp_execution_time = 0.0f;
  std::array<float, 3> face_orientation{0.0f, 0.0f, 0.0f};
  std::array<float, 3> face_orientation_std{0.0f, 0.0f, 0.0f};
  std::array<float, 2> face_position{0.0f, 0.0f};
  std::array<float, 2> face_position_std{0.0f, 0.0f};
  float face_prob = 0.0f;
  float left_eye_prob = 0.0f;
  float right_eye_prob = 0.0f;
  float left_blink_prob = 0.0f;
  float right_blink_prob = 0.0f;
  float sunglasses_prob = 0.0f;
  float poor_vision = 0.0f;
  float partial_face = 0.0f;
  float distracted_pose = 0.0f;
  float distracted_eyes = 0.0f;
  float occluded_prob = 0.0f;
  bool valid = false;
};

struct DriverMonitoringStateMsg {
  bool face_detected = false;
  bool is_distracted = false;
  bool is_rhd = false;
  bool is_low_std = true;
  bool is_active_mode = true;
  float awareness_status = 1.0f;
  float awareness_active = 1.0f;
  float awareness_passive = 1.0f;
  float step_change = 0.0f;
  float pose_pitch_offset = 0.0f;
  uint32_t pose_pitch_valid_count = 0;
  float pose_yaw_offset = 0.0f;
  uint32_t pose_yaw_valid_count = 0;
  uint32_t hi_std_count = 0;
  std::vector<uint16_t> events;
  bool valid = false;
};

struct ClocksMsg {
  uint64_t boot_time_nanos = 0;
  uint64_t monotonic_nanos = 0;
  uint64_t monotonic_raw_nanos = 0;
  uint64_t wall_time_nanos = 0;
  uint64_t modem_uptime_millis = 0;
  bool valid = false;
};

struct UbloxRawMsg {
  std::vector<uint8_t> data;
  int64_t mono_time_ns = 0;
  bool valid = false;
};

struct ProcLogMsg {
  int self_pid = 0;
  uint32_t self_num_threads = 0;
  uint32_t cpu_count = 0;
  double self_cpu_user_s = 0.0;
  double self_cpu_system_s = 0.0;
  uint64_t self_mem_rss_bytes = 0;
  uint64_t self_mem_vms_bytes = 0;
  uint64_t mem_total_bytes = 0;
  uint64_t mem_free_bytes = 0;
  uint64_t mem_available_bytes = 0;
  uint64_t mem_cached_bytes = 0;
  bool valid = false;
};

struct DeviceStateMsg {
  bool started = true;
  ThermalStatus thermal_status = ThermalStatus::Green;
  double max_temp_c = 35.0;
  double cpu_temp_c = 35.0;
  double gpu_temp_c = 35.0;
  double battery_temp_c = 35.0;
  int battery_percent = 100;
  double free_space_percent = 50.0;
  double memory_usage_percent = 30.0;
  bool usb_online = true;
};

struct ImuSensorMsg {
  Vec3d gyro_rad_s{};
  Vec3d gyro_uncal_rad_s{};
  Vec3d gyro_bias_rad_s{};
  Vec3d accel_m_s2{};
  Vec3d mag_uT{};
  double temp_c = 25.0;
  int64_t sensor_ts_ns = 0;
  int64_t mono_ts_ns = 0;
  bool has_gyro_uncal = false;
  bool has_mag = false;
  bool has_temp = false;
  bool valid = false;
};

struct GpsLocationMsg {
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
  double speed = 0.0;
  std::array<double, 3> v_ned{0.0, 0.0, 0.0};
  double bearing_deg = 0.0;
  double accuracy = 100.0;
  double vertical_accuracy = 100.0;
  double speed_accuracy = 100.0;
  double bearing_accuracy_deg = 180.0;
  uint32_t flags = 0;
  int64_t unix_timestamp_millis = 0;
  bool valid = false;
};

struct PeripheralStateMsg {
  uint8_t panda_type = 0;
  uint32_t voltage_mv = 0;
  uint32_t current_ma = 0;
  uint16_t fan_speed_rpm = 0;
  uint8_t usb_power_mode = 0;
  bool valid = false;
};

struct LiveLocationKalmanMsg {
  enum class Status : int { Uninitialized = 0, Uncalibrated = 1, Valid = 2 };
  Status status = Status::Uninitialized;
  Vec3d position_geodetic{};
  Vec3d position_ecef{};
  Vec3d position_ecef_std{};
  Vec3d velocity_ecef{};
  Vec3d velocity_device{};
  Vec3d velocity_calib{};
  Vec3d acceleration_device{};
  Vec3d acceleration_calib{};
  Vec3d orientation_ecef{};
  Vec3d orientation_ned{};
  Vec3d orientation_ned_std{};
  Vec3d calibrated_orientation_ned{};
  Vec3d angular_velocity_device{};
  Vec3d angular_velocity_calib{};
  Vec3d angular_velocity_calib_std{};
  bool angular_velocity_calib_valid = false;
  bool posenet_ok = true;
  bool device_stable = true;
  bool excessive_resets = false;
  bool sensors_ok = true;
  bool inputs_ok = true;
  bool gps_ok = false;
  double time_since_reset = 0.0;
  bool valid = false;
};

struct LiveParametersMsg {
  bool valid = false;
  bool sensor_valid = false;
  bool posenet_valid = false;
  double gyro_bias = 0.0;
  double angle_offset_deg = 0.0;
  double angle_offset_average_deg = 0.0;
  double angle_offset_fast_std = 0.0;
  double angle_offset_average_std = 0.0;
  double stiffness_factor = 1.0;
  double stiffness_factor_std = 0.0;
  double steer_ratio = 15.0;
  double steer_ratio_std = 0.0;
  double roll = 0.0;
  double roll_std = 0.0;
  double filter_state_std = 0.0;
};

struct ManagedProcessStatus {
  std::string name;
  bool running = false;
  bool should_be_running = false;
  bool watchdog_ok = true;
  uint32_t restarts = 0;
  double hz = 0.0;
  int64_t last_heartbeat_age_ms = 0;
  bool starting = false;
};

struct LiveTorqueParametersMsg {
  int version = 1;
  bool use_params = false;
  bool live_valid = false;
  double lat_accel_factor_raw = 0.0;
  double lat_accel_offset_raw = 0.0;
  double friction_coeff_raw = 0.0;
  double lat_accel_factor_filtered = 0.0;
  double lat_accel_offset_filtered = 0.0;
  double friction_coeff_filtered = 0.0;
  int total_bucket_points = 0;
  double decay = 50.0;
  double max_resets = 0.0;
  bool valid = false;
};

struct PandaCanBusHealth {
  bool bus_off = false;
  uint32_t bus_off_cnt = 0;
  bool error_warning = false;
  bool error_passive = false;
  uint8_t last_error = 0;
  uint8_t receive_error_cnt = 0;
  uint8_t transmit_error_cnt = 0;
  uint32_t total_error_cnt = 0;
  uint32_t total_tx_cnt = 0;
  uint32_t total_rx_cnt = 0;
  uint32_t total_fwd_cnt = 0;
  uint16_t can_speed = 0;
  uint16_t can_data_speed = 0;
  bool canfd_enabled = false;
};

struct PandaStateMsg {
  bool connected = false;
  bool comms_healthy = false;
  bool bootstub = false;
  bool has_ublox = false;
  uint8_t panda_type = 0;  // PandaType enum
  std::string panda_type_str = "UNKNOWN";
  std::string serial;
  std::string fw_version;
  uint8_t health_pkt_ver = 0;
  uint8_t can_pkt_ver = 0;
  uint8_t can_health_pkt_ver = 0;
  uint32_t uptime = 0;
  uint32_t voltage_mv = 0;
  uint32_t current_ma = 0;
  uint32_t safety_tx_blocked = 0;
  uint32_t safety_rx_invalid = 0;
  uint32_t tx_buffer_overflow = 0;
  uint32_t rx_buffer_overflow = 0;
  uint32_t faults_mask = 0;
  bool ignition_line = false;
  bool ignition_can = false;
  bool controls_allowed = false;
  uint8_t harness_status = 0;
  uint8_t safety_model = 0;
  uint16_t safety_param = 0;
  uint8_t fault_status = 0;
  bool power_save_enabled = false;
  bool heartbeat_lost = false;
  uint16_t alternative_experience = 0;
  float interrupt_load = 0.0f;
  uint8_t fan_power = 0;
  uint16_t fan_speed_rpm = 0;
  bool safety_rx_checks_invalid = false;
  float sbu1_voltage_v = 0.0f;
  float sbu2_voltage_v = 0.0f;
  uint64_t total_rx_frames = 0;
  uint64_t total_tx_frames = 0;
  uint32_t checksum_errors = 0;
  double rx_fps = 0.0;
  std::array<PandaCanBusHealth, 3> can_health{};
  bool valid = false;
};

inline constexpr int64_t kPandaStateMaxAgeNs = 2'500'000'000LL;

struct CanFrameMsg {
  uint32_t address = 0;
  uint32_t bus_time = 0;
  uint32_t src = 0;
  uint8_t len = 0;
  std::array<uint8_t, 64> dat{};
};

struct CanBatchMsg {
  int64_t mono_time_ns = 0;
  std::vector<CanFrameMsg> frames;
  bool valid = true;
};

struct AndroidLogMsg {
  uint64_t wall_time_ns = 0;
  int32_t pid = 0;
  int32_t tid = 0;
  uint8_t id = 0;
  uint8_t priority = 0;
  std::string tag;
  std::string message;
};

struct RoadEncodeMsg {
  uint64_t stream_id = 0;
  uint64_t frame_id = 0;
  int64_t timestamp_eof_ns = 0;
  uint32_t packet_index = 0;
  bool keyframe = false;
  std::vector<uint8_t> parameter_sets;
  std::vector<uint8_t> data;
};

struct ManagerStateMsg {
  std::vector<ManagedProcessStatus> processes;
  bool all_critical_running = true;
};

// ---------------------------------------------------------------------------
// Thread-Safe Typed Pub/Sub Channel (replaces ZMQ/msgq SubMaster/PubMaster)
// ---------------------------------------------------------------------------
template <typename T>
class TopicChannel {
 public:
  struct RecordedSample {
    int64_t mono_time_ns;
    T message;
  };

  class Recording {
   public:
    struct Batch {
      std::deque<RecordedSample> samples;
      size_t dropped = 0;
    };

    explicit Recording(size_t capacity) : capacity_(capacity) {}

    Batch drain() {
      std::lock_guard lk(mutex_);
      return std::exchange(batch_, Batch{});
    }

   private:
    friend class TopicChannel;

    void push(int64_t mono_time_ns, const T& message) {
      std::lock_guard lk(mutex_);
      if (batch_.samples.size() == capacity_) {
        batch_.samples.pop_front();
        ++batch_.dropped;
      }
      batch_.samples.push_back({mono_time_ns, message});
    }

    const size_t capacity_;
    std::mutex mutex_;
    Batch batch_;
  };

  std::shared_ptr<Recording> record(size_t capacity) {
    auto recording = std::make_shared<Recording>(std::max(size_t{1}, capacity));
    std::lock_guard lk(mtx_);
    recording_ = recording;
    return recording;
  }

  bool is_recording() const {
    std::lock_guard lk(mtx_);
    return !recording_.expired();
  }

  void publish(const T& msg) {
    const int64_t now = monotonic_time_ns();
    {
      std::lock_guard lk(mtx_);
      data_ = msg;
      if (last_pub_ns_ > 0 && now > last_pub_ns_) {
        const double inst_hz = 1e9 / static_cast<double>(now - last_pub_ns_);
        ema_hz_ = (ema_hz_ <= 0.0) ? inst_hz : (0.85 * ema_hz_ + 0.15 * inst_hz);
      }
      last_pub_ns_ = now;
      ++seq_;
      if (auto recording = recording_.lock()) recording->push(now, msg);
    }
    cv_.notify_all();
  }

  // Non-blocking snapshot; returns false if never published.
  bool latest(T& out, uint64_t* out_seq = nullptr, int64_t* out_ts_ns = nullptr) const {
    std::lock_guard lk(mtx_);
    if (seq_ == 0) return false;
    out = data_;
    if (out_seq) *out_seq = seq_;
    if (out_ts_ns) *out_ts_ns = last_pub_ns_;
    return true;
  }

  // Blocks until seq > last_seq or timeout_ms elapses or stop_flag becomes false.
  bool wait_next(uint64_t& last_seq, T& out, int timeout_ms, const std::atomic<bool>& running) const {
    std::unique_lock lk(mtx_);
    if (seq_ <= last_seq && timeout_ms > 0) {
      cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] {
        return seq_ > last_seq || !running.load(std::memory_order_acquire);
      });
    }
    if (seq_ <= last_seq) return false;
    last_seq = seq_;
    out = data_;
    return true;
  }

  void wake_all() { cv_.notify_all(); }

  bool is_alive(int64_t max_age_ms = 1000) const noexcept {
    std::lock_guard lk(mtx_);
    if (seq_ == 0) return false;
    return (monotonic_time_ns() - last_pub_ns_) <= max_age_ms * 1000000LL;
  }

  uint64_t sequence() const noexcept {
    std::lock_guard lk(mtx_);
    return seq_;
  }

  int64_t last_timestamp_ns() const noexcept {
    std::lock_guard lk(mtx_);
    return last_pub_ns_;
  }

  double measured_hz() const noexcept {
    std::lock_guard lk(mtx_);
    if (seq_ == 0) return 0.0;
    if ((monotonic_time_ns() - last_pub_ns_) > 2000000000LL) return 0.0;
    return ema_hz_;
  }

 private:
  std::weak_ptr<Recording> recording_;
  mutable std::mutex mtx_;
  mutable std::condition_variable cv_;
  T data_{};
  uint64_t seq_ = 0;
  int64_t last_pub_ns_ = 0;
  double ema_hz_ = 0.0;
};

// Central in-process message bus matching cereal/services.py
struct ServiceBus {
  TopicChannel<RoadCameraStateMsg> road_camera_state;
  TopicChannel<ModelV2Msg> model_v2;
  TopicChannel<CameraOdometryMsg> camera_odometry;
  TopicChannel<LiveCalibrationMsg> live_calibration;
  TopicChannel<CarStateMsg> car_state;
  TopicChannel<RadarStateMsg> radar_state;
  TopicChannel<LateralPlanMsg> lateral_plan;
  TopicChannel<LongitudinalPlanMsg> longitudinal_plan;
  TopicChannel<UiPlanMsg> ui_plan;
  TopicChannel<ControlsStateMsg> controls_state;
  TopicChannel<CarControlMsg> car_control;
  TopicChannel<DeviceStateMsg> device_state;
  TopicChannel<ImuSensorMsg> imu_sensor;
  TopicChannel<LiveLocationKalmanMsg> live_location_kalman;
  TopicChannel<LiveParametersMsg> live_parameters;
  TopicChannel<LiveTorqueParametersMsg> live_torque_parameters;
  TopicChannel<PandaStateMsg> panda_state;
  TopicChannel<PeripheralStateMsg> peripheral_state;
  TopicChannel<GpsLocationMsg> gps_location;
  TopicChannel<GnssMeasurementsMsg> gnss_measurements;
  TopicChannel<DriverStateMsg> driver_state;
  TopicChannel<DriverMonitoringStateMsg> driver_monitoring_state;
  TopicChannel<ClocksMsg> clocks;
  TopicChannel<UbloxRawMsg> ublox_raw;
  TopicChannel<ProcLogMsg> proc_log;
  TopicChannel<CanBatchMsg> can_rx;
  TopicChannel<CanBatchMsg> sendcan;
  TopicChannel<AndroidLogMsg> android_log;
  TopicChannel<std::string> log_message;
  TopicChannel<std::string> error_log_message;
  TopicChannel<RoadEncodeMsg> road_encode;
  std::atomic<bool> road_encoder_active{false};
  TopicChannel<ManagerStateMsg> manager_state;

  void wake_all() {
    road_camera_state.wake_all();
    model_v2.wake_all();
    camera_odometry.wake_all();
    live_calibration.wake_all();
    car_state.wake_all();
    radar_state.wake_all();
    lateral_plan.wake_all();
    longitudinal_plan.wake_all();
    ui_plan.wake_all();
    controls_state.wake_all();
    car_control.wake_all();
    device_state.wake_all();
    imu_sensor.wake_all();
    live_location_kalman.wake_all();
    live_parameters.wake_all();
    live_torque_parameters.wake_all();
    panda_state.wake_all();
    peripheral_state.wake_all();
    gps_location.wake_all();
    gnss_measurements.wake_all();
    driver_state.wake_all();
    driver_monitoring_state.wake_all();
    clocks.wake_all();
    ublox_raw.wake_all();
    proc_log.wake_all();
    can_rx.wake_all();
    sendcan.wake_all();
    android_log.wake_all();
    log_message.wake_all();
    error_log_message.wake_all();
    road_encode.wake_all();
    manager_state.wake_all();
  }
};

// Deterministic snapshot of core service liveness & publish frequencies
// (mirrors cereal SubMaster.alive / SubMaster.freq_ok / SubMaster.valid in controlsd.py)
struct ServiceHealthSnapshot {
  bool camera_alive = true;
  double camera_hz = 20.0;
  bool model_alive = true;
  double model_hz = 20.0;
  bool calibration_alive = true;
  bool radar_alive = true;
  double radar_hz = 20.0;
  bool lateral_plan_alive = true;
  double lateral_plan_hz = 20.0;
  bool longitudinal_plan_alive = true;
  double longitudinal_plan_hz = 20.0;
  bool device_state_alive = true;
  bool imu_alive = true;
  bool panda_alive = true;
  bool can_rx_alive = true;
  bool intrinsic_calib_active = false;

  static ServiceHealthSnapshot capture(const ServiceBus& bus, bool intr_calib_active = false) noexcept {
    ServiceHealthSnapshot h{};
    h.intrinsic_calib_active = intr_calib_active;
    h.camera_alive = bus.road_camera_state.is_alive(1000);
    h.camera_hz = bus.road_camera_state.measured_hz();
    h.model_alive = bus.model_v2.is_alive(1000);
    h.model_hz = bus.model_v2.measured_hz();
    h.calibration_alive = bus.live_calibration.is_alive(3000);
    h.radar_alive = bus.radar_state.is_alive(1000);
    h.radar_hz = bus.radar_state.measured_hz();
    h.lateral_plan_alive = bus.lateral_plan.is_alive(1000);
    h.lateral_plan_hz = bus.lateral_plan.measured_hz();
    h.longitudinal_plan_alive = bus.longitudinal_plan.is_alive(1000);
    h.longitudinal_plan_hz = bus.longitudinal_plan.measured_hz();
    h.device_state_alive = bus.device_state.is_alive(3000);
    h.imu_alive = bus.imu_sensor.is_alive(1000);
    h.panda_alive = bus.panda_state.is_alive(2000);
    h.can_rx_alive = bus.can_rx.is_alive(1000);
    return h;
  }
};

}  // namespace lp
