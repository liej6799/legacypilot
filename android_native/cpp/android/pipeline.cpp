#include "pipeline.hpp"

#include "../core/pigeon_service.hpp"
#include "../core/stats_service.hpp"
#include "logcat_service.hpp"
#include "logger_service.hpp"
#include "native_log_capture.hpp"
#include "road_encoder.hpp"

#include <android/log.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

#define LP_PIPE_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_PIPE", __VA_ARGS__)
#define LP_PIPE_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_PIPE", __VA_ARGS__)
#define LP_PIPE_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_PIPE", __VA_ARGS__)

namespace lp {

namespace {

Vec2 corners_centroid(const std::vector<Vec2>& pts) noexcept {
  if (pts.empty()) return {};
  double sx = 0.0, sy = 0.0;
  for (const auto& p : pts) { sx += p.x; sy += p.y; }
  return {static_cast<float>(sx / pts.size()), static_cast<float>(sy / pts.size())};
}

}  // namespace

NativePipeline::NativePipeline(AAssetManager* asset_mgr, std::string cache_dir)
    : asset_mgr_(asset_mgr),
      cache_dir_(std::move(cache_dir)),
      base_dir_(cache_dir_ + "/.."),
      params_path_(base_dir_ + "/native_params.cfg"),
      calib_path_(base_dir_ + "/native_calib.cfg"),
      intr_path_(base_dir_ + "/native_intrinsics.cfg") {}

NativePipeline::~NativePipeline() {
  stop();
  std::lock_guard lk(panda_usb_mtx_);
  if (panda_usb_fd_ >= 0) {
    ::close(panda_usb_fd_);
    panda_usb_fd_ = -1;
  }
}

void NativePipeline::on_surface_ready(ANativeWindow* window, int width, int height) {
  std::lock_guard lk(lifecycle_mtx_);
  stop();
  if (!window) return;

  window_ = window;
  ANativeWindow_acquire(window_);
  pending_w_.store(width, std::memory_order_relaxed);
  pending_h_.store(height, std::memory_order_relaxed);
  size_dirty_.store(false, std::memory_order_relaxed);


  {
    std::lock_guard clk(cfg_mtx_);
    all_cameras_ = CameraNdk::enumerate_cameras();
    custom_intrinsics_.load_from_file(intr_path_);
  }

  // Publish initial CarState (no CAN / Panda yet -> honest v_ego = 0.0)
  CarStateMsg init_cs{};
  init_cs.v_ego = 0.0;
  init_cs.standstill = true;
  init_cs.can_valid = false;
  bus_.car_state.publish(init_cs);

  // Start on-road services after thermald sees a fresh Panda ignition state.
  DeviceStateMsg init_dev{};
  init_dev.started = false;
  bus_.device_state.publish(init_dev);
  bus_.panda_state.publish(PandaStateMsg{});

  const std::string params_dir = base_dir_ + "/params";
  std::error_code params_error;
  std::filesystem::create_directories(params_dir, params_error);
  if (params_error) {
    LP_PIPE_LOGE("manager could not create Params directory: %s", params_error.message().c_str());
  }
  manager_ = std::make_unique<ProcessManager>(bus_, 500, params_dir);
  manager_->register_thread("logmessaged", ThreadPolicy::AlwaysRun,  [this](ThreadContext& c) { thread_logmessaged(c); },  6.0);
  manager_->register_thread("thermald",     ThreadPolicy::AlwaysRun,  [this](ThreadContext& c) { thread_thermald(c); },     6.0);
  manager_->register_thread("pandad",       ThreadPolicy::AlwaysRun,  [this](ThreadContext& c) { thread_pandad(c); },       4.0);
  manager_->register_thread("sensord",      ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_sensord(c); },      4.0);
  manager_->register_thread("camerad",      ThreadPolicy::DriverView, [this](ThreadContext& c) { thread_camerad(c); },      5.0);
  manager_->register_thread("modeld",       ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_modeld(c); },       8.0, true, 30.0);
  manager_->register_thread("calibrationd", ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_calibrationd(c); }, 5.0);
  manager_->register_thread("locationd",    ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_locationd(c); },    5.0);
  manager_->register_thread("paramsd",      ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_paramsd(c); },      5.0);
  manager_->register_thread("torqued",      ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_torqued(c); },      5.0);
  manager_->register_thread("radard",       ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_radard(c); },       5.0);
  manager_->register_thread("plannerd",     ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_plannerd(c); },     5.0);
  manager_->register_thread("controlsd",    ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_controlsd(c); },    4.0);
  manager_->register_thread("dmonitoringmodeld", ThreadPolicy::DriverView, [this](ThreadContext& c) { thread_dmonitoringmodeld(c); }, 4.0, true, 15.0);
  manager_->register_thread("dmonitoringd", ThreadPolicy::DriverView, [this](ThreadContext& c) { thread_dmonitoringd(c); }, 4.0);
  manager_->register_thread("clocksd",      ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_clocksd(c); },      5.0);
  manager_->register_thread("pigeond",      ThreadPolicy::Ublox,      [this](ThreadContext& c) { thread_pigeond(c); },      5.0);
  manager_->register_thread("statsd",       ThreadPolicy::AlwaysRun,  [this](ThreadContext& c) { thread_statsd(c); },       5.0);
  manager_->register_thread("ubloxd",       ThreadPolicy::Ublox,      [this](ThreadContext& c) { thread_ubloxd(c); },       5.0);
  manager_->register_thread("proclogd",     ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_proclogd(c); },     6.0);
  manager_->register_thread("loggerd",      ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_loggerd(c); },      6.0);
  manager_->register_thread("encoderd",     ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_encoderd(c); },     6.0);
  manager_->register_thread("logcatd",     ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_logcatd(c); },       6.0);
  manager_->register_thread("deleter",      ThreadPolicy::AlwaysRun,  [this](ThreadContext& c) { thread_deleter(c); },      6.0);
  manager_->register_thread("soundd",       ThreadPolicy::OnlyOnroad, [this](ThreadContext& c) { thread_soundd(c); },       4.0);
  manager_->register_thread("ui",           ThreadPolicy::AlwaysRun,  [this, w = window_, width, height](ThreadContext& c) {
    thread_ui(c, w, width, height);
  }, 6.0, true, 15.0);

  manager_->start();
  LP_PIPE_LOGI("ProcessManager started with %zu registered services", manager_->snapshot().size());
}

void NativePipeline::on_surface_changed(int width, int height) {
  pending_w_.store(width, std::memory_order_relaxed);
  pending_h_.store(height, std::memory_order_relaxed);
  size_dirty_.store(true, std::memory_order_release);
  touch_cv_.notify_all();
  frame_hub_.wake_all();
}

void NativePipeline::on_surface_destroyed() {
  std::lock_guard lk(lifecycle_mtx_);
  stop();
}

void NativePipeline::on_touch(int action, float x, float y) {
  // Ignore high-rate ACTION_MOVE (2) events so 240Hz digitizers never flood touch_queue_
  if (action != 0 && action != 1 && action != 3) return;
  const int64_t ts_ns = monotonic_time_ns();
  {
    std::lock_guard lk(touch_mtx_);
    if (touch_queue_.size() < 32) {
      touch_queue_.push_back({action, x, y, ts_ns});
    }
    touch_pending_.store(true, std::memory_order_release);
  }
  touch_cv_.notify_all();
  frame_hub_.wake_all();
}

void NativePipeline::on_panda_usb_attached(int fd, std::string serial, uint16_t vid, uint16_t pid) {
  if (fd < 0) return;
  const int dup_fd = ::dup(fd);
  if (dup_fd < 0) {
    LP_PIPE_LOGE("LP_PANDA dup(fd=%d) failed", fd);
    return;
  }
  {
    std::lock_guard lk(panda_usb_mtx_);
    if (panda_usb_fd_ >= 0) {
      ::close(panda_usb_fd_);
    }
    panda_usb_fd_ = dup_fd;
    panda_usb_serial_ = std::move(serial);
    panda_usb_vid_ = vid;
    panda_usb_pid_ = pid;
    ++panda_usb_gen_;
  }
  panda_usb_cv_.notify_all();
  LP_PIPE_LOGI("LP_PANDA USB FD attached: dup_fd=%d vid=0x%04x pid=0x%04x", dup_fd, vid, pid);
}

void NativePipeline::on_panda_usb_detached() {
  {
    std::lock_guard lk(panda_usb_mtx_);
    if (panda_usb_fd_ >= 0) {
      ::close(panda_usb_fd_);
      panda_usb_fd_ = -1;
    }
    panda_usb_serial_.clear();
    panda_usb_vid_ = 0;
    panda_usb_pid_ = 0;
    ++panda_usb_gen_;
  }
  panda_usb_cv_.notify_all();
  LP_PIPE_LOGI("LP_PANDA USB detached");
}

void NativePipeline::on_gps_location(double lat, double lon, double alt,
                                     double vn, double ve, double vd,
                                     double bearing_deg, double accuracy, double v_acc,
                                     double speed_acc, double bearing_acc,
                                     uint32_t flags, int64_t unix_ts_ms) {
  GpsLocationMsg gps{};
  gps.latitude = lat;
  gps.longitude = lon;
  gps.altitude = alt;
  gps.v_ned = {{vn, ve, vd}};
  gps.bearing_deg = bearing_deg;
  gps.accuracy = accuracy;
  gps.vertical_accuracy = v_acc;
  gps.speed_accuracy = speed_acc;
  gps.bearing_accuracy_deg = bearing_acc;
  gps.flags = flags;
  gps.unix_timestamp_millis = unix_ts_ms;
  gps.valid = (flags % 2U == 1U);
  const auto pigeon_fix = pigeon_last_fix_ns_.load(std::memory_order_acquire);
  if (pigeon_fix != 0 && monotonic_time_ns() - pigeon_fix < 2'000'000'000LL) return;
  bus_.gps_location.publish(gps);
}

void NativePipeline::stop() {
  if (manager_) {
    frame_hub_.wake_all();
    touch_cv_.notify_all();
    panda_usb_cv_.notify_all();
    bus_.wake_all();
    manager_->stop_all();
    manager_.reset();
  }
  frame_hub_.clear();
  if (window_) {
    ANativeWindow_release(window_);
    window_ = nullptr;
  }
}

bool NativePipeline::load_model_bytes(std::vector<uint8_t>& out_bytes, std::string* err_out) {
  static constexpr const char* kOverridePath = "/data/local/tmp/supercombo.thneed";
  {
    std::ifstream ifs(kOverridePath, std::ios::binary | std::ios::ate);
    if (ifs.is_open()) {
      const auto sz = static_cast<size_t>(ifs.tellg());
      if (sz > 1024) {
        out_bytes.resize(sz);
        ifs.seekg(0);
        ifs.read(reinterpret_cast<char*>(out_bytes.data()), static_cast<std::streamsize>(sz));
        LP_PIPE_LOGI("Loaded override model from %s (%zu bytes)", kOverridePath, sz);
        return true;
      }
    }
  }
  if (!asset_mgr_) {
    if (err_out) *err_out = "AAssetManager is null";
    return false;
  }
  AAsset* asset = AAssetManager_open(asset_mgr_, "supercombo.thneed", AASSET_MODE_BUFFER);
  if (!asset) {
    if (err_out) *err_out = "Missing APK asset: supercombo.thneed";
    return false;
  }
  const auto sz = static_cast<size_t>(AAsset_getLength64(asset));
  out_bytes.resize(sz);
  const int64_t rd = AAsset_read(asset, out_bytes.data(), sz);
  AAsset_close(asset);
  if (rd != static_cast<int64_t>(sz)) {
    if (err_out) *err_out = "Failed reading supercombo.thneed from APK assets";
    return false;
  }
  return true;
}

Mat3 NativePipeline::get_active_intrinsics_locked() const noexcept {
  return resolve_camera_intrinsics(intrinsics_preset_, auto_sensor_k_, custom_intrinsics_,
                                   active_cam_w_, active_cam_h_);
}

void NativePipeline::recompute_active_intrinsics() {
  std::lock_guard lk(cfg_mtx_);
  active_intrinsics_ = get_active_intrinsics_locked();
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 1: thermald (2 Hz, AlwaysRun) — ports selfdrive/thermald/{thermald.py, power_monitoring.py}
// Live ThermalMonitor + PowerMonitoring + OffroadAlertTracker backed by atomic ParamsStore
// ---------------------------------------------------------------------------
void NativePipeline::thread_thermald(ThreadContext& ctx) {
  ThermalMonitor monitor;
  PowerMonitoring power_mon;
  OffroadAlertTracker offroad_alerts;
  ParamsStore params(base_dir_ + "/params");

  while (ctx.running()) {
    PandaStateMsg ps{};
    int64_t panda_time_ns = 0;
    const int64_t now_ns = monotonic_time_ns();
    const bool has_panda = bus_.panda_state.latest(ps, nullptr, &panda_time_ns) &&
                           ps.valid && ps.connected && now_ns - panda_time_ns < kPandaStateMaxAgeNs;
    const bool onroad = has_panda && (ps.ignition_line || ps.ignition_can);
    const auto msg = monitor.sample_device_state(onroad, base_dir_);
    bus_.device_state.publish(msg);

    // Live PowerMonitoring & OffroadAlertTracker (exact stock thermald.py)
    const double now_s = static_cast<double>(now_ns) * 1e-9;
    if (has_panda) {
      power_mon.calculate(static_cast<double>(ps.voltage_mv),
                          ps.ignition_line || ps.ignition_can, now_s, 3.0);
    } else {
      power_mon.calculate(std::nullopt, false, now_s, 0.0);
    }
    offroad_alerts.set_offroad_alert_if_changed(
        "Offroad_TemperatureTooHigh",
        msg.thermal_status >= ThermalStatus::Red,
        std::to_string(static_cast<int>(msg.max_temp_c)) + " C",
        params);
    offroad_alerts.set_offroad_alert_if_changed(
        "Offroad_StorageMissing",
        msg.free_space_percent < 7.0,
        "Free space below 7%",
        params);

    ctx.heartbeat();
    // Sleep 500 ms (2 Hz) in 50 ms slices for crisp shutdown
    for (int i = 0; i < 10 && ctx.running(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 1C: soundd (20 Hz, AlwaysRun) — Native Android AAudio alerts
// ---------------------------------------------------------------------------
void NativePipeline::thread_soundd(ThreadContext& ctx) {
  SoundNdk sound;
  sound.run_loop(ctx.stop_token(), [&] { ctx.heartbeat(); }, bus_);
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 1B: pandad (100 Hz CAN RX + 2 Hz health/heartbeat, AlwaysRun)
// Ports selfdrive/boardd/{boardd.cc, panda.cc, panda_comms.cc, pandad.py}
// Direct Linux usbdevfs ioctl transport over Android UsbManager one-time FD!
// ---------------------------------------------------------------------------
void NativePipeline::thread_pandad(ThreadContext& ctx) {
  std::vector<std::unique_ptr<PandaDaemon>> daemons;
  uint64_t active_gen = 0;
  uint64_t last_sendcan_seq = 0;
  int64_t last_state_ns = 0;
  int64_t last_log_ns = 0;
  bool safety_setter_applied = false;

  auto publish_disconnected = [&]() {
    PandaStateMsg ps{};
    ps.connected = false;
    ps.valid = false;
    bus_.panda_state.publish(ps);
    CarStateMsg cs{};
    bus_.car_state.latest(cs);
    if (cs.panda_connected || cs.can_valid || !cs.can_timeout) {
      cs.panda_connected = false;
      cs.can_valid = false;
      cs.can_timeout = true;
      bus_.car_state.publish(cs);
    }
  };

  while (ctx.running()) {
    int new_fd = -1;
    std::string new_serial;
    uint16_t new_pid = 0;
    uint64_t cur_gen = 0;
    {
      std::lock_guard lk(panda_usb_mtx_);
      cur_gen = panda_usb_gen_;
      if (cur_gen != active_gen) {
        new_fd = panda_usb_fd_;
        new_serial = panda_usb_serial_;
        new_pid = panda_usb_pid_;
      }
    }

    if (cur_gen != active_gen) {
      active_gen = cur_gen;
      pigeon_device_.publish(nullptr);
      daemons.clear();
      safety_setter_applied = false;
      if (new_fd >= 0) {
        auto handle = std::make_unique<PandaUsbFdHandle>(new_fd, new_serial, /*take_dup=*/true);
        const bool is_bootstub = (new_pid == kPandaUsbPidBootstub);
        const uint32_t bus_offset = static_cast<uint32_t>(daemons.size() * kPandaBusCnt);
        auto dev = std::make_shared<PandaDevice>(std::move(handle), bus_offset, is_bootstub);
        if (dev->connected()) {
          const auto& pv = dev->packet_versions();
          char sig_hex[17] = {0};
          const auto& sig = dev->fw_signature();
          for (size_t i = 0; i < std::min<size_t>(sig.size(), 8); ++i) {
            std::snprintf(&sig_hex[i * 2], 3, "%02x", sig[i]);
          }
          LP_PIPE_LOGI("LP_PANDA connected: type=%s(%u) serial=%s fw=\"%s\" pkt_ver=(h:%u,c:%u,ch:%u) sig=%s bootstub=%d",
                       panda_type_name(dev->hw_type()),
                       static_cast<unsigned>(dev->hw_type()),
                       dev->hw_serial().c_str(),
                       dev->fw_version_str().c_str(),
                       pv.health_version, pv.can_version, pv.can_health_version,
                       sig_hex, is_bootstub ? 1 : 0);
          if (!is_bootstub && dev->hw_type() == PandaType::GreyPanda) pigeon_device_.publish(dev);
          daemons.push_back(std::make_unique<PandaDaemon>(std::move(dev)));
          last_state_ns = 0;
        } else {
          LP_PIPE_LOGE("LP_PANDA failed to open usbdevfs handle for fd=%d", new_fd);
          publish_disconnected();
        }
      } else {
        publish_disconnected();
      }
    }

    if (daemons.empty() || !daemons[0]->connected()) {
      if (!daemons.empty()) {
        LP_PIPE_LOGW("LP_PANDA connection lost; resetting daemon");
        pigeon_device_.publish(nullptr);
        daemons.clear();
      }
      const int64_t now_ns = monotonic_time_ns();
      if (now_ns - last_state_ns >= 500'000'000LL) {
        publish_disconnected();
        last_state_ns = now_ns;
      }
      ctx.heartbeat();
      std::unique_lock lk(panda_usb_mtx_);
      panda_usb_cv_.wait_for(lk, std::chrono::milliseconds(100), [&] {
        return !ctx.running() || panda_usb_gen_ != active_gen;
      });
      continue;
    }

    auto& daemon = daemons[0];

    // 1) 100 Hz CAN RX polling (always publish can_rx at 100 Hz, paced to 10 ms)
    const auto t_tick0 = std::chrono::steady_clock::now();
    CanBatchMsg rx_batch{};
    for (auto& d : daemons) {
      CanBatchMsg sub{};
      (void)d->poll_can_rx(sub);
      rx_batch.mono_time_ns = sub.mono_time_ns;
      rx_batch.valid = rx_batch.valid && sub.valid;
      rx_batch.frames.insert(rx_batch.frames.end(), sub.frames.begin(), sub.frames.end());
    }
    bus_.can_rx.publish(rx_batch);

    // 2) Drain outbound sendcan (fail-closed allow_tx=false while blank vehicle NO_OUTPUT)
    CanBatchMsg tx_batch{};
    uint64_t sc_seq = 0;
    if (bus_.sendcan.latest(tx_batch, &sc_seq) && sc_seq > last_sendcan_seq) {
      last_sendcan_seq = sc_seq;
      for (auto& d : daemons) {
        d->send_can_batch(tx_batch, /*allow_tx=*/false);
      }
    }

    // 3) 2 Hz Panda health + peripheralState + peripheral_control + safety_setter + heartbeat
    const int64_t now_ns = monotonic_time_ns();
    if (now_ns - last_state_ns >= 500'000'000LL) {
      ControlsStateMsg ctrl{};
      bus_.controls_state.latest(ctrl);
      const PandaStateMsg ps = daemon->poll_state_2hz(ctrl.enabled, /*force_no_output=*/true);
      bus_.panda_state.publish(ps);
      bus_.peripheral_state.publish(daemon->build_peripheral_state(ps));

      // Live safety_setter_thread equivalent (blank vehicle -> SafetyMode::NoOutput)
      if (!safety_setter_applied && ctrl.valid) {
        SafetyConfig blank_cfg{SafetyMode::NoOutput, 0U, 0U};
        safety_setter_applied = daemon->apply_safety_config(blank_cfg, true, true, false);
      }

      // Live peripheral_control_thread equivalent (fan/IR/USB power/RTC)
      const bool ign_on = ps.ignition_line || ps.ignition_can;
      daemon->peripheral_control_tick(/*charging_disabled=*/false, 0U, 0, false, ign_on);

      // Honest CAN liveness from CanMonitor (NOT Panda USB comms health!)
      const bool can_timeout = daemon->can_monitor().is_can_timeout(now_ns);
      const bool can_valid = daemon->can_monitor().is_can_valid(now_ns, ps);
      CarStateMsg cs{};
      bus_.car_state.latest(cs);
      if (cs.panda_connected != ps.connected ||
          cs.can_valid != can_valid ||
          cs.can_timeout != can_timeout) {
        cs.panda_connected = ps.connected;
        cs.can_valid = can_valid;
        cs.can_timeout = can_timeout;
        bus_.car_state.publish(cs);
      }

      if (now_ns - last_log_ns >= 2'000'000'000LL) {
        LP_PIPE_LOGI("LP_PANDA health: type=%s V=%umV I=%umA ign=(line:%d,can:%d) safety=%u pwr_save=%d hb_lost=%d can=(valid:%d,tmo:%d) up=%us rx=%.1f/s(tot:%llu) err=%u",
                     ps.panda_type_str.c_str(),
                     ps.voltage_mv, ps.current_ma,
                     ps.ignition_line ? 1 : 0, ps.ignition_can ? 1 : 0,
                     static_cast<unsigned>(ps.safety_model),
                     ps.power_save_enabled ? 1 : 0,
                     ps.heartbeat_lost ? 1 : 0,
                     can_valid ? 1 : 0, can_timeout ? 1 : 0,
                     ps.uptime,
                     ps.rx_fps,
                     static_cast<unsigned long long>(ps.total_rx_frames),
                     ps.checksum_errors);
        last_log_ns = now_ns;
      }
      last_state_ns = now_ns;
    }

    ctx.heartbeat();
    const auto elapsed = std::chrono::steady_clock::now() - t_tick0;
    constexpr auto kCanPeriod = std::chrono::milliseconds(10);  // 100 Hz
    if (elapsed < kCanPeriod) {
      std::this_thread::sleep_for(kCanPeriod - elapsed);
    }
  }

  pigeon_device_.publish(nullptr);
  daemons.clear();
  publish_disconnected();
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 2: sensord (100 Hz, OnlyOnroad) — Android NDK ASensorManager IMU
// ---------------------------------------------------------------------------
void NativePipeline::thread_sensord(ThreadContext& ctx) {
  SensorNdk sensor;
  sensor.run_loop(ctx.stop_token(), [&] { ctx.heartbeat(); }, bus_);
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 3: camerad (20-30 Hz, AlwaysRun) — NDK Camera2 -> Zero-Copy VisionFrameHub
// ---------------------------------------------------------------------------
void NativePipeline::thread_camerad(ThreadContext& ctx) {
  setpriority(PRIO_PROCESS, 0, -8);

  CameraNdk camera;
  CameraNdk driver;
  std::string front_id;
  for (const auto& info : CameraNdk::enumerate_cameras()) {
    if (info.facing == ACAMERA_LENS_FACING_FRONT) {
      front_id = info.id;
      break;
    }
  }
  bool driver_streaming = false;
  auto open_cam = [&](const std::string& pref_id, bool allow_driver = true) -> bool {
    driver_frames_.publish(nullptr);
    driver.stop();
    driver_streaming = false;
    std::string err;
    bool road_open = camera.open(kEonRoadWidth, kEonRoadHeight, kModelFreq, &err, pref_id);
    if (road_open && allow_driver && !front_id.empty() && front_id != camera.active_camera_id()) {
      driver_streaming = driver.open(640, 480, 10, &err, front_id, /*cpu_yuv=*/true);
      if (!driver_streaming) LP_PIPE_LOGW("Driver camera unavailable: %s", err.c_str());
    }
    if (road_open) road_open = camera.start_capture(&err);
    if (road_open && driver_streaming) {
      driver_streaming = driver.start_capture(&err);
      if (driver_streaming) {
        LP_PIPE_LOGI("Driver camera streaming id=%s %dx%d @ %d fps", driver.active_camera_id().c_str(),
                     driver.width(), driver.height(), driver.actual_fps());
      } else {
        LP_PIPE_LOGW("Driver camera session unavailable: %s", err.c_str());
        // Retry the road camera independently after a failed concurrent session.
        road_open = camera.start(kEonRoadWidth, kEonRoadHeight, kModelFreq, &err, pref_id);
      }
    }
    if (!road_open) {
      const bool retry_road = driver_streaming || !pref_id.empty();
      driver.stop();
      driver_streaming = false;
      if (retry_road) road_open = camera.start(kEonRoadWidth, kEonRoadHeight, kModelFreq, &err);
    }
    if (!road_open) {
      LP_PIPE_LOGE("camerad start(%s) failed: %s", pref_id.c_str(), err.c_str());
      return false;
    }
    {
      std::lock_guard lk(cfg_mtx_);
      active_camera_id_ = camera.active_camera_id();
      active_cam_w_ = camera.width();
      active_cam_h_ = camera.height();
      auto_sensor_k_ = camera.intrinsics();
      active_intrinsics_ = get_active_intrinsics_locked();
    }
    LP_PIPE_LOGI("camerad streaming id=%s %dx%d @ %d fps",
                 camera.active_camera_id().c_str(), camera.width(), camera.height(), camera.actual_fps());
    return true;
  };

  std::string initial_cam;
  {
    std::lock_guard lk(cfg_mtx_);
    initial_cam = desired_camera_id_;
  }
  if (!open_cam(initial_cam)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    return;  // managerd will retry automatically
  }

  bool logged_first = false;
  int64_t last_road_frame = monotonic_time_ns();
  while (ctx.running()) {
    if (camera_switch_req_.exchange(false, std::memory_order_acq_rel)) {
      std::string next_id;
      {
        std::lock_guard lk(cfg_mtx_);
        next_id = desired_camera_id_;
      }
      frame_hub_.clear();
      camera.stop();
      if (!open_cam(next_id)) return;
      last_road_frame = monotonic_time_ns();
      logged_first = false;
    }

    CameraFrame front{};
    if (driver_streaming && driver.acquire_latest(front, 0)) {
      const int rotation = (driver.sensor_orientation() + display_rotation_.load()) % 360;
      auto frame = copy_driver_frame(front, rotation);
      CameraNdk::release_frame(front);
      if (frame) driver_frames_.publish(std::move(frame));
    }

    CameraFrame raw{};
    if (!camera.acquire_latest(raw, 60)) {
      if (driver_streaming && monotonic_time_ns() - last_road_frame > 1'500'000'000LL) {
        const auto road_id = camera.active_camera_id();
        frame_hub_.clear();
        LP_PIPE_LOGW("Concurrent camera stopped road frames, reopening road camera alone");
        if (!open_cam(road_id, /*allow_driver=*/false)) return;
        last_road_frame = monotonic_time_ns();
      }
      ctx.heartbeat();
      continue;
    }
    last_road_frame = raw.acquired_ns;

    if (!logged_first && raw.ahb) {
      AHardwareBuffer_Desc d{};
      AHardwareBuffer_describe(raw.ahb, &d);
      LP_PIPE_LOGI("First camera AHB: %ux%u stride=%u fmt=0x%x usage=0x%llx",
                   d.width, d.height, d.stride, d.format, static_cast<unsigned long long>(d.usage));
      logged_first = true;
    }

    Mat3 active_k{};
    {
      std::lock_guard lk(cfg_mtx_);
      active_k = active_intrinsics_;
    }

    auto shared = std::make_shared<SharedCameraFrame>(raw, camera.actual_fps(), active_k);
    frame_hub_.publish(shared);

    RoadCameraStateMsg cmsg{};
    cmsg.frame_id = shared->frame_id;
    cmsg.timestamp_eof_ns = shared->acquired_ns;
    cmsg.width = shared->width;
    cmsg.height = shared->height;
    cmsg.actual_fps = shared->actual_fps;
    cmsg.dropped_frames = camera.dropped_frames();
    cmsg.intrinsics = active_k;
    bus_.road_camera_state.publish(cmsg);
    ctx.heartbeat();
  }

  driver_frames_.publish(nullptr);
  frame_hub_.clear();
  driver.stop();
  camera.stop();
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 4: modeld (20.0 Hz, OnlyOnroad) — Offscreen GLES3 Warp + OpenCL FP16 Thneed
// ---------------------------------------------------------------------------
void NativePipeline::thread_modeld(ThreadContext& ctx) {
  setpriority(PRIO_PROCESS, 0, -10);

  const auto t0 = std::chrono::steady_clock::now();
  std::string err;
  std::vector<uint8_t> model_bytes;
  if (!load_model_bytes(model_bytes, &err)) {
    LP_PIPE_LOGE("modeld load_model_bytes failed: %s", err.c_str());
    return;
  }

  DrivingEngine engine;
  if (!engine.init_from_memory(model_bytes, cache_dir_, is_rhd_.load(std::memory_order_relaxed), true, &err)) {
    LP_PIPE_LOGE("modeld DrivingEngine init failed: %s", err.c_str());
    return;
  }
  model_bytes.clear();
  model_bytes.shrink_to_fit();
  const double init_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  // Dedicated offscreen Pbuffer EGL/GLES3 context for concurrent zero-copy warp!
  GlRenderer warp_gl;
  bool has_pbuffer = warp_gl.init_offscreen_pbuffer(&err);
  if (has_pbuffer) {
    warp_gl.attach_opencl(engine.cl(), &err);
  } else {
    LP_PIPE_LOGW("modeld offscreen Pbuffer unavailable (%s)", err.c_str());
  }

  const bool use_shared_warp_ahb = has_pbuffer && warp_gl.has_shared_warped_cl();
  const bool use_egl_image_cl = has_pbuffer && warp_gl.shared_warped_is_egl_image();
  const char* zc_label = use_shared_warp_ahb
                             ? (use_egl_image_cl ? "ZC-EGL-IMG-CL" : "ZC-EGL-AHB-CL")
                             : (engine.cl().has_arm_import_ahb ? "ZC-DIRECT-AHB-CL" : "CL-FALLBACK");

  {
    std::lock_guard lk(cfg_mtx_);
    gpu_name_ = engine.cl().device_name;
    zero_copy_mode_ = zc_label;
    model_kernels_ = static_cast<int>(engine.runner().kernel_count());
    model_cache_hits_ = static_cast<int>(engine.runner().cached_program_hits());
    model_programs_ = static_cast<int>(engine.runner().program_count());
    model_init_ms_ = init_ms;
  }
  LP_PIPE_LOGI("modeld ready in %.1f ms (CL=%s, kernels=%zu, cache=%zu/%zu, mode=%s)",
               init_ms, engine.cl().device_name.c_str(), engine.runner().kernel_count(),
               engine.runner().cached_program_hits(), engine.runner().program_count(), zc_label);

  constexpr int64_t kTargetPeriodNs = 1000000000LL / kModelFreq;  // 50 ms (20.0 Hz)
  uint64_t last_frame_seq = 0;
  int64_t next_target_ns = 0;
  int64_t last_log_ns = monotonic_time_ns();
  uint64_t log_frames = 0;
  bool last_rhd = is_rhd_.load(std::memory_order_relaxed);
  double ema_e2e_ms = 0.0, ema_pre_ms = 0.0, ema_inf_ms = 0.0;
  std::string last_cam_id;

  while (ctx.running()) {
    // Pause heavy OpenCL inference while user is calibrating checkerboard intrinsics
    if (intrinsic_calib_active_.load(std::memory_order_acquire)) {
      next_target_ns = 0;
      ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    auto frame = frame_hub_.wait_next(last_frame_seq, 60, ctx.stop_token());
    if (!frame || !frame->ahb) {
      ctx.heartbeat();
      continue;
    }

    // Phase-locked 20.00 Hz pacer (handles 30/60 Hz camera feeds cleanly with 0 jitter)
    const int64_t now_ns = monotonic_time_ns();
    if (frame->actual_fps > kModelFreq) {
      if (next_target_ns == 0) {
        next_target_ns = now_ns;
      } else {
        const int64_t half_cam_period_ns = 500000000LL / std::max(frame->actual_fps, 24);
        if (now_ns + half_cam_period_ns < next_target_ns) {
          continue;
        }
      }
      next_target_ns += kTargetPeriodNs;
      if (now_ns - next_target_ns > 2 * kTargetPeriodNs) {
        next_target_ns = now_ns + kTargetPeriodNs;
      }
    }

    const bool cur_rhd = is_rhd_.load(std::memory_order_relaxed);
    if (cur_rhd != last_rhd) {
      last_rhd = cur_rhd;
      engine.set_rhd(cur_rhd);
    }

    {
      std::lock_guard lk(cfg_mtx_);
      if (active_camera_id_ != last_cam_id) {
        last_cam_id = active_camera_id_;
        engine.reset_temporal_state();
      }
    }

    LiveCalibrationMsg cal_msg{};
    Vec3d rpy_calib{{0.0, 0.0, 0.0}};
    if (bus_.live_calibration.latest(cal_msg)) {
      rpy_calib = cal_msg.snap.smooth_rpy;
    }

    LateralPlanMsg lat_msg{};
    int desire_idx = 0;
    if (bus_.lateral_plan.latest(lat_msg)) {
      desire_idx = static_cast<int>(lat_msg.desire);
    }

    const Mat3 warp_mat = compute_model_warp_matrix(rpy_calib, frame->intrinsics, false, 1.0f);
    ParsedDrivingOutput parsed{};
    StepTimingsMs step_t{};
    bool infer_ok = false;

    if (use_shared_warp_ahb) {
      const auto tw0 = std::chrono::steady_clock::now();
      warp_gl.bind_camera_ahb(frame->ahb);
      warp_gl.render_warp_to_shared_ahb(warp_mat, frame->width, frame->height);
      warp_gl.release_camera_ahb();
      const auto tw1 = std::chrono::steady_clock::now();
      const double gl_warp_ms = std::chrono::duration<double, std::milli>(tw1 - tw0).count();

      if (use_egl_image_cl) {
        infer_ok = engine.step_warped_egl_image_cl(warp_gl.shared_warped_clmem(), parsed, &step_t, desire_idx, &err);
      } else {
        infer_ok = engine.step_warped_rgba_cl(warp_gl.shared_warped_clmem(),
                                              warp_gl.shared_warped_row_stride_bytes(),
                                              parsed, &step_t, desire_idx, &err);
      }
      step_t.preprocess_ms += gl_warp_ms;
    } else if (engine.cl().has_arm_import_ahb && engine.cl().api.clImportMemoryARM) {
      const cl_import_properties_arm props[] = {
          CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM, 0,
      };
      cl_int cl_err = CL_SUCCESS;
      cl_mem cam_cl = engine.cl().api.clImportMemoryARM(
          engine.cl().context, CL_MEM_READ_ONLY, props, frame->ahb, 0, &cl_err);
      if (cl_err == CL_SUCCESS && cam_cl) {
        AHardwareBuffer_Desc desc{};
        AHardwareBuffer_describe(frame->ahb, &desc);
        const auto layout = YuvBufferLayout::semi_planar_nv21(frame->width, frame->height, static_cast<int>(desc.stride));
        infer_ok = engine.step_yuv_cl(cam_cl, layout, warp_mat, parsed, &step_t, desire_idx, false, &err);
        engine.cl().api.clReleaseMemObject(cam_cl);
      }
    }

    if (!infer_ok) {
      if (!err.empty()) LP_PIPE_LOGE("modeld inference error: %s", err.c_str());
      continue;
    }

    const int64_t done_ns = monotonic_time_ns();
    const double e2e_ms = static_cast<double>(done_ns - frame->acquired_ns) / 1e6;
    ema_e2e_ms = (ema_e2e_ms == 0.0) ? e2e_ms : (0.85 * ema_e2e_ms + 0.15 * e2e_ms);
    ema_pre_ms = (ema_pre_ms == 0.0) ? step_t.preprocess_ms : (0.85 * ema_pre_ms + 0.15 * step_t.preprocess_ms);
    ema_inf_ms = (ema_inf_ms == 0.0) ? step_t.inference_ms : (0.85 * ema_inf_ms + 0.15 * step_t.inference_ms);

    // Publish modelV2 + cameraOdometry to ServiceBus (exact stock driving.cc split!)
    ModelV2Msg mmsg{};
    mmsg.frame_id = frame->frame_id;
    mmsg.timestamp_eof_ns = done_ns;
    mmsg.preprocess_ms = ema_pre_ms;
    mmsg.inference_ms = ema_inf_ms;
    mmsg.out = parsed;
    mmsg.zero_copy_mode = zc_label;
    mmsg.valid = true;
    bus_.model_v2.publish(mmsg);

    CameraOdometryMsg odom{};
    odom.frame_id = frame->frame_id;
    odom.timestamp_eof_ns = done_ns;
    odom.trans = {{parsed.pose_trans[0], parsed.pose_trans[1], parsed.pose_trans[2]}};
    odom.rot = {{parsed.pose_rot[0], parsed.pose_rot[1], parsed.pose_rot[2]}};
    odom.trans_std = {{parsed.pose_trans_std[0], parsed.pose_trans_std[1], parsed.pose_trans_std[2]}};
    odom.rot_std = {{parsed.pose_rot_std[0], parsed.pose_rot_std[1], parsed.pose_rot_std[2]}};
    odom.valid = true;
    bus_.camera_odometry.publish(odom);
    ctx.heartbeat();  // True 20.0 Hz inference heartbeat!

    ++log_frames;
    if (done_ns - last_log_ns >= 1000000000LL) {
      const double win_s = static_cast<double>(done_ns - last_log_ns) / 1e9;
      const double meas_fps = static_cast<double>(log_frames) / win_s;
      RoadCameraStateMsg cstat{};
      bus_.road_camera_state.latest(cstat);
      LP_PIPE_LOGI("LP_BENCH fps=%.2f e2e_ms=%.2f pre_ms=%.2f inf_ms=%.2f cam=%dx%d mode=%s cal=%d%% drop=%llu lane_probs=[%.2f,%.2f,%.2f,%.2f]",
                   meas_fps, ema_e2e_ms, ema_pre_ms, ema_inf_ms,
                   frame->width, frame->height, zc_label, cal_msg.snap.cal_perc,
                   static_cast<unsigned long long>(cstat.dropped_frames),
                   parsed.lane_line_probs[0], parsed.lane_line_probs[1],
                   parsed.lane_line_probs[2], parsed.lane_line_probs[3]);
      last_log_ns = done_ns;
      log_frames = 0;
    }
  }

  warp_gl.destroy();
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 5: calibrationd (20 Hz ingest / 4 Hz publish, OnlyOnroad)
// ---------------------------------------------------------------------------
void NativePipeline::thread_calibrationd(ThreadContext& ctx) {
  LiveCalibrator calibrator;
  if (calibrator.load_from_file(calib_path_)) {
    const auto s0 = calibrator.snapshot();
    LP_PIPE_LOGI("calibrationd restored: status=%s perc=%d%% blocks=%d",
                 LiveCalibrator::status_name(s0.status), s0.cal_perc, s0.valid_blocks);
  }

  // Publish initial state immediately so controlsd & ui have valid liveCalibration on frame 0
  {
    LiveCalibrationMsg init_msg{};
    init_msg.snap = calibrator.snapshot();
    init_msg.valid = true;
    bus_.live_calibration.publish(init_msg);
  }

  uint64_t odom_seq = 0;
  uint64_t step_cnt = 0;
  while (ctx.running()) {
    if (reset_calib_req_.exchange(false, std::memory_order_acq_rel)) {
      calibrator.reset();
      std::remove(calib_path_.c_str());
      LiveCalibrationMsg m{};
      m.snap = calibrator.snapshot();
      m.valid = true;
      bus_.live_calibration.publish(m);
      LP_PIPE_LOGI("calibrationd reset & removed persisted file");
    }

    CameraOdometryMsg odom{};
    if (bus_.camera_odometry.wait_next(odom_seq, odom, 100, ctx.stop_token())) {
      CarStateMsg cs{};
      bus_.car_state.latest(cs);
      calibrator.handle_v_ego(cs.v_ego);
      calibrator.handle_cam_odom(odom.trans, odom.rot, odom.trans_std);
      if (calibrator.write_this_cycle()) {
        calibrator.save_to_file(calib_path_);
      }
      // Publish at 4 Hz (every 5th 20 Hz cameraOdometry frame, exact stock calibrationd.py:287)
      if ((step_cnt++ % 5) == 0) {
        LiveCalibrationMsg m{};
        m.snap = calibrator.snapshot();
        m.valid = true;
        bus_.live_calibration.publish(m);
      }
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 6: locationd (20 Hz, OnlyOnroad) — Rednose 22-State LiveKalman ESKF
// ---------------------------------------------------------------------------
void NativePipeline::thread_locationd(ThreadContext& ctx) {
  LocalizerService localizer;
  uint64_t odom_seq = 0;
  uint64_t imu_seq = 0;
  uint64_t cal_seq = 0;
  uint64_t gps_seq = 0;

  while (ctx.running()) {
    CameraOdometryMsg odom{};
    const bool got_odom = bus_.camera_odometry.wait_next(odom_seq, odom, 60, ctx.stop_token());
    const double now_s = static_cast<double>(monotonic_time_ns()) * 1e-9;

    ImuSensorMsg imu{};
    uint64_t cur_imu_seq = 0;
    if (bus_.imu_sensor.latest(imu, &cur_imu_seq) && cur_imu_seq != imu_seq) {
      imu_seq = cur_imu_seq;
      localizer.handle_imu(now_s, imu);
    }

    GpsLocationMsg gps{};
    uint64_t cur_gps_seq = 0;
    if (bus_.gps_location.latest(gps, &cur_gps_seq) && cur_gps_seq != gps_seq) {
      gps_seq = cur_gps_seq;
      localizer.handle_gps(now_s, gps);
    }

    GnssMeasurementsMsg gnss{};
    if (bus_.gnss_measurements.latest(gnss) && gnss.pos_valid) {
      localizer.handle_gnss(now_s, gnss);
    }

    LiveCalibrationMsg cal{};
    uint64_t cur_cal_seq = 0;
    if (bus_.live_calibration.latest(cal, &cur_cal_seq) && cur_cal_seq != cal_seq) {
      cal_seq = cur_cal_seq;
      localizer.handle_live_calib(now_s, cal);
    }

    CarStateMsg cs{};
    if (bus_.car_state.latest(cs)) {
      localizer.handle_car_state(now_s, cs);
    }

    if (got_odom) {
      localizer.handle_cam_odo(now_s, odom);
      const LiveLocationKalmanMsg llk = localizer.build_live_location(now_s);
      bus_.live_location_kalman.publish(llk);
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 7: paramsd (20 Hz, OnlyOnroad) — Rednose 9-State CarKalman EKF
// ---------------------------------------------------------------------------
void NativePipeline::thread_paramsd(ThreadContext& ctx) {
  ParamsLearnerService learner;
  uint64_t llk_seq = 0;

  while (ctx.running()) {
    LiveLocationKalmanMsg llk{};
    if (bus_.live_location_kalman.wait_next(llk_seq, llk, 100, ctx.stop_token())) {
      const double now_s = static_cast<double>(monotonic_time_ns()) * 1e-9;
      CarStateMsg cs{};
      if (bus_.car_state.latest(cs)) {
        learner.handle_car_state(now_s, cs);
      }
      learner.handle_live_location(now_s, llk);
      bus_.live_parameters.publish(learner.get_msg());
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 8: torqued (4 Hz publish, OnlyOnroad) — Online TorqueBuckets + SVD/TLS
// ---------------------------------------------------------------------------
void NativePipeline::thread_torqued(ThreadContext& ctx) {
  TorqueEstimator estimator;
  uint64_t llk_seq = 0;
  uint64_t frame = 0;

  while (ctx.running()) {
    LiveLocationKalmanMsg llk{};
    if (bus_.live_location_kalman.wait_next(llk_seq, llk, 100, ctx.stop_token())) {
      const double now_s = static_cast<double>(monotonic_time_ns()) * 1e-9;
      CarStateMsg cs{};
      ControlsStateMsg ctrl{};
      if (bus_.car_state.latest(cs)) {
        estimator.handle_car_state(now_s, cs.v_ego, cs.steering_pressed);
      }
      if (bus_.controls_state.latest(ctrl)) {
        estimator.handle_car_control(now_s, 0.0, ctrl.active);
      }
      estimator.handle_live_location(now_s, llk.angular_velocity_calib[2], llk.orientation_ned[0]);
      if ((frame++ % 5) == 0) {
        bus_.live_torque_parameters.publish(estimator.get_msg(llk.valid));
      }
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 9: radard (20 Hz, OnlyOnroad) — ports selfdrive/controls/radard.py
// ---------------------------------------------------------------------------
void NativePipeline::thread_radard(ThreadContext& ctx) {
  RadarD radar(0.05, 0);
  uint64_t md_seq = 0;
  std::vector<RadarPointInput> empty_pts;

  while (ctx.running()) {
    ModelV2Msg md{};
    if (bus_.model_v2.wait_next(md_seq, md, 100, ctx.stop_token())) {
      CarStateMsg cs{};
      const bool cs_ok = bus_.car_state.latest(cs);
      VisionLeadInput l0{};
      l0.x = md.out.leads_v3[0].x[0];
      l0.y = md.out.leads_v3[0].y[0];
      l0.v = md.out.leads_v3[0].v[0];
      l0.x_std = md.out.leads_v3[0].x_std[0];
      l0.y_std = md.out.leads_v3[0].y_std[0];
      l0.v_std = md.out.leads_v3[0].v_std[0];
      l0.prob = md.out.leads_v3[0].prob;

      VisionLeadInput l1{};
      l1.x = md.out.leads_v3[1].x[0];
      l1.y = md.out.leads_v3[1].y[0];
      l1.v = md.out.leads_v3[1].v[0];
      l1.x_std = md.out.leads_v3[1].x_std[0];
      l1.y_std = md.out.leads_v3[1].y_std[0];
      l1.v_std = md.out.leads_v3[1].v_std[0];
      l1.prob = md.out.leads_v3[1].prob;

      const double model_v_ego = cs_ok && cs.can_valid ? cs.v_ego : static_cast<double>(md.out.pose_trans[0]);
      const RadarStateMsg rs = radar.update(cs.v_ego, cs_ok, l0, l1, model_v_ego, true,
                                            empty_pts, md.timestamp_eof_ns, bus_.car_state.last_timestamp_ns());
      bus_.radar_state.publish(rs);
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 7: plannerd (20 Hz, OnlyOnroad) — Lateral + Longitudinal Planner
// ---------------------------------------------------------------------------
void NativePipeline::thread_plannerd(ThreadContext& ctx) {
  DrivingPlanner planner;
  uint64_t md_seq = 0;

  while (ctx.running()) {
    ModelV2Msg md{};
    if (bus_.model_v2.wait_next(md_seq, md, 100, ctx.stop_token())) {
      RadarStateMsg rs{};
      CarStateMsg cs{};
      ControlsStateMsg ctrl{};
      bus_.radar_state.latest(rs);
      bus_.car_state.latest(cs);
      bus_.controls_state.latest(ctrl);

      LateralPlanMsg lat{};
      LongitudinalPlanMsg lon{};
      UiPlanMsg uip{};
      planner.update(md, rs, cs, ctrl, LongitudinalPersonality::Standard, lat, lon, &uip);
      bus_.lateral_plan.publish(lat);
      bus_.longitudinal_plan.publish(lon);
      if (uip.valid) bus_.ui_plan.publish(uip);
    }
    ctx.heartbeat();
  }
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 8: controlsd (100 Hz, OnlyOnroad) — State Machine & Stock Alert Arbitration
// ---------------------------------------------------------------------------
void NativePipeline::thread_controlsd(ThreadContext& ctx) {
  ControlsManager controls;
  constexpr auto kPeriod = std::chrono::milliseconds(10);  // 100 Hz

  while (ctx.running()) {
    const auto t0 = std::chrono::steady_clock::now();
    CarStateMsg cs{};
    LiveCalibrationMsg cal{};
    DeviceStateMsg dev{};
    LateralPlanMsg lat{};
    LongitudinalPlanMsg lon{};
    ManagerStateMsg mgr{};
    PandaStateMsg ps{};
    LiveLocationKalmanMsg loc{};
    LiveParametersMsg lp_msg{};
    LiveTorqueParametersMsg ltp_msg{};
    ModelV2Msg md{};
    CanBatchMsg can_rx{};
    DriverMonitoringStateMsg dm{};
    bus_.car_state.latest(cs);
    bus_.live_calibration.latest(cal);
    bus_.device_state.latest(dev);
    bus_.lateral_plan.latest(lat);
    bus_.longitudinal_plan.latest(lon);
    bus_.manager_state.latest(mgr);
    const bool has_ps = bus_.panda_state.latest(ps);
    const bool has_loc = bus_.live_location_kalman.latest(loc);
    const bool has_lp = bus_.live_parameters.latest(lp_msg);
    const bool has_ltp = bus_.live_torque_parameters.latest(ltp_msg);
    const bool has_md = bus_.model_v2.latest(md);
    const bool has_dm = bus_.driver_monitoring_state.latest(dm);
    if (bus_.can_rx.latest(can_rx)) {
      controls.data_sample(can_rx, has_ps ? &ps : nullptr, cs);
    }

    const ServiceHealthSnapshot health = ServiceHealthSnapshot::capture(
        bus_, intrinsic_calib_active_.load(std::memory_order_acquire));

    CarControlMsg cc{};
    const ControlsStateMsg out = controls.step(
        cs, cal, dev, lat, lon, mgr,
        openpilot_enabled_.load(std::memory_order_relaxed),
        experimental_mode_.load(std::memory_order_relaxed),
        is_metric_.load(std::memory_order_relaxed),
        health,
        has_ps ? &ps : nullptr,
        has_loc ? &loc : nullptr,
        has_lp ? &lp_msg : nullptr,
        has_md ? &md : nullptr,
        has_ltp ? &ltp_msg : nullptr,
        &cc,
        has_dm ? &dm : nullptr);
    bus_.controls_state.publish(out);
    if (cc.valid) bus_.car_control.publish(cc);
    ctx.heartbeat();

    const auto elapsed = std::chrono::steady_clock::now() - t0;
    if (elapsed < kPeriod) {
      std::this_thread::sleep_for(kPeriod - elapsed);
    }
  }
}

// ---------------------------------------------------------------------------
// Driver camera inference and the driver-monitoring state machine.
// ---------------------------------------------------------------------------
void NativePipeline::thread_dmonitoringmodeld(ThreadContext& ctx) {
  try {
    DriverMonitoringModel model(asset_mgr_);
    uint64_t frame_seq = driver_frames_.sequence();
    uint32_t samples = 0;
    int64_t last_report = monotonic_time_ns();
    double inference_seconds = 0.0;

    while (ctx.running()) {
      std::shared_ptr<const DriverCameraFrame> frame;
      if (driver_frames_.wait_next(frame_seq, frame, 100, ctx.stop_token()) && frame &&
          monotonic_time_ns() - frame->acquired_ns < 350'000'000LL) {
        LiveCalibrationMsg calibration{};
        bus_.live_calibration.latest(calibration);
        const auto& rpy = calibration.snap.smooth_rpy;
        const std::array<float, 3> calib{static_cast<float>(rpy[0]), static_cast<float>(rpy[1]),
                                        static_cast<float>(rpy[2])};
        auto state = model.evaluate(*frame, is_rhd_.load(std::memory_order_relaxed), calib);
        if (state.valid && monotonic_time_ns() - frame->acquired_ns < 350'000'000LL) {
          ++samples;
          inference_seconds += state.model_execution_time;
          bus_.driver_state.publish(std::move(state));
        }
      }
      const int64_t now = monotonic_time_ns();
      if (now - last_report >= 5'000'000'000LL) {
        if (samples > 0) {
          LP_PIPE_LOGI("dmonitoringmodeld: %.1f Hz, %.1f ms/frame, road camera %.1f Hz",
                       samples * 1e9 / (now - last_report), inference_seconds * 1000.0 / samples,
                       bus_.road_camera_state.measured_hz());
        }
        samples = 0;
        inference_seconds = 0.0;
        last_report = now;
      }
      ctx.heartbeat();
    }
  } catch (const std::exception& error) {
    LP_PIPE_LOGE("dmonitoringmodeld failed: %s", error.what());
  }
  bus_.driver_state.publish(DriverStateMsg{});
}

void NativePipeline::thread_dmonitoringd(ThreadContext& ctx) {
  bool is_rhd = is_rhd_.load(std::memory_order_relaxed);
  const DriverMonitorSettings settings(/*tici=*/false, 0.1);
  DriverStatus dm(is_rhd, settings);
  constexpr auto kPeriod = std::chrono::milliseconds(100);  // 10 Hz (stock DT_DMON = 0.1s)
  bool had_model_input = false;
  uint64_t last_model_seq = 0;

  while (ctx.running()) {
    const auto t0 = std::chrono::steady_clock::now();
    CarStateMsg cs{};
    LiveCalibrationMsg cal{};
    ControlsStateMsg ctrl{};
    bus_.car_state.latest(cs);
    bus_.live_calibration.latest(cal);
    bus_.controls_state.latest(ctrl);

    const bool right_hand_drive = is_rhd_.load(std::memory_order_relaxed);
    if (right_hand_drive != is_rhd) {
      is_rhd = right_hand_drive;
      dm = DriverStatus(is_rhd, settings);
      had_model_input = false;
    }
    DriverStateMsg ds{};
    uint64_t model_seq = 0;
    const bool model_fresh = bus_.driver_state.latest(ds, &model_seq) && ds.valid &&
                             ds.is_rhd == is_rhd &&
                             monotonic_time_ns() - ds.frame_mono_time_ns < 350'000'000LL;
    if (model_fresh != had_model_input) {
      LP_PIPE_LOGI("dmonitoringd: camera model %s", model_fresh ? "active" : "unavailable");
      if (!model_fresh) dm.clear_model_observation();
      had_model_input = model_fresh;
    }
    ds.valid = model_fresh && model_seq != last_model_seq;
    if (ds.valid) last_model_seq = model_seq;
    const std::array<double, 3> rpy = {
        cal.snap.smooth_rpy[0], cal.snap.smooth_rpy[1], cal.snap.smooth_rpy[2]};
    const DriverMonitoringStateMsg out = dm.step_daemon(ds, rpy, cs, ctrl.enabled);
    bus_.driver_monitoring_state.publish(out);
    ctx.heartbeat();

    const auto elapsed = std::chrono::steady_clock::now() - t0;
    if (elapsed < kPeriod) {
      std::this_thread::sleep_for(kPeriod - elapsed);
    }
  }
}

// ---------------------------------------------------------------------------
// clocksd (1 Hz, OnlyOnroad) — Monotonic / Wall / Boottime Sync
// ---------------------------------------------------------------------------
void NativePipeline::thread_clocksd(ThreadContext& ctx) {
  while (ctx.running()) {
    bus_.clocks.publish(ClocksService::sample());
    ctx.heartbeat();
    for (int i = 0; i < 10 && ctx.running(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
}

// ---------------------------------------------------------------------------
// pigeond powers and streams a supported Panda UART receiver.
void NativePipeline::thread_pigeond(ThreadContext& ctx) {
  using namespace std::chrono_literals;
  while (ctx.running()) {
    std::shared_ptr<PandaDevice> panda;
    if (!pigeon_device_.latest(panda) || !panda || !panda->connected()) {
      ctx.heartbeat();
      std::this_thread::sleep_for(100ms);
      continue;
    }
    PigeonService receiver(*panda);
    const auto running = [&] {
      std::shared_ptr<PandaDevice> current;
      return ctx.running() && panda->connected() && pigeon_device_.latest(current) && current == panda;
    };
    bool started = false;
    try {
      started = receiver.start(running, [&] { ctx.heartbeat(); });
      if (started) {
        LP_PIPE_LOGI("pigeond: receiver configured");
        auto last_data = std::chrono::steady_clock::now();
        while (running() && std::chrono::steady_clock::now() - last_data < 3s) {
          auto bytes = receiver.read();
          if (!bytes.empty()) {
            last_data = std::chrono::steady_clock::now();
            bus_.ublox_raw.publish(UbloxRawMsg{std::move(bytes), monotonic_time_ns(), true});
          }
          ctx.heartbeat();
          std::this_thread::sleep_for(10ms);
        }
      }
    } catch (...) {
      receiver.stop(false);
      bus_.ublox_raw.publish(UbloxRawMsg{});
      throw;
    }

    receiver.stop(started && !ctx.running());
    bus_.ublox_raw.publish(UbloxRawMsg{});
    if (running()) {
      LP_PIPE_LOGW("pigeond: receiver %s, retrying", started ? "stopped sending bytes" : "initialization did not complete");
      for (int i = 0; i < 20 && running(); ++i) {
        ctx.heartbeat();
        std::this_thread::sleep_for(100ms);
      }
    }
  }
}

// ubloxd converts the ordered raw receiver stream into navigation fixes.
void NativePipeline::thread_ubloxd(ThreadContext& ctx) {
  UbloxMsgParser parser;
  auto pending = bus_.ublox_raw.record(128);
  uint64_t raw_seq = 0;
  while (ctx.running()) {
    UbloxRawMsg latest{};
    (void)bus_.ublox_raw.wait_next(raw_seq, latest, 100, ctx.stop_token());
    const auto batch = pending->drain();
    if (batch.dropped) parser.reset();
    for (const auto& sample : batch.samples) {
      const auto& raw = sample.message;
      if (!raw.valid) {
        parser.reset();
        pigeon_last_fix_ns_.store(0, std::memory_order_release);
        continue;
      }
      const float t_s = static_cast<float>(raw.mono_time_ns) * 1e-9f;
      for (const auto& packet : parser.feed_chunk(t_s, raw.data.data(), raw.data.size())) {
        if (packet.type == ublox::ParsedType::NavPvt && packet.gps_location.valid) {
          pigeon_last_fix_ns_.store(raw.mono_time_ns, std::memory_order_release);
          bus_.gps_location.publish(packet.gps_location);
        }
      }
    }
    ctx.heartbeat();
  }
  pigeon_last_fix_ns_.store(0, std::memory_order_release);
}

void NativePipeline::thread_statsd(ThreadContext& ctx) {
  using namespace std::chrono_literals;
  StatsStorage storage(base_dir_ + "/stats");
  ParamsStore params(base_dir_ + "/params");
  StatsWindow window;
  bool started = false;
  auto next_flush = std::chrono::steady_clock::now() + 60s;
  auto flush = [&] {
    const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    try {
      if (!storage.persist(window.render(started, now, params.get("DongleId").value_or("")), now)) {
        LP_PIPE_LOGW("statsd: could not store metrics window");
      }
    } catch (const std::exception& error) {
      LP_PIPE_LOGW("statsd: %s", error.what());
    }
    window = {};
    next_flush = std::chrono::steady_clock::now() + 60s;
  };

  while (ctx.running()) {
    DeviceStateMsg device{};
    if (bus_.device_state.latest(device)) {
      if (device.started != started || std::chrono::steady_clock::now() >= next_flush) flush();
      started = device.started;
      window.gauge("free_space_percent", device.free_space_percent);
      window.gauge("memory_usage_percent", device.memory_usage_percent);
      window.gauge("battery_percent", device.battery_percent);
      window.sample("max_temperature_c", device.max_temp_c);
    }
    PandaStateMsg panda{};
    if (bus_.panda_state.latest(panda) && panda.connected && panda.valid) {
      window.sample("panda_can_rx_fps", panda.rx_fps);
    }
    ProcLogMsg process{};
    if (bus_.proc_log.is_alive(3000) && bus_.proc_log.latest(process) && process.valid) {
      window.gauge("process_rss_bytes", static_cast<double>(process.self_mem_rss_bytes));
    }
    ctx.heartbeat();
    for (int i = 0; i < 10 && ctx.running(); ++i) std::this_thread::sleep_for(100ms);
  }
  flush();
}

// ---------------------------------------------------------------------------
// proclogd (0.5 Hz, OnlyOnroad) — /proc Profiler
// ---------------------------------------------------------------------------
void NativePipeline::thread_proclogd(ThreadContext& ctx) {
  while (ctx.running()) {
    bus_.proc_log.publish(ProcLogService::sample());
    ctx.heartbeat();
    for (int i = 0; i < 20 && ctx.running(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
}

void NativePipeline::thread_deleter(ThreadContext& ctx) {
  const std::string routes_dir = base_dir_ + "/routes";
  while (ctx.running()) {
    (void)DeleterService::step(routes_dir);
    for (int slice = 0; slice < 300 && ctx.running(); ++slice) {
      if (slice % 10 == 0) ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
}

bool NativePipeline::routes_upload_allowed() const {
  DeviceStateMsg state{};
  int64_t sampled_at = 0;
  return bus_.device_state.latest(state, nullptr, &sampled_at) &&
         !state.started && monotonic_time_ns() - sampled_at < 2'000'000'000LL;
}

void NativePipeline::thread_loggerd(ThreadContext& ctx) {
  run_route_logger(bus_, base_dir_ + "/routes", ctx);
}

void NativePipeline::thread_encoderd(ThreadContext& ctx) {
  struct EncoderActivity {
    std::atomic<bool>& running;
    explicit EncoderActivity(std::atomic<bool>& state) : running(state) { running.store(true); }
    ~EncoderActivity() { running.store(false); }
  } activity(bus_.road_encoder_active);

  std::optional<RoadEncoder> encoder;
  uint64_t sequence = 0;
  while (ctx.running()) {
    if (!bus_.road_encode.is_recording()) {
      encoder.reset();
      ctx.heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    auto frame = frame_hub_.wait_next(sequence, 50, ctx.stop_token());
    if (frame && ctx.running() && monotonic_time_ns() - frame->acquired_ns < 500'000'000) {
      if (!encoder || !encoder->matches(frame->width, frame->height)) {
        if (encoder) encoder->finish(bus_.road_encode);
        encoder.emplace(frame->width, frame->height, frame->actual_fps);
      }
      encoder->submit(frame->ahb, frame->frame_id, frame->acquired_ns);
    }
    if (encoder) encoder->drain(bus_.road_encode);
    ctx.heartbeat();
  }
  if (encoder) encoder->finish(bus_.road_encode);
}

void NativePipeline::thread_logcatd(ThreadContext& ctx) {
  run_logcat(bus_, ctx);
}

void NativePipeline::thread_logmessaged(ThreadContext& ctx) {
  run_native_log_capture(bus_, base_dir_ + "/log", ctx);
}

// ---------------------------------------------------------------------------
// MANAGED THREAD 9: ui (20-60 Hz, AlwaysRun, watchdog 6s) — Dedicated EGL/GLES3 UI Thread
// Never blocked by OpenCL inference -> <4 ms touch latency even mid-inference!
// ---------------------------------------------------------------------------
void NativePipeline::thread_ui(ThreadContext& ctx, ANativeWindow* window, int init_w, int init_h) {
  setpriority(PRIO_PROCESS, 0, -6);

  std::string err;
  GlRenderer renderer;
  if (!renderer.init_egl(window, &err)) {
    LP_PIPE_LOGE("ui GlRenderer init_egl failed: %s", err.c_str());
    return;
  }
  if (init_w > 0 && init_h > 0) {
    renderer.resize(init_w, init_h);
  }

  StockUi ui;
  if (!ui.init(asset_mgr_, params_path_, &err)) {
    LP_PIPE_LOGE("ui StockUi init failed: %s", err.c_str());
    renderer.destroy();
    return;
  }

  // Push loaded settings to shared pipeline atomics/config immediately
  {
    std::lock_guard lk(cfg_mtx_);
    desired_camera_id_ = ui.settings().camera_id;
    intrinsics_preset_ = ui.settings().intrinsics_preset;
    active_intrinsics_ = get_active_intrinsics_locked();
  }
  is_rhd_.store(ui.settings().is_rhd, std::memory_order_relaxed);
  openpilot_enabled_.store(ui.settings().openpilot_enabled, std::memory_order_relaxed);
  experimental_mode_.store(ui.settings().experimental_mode, std::memory_order_relaxed);
  is_metric_.store(ui.settings().is_metric, std::memory_order_relaxed);

  const int64_t boot_t0_ns = monotonic_time_ns();

  auto build_dev_info = [&]() -> UiDeviceInfo {
    std::lock_guard lk(cfg_mtx_);
    UiDeviceInfo info{};
    info.gpu_name = gpu_name_;
    info.zero_copy_mode = zero_copy_mode_;
    info.cameras = all_cameras_;
    info.active_camera_id = active_camera_id_;
    info.active_camera_label = "Cam " + active_camera_id_;
    for (const auto& c : all_cameras_) {
      if (c.id == active_camera_id_) { info.active_camera_label = c.label; break; }
    }
    info.cam_w = active_cam_w_;
    info.cam_h = active_cam_h_;
    info.kernel_count = model_kernels_;
    info.cache_hits = model_cache_hits_;
    info.program_count = model_programs_;
    info.init_ms = model_init_ms_;
    info.active_intrinsics = active_intrinsics_;
    info.custom_intrinsics = custom_intrinsics_;
    return info;
  };
  ui.show_home(build_dev_info());

  IntrinsicCalibrator intr_calibrator;
  {
    std::lock_guard lk(cfg_mtx_);
    intr_calibrator.reset(active_cam_w_, active_cam_h_);
  }
  IntrinsicCalibUiState intr_ui{};
  {
    std::lock_guard lk(cfg_mtx_);
    intr_ui.solved = custom_intrinsics_;
  }
  std::vector<uint8_t> calib_gray_buf;
  int stable_board_frames = 0;
  int64_t last_auto_cap_ns = 0;

  std::shared_ptr<SharedCameraFrame> held_frame;
  uint64_t last_frame_seq = 0;
  int64_t pending_touch_down_ns = 0;
  double ema_gl_ms = 2.0;

  auto drain_touches = [&]() -> bool {
    bool any = false;
    std::lock_guard lk(touch_mtx_);
    while (!touch_queue_.empty()) {
      const auto ev = touch_queue_.front();
      touch_queue_.pop_front();
      if (ev.action == 0) pending_touch_down_ns = ev.ts_ns;
      ui.on_touch(ev.action, ev.x, ev.y);
      any = true;
    }
    touch_pending_.store(false, std::memory_order_release);
    return any;
  };

  auto sync_ui_settings = [&]() {
    is_rhd_.store(ui.settings().is_rhd, std::memory_order_relaxed);
    openpilot_enabled_.store(ui.settings().openpilot_enabled, std::memory_order_relaxed);
    experimental_mode_.store(ui.settings().experimental_mode, std::memory_order_relaxed);
    is_metric_.store(ui.settings().is_metric, std::memory_order_relaxed);
    intrinsic_calib_active_.store(ui.needs_intrinsic_calib_camera(), std::memory_order_release);
    manager_->set_driver_view(ui.needs_intrinsic_calib_camera() || ui.needs_camera_render());

    if (ui.settings().reset_calibration_requested) {
      ui.settings().reset_calibration_requested = false;
      reset_calib_req_.store(true, std::memory_order_release);
    }
    if (ui.settings().camera_switch_requested) {
      ui.settings().camera_switch_requested = false;
      {
        std::lock_guard lk(cfg_mtx_);
        desired_camera_id_ = ui.settings().camera_id;
      }
      camera_switch_req_.store(true, std::memory_order_release);
      if (held_frame) {
        renderer.release_camera_ahb();
        held_frame.reset();
      }
      intr_ui.captured_views = 0;
      intr_ui.captured_centers.clear();
      intr_ui.live_corners.clear();
      intr_ui.board_detected = false;
    }
    if (ui.settings().intrinsics_changed_requested) {
      ui.settings().intrinsics_changed_requested = false;
      {
        std::lock_guard lk(cfg_mtx_);
        intrinsics_preset_ = ui.settings().intrinsics_preset;
        active_intrinsics_ = get_active_intrinsics_locked();
      }
      ui.update_device_info(build_dev_info());
    }
    if (ui.settings().intrinsic_clear_requested) {
      ui.settings().intrinsic_clear_requested = false;
      int cw = 1280, ch = 960;
      {
        std::lock_guard lk(cfg_mtx_);
        cw = active_cam_w_; ch = active_cam_h_;
      }
      intr_calibrator.reset(cw, ch);
      intr_ui.captured_views = 0;
      intr_ui.captured_centers.clear();
      intr_ui.last_solve_ok = false;
      intr_ui.status_msg = "Cleared views — point at 9x6 board";
    }
    if (ui.settings().intrinsic_solve_requested) {
      ui.settings().intrinsic_solve_requested = false;
      IntrinsicCalibrationResult solved{};
      std::string serr;
      if (intr_calibrator.solve(solved, &serr)) {
        solved.save_to_file(intr_path_);
        {
          std::lock_guard lk(cfg_mtx_);
          custom_intrinsics_ = solved;
          intrinsics_preset_ = IntrinsicsPreset::CustomCalibrated;
          active_intrinsics_ = get_active_intrinsics_locked();
        }
        intr_ui.solved = solved;
        intr_ui.last_solve_ok = true;
        char msg[96];
        std::snprintf(msg, sizeof(msg), "Solved & Applied! RMSE=%.2f px", solved.reproj_rmse_px);
        intr_ui.status_msg = msg;
        ui.on_intrinsics_solved(build_dev_info());
        LP_PIPE_LOGI("Intrinsics calibrated & applied: fx=%.2f fy=%.2f cx=%.2f cy=%.2f k1=%.4f k2=%.4f rmse=%.3fpx",
                     solved.fx, solved.fy, solved.cx, solved.cy, solved.k1, solved.k2, solved.reproj_rmse_px);
      } else {
        intr_ui.last_solve_ok = false;
        intr_ui.status_msg = serr.empty() ? "Solve failed — add more angles" : serr;
      }
    }
  };

  while (ctx.running()) {
    if (size_dirty_.exchange(false, std::memory_order_acq_rel)) {
      renderer.resize(pending_w_.load(std::memory_order_relaxed),
                      pending_h_.load(std::memory_order_relaxed));
    }

    DeviceStateMsg dev{};
    bus_.device_state.latest(dev);
    ui.set_started(dev.started);
    drain_touches();
    sync_ui_settings();

    const double t_sec = static_cast<double>(monotonic_time_ns() - boot_t0_ns) / 1e9;
    ModelV2Msg md{};
    LiveCalibrationMsg cal{};
    ControlsStateMsg ctrl{};
    RadarStateMsg rs{};
    ManagerStateMsg mgr{};
    RoadCameraStateMsg cstat{};
    PandaStateMsg ps{};
    bus_.model_v2.latest(md);
    bus_.live_calibration.latest(cal);
    bus_.controls_state.latest(ctrl);
    bus_.radar_state.latest(rs);
    bus_.manager_state.latest(mgr);
    bus_.road_camera_state.latest(cstat);
    bus_.panda_state.latest(ps);

    HudMetrics hud{};
    hud.fps = bus_.model_v2.measured_hz();
    hud.preprocess_ms = md.preprocess_ms;
    hud.inference_ms = md.inference_ms;
    hud.gl_ms = ema_gl_ms;
    hud.e2e_ms = md.preprocess_ms + md.inference_ms + ema_gl_ms;
    hud.cam_w = cstat.width;
    hud.cam_h = cstat.height;
    hud.dropped = cstat.dropped_frames;
    hud.lane_probs = md.out.lane_line_probs;
    hud.zero_copy_mode = md.zero_copy_mode;

    // MODE A: Intrinsics Calibration Page (live camera + 9x6 checkerboard detector)
    if (ui.needs_intrinsic_calib_camera()) {
      auto nf = frame_hub_.wait_next(last_frame_seq, 35, ctx.stop_token(), &touch_pending_);
      if (nf && nf->ahb) {
        if (held_frame && (held_frame->width != nf->width || held_frame->height != nf->height)) {
          intr_calibrator.reset(nf->width, nf->height);
        }
        renderer.release_camera_ahb();
        held_frame = nf;
        renderer.bind_camera_ahb(held_frame->ahb);

        constexpr int kDetW = 640, kDetH = 480;
        if (renderer.read_camera_grayscale(kDetW, kDetH, calib_gray_buf)) {
          std::vector<Vec2> det;
          const bool found = CheckerboardDetector::detect(
              calib_gray_buf.data(), kDetW, kDetH,
              intr_calibrator.board_cols(), intr_calibrator.board_rows(), det);
          intr_ui.board_detected = found;
          if (found) {
            const float sx = static_cast<float>(held_frame->width) / static_cast<float>(kDetW);
            const float sy = static_cast<float>(held_frame->height) / static_cast<float>(kDetH);
            for (auto& p : det) { p.x *= sx; p.y *= sy; }
            intr_ui.live_corners = std::move(det);
            ++stable_board_frames;

            const int64_t now_ns = monotonic_time_ns();
            const bool man_req = ui.settings().intrinsic_capture_requested;
            const bool auto_ok = ui.settings().intrinsic_auto_capture &&
                                 (stable_board_frames >= 3) &&
                                 (now_ns - last_auto_cap_ns > 700000000LL) &&
                                 (intr_calibrator.view_count() < IntrinsicCalibrator::kRecommendedViews) &&
                                 intr_calibrator.is_view_diverse(intr_ui.live_corners, 38.0f);
            if (man_req || auto_ok) {
              ui.settings().intrinsic_capture_requested = false;
              if (intr_calibrator.add_view(intr_ui.live_corners)) {
                intr_ui.captured_views = intr_calibrator.view_count();
                intr_ui.captured_centers.push_back(corners_centroid(intr_ui.live_corners));
                last_auto_cap_ns = now_ns;
                char cmsg[80];
                std::snprintf(cmsg, sizeof(cmsg), "Captured view %d / %d!",
                              intr_ui.captured_views, intr_ui.recommended_views);
                intr_ui.status_msg = cmsg;
              }
            }
          } else {
            stable_board_frames = 0;
            intr_ui.live_corners.clear();
            ui.settings().intrinsic_capture_requested = false;
          }
        }
      }

      const UiRect icam_r = ui.get_intrinsic_camera_rect(renderer.width(), renderer.height());
      const int cw = held_frame ? held_frame->width : 1280;
      const int ch = held_frame ? held_frame->height : 960;
      const Mat3 k = held_frame ? held_frame->intrinsics : kEonFcamIntrinsics;
      const ScreenTransform ist = compute_screen_transform(
          static_cast<int>(icam_r.w), static_cast<int>(icam_r.h), cw, ch, k, {{0, 0, 0}}, false);
      renderer.clear_screen();
      if (held_frame) {
        renderer.render_camera_only(static_cast<int>(icam_r.x), static_cast<int>(icam_r.y),
                                    static_cast<int>(icam_r.w), static_cast<int>(icam_r.h), ist);
      }
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, md.out, ist, hud,
                        cal.snap, intr_ui, ctrl, dev, rs, mgr, ps);
      renderer.swap_buffers();
      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (IntrCalib): %.2f ms",
                     static_cast<double>(monotonic_time_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
      ctx.heartbeat();
      continue;
    }

    // MODE B: Settings / OffroadHome (ZERO camera blocking, <2 ms touch wake)
    if (!ui.needs_camera_render()) {
      if (held_frame) {
        renderer.release_camera_ahb();
        held_frame.reset();
      }
      ui.update_device_info(build_dev_info());
      renderer.clear_screen();
      const ScreenTransform dummy_st{};
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, md.out, dummy_st, hud,
                        cal.snap, intr_ui, ctrl, dev, rs, mgr, ps);
      renderer.swap_buffers();
      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (UI): %.2f ms",
                     static_cast<double>(monotonic_time_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
      ctx.heartbeat();

      std::unique_lock lk(touch_mtx_);
      touch_cv_.wait_for(lk, std::chrono::milliseconds(50), [&] {
        return !touch_queue_.empty() || !ctx.running() || size_dirty_.load(std::memory_order_acquire);
      });
      continue;
    }

    // MODE C: Onroad live camera + lane ribbons + stock HUD (completely decoupled from 25ms OpenCL thread!)
    auto nf = frame_hub_.wait_next(last_frame_seq, 40, ctx.stop_token(), &touch_pending_);
    if (nf && nf->ahb) {
      renderer.release_camera_ahb();
      held_frame = nf;
      renderer.bind_camera_ahb(held_frame->ahb);
    }

    // Drain any touch right before drawing so tap-to-swap is <4 ms ALWAYS!
    if (touch_pending_.load(std::memory_order_acquire)) {
      drain_touches();
      sync_ui_settings();
      if (!ui.needs_camera_render()) continue;
    }

    if (held_frame && held_frame->ahb) {
      const auto t_gl0 = std::chrono::steady_clock::now();
      const UiRect cam_rect = ui.get_onroad_camera_rect(renderer.width(), renderer.height());
      const ScreenTransform st = compute_screen_transform(
          static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
          held_frame->width, held_frame->height, held_frame->intrinsics, cal.snap.smooth_rpy, true);

      UiPlanMsg uip{};
      ParsedDrivingOutput draw_out = md.out;
      if (bus_.ui_plan.latest(uip) && uip.valid && uip.pos_x[kTrajectorySize - 1] > 1.0f) {
        draw_out.path.x = uip.pos_x;
        draw_out.path.y = uip.pos_y;
        draw_out.path.z = uip.pos_z;
        draw_out.max_draw_distance = std::clamp(uip.pos_x[kTrajectorySize - 1], kMinDrawDistance, kMaxDrawDistance);
      }

      renderer.clear_screen();
      if (dev.started) {
        renderer.render_camera_and_lanes(
            static_cast<int>(cam_rect.x), static_cast<int>(cam_rect.y),
            static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
            st, draw_out, ui.settings().experimental_mode);
      } else {
        renderer.render_camera_only(static_cast<int>(cam_rect.x), static_cast<int>(cam_rect.y),
                                    static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h), st);
      }

      ScreenTransform ui_st = st;
      ui_st.sx_bias += cam_rect.x;
      ui_st.sy_bias += cam_rect.y;
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, md.out, ui_st, hud,
                        cal.snap, intr_ui, ctrl, dev, rs, mgr, ps);
      renderer.swap_buffers();
      const auto t_gl1 = std::chrono::steady_clock::now();
      const double gl_ms = std::chrono::duration<double, std::milli>(t_gl1 - t_gl0).count();
      ema_gl_ms = 0.85 * ema_gl_ms + 0.15 * gl_ms;

      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (Onroad-decoupled): %.2f ms",
                     static_cast<double>(monotonic_time_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
    } else {
      renderer.clear_screen();
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, md.out, ScreenTransform{}, hud,
                        cal.snap, intr_ui, ctrl, dev, rs, mgr, ps);
      renderer.swap_buffers();
    }
    ctx.heartbeat();
  }

  if (held_frame) {
    renderer.release_camera_ahb();
    held_frame.reset();
  }
  manager_->set_driver_view(false);
  intrinsic_calib_active_.store(false, std::memory_order_release);
  ui.destroy();
  renderer.destroy();
}

}  // namespace lp
