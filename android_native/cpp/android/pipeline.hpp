#pragma once

#include <android/asset_manager.h>
#include <android/native_window.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "../core/clocks_service.hpp"
#include "../core/controls_service.hpp"
#include "../core/dmonitoring_service.hpp"
#include "../core/driving_engine.hpp"
#include "../core/intrinsic_calibrator.hpp"
#include "../core/location_service.hpp"
#include "../core/panda_service.hpp"
#include "../core/params_service.hpp"
#include "../core/planner_service.hpp"
#include "../core/process_manager.hpp"
#include "../core/radar_service.hpp"
#include "../core/service_bus.hpp"
#include "../core/system_services.hpp"
#include "../core/thermal_service.hpp"
#include "../core/torque_service.hpp"
#include "../core/ublox_service.hpp"
#include "camera_ndk.hpp"
#include "driver_monitoring_model.hpp"
#include "gl_renderer.hpp"
#include "sensor_ndk.hpp"
#include "sound_ndk.hpp"
#include "stock_ui.hpp"

namespace lp {

struct TouchEvent {
  int action = 0;
  float x = 0.0f;
  float y = 0.0f;
  int64_t ts_ns = 0;
};

// Thread-safe zero-copy VisionIPC-style camera frame hub (camerad -> modeld & ui)
class VisionFrameHub {
 public:
  void publish(std::shared_ptr<SharedCameraFrame> frame) {
    {
      std::lock_guard lk(mtx_);
      latest_ = std::move(frame);
      ++seq_;
    }
    cv_.notify_all();
  }

  std::shared_ptr<SharedCameraFrame> latest(uint64_t* out_seq = nullptr) const {
    std::lock_guard lk(mtx_);
    if (out_seq) *out_seq = seq_;
    return latest_;
  }

  std::shared_ptr<SharedCameraFrame> wait_next(uint64_t& last_seq, int timeout_ms,
                                               const std::atomic<bool>& running,
                                               const std::atomic<bool>* extra_wake = nullptr) const {
    std::unique_lock lk(mtx_);
    if (seq_ <= last_seq && timeout_ms > 0) {
      cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] {
        return seq_ > last_seq ||
               !running.load(std::memory_order_acquire) ||
               (extra_wake && extra_wake->load(std::memory_order_acquire));
      });
    }
    if (seq_ > last_seq) {
      last_seq = seq_;
      return latest_;
    }
    return nullptr;
  }

  void wake_all() { cv_.notify_all(); }

  void clear() {
    std::lock_guard lk(mtx_);
    latest_.reset();
  }

 private:
  mutable std::mutex mtx_;
  mutable std::condition_variable cv_;
  std::shared_ptr<SharedCameraFrame> latest_;
  uint64_t seq_ = 0;
};

// Android service threads share ServiceBus and VisionFrameHub.
class NativePipeline {
 public:
  NativePipeline(AAssetManager* asset_mgr, std::string cache_dir);
  ~NativePipeline();

  NativePipeline(const NativePipeline&) = delete;
  NativePipeline& operator=(const NativePipeline&) = delete;

  void on_surface_ready(ANativeWindow* window, int width, int height);
  void on_surface_changed(int width, int height);
  void on_surface_destroyed();
  void on_touch(int action, float x, float y);
  void on_panda_usb_attached(int fd, std::string serial, uint16_t vid, uint16_t pid);
  void on_panda_usb_detached();
  void on_gps_location(double lat, double lon, double alt,
                       double vn, double ve, double vd,
                       double bearing_deg, double accuracy, double v_acc,
                       double speed_acc, double bearing_acc,
                       uint32_t flags, int64_t unix_ts_ms);
  void stop();
  bool routes_upload_allowed() const;
  void set_display_rotation(int degrees) noexcept { display_rotation_.store(degrees); }

 private:
  bool load_model_bytes(std::vector<uint8_t>& out_bytes, std::string* err_out);
  Mat3 get_active_intrinsics_locked() const noexcept;
  void recompute_active_intrinsics();

  // Managed thread entry points (each supervised by ProcessManager / managerd)
  void thread_thermald(ThreadContext& ctx);
  void thread_pandad(ThreadContext& ctx);
  void thread_soundd(ThreadContext& ctx);
  void thread_sensord(ThreadContext& ctx);
  void thread_camerad(ThreadContext& ctx);
  void thread_modeld(ThreadContext& ctx);
  void thread_calibrationd(ThreadContext& ctx);
  void thread_locationd(ThreadContext& ctx);
  void thread_paramsd(ThreadContext& ctx);
  void thread_torqued(ThreadContext& ctx);
  void thread_radard(ThreadContext& ctx);
  void thread_plannerd(ThreadContext& ctx);
  void thread_controlsd(ThreadContext& ctx);
  void thread_dmonitoringmodeld(ThreadContext& ctx);
  void thread_dmonitoringd(ThreadContext& ctx);
  void thread_clocksd(ThreadContext& ctx);
  void thread_pigeond(ThreadContext& ctx);
  void thread_ubloxd(ThreadContext& ctx);
  void thread_statsd(ThreadContext& ctx);
  void thread_proclogd(ThreadContext& ctx);
  void thread_loggerd(ThreadContext& ctx);
  void thread_encoderd(ThreadContext& ctx);
  void thread_logcatd(ThreadContext& ctx);
  void thread_logmessaged(ThreadContext& ctx);
  void thread_deleter(ThreadContext& ctx);
  void thread_ui(ThreadContext& ctx, ANativeWindow* window, int init_w, int init_h);

  AAssetManager* asset_mgr_ = nullptr;
  std::string cache_dir_;
  std::string base_dir_;
  std::string params_path_;
  std::string calib_path_;
  std::string intr_path_;

  std::mutex lifecycle_mtx_;
  ANativeWindow* window_ = nullptr;
  std::unique_ptr<ProcessManager> manager_;
  ServiceBus bus_;
  TopicChannel<std::shared_ptr<PandaDevice>> pigeon_device_;
  std::atomic<int64_t> pigeon_last_fix_ns_{0};
  VisionFrameHub frame_hub_;
  TopicChannel<std::shared_ptr<const DriverCameraFrame>> driver_frames_;
  std::atomic<int> display_rotation_{90};

  std::atomic<int> pending_w_{0};
  std::atomic<int> pending_h_{0};
  std::atomic<bool> size_dirty_{false};

  // Touch queue (wakes ui thread in <0.1 ms)
  std::mutex touch_mtx_;
  std::condition_variable touch_cv_;
  std::deque<TouchEvent> touch_queue_;
  std::atomic<bool> touch_pending_{false};

  // One-time Panda USB FD handoff state (Kotlin UsbManager -> native pandad thread)
  std::mutex panda_usb_mtx_;
  std::condition_variable panda_usb_cv_;
  int panda_usb_fd_ = -1;
  std::string panda_usb_serial_;
  uint16_t panda_usb_vid_ = 0;
  uint16_t panda_usb_pid_ = 0;
  uint64_t panda_usb_gen_ = 0;

  // Cross-thread shared configuration & status (guarded by cfg_mtx_)
  mutable std::mutex cfg_mtx_;
  std::vector<CameraInfo> all_cameras_;
  std::string desired_camera_id_;
  std::string active_camera_id_;
  int active_cam_w_ = kEonRoadWidth;
  int active_cam_h_ = kEonRoadHeight;
  Mat3 auto_sensor_k_ = kEonFcamIntrinsics;
  Mat3 active_intrinsics_ = kEonFcamIntrinsics;
  IntrinsicsPreset intrinsics_preset_ = IntrinsicsPreset::AutoSensor;
  IntrinsicCalibrationResult custom_intrinsics_{};
  std::string gpu_name_ = "OpenCL GPU";
  std::string zero_copy_mode_ = "ZC-EGL-IMG-CL";
  int model_kernels_ = 207;
  int model_cache_hits_ = 0;
  int model_programs_ = 86;
  double model_init_ms_ = 0.0;

  // Cross-thread atomic flags
  std::atomic<bool> camera_switch_req_{false};
  std::atomic<bool> reset_calib_req_{false};
  std::atomic<bool> is_rhd_{false};
  std::atomic<bool> openpilot_enabled_{true};
  std::atomic<bool> experimental_mode_{false};
  std::atomic<bool> is_metric_{true};
  std::atomic<bool> intrinsic_calib_active_{false};
};

}  // namespace lp
