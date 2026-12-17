#pragma once

#include <android/hardware_buffer.h>
#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraManager.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "../core/camera_math.hpp"

namespace lp {

struct CameraInfo {
  std::string id;
  std::string label;
  int facing = 1;  // 0=FRONT, 1=BACK, 2=EXTERNAL
  float focal_mm = 0.0f;
  float sensor_w_mm = 0.0f;
  float sensor_h_mm = 0.0f;
};

struct CameraFrame {
  AImage* image = nullptr;
  AHardwareBuffer* ahb = nullptr;
  int64_t timestamp_ns = 0;  // Hardware capture timestamp (ns)
  int64_t acquired_ns = 0;   // CLOCK_MONOTONIC timestamp when acquired by NDK callback
  uint64_t frame_id = 0;
  int width = 0;
  int height = 0;
};

// Zero-copy refcounted camera frame shared concurrently between camerad -> modeld and camerad -> ui.
// Automatically returns AImage to AImageReader when the last consumer drops its shared_ptr!
struct SharedCameraFrame {
  AImage* image = nullptr;
  AHardwareBuffer* ahb = nullptr;
  int64_t timestamp_ns = 0;
  int64_t acquired_ns = 0;
  uint64_t frame_id = 0;
  int width = 0;
  int height = 0;
  int actual_fps = 20;
  Mat3 intrinsics = kEonFcamIntrinsics;

  explicit SharedCameraFrame(CameraFrame f, int fps, const Mat3& K) noexcept
      : image(f.image),
        ahb(f.ahb),
        timestamp_ns(f.timestamp_ns),
        acquired_ns(f.acquired_ns),
        frame_id(f.frame_id),
        width(f.width),
        height(f.height),
        actual_fps(fps),
        intrinsics(K) {}

  ~SharedCameraFrame() {
    if (image) {
      AImage_delete(image);
      image = nullptr;
      ahb = nullptr;
    }
  }

  SharedCameraFrame(const SharedCameraFrame&) = delete;
  SharedCameraFrame& operator=(const SharedCameraFrame&) = delete;
};

// 100% NDK C++23 Camera2 capture (ZERO Java Camera2 / ImageReader / per-frame JNI!)
// Targets stock openpilot Comma 2 / Infinix road resolution (1164x874) at 20 Hz,
// delivering zero-copy AHardwareBuffer frames directly to the GPU thread.
class CameraNdk {
 public:
  CameraNdk() = default;
  ~CameraNdk() { stop(); }

  CameraNdk(const CameraNdk&) = delete;
  CameraNdk& operator=(const CameraNdk&) = delete;

  static std::vector<CameraInfo> enumerate_cameras();

  bool start(int target_w = kEonRoadWidth,
             int target_h = kEonRoadHeight,
             int target_fps = 20,
             std::string* err_out = nullptr,
             const std::string& preferred_camera_id = {});
  bool open(int target_w, int target_h, int target_fps, std::string* err_out,
            const std::string& preferred_camera_id, bool cpu_yuv = false);
  bool start_capture(std::string* err_out);
  void stop();

  // Blocks up to timeout_ms waiting for a newer camera frame (automatically drops stale frames).
  // Returns early if wake() is called (e.g., on instant UI touch).
  bool acquire_latest(CameraFrame& out, int timeout_ms = 100);

  // Immediately wakes any thread blocked inside acquire_latest().
  void wake();

  // Releases the AImage back to AImageReader's buffer pool after GPU consumption.
  static void release_frame(CameraFrame& frame) noexcept;

  const std::string& active_camera_id() const noexcept { return active_camera_id_; }
  int width() const noexcept { return width_; }
  int height() const noexcept { return height_; }
  int actual_fps() const noexcept { return actual_fps_; }
  int sensor_orientation() const noexcept { return sensor_orientation_; }
  Mat3 intrinsics() const noexcept { return intrinsics_; }
  uint64_t dropped_frames() const noexcept { return dropped_frames_.load(std::memory_order_relaxed); }

 private:
  static void on_image_available(void* ctx, AImageReader* reader);
  static void on_device_disconnected(void* ctx, ACameraDevice* dev);
  static void on_device_error(void* ctx, ACameraDevice* dev, int error);
  static void on_session_active(void* ctx, ACameraCaptureSession* session);
  static void on_session_ready(void* ctx, ACameraCaptureSession* session);
  static void on_session_closed(void* ctx, ACameraCaptureSession* session);

  void handle_new_image(AImageReader* reader);

  ACameraManager* manager_ = nullptr;
  ACameraDevice* device_ = nullptr;
  AImageReader* reader_ = nullptr;
  ANativeWindow* reader_window_ = nullptr;
  ACaptureSessionOutputContainer* output_container_ = nullptr;
  ACaptureSessionOutput* session_output_ = nullptr;
  ACameraCaptureSession* session_ = nullptr;
  ACaptureRequest* capture_request_ = nullptr;
  ACameraOutputTarget* output_target_ = nullptr;

  std::string active_camera_id_;
  int width_ = kEonRoadWidth;
  int height_ = kEonRoadHeight;
  int actual_fps_ = 20;
  int sensor_orientation_ = 0;
  int32_t fps_range_[2] = {20, 20};
  bool cpu_yuv_ = false;
  Mat3 intrinsics_ = kEonFcamIntrinsics;

  std::mutex mtx_;
  std::condition_variable cv_;
  CameraFrame latest_{};
  bool has_latest_ = false;
  bool wake_requested_ = false;
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> frame_counter_{0};
  std::atomic<uint64_t> dropped_frames_{0};
};

}  // namespace lp
