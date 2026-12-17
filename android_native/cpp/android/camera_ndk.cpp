#include "camera_ndk.hpp"

#include <android/log.h>
#include <camera/NdkCameraMetadata.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <limits>
#include <vector>

#define LP_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_CAM", __VA_ARGS__)
#define LP_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_CAM", __VA_ARGS__)
#define LP_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_CAM", __VA_ARGS__)

namespace lp {

namespace {

int64_t monotonic_ns() noexcept {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

}  // namespace

void CameraNdk::on_image_available(void* ctx, AImageReader* reader) {
  auto* self = static_cast<CameraNdk*>(ctx);
  if (self) self->handle_new_image(reader);
}

void CameraNdk::on_device_disconnected(void*, ACameraDevice*) {
  LP_LOGW("Camera device disconnected");
}

void CameraNdk::on_device_error(void*, ACameraDevice*, int error) {
  LP_LOGE("Camera device error: %d", error);
}

void CameraNdk::on_session_active(void*, ACameraCaptureSession*) {
  LP_LOGI("Camera capture session active");
}

void CameraNdk::on_session_ready(void*, ACameraCaptureSession*) {}
void CameraNdk::on_session_closed(void*, ACameraCaptureSession*) {}

void CameraNdk::handle_new_image(AImageReader* reader) {
  if (!running_.load(std::memory_order_acquire)) return;

  AImage* img = nullptr;
  const media_status_t st = AImageReader_acquireLatestImage(reader, &img);
  if (st != AMEDIA_OK || !img) return;

  AHardwareBuffer* ahb = nullptr;
  if (!cpu_yuv_ && (AImage_getHardwareBuffer(img, &ahb) != AMEDIA_OK || !ahb)) {
    AImage_delete(img);
    return;
  }

  int64_t ts_ns = 0;
  AImage_getTimestamp(img, &ts_ns);

  CameraFrame nf{};
  nf.image = img;
  nf.ahb = ahb;
  nf.timestamp_ns = ts_ns;
  nf.acquired_ns = monotonic_ns();
  nf.frame_id = frame_counter_.fetch_add(1, std::memory_order_relaxed) + 1;
  nf.width = width_;
  nf.height = height_;

  {
    std::lock_guard lk(mtx_);
    if (!running_.load(std::memory_order_acquire)) {
      AImage_delete(nf.image);
      return;
    }
    if (has_latest_ && latest_.image) {
      AImage_delete(latest_.image);
      dropped_frames_.fetch_add(1, std::memory_order_relaxed);
    }
    latest_ = nf;
    has_latest_ = true;
  }
  cv_.notify_one();
}

std::vector<CameraInfo> CameraNdk::enumerate_cameras() {
  std::vector<CameraInfo> out;
  ACameraManager* mgr = ACameraManager_create();
  if (!mgr) return out;
  ACameraIdList* id_list = nullptr;
  if (ACameraManager_getCameraIdList(mgr, &id_list) == ACAMERA_OK && id_list) {
    for (int i = 0; i < id_list->numCameras; ++i) {
      const char* cid = id_list->cameraIds[i];
      ACameraMetadata* meta = nullptr;
      if (ACameraManager_getCameraCharacteristics(mgr, cid, &meta) != ACAMERA_OK || !meta) continue;
      CameraInfo info{};
      info.id = cid;
      ACameraMetadata_const_entry facing{};
      if (ACameraMetadata_getConstEntry(meta, ACAMERA_LENS_FACING, &facing) == ACAMERA_OK && facing.count > 0) {
        info.facing = facing.data.u8[0];
      }
      ACameraMetadata_const_entry focal{};
      if (ACameraMetadata_getConstEntry(meta, ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS, &focal) == ACAMERA_OK && focal.count > 0) {
        info.focal_mm = focal.data.f[0];
      }
      ACameraMetadata_const_entry phys{};
      if (ACameraMetadata_getConstEntry(meta, ACAMERA_SENSOR_INFO_PHYSICAL_SIZE, &phys) == ACAMERA_OK && phys.count >= 2) {
        info.sensor_w_mm = phys.data.f[0];
        info.sensor_h_mm = phys.data.f[1];
      }
      ACameraMetadata_free(meta);

      const char* fstr = (info.facing == ACAMERA_LENS_FACING_BACK)
                             ? "Back"
                             : ((info.facing == ACAMERA_LENS_FACING_FRONT) ? "Front" : "Ext");
      char lbuf[64];
      if (info.focal_mm > 0.1f) {
        std::snprintf(lbuf, sizeof(lbuf), "Cam %s (%s %.1fmm)", cid, fstr, info.focal_mm);
      } else {
        std::snprintf(lbuf, sizeof(lbuf), "Cam %s (%s)", cid, fstr);
      }
      info.label = lbuf;
      out.push_back(std::move(info));
    }
    ACameraManager_deleteCameraIdList(id_list);
  }
  ACameraManager_delete(mgr);
  return out;
}

bool CameraNdk::start(int target_w, int target_h, int target_fps, std::string* err_out,
                      const std::string& preferred_camera_id) {
  return open(target_w, target_h, target_fps, err_out, preferred_camera_id) &&
         start_capture(err_out);
}

bool CameraNdk::open(int target_w, int target_h, int target_fps, std::string* err_out,
                     const std::string& preferred_camera_id, bool cpu_yuv) {
  stop();
  cpu_yuv_ = cpu_yuv;
  const int stream_format = cpu_yuv ? AIMAGE_FORMAT_YUV_420_888 : AIMAGE_FORMAT_PRIVATE;

  manager_ = ACameraManager_create();
  if (!manager_) {
    if (err_out) *err_out = "ACameraManager_create failed";
    return false;
  }

  ACameraIdList* id_list = nullptr;
  if (ACameraManager_getCameraIdList(manager_, &id_list) != ACAMERA_OK || !id_list || id_list->numCameras == 0) {
    if (err_out) *err_out = "No cameras found via NDK Camera2";
    stop();
    return false;
  }

  std::string selected_id;
  ACameraMetadata* selected_meta = nullptr;

  if (!preferred_camera_id.empty()) {
    for (int i = 0; i < id_list->numCameras; ++i) {
      if (preferred_camera_id == id_list->cameraIds[i]) {
        ACameraMetadata* meta = nullptr;
        if (ACameraManager_getCameraCharacteristics(manager_, preferred_camera_id.c_str(), &meta) == ACAMERA_OK && meta) {
          selected_id = preferred_camera_id;
          selected_meta = meta;
          break;
        }
      }
    }
  }

  if (selected_id.empty() && cpu_yuv) {
    if (err_out) *err_out = "Front camera is unavailable";
    ACameraManager_deleteCameraIdList(id_list);
    stop();
    return false;
  }

  if (selected_id.empty()) {
    for (int i = 0; i < id_list->numCameras; ++i) {
      const char* cid = id_list->cameraIds[i];
      ACameraMetadata* meta = nullptr;
      if (ACameraManager_getCameraCharacteristics(manager_, cid, &meta) != ACAMERA_OK || !meta) continue;

      ACameraMetadata_const_entry facing{};
      if (ACameraMetadata_getConstEntry(meta, ACAMERA_LENS_FACING, &facing) == ACAMERA_OK &&
          facing.data.u8[0] == ACAMERA_LENS_FACING_BACK) {
        selected_id = cid;
        selected_meta = meta;
        break;
      }
      ACameraMetadata_free(meta);
    }
  }

  if (selected_id.empty()) {
    selected_id = id_list->cameraIds[0];
    ACameraManager_getCameraCharacteristics(manager_, selected_id.c_str(), &selected_meta);
  }
  ACameraManager_deleteCameraIdList(id_list);

  // Choose exact stock resolution (1164x874) if supported, otherwise closest 4:3 >= target_w x target_h
  int best_w = target_w;
  int best_h = target_h;
  int32_t fps_min = target_fps;
  int32_t fps_max = target_fps;

  if (selected_meta) {
    ACameraMetadata_const_entry orient{};
    if (ACameraMetadata_getConstEntry(selected_meta, ACAMERA_SENSOR_ORIENTATION, &orient) == ACAMERA_OK) {
      sensor_orientation_ = orient.data.i32[0];
    }

    ACameraMetadata_const_entry configs{};
    if (ACameraMetadata_getConstEntry(selected_meta, ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &configs) == ACAMERA_OK) {
      double best_score = std::numeric_limits<double>::max();
      const double target_aspect = static_cast<double>(target_w) / static_cast<double>(target_h);
      for (uint32_t i = 0; i + 3 < configs.count; i += 4) {
        const int32_t fmt = configs.data.i32[i + 0];
        const int32_t w = configs.data.i32[i + 1];
        const int32_t h = configs.data.i32[i + 2];
        const int32_t is_input = configs.data.i32[i + 3];
        if (is_input != 0 || fmt != stream_format) continue;
        if (w < 640 || h < 480) continue;

        if (w == target_w && h == target_h) {
          best_w = w;
          best_h = h;
          break;
        }
        const double aspect = static_cast<double>(w) / static_cast<double>(h);
        const double aspect_pen = std::abs(aspect - target_aspect) * 2000.0;
        const double size_pen = std::abs(w - target_w) + std::abs(h - target_h);
        const double undersize_pen = (w < target_w || h < target_h) ? 1500.0 : 0.0;
        const double score = aspect_pen + size_pen + undersize_pen;
        if (score < best_score) {
          best_score = score;
          best_w = w;
          best_h = h;
        }
      }
    }

    // Choose locked 20 Hz AE FPS range if available; otherwise prefer 60 Hz (exact 3:1 -> 20 Hz)
    // or fixed 30 Hz (exact 3:2 -> 20 Hz) so the phase-locked 20 Hz pacer hits 20.00 Hz cleanly!
    ACameraMetadata_const_entry fps_ranges{};
    if (ACameraMetadata_getConstEntry(selected_meta, ACAMERA_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES, &fps_ranges) == ACAMERA_OK) {
      int best_prio = std::numeric_limits<int>::max();
      for (uint32_t i = 0; i + 1 < fps_ranges.count; i += 2) {
        const int32_t rmin = fps_ranges.data.i32[i];
        const int32_t rmax = fps_ranges.data.i32[i + 1];
        LP_LOGI("Camera FPS range candidate: [%d, %d]", rmin, rmax);
        int prio = 1000 + std::abs(rmax - target_fps) * 10 + std::abs(rmin - target_fps);
        if (cpu_yuv) {
          prio = rmin == rmax && rmin >= target_fps ? rmax - target_fps
                                                  : 1000 + std::abs(rmax - target_fps);
        } else if (rmin == target_fps && rmax == target_fps) {
          prio = 0;  // Exact [20, 20]
        } else if (rmin == 60 && rmax == 60) {
          prio = 1;  // Fixed 60 Hz -> exact 20.00 Hz (every 3rd frame)
        } else if (rmin == 30 && rmax == 30) {
          prio = 2;  // Fixed 30 Hz -> exact 20.00 Hz (2 of every 3 frames, no low-light AE drop)
        } else if (rmin >= 20 && rmax == 30) {
          prio = 3;  // [20..30]
        } else if (rmin >= 15 && rmax == 30) {
          prio = 4;  // [15..30]
        } else if (rmax >= 20) {
          prio = 10 + std::abs(rmax - 30);
        }
        if (prio < best_prio) {
          best_prio = prio;
          fps_min = rmin;
          fps_max = rmax;
        }
      }
    }

    // Derive camera intrinsics from Android sensor focal length + physical size (or scale Infinix/EON)
    ACameraMetadata_const_entry focal{};
    ACameraMetadata_const_entry phys{};
    if (best_w == kEonRoadWidth && best_h == kEonRoadHeight) {
      intrinsics_ = kInfinixRoadIntrinsics;
    } else if (ACameraMetadata_getConstEntry(selected_meta, ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS, &focal) == ACAMERA_OK &&
               ACameraMetadata_getConstEntry(selected_meta, ACAMERA_SENSOR_INFO_PHYSICAL_SIZE, &phys) == ACAMERA_OK &&
               focal.count >= 1 && phys.count >= 2 && phys.data.f[0] > 0.1f && phys.data.f[1] > 0.1f) {
      intrinsics_ = intrinsics_from_sensor(focal.data.f[0], phys.data.f[0], phys.data.f[1], best_w, best_h);
    } else {
      intrinsics_ = scale_intrinsics(kEonFcamIntrinsics, kEonRoadWidth, kEonRoadHeight, best_w, best_h);
    }

    ACameraMetadata_free(selected_meta);
  }

  active_camera_id_ = selected_id;
  width_ = best_w;
  height_ = best_h;
  actual_fps_ = fps_max;
  fps_range_[0] = fps_min;
  fps_range_[1] = fps_max;
  LP_LOGI("Opening camera %s: %dx%d fps=[%d,%d] orient=%d fx=%.1f fy=%.1f",
          selected_id.c_str(), width_, height_, fps_min, fps_max, sensor_orientation_,
          intrinsics_(0, 0), intrinsics_(1, 1));

  // Use AIMAGE_FORMAT_PRIVATE (HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED) with GPU_SAMPLED_IMAGE:
  // This negotiates the native GPU format (e.g., Qualcomm UBWC NV12 / Mali AFBC) with exact
  // Cb/Cr chroma ordering matching GL_TEXTURE_EXTERNAL_OES (avoids Qualcomm YUV_420_888 NV21/NV12 UV swap!).
  // 8 images so camerad, modeld, and ui can concurrently hold refcounted zero-copy frames safely
  const uint64_t usage = cpu_yuv ? AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN : AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE;
  const media_status_t rst = AImageReader_newWithUsage(width_, height_, stream_format,
                                                       usage, cpu_yuv ? 4 : 8, &reader_);
  if (rst != AMEDIA_OK || !reader_) {
    if (err_out) *err_out = "AImageReader_newWithUsage failed: " + std::to_string(rst);
    stop();
    return false;
  }

  AImageReader_ImageListener listener{this, &CameraNdk::on_image_available};
  AImageReader_setImageListener(reader_, &listener);
  AImageReader_getWindow(reader_, &reader_window_);

  ACameraDevice_StateCallbacks dev_cbs{this, &CameraNdk::on_device_disconnected, &CameraNdk::on_device_error};
  if (ACameraManager_openCamera(manager_, selected_id.c_str(), &dev_cbs, &device_) != ACAMERA_OK || !device_) {
    if (err_out) *err_out = "ACameraManager_openCamera failed (check CAMERA permission)";
    stop();
    return false;
  }

  return true;
}

bool CameraNdk::start_capture(std::string* err_out) {
  if (!device_ || !reader_window_) {
    if (err_out) *err_out = "Camera has not been opened";
    stop();
    return false;
  }
  ACaptureSessionOutputContainer_create(&output_container_);
  ACaptureSessionOutput_create(reader_window_, &session_output_);
  ACaptureSessionOutputContainer_add(output_container_, session_output_);

  ACameraCaptureSession_stateCallbacks sess_cbs{
      this, &CameraNdk::on_session_closed, &CameraNdk::on_session_ready, &CameraNdk::on_session_active};
  if (ACameraDevice_createCaptureSession(device_, output_container_, &sess_cbs, &session_) != ACAMERA_OK || !session_) {
    if (err_out) *err_out = "ACameraDevice_createCaptureSession failed";
    stop();
    return false;
  }

  if (ACameraDevice_createCaptureRequest(device_, cpu_yuv_ ? TEMPLATE_PREVIEW : TEMPLATE_RECORD, &capture_request_) != ACAMERA_OK || !capture_request_) {
    if (err_out) *err_out = "ACameraDevice_createCaptureRequest failed";
    stop();
    return false;
  }

  ACaptureRequest_setEntry_i32(capture_request_, ACAMERA_CONTROL_AE_TARGET_FPS_RANGE, 2, fps_range_);
  const uint8_t af_mode = ACAMERA_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
  ACaptureRequest_setEntry_u8(capture_request_, ACAMERA_CONTROL_AF_MODE, 1, &af_mode);
  const uint8_t ae_mode = ACAMERA_CONTROL_AE_MODE_ON;
  ACaptureRequest_setEntry_u8(capture_request_, ACAMERA_CONTROL_AE_MODE, 1, &ae_mode);

  ACameraOutputTarget_create(reader_window_, &output_target_);
  ACaptureRequest_addTarget(capture_request_, output_target_);

  running_.store(true, std::memory_order_release);
  if (ACameraCaptureSession_setRepeatingRequest(session_, nullptr, 1, &capture_request_, nullptr) != ACAMERA_OK) {
    if (err_out) *err_out = "ACameraCaptureSession_setRepeatingRequest failed";
    stop();
    return false;
  }

  return true;
}

void CameraNdk::stop() {
  running_.store(false, std::memory_order_release);
  cv_.notify_all();

  if (session_) {
    ACameraCaptureSession_stopRepeating(session_);
    ACameraCaptureSession_close(session_);
    session_ = nullptr;
  }
  if (capture_request_) {
    if (output_target_) ACaptureRequest_removeTarget(capture_request_, output_target_);
    ACaptureRequest_free(capture_request_);
    capture_request_ = nullptr;
  }
  if (output_target_) {
    ACameraOutputTarget_free(output_target_);
    output_target_ = nullptr;
  }
  if (session_output_) {
    if (output_container_) ACaptureSessionOutputContainer_remove(output_container_, session_output_);
    ACaptureSessionOutput_free(session_output_);
    session_output_ = nullptr;
  }
  if (output_container_) {
    ACaptureSessionOutputContainer_free(output_container_);
    output_container_ = nullptr;
  }
  if (device_) {
    ACameraDevice_close(device_);
    device_ = nullptr;
  }
  if (reader_) {
    {
      std::lock_guard lk(mtx_);
      if (latest_.image) AImage_delete(latest_.image);
      latest_ = {};
      has_latest_ = false;
    }
    AImageReader_delete(reader_);
    reader_ = nullptr;
    reader_window_ = nullptr;
  }
  if (manager_) {
    ACameraManager_delete(manager_);
    manager_ = nullptr;
  }

}

void CameraNdk::wake() {
  {
    std::lock_guard lk(mtx_);
    wake_requested_ = true;
  }
  cv_.notify_one();
}

bool CameraNdk::acquire_latest(CameraFrame& out, int timeout_ms) {
  std::unique_lock lk(mtx_);
  if (!has_latest_ && timeout_ms > 0) {
    cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] {
      return has_latest_ || wake_requested_ || !running_.load(std::memory_order_acquire);
    });
  }
  wake_requested_ = false;
  if (!has_latest_) return false;
  out = latest_;
  latest_ = {};
  has_latest_ = false;
  return true;
}

void CameraNdk::release_frame(CameraFrame& frame) noexcept {
  if (frame.image) {
    AImage_delete(frame.image);
    frame.image = nullptr;
    frame.ahb = nullptr;
  }
}

}  // namespace lp
