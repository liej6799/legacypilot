#pragma once

#include <android/asset_manager.h>
#include <android/native_window.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "../core/driving_engine.hpp"
#include "camera_ndk.hpp"
#include "gl_renderer.hpp"
#include "stock_ui.hpp"

namespace lp {

struct TouchEvent {
  int action = 0;
  float x = 0.0f;
  float y = 0.0f;
  int64_t ts_ns = 0;
};

// Dedicated native C++23 20 Hz camera -> zero-copy GPU inference -> Stock openpilot GLES3 UI pipeline.
// Runs entirely in native C++ pthreads with ZERO Java UI code and ZERO Python.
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
  void stop();

 private:
  void worker_loop(ANativeWindow* window, int init_w, int init_h);
  bool load_model_bytes(std::vector<uint8_t>& out_bytes, std::string* err_out);

  AAssetManager* asset_mgr_ = nullptr;
  std::string cache_dir_;

  std::mutex lifecycle_mtx_;
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::atomic<int> pending_w_{0};
  std::atomic<int> pending_h_{0};
  std::atomic<bool> size_dirty_{false};

  std::mutex touch_mtx_;
  std::condition_variable touch_cv_;
  std::deque<TouchEvent> touch_queue_;
  std::atomic<bool> touch_pending_{false};
  CameraNdk* active_camera_ = nullptr;  // guarded by touch_mtx_
};

}  // namespace lp
