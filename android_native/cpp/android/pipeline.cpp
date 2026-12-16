#include "pipeline.hpp"

#include <android/log.h>
#include <sys/resource.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <vector>

#include "../core/intrinsic_calibrator.hpp"

#define LP_PIPE_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_PIPE", __VA_ARGS__)
#define LP_PIPE_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_PIPE", __VA_ARGS__)
#define LP_PIPE_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_PIPE", __VA_ARGS__)

namespace lp {

namespace {

int64_t monotonic_ns() noexcept {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

Vec2 corners_centroid(const std::vector<Vec2>& pts) noexcept {
  if (pts.empty()) return {};
  double sx = 0.0, sy = 0.0;
  for (const auto& p : pts) { sx += p.x; sy += p.y; }
  return {static_cast<float>(sx / pts.size()), static_cast<float>(sy / pts.size())};
}

}  // namespace

NativePipeline::NativePipeline(AAssetManager* asset_mgr, std::string cache_dir)
    : asset_mgr_(asset_mgr), cache_dir_(std::move(cache_dir)) {}

NativePipeline::~NativePipeline() {
  stop();
}

void NativePipeline::on_surface_ready(ANativeWindow* window, int width, int height) {
  std::lock_guard lk(lifecycle_mtx_);
  stop();
  if (!window) return;
  ANativeWindow_acquire(window);
  pending_w_.store(width, std::memory_order_relaxed);
  pending_h_.store(height, std::memory_order_relaxed);
  size_dirty_.store(false, std::memory_order_relaxed);
  running_.store(true, std::memory_order_release);
  worker_ = std::thread(&NativePipeline::worker_loop, this, window, width, height);
}

void NativePipeline::on_surface_changed(int width, int height) {
  pending_w_.store(width, std::memory_order_relaxed);
  pending_h_.store(height, std::memory_order_relaxed);
  size_dirty_.store(true, std::memory_order_release);
}

void NativePipeline::on_surface_destroyed() {
  std::lock_guard lk(lifecycle_mtx_);
  stop();
}

void NativePipeline::on_touch(int action, float x, float y) {
  // Ignore high-rate ACTION_MOVE (2) events so 240Hz digitizers never flood touch_queue_
  if (action != 0 && action != 1 && action != 3) return;
  const int64_t ts_ns = monotonic_ns();
  CameraNdk* cam_to_wake = nullptr;
  {
    std::lock_guard lk(touch_mtx_);
    if (touch_queue_.size() < 32) {
      touch_queue_.push_back({action, x, y, ts_ns});
    }
    touch_pending_.store(true, std::memory_order_release);
    cam_to_wake = active_camera_;
  }
  touch_cv_.notify_one();
  if (cam_to_wake) {
    cam_to_wake->wake();
  }
}

void NativePipeline::stop() {
  running_.store(false, std::memory_order_release);
  {
    std::lock_guard lk(touch_mtx_);
    if (active_camera_) active_camera_->wake();
  }
  touch_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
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

void NativePipeline::worker_loop(ANativeWindow* window, int init_w, int init_h) {
  setpriority(PRIO_PROCESS, 0, -10);

  std::string err;
  GlRenderer renderer;
  if (!renderer.init_egl(window, &err)) {
    LP_PIPE_LOGE("GlRenderer EGL init failed: %s", err.c_str());
    ANativeWindow_release(window);
    return;
  }
  if (init_w > 0 && init_h > 0) {
    renderer.resize(init_w, init_h);
  }

  const std::string base_dir = cache_dir_ + "/..";
  const std::string params_path = base_dir + "/native_params.cfg";
  const std::string calib_path = base_dir + "/native_calib.cfg";
  const std::string intr_path = base_dir + "/native_intrinsics.cfg";

  StockUi ui;
  if (!ui.init(asset_mgr_, params_path, &err)) {
    LP_PIPE_LOGE("StockUi init failed: %s", err.c_str());
    renderer.destroy();
    ANativeWindow_release(window);
    return;
  }

  // STAGE 1 (Stock spinner.cc): Render rotating comma spinner at 60 FPS while DrivingEngine loads OpenCL + model!
  const int64_t boot_t0_ns = monotonic_ns();
  DrivingEngine engine;
  std::atomic<bool> engine_done{false};
  std::atomic<bool> engine_ok{false};
  std::string engine_err;
  double init_ms = 0.0;

  std::thread init_thread([&] {
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<uint8_t> model_bytes;
    if (!load_model_bytes(model_bytes, &engine_err)) {
      engine_ok.store(false);
      engine_done.store(true);
      return;
    }
    const bool ok = engine.init_from_memory(model_bytes, cache_dir_, ui.settings().is_rhd, true, &engine_err);
    model_bytes.clear();
    model_bytes.shrink_to_fit();
    init_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    engine_ok.store(ok);
    engine_done.store(true);
  });

  while (running_.load(std::memory_order_acquire) && !engine_done.load(std::memory_order_acquire)) {
    if (size_dirty_.exchange(false, std::memory_order_acq_rel)) {
      renderer.resize(pending_w_.load(std::memory_order_relaxed),
                      pending_h_.load(std::memory_order_relaxed));
    }
    const double t_sec = static_cast<double>(monotonic_ns() - boot_t0_ns) / 1e9;
    const float prog = std::min(0.92f, 0.12f + static_cast<float>(t_sec) * 0.25f);
    ui.set_boot_progress(prog, t_sec > 1.2 ? "Compiling OpenCL GPU kernels..." : "Loading openpilot...");
    ui.render_spinner(renderer.width(), renderer.height(), t_sec);
    renderer.swap_buffers();
  }
  init_thread.join();

  if (!running_.load(std::memory_order_acquire)) {
    ui.destroy();
    renderer.destroy();
    ANativeWindow_release(window);
    return;
  }

  if (!engine_ok.load()) {
    LP_PIPE_LOGE("DrivingEngine init failed: %s", engine_err.c_str());
    ui.destroy();
    renderer.destroy();
    ANativeWindow_release(window);
    return;
  }

  // Restore saved stock live calibration (if present)
  if (engine.calibrator().load_from_file(calib_path)) {
    const auto s0 = engine.calibrator().snapshot();
    LP_PIPE_LOGI("Restored LiveCalibration: status=%s perc=%d%% blocks=%d rpy=[%.4f,%.4f,%.4f]",
                 LiveCalibrator::status_name(s0.status), s0.cal_perc, s0.valid_blocks,
                 s0.smooth_rpy[0], s0.smooth_rpy[1], s0.smooth_rpy[2]);
  }

  // Restore saved custom checkerboard intrinsics (if present)
  IntrinsicCalibrationResult custom_intr{};
  if (custom_intr.load_from_file(intr_path)) {
    LP_PIPE_LOGI("Restored Custom Intrinsics (%dx%d): fx=%.1f fy=%.1f cx=%.1f cy=%.1f rmse=%.2fpx",
                 custom_intr.img_w, custom_intr.img_h, custom_intr.fx, custom_intr.fy,
                 custom_intr.cx, custom_intr.cy, custom_intr.reproj_rmse_px);
  }

  LP_PIPE_LOGI("DrivingEngine ready in %.1f ms (CL=%s, kernels=%zu, cache_hits=%zu/%zu, arm_ahb=%d)",
               init_ms, engine.cl().device_name.c_str(), engine.runner().kernel_count(),
               engine.runner().cached_program_hits(), engine.runner().program_count(),
               engine.cl().has_arm_import_ahb ? 1 : 0);

  renderer.attach_opencl(engine.cl(), &err);

  // Enumerate all internal NDK cameras so Settings -> Camera can switch between them live
  const std::vector<CameraInfo> all_cameras = CameraNdk::enumerate_cameras();
  LP_PIPE_LOGI("Enumerated %zu Android NDK cameras", all_cameras.size());

  CameraNdk camera;
  if (!camera.start(kEonRoadWidth, kEonRoadHeight, kModelFreq, &err, ui.settings().camera_id)) {
    LP_PIPE_LOGE("CameraNdk start failed: %s", err.c_str());
    ui.destroy();
    renderer.destroy();
    ANativeWindow_release(window);
    return;
  }
  {
    std::lock_guard lk(touch_mtx_);
    active_camera_ = &camera;
  }

  int cam_w = camera.width();
  int cam_h = camera.height();
  Mat3 auto_sensor_k = camera.intrinsics();
  Mat3 cam_intrinsics = resolve_camera_intrinsics(ui.settings().intrinsics_preset, auto_sensor_k, custom_intr, cam_w, cam_h);

  const bool use_shared_warp_ahb = renderer.has_shared_warped_cl();
  const bool use_egl_image_cl = renderer.shared_warped_is_egl_image();
  const char* zero_copy_label = use_shared_warp_ahb
                                    ? (use_egl_image_cl ? "ZC-EGL-IMG-CL" : "ZC-EGL-AHB-CL")
                                    : (engine.cl().has_arm_import_ahb ? "ZC-DIRECT-AHB-CL" : "CL-FALLBACK");

  auto lookup_cam_label = [&](const std::string& cid) -> std::string {
    for (const auto& c : all_cameras) {
      if (c.id == cid) return c.label;
    }
    return "Cam " + cid;
  };

  UiDeviceInfo dev_info{};
  dev_info.gpu_name = engine.cl().device_name;
  dev_info.zero_copy_mode = zero_copy_label;
  dev_info.cameras = all_cameras;
  dev_info.active_camera_id = camera.active_camera_id();
  dev_info.active_camera_label = lookup_cam_label(camera.active_camera_id());
  dev_info.cam_w = cam_w;
  dev_info.cam_h = cam_h;
  dev_info.kernel_count = static_cast<int>(engine.runner().kernel_count());
  dev_info.cache_hits = static_cast<int>(engine.runner().cached_program_hits());
  dev_info.program_count = static_cast<int>(engine.runner().program_count());
  dev_info.init_ms = init_ms;
  dev_info.active_intrinsics = cam_intrinsics;
  dev_info.custom_intrinsics = custom_intr;
  ui.on_engine_ready(dev_info);

  // Intrinsic Checkerboard Calibration state
  IntrinsicCalibrator intr_calibrator;
  intr_calibrator.reset(cam_w, cam_h);
  IntrinsicCalibUiState intr_ui{};
  intr_ui.solved = custom_intr;
  std::vector<uint8_t> calib_gray_buf;
  int stable_board_frames = 0;
  int64_t last_auto_cap_ns = 0;

  ParsedDrivingOutput parsed{};
  HudMetrics hud{};
  hud.cam_w = cam_w;
  hud.cam_h = cam_h;
  hud.zero_copy_mode = zero_copy_label;

  double ema_fps = 20.0;
  double ema_e2e_ms = 0.0;
  double ema_pre_ms = 0.0;
  double ema_inf_ms = 0.0;
  double ema_gl_ms = 0.0;

  int64_t last_swap_ns = 0;
  int64_t next_target_ns = 0;
  int64_t last_log_ns = monotonic_ns();
  uint64_t log_frames = 0;
  bool last_rhd = ui.settings().is_rhd;
  CameraFrame held_frame_{};
  constexpr int64_t kTargetPeriodNs = 1000000000LL / kModelFreq;  // 50 ms (20 Hz)

  int64_t pending_touch_down_ns = 0;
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

  auto sync_dev_info = [&]() {
    dev_info.active_camera_id = camera.active_camera_id();
    dev_info.active_camera_label = lookup_cam_label(camera.active_camera_id());
    dev_info.cam_w = cam_w;
    dev_info.cam_h = cam_h;
    dev_info.active_intrinsics = cam_intrinsics;
    dev_info.custom_intrinsics = custom_intr;
    hud.cam_w = cam_w;
    hud.cam_h = cam_h;
    ui.update_device_info(dev_info);
  };

  auto apply_live_settings = [&]() {
    if (ui.settings().is_rhd != last_rhd) {
      last_rhd = ui.settings().is_rhd;
      engine.set_rhd(last_rhd);
    }
    if (ui.settings().reset_calibration_requested) {
      ui.settings().reset_calibration_requested = false;
      engine.calibrator().reset();
      std::remove(calib_path.c_str());
      LP_PIPE_LOGI("LiveCalibration reset & persisted file removed");
    }
    if (ui.settings().camera_switch_requested) {
      ui.settings().camera_switch_requested = false;
      const std::string target_id = ui.settings().camera_id;
      LP_PIPE_LOGI("Switching internal camera to id=%s", target_id.c_str());
      if (held_frame_.image) {
        renderer.release_camera_ahb();
        CameraNdk::release_frame(held_frame_);
      }
      {
        std::lock_guard lk(touch_mtx_);
        active_camera_ = nullptr;
      }
      camera.stop();
      std::string cerr;
      if (!camera.start(kEonRoadWidth, kEonRoadHeight, kModelFreq, &cerr, target_id)) {
        LP_PIPE_LOGE("Camera switch to %s failed (%s); falling back to default", target_id.c_str(), cerr.c_str());
        camera.start(kEonRoadWidth, kEonRoadHeight, kModelFreq, &cerr);
      }
      {
        std::lock_guard lk(touch_mtx_);
        active_camera_ = &camera;
      }
      cam_w = camera.width();
      cam_h = camera.height();
      auto_sensor_k = camera.intrinsics();
      cam_intrinsics = resolve_camera_intrinsics(ui.settings().intrinsics_preset, auto_sensor_k, custom_intr, cam_w, cam_h);
      engine.reset_temporal_state();
      intr_calibrator.reset(cam_w, cam_h);
      intr_ui.captured_views = 0;
      intr_ui.captured_centers.clear();
      intr_ui.live_corners.clear();
      intr_ui.board_detected = false;
      sync_dev_info();
      next_target_ns = 0;
    }
    if (ui.settings().intrinsics_changed_requested) {
      ui.settings().intrinsics_changed_requested = false;
      cam_intrinsics = resolve_camera_intrinsics(ui.settings().intrinsics_preset, auto_sensor_k, custom_intr, cam_w, cam_h);
      sync_dev_info();
      LP_PIPE_LOGI("Updated active intrinsics preset=%s -> fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
                   intrinsics_preset_name(ui.settings().intrinsics_preset),
                   cam_intrinsics(0, 0), cam_intrinsics(1, 1), cam_intrinsics(0, 2), cam_intrinsics(1, 2));
    }
    if (ui.settings().intrinsic_clear_requested) {
      ui.settings().intrinsic_clear_requested = false;
      intr_calibrator.reset(cam_w, cam_h);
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
        custom_intr = solved;
        custom_intr.save_to_file(intr_path);
        ui.settings().intrinsics_preset = IntrinsicsPreset::CustomCalibrated;
        cam_intrinsics = resolve_camera_intrinsics(ui.settings().intrinsics_preset, auto_sensor_k, custom_intr, cam_w, cam_h);
        intr_ui.solved = solved;
        intr_ui.last_solve_ok = true;
        char msg[96];
        std::snprintf(msg, sizeof(msg), "Solved & Applied! RMSE=%.2f px", solved.reproj_rmse_px);
        intr_ui.status_msg = msg;
        sync_dev_info();
        // Persist CustomCalibrated preset and return cleanly to Settings -> Camera so user sees applied K!
        ui.on_intrinsics_solved(dev_info);
        LP_PIPE_LOGI("Intrinsics calibrated & applied: fx=%.2f fy=%.2f cx=%.2f cy=%.2f k1=%.4f k2=%.4f rmse=%.3fpx",
                     solved.fx, solved.fy, solved.cx, solved.cy, solved.k1, solved.k2, solved.reproj_rmse_px);
      } else {
        intr_ui.last_solve_ok = false;
        intr_ui.status_msg = serr.empty() ? "Solve failed — add more angles" : serr;
      }
    }
  };

  auto render_held_onroad_ui = [&](double t_sec, const LiveCalibrator::Snapshot& csnap) {
    if (!held_frame_.ahb) return;
    const UiRect cam_rect = ui.get_onroad_camera_rect(renderer.width(), renderer.height());
    const ScreenTransform st = compute_screen_transform(
        static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
        cam_w, cam_h, cam_intrinsics, csnap.smooth_rpy, true);
    renderer.clear_screen();
    renderer.render_camera_and_lanes(
        static_cast<int>(cam_rect.x), static_cast<int>(cam_rect.y),
        static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
        st, parsed, ui.settings().experimental_mode);
    ScreenTransform ui_st = st;
    ui_st.sx_bias += cam_rect.x;
    ui_st.sy_bias += cam_rect.y;
    ui.render_overlay(renderer.width(), renderer.height(), t_sec, parsed, ui_st, hud, csnap, intr_ui);
    renderer.swap_buffers();
  };

  while (running_.load(std::memory_order_acquire)) {
    if (size_dirty_.exchange(false, std::memory_order_acq_rel)) {
      renderer.resize(pending_w_.load(std::memory_order_relaxed),
                      pending_h_.load(std::memory_order_relaxed));
    }

    const bool got_touch = drain_touches();
    apply_live_settings();

    const double t_sec = static_cast<double>(monotonic_ns() - boot_t0_ns) / 1e9;
    const LiveCalibrator::Snapshot csnap = engine.calibrator().snapshot();

    // MODE A: Interactive Camera Intrinsics Calibration Page (live camera + 9x6 checkerboard detector)
    if (ui.needs_intrinsic_calib_camera()) {
      CameraFrame frame{};
      if (camera.acquire_latest(frame, 35)) {
        if (held_frame_.image) {
          renderer.release_camera_ahb();
          CameraNdk::release_frame(held_frame_);
        }
        held_frame_ = frame;
        renderer.bind_camera_ahb(held_frame_.ahb);

        // Downsample camera frame to 640x480 grayscale on GPU and detect 9x6 inner corners
        constexpr int kDetW = 640;
        constexpr int kDetH = 480;
        if (renderer.read_camera_grayscale(kDetW, kDetH, calib_gray_buf)) {
          std::vector<Vec2> det_corners;
          const bool found = CheckerboardDetector::detect(
              calib_gray_buf.data(), kDetW, kDetH,
              intr_calibrator.board_cols(), intr_calibrator.board_rows(), det_corners);
          intr_ui.board_detected = found;
          if (found) {
            const float sx = static_cast<float>(cam_w) / static_cast<float>(kDetW);
            const float sy = static_cast<float>(cam_h) / static_cast<float>(kDetH);
            for (auto& p : det_corners) { p.x *= sx; p.y *= sy; }
            intr_ui.live_corners = std::move(det_corners);
            ++stable_board_frames;

            const int64_t now_cap_ns = monotonic_ns();
            const bool manual_req = ui.settings().intrinsic_capture_requested;
            const bool auto_ok = ui.settings().intrinsic_auto_capture &&
                                 (stable_board_frames >= 3) &&
                                 (now_cap_ns - last_auto_cap_ns > 700000000LL) &&
                                 (intr_calibrator.view_count() < IntrinsicCalibrator::kRecommendedViews) &&
                                 intr_calibrator.is_view_diverse(intr_ui.live_corners, 38.0f);
            if (manual_req || auto_ok) {
              ui.settings().intrinsic_capture_requested = false;
              if (intr_calibrator.add_view(intr_ui.live_corners)) {
                intr_ui.captured_views = intr_calibrator.view_count();
                intr_ui.captured_centers.push_back(corners_centroid(intr_ui.live_corners));
                last_auto_cap_ns = now_cap_ns;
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
      const ScreenTransform ist = compute_screen_transform(
          static_cast<int>(icam_r.w), static_cast<int>(icam_r.h),
          cam_w, cam_h, cam_intrinsics, {{0.0, 0.0, 0.0}}, false);
      renderer.clear_screen();
      if (held_frame_.ahb) {
        renderer.render_camera_only(static_cast<int>(icam_r.x), static_cast<int>(icam_r.y),
                                    static_cast<int>(icam_r.w), static_cast<int>(icam_r.h), ist);
      }
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, parsed, ist, hud, csnap, intr_ui);
      renderer.swap_buffers();
      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (IntrCalib): %.2f ms",
                     static_cast<double>(monotonic_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
      next_target_ns = 0;
      continue;
    }

    // MODE B: Settings / OffroadHome (never block on camera; wake in <1 ms on touch)
    if (!ui.needs_camera_render()) {
      if (held_frame_.image) {
        renderer.release_camera_ahb();
        CameraNdk::release_frame(held_frame_);
      }
      CameraFrame drop_f{};
      if (camera.acquire_latest(drop_f, 0)) {
        CameraNdk::release_frame(drop_f);
      }
      renderer.clear_screen();
      const ScreenTransform dummy_st{};
      ui.render_overlay(renderer.width(), renderer.height(), t_sec, parsed, dummy_st, hud, csnap, intr_ui);
      renderer.swap_buffers();
      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (UI): %.2f ms",
                     static_cast<double>(monotonic_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
      next_target_ns = 0;

      std::unique_lock lk(touch_mtx_);
      touch_cv_.wait_for(lk, std::chrono::milliseconds(30), [&] {
        return !touch_queue_.empty() || !running_.load(std::memory_order_acquire) ||
               size_dirty_.load(std::memory_order_acquire);
      });
      continue;
    }

    // MODE C: Onroad 20 Hz Camera -> Zero-Copy GPU Inference -> Stock LiveCalibrator -> GLES3 UI
    if (got_touch && held_frame_.ahb) {
      render_held_onroad_ui(t_sec, csnap);
      if (pending_touch_down_ns > 0) {
        LP_PIPE_LOGI("Touch-to-swap latency (Onroad-fast): %.2f ms",
                     static_cast<double>(monotonic_ns() - pending_touch_down_ns) / 1e6);
        pending_touch_down_ns = 0;
      }
    }

    CameraFrame frame{};
    if (!camera.acquire_latest(frame, 50)) {
      continue;
    }

    const int64_t now_ns = monotonic_ns();
    if (camera.actual_fps() > kModelFreq) {
      if (next_target_ns == 0) {
        next_target_ns = now_ns;
      } else {
        const int64_t half_cam_period_ns = 500000000LL / std::max(camera.actual_fps(), 24);
        if (now_ns + half_cam_period_ns < next_target_ns) {
          CameraNdk::release_frame(frame);
          continue;
        }
      }
      next_target_ns += kTargetPeriodNs;
      if (now_ns - next_target_ns > 2 * kTargetPeriodNs) {
        next_target_ns = now_ns + kTargetPeriodNs;
      }
    }

    if (held_frame_.image) {
      renderer.release_camera_ahb();
      CameraNdk::release_frame(held_frame_);
    }
    held_frame_ = frame;

    if (engine.frame_count() == 0 && held_frame_.ahb) {
      AHardwareBuffer_Desc d{};
      AHardwareBuffer_describe(held_frame_.ahb, &d);
      LP_PIPE_LOGI("First camera AHB: %ux%u stride=%u fmt=0x%x usage=0x%llx",
                   d.width, d.height, d.stride, d.format, static_cast<unsigned long long>(d.usage));
    }
    renderer.bind_camera_ahb(held_frame_.ahb);

    const Vec3d rpy_calib = csnap.smooth_rpy;
    const Mat3 warp_mat = compute_model_warp_matrix(rpy_calib, cam_intrinsics, false, 1.0f);
    StepTimingsMs step_t{};
    bool infer_ok = false;

    if (use_shared_warp_ahb) {
      const auto tw0 = std::chrono::steady_clock::now();
      renderer.render_warp_to_shared_ahb(warp_mat, cam_w, cam_h);
      const auto tw1 = std::chrono::steady_clock::now();
      const double gl_warp_ms = std::chrono::duration<double, std::milli>(tw1 - tw0).count();

      if (use_egl_image_cl) {
        infer_ok = engine.step_warped_egl_image_cl(
            renderer.shared_warped_clmem(), parsed, &step_t, 0, &err);
      } else {
        infer_ok = engine.step_warped_rgba_cl(
            renderer.shared_warped_clmem(),
            renderer.shared_warped_row_stride_bytes(),
            parsed, &step_t, 0, &err);
      }
      step_t.preprocess_ms += gl_warp_ms;
    } else if (engine.cl().has_arm_import_ahb && engine.cl().api.clImportMemoryARM) {
      const cl_import_properties_arm props[] = {
          CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM, 0,
      };
      cl_int cl_err = CL_SUCCESS;
      cl_mem cam_cl = engine.cl().api.clImportMemoryARM(
          engine.cl().context, CL_MEM_READ_ONLY, props, held_frame_.ahb, 0, &cl_err);
      if (cl_err == CL_SUCCESS && cam_cl) {
        AHardwareBuffer_Desc desc{};
        AHardwareBuffer_describe(held_frame_.ahb, &desc);
        const auto layout = YuvBufferLayout::semi_planar_nv21(cam_w, cam_h, static_cast<int>(desc.stride));
        infer_ok = engine.step_yuv_cl(cam_cl, layout, warp_mat, parsed, &step_t, 0, false, &err);
        engine.cl().api.clReleaseMemObject(cam_cl);
      }
    }

    if (infer_ok) {
      // Feed bit-perfect stock calibrationd.py logic from real supercombo cameraOdometry pose.
      // v_ego comes ONLY from real vehicle speed (0.0 m/s without CAN/Panda — NEVER faked from pose prior!).
      constexpr double kRealVEgoMs = 0.0;
      engine.calibrator().handle_v_ego(kRealVEgoMs);
      engine.calibrator().handle_cam_odom(
          {{parsed.pose_trans[0], parsed.pose_trans[1], parsed.pose_trans[2]}},
          {{parsed.pose_rot[0], parsed.pose_rot[1], parsed.pose_rot[2]}},
          {{parsed.pose_trans_std[0], parsed.pose_trans_std[1], parsed.pose_trans_std[2]}});
      if (engine.calibrator().write_this_cycle()) {
        engine.calibrator().save_to_file(calib_path);
      }
    } else if (!err.empty()) {
      LP_PIPE_LOGE("Inference step error: %s", err.c_str());
    }

    // Drain any touch that arrived DURING the ~25 ms OpenCL pass right BEFORE rendering this frame!
    if (touch_pending_.load(std::memory_order_acquire)) {
      drain_touches();
      apply_live_settings();
      if (!ui.needs_camera_render()) {
        continue;
      }
    }

    const LiveCalibrator::Snapshot csnap_post = engine.calibrator().snapshot();
    const auto t_gl0 = std::chrono::steady_clock::now();
    const UiRect cam_rect = ui.get_onroad_camera_rect(renderer.width(), renderer.height());
    const ScreenTransform st = compute_screen_transform(
        static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
        cam_w, cam_h, cam_intrinsics, csnap_post.smooth_rpy, true);
    hud.fps = ema_fps;
    hud.e2e_ms = ema_e2e_ms;
    hud.preprocess_ms = ema_pre_ms;
    hud.inference_ms = ema_inf_ms;
    hud.gl_ms = ema_gl_ms;
    hud.dropped = camera.dropped_frames();
    hud.lane_probs = parsed.lane_line_probs;

    renderer.clear_screen();
    renderer.render_camera_and_lanes(
        static_cast<int>(cam_rect.x), static_cast<int>(cam_rect.y),
        static_cast<int>(cam_rect.w), static_cast<int>(cam_rect.h),
        st, parsed, ui.settings().experimental_mode);

    ScreenTransform ui_st = st;
    ui_st.sx_bias += cam_rect.x;
    ui_st.sy_bias += cam_rect.y;
    ui.render_overlay(renderer.width(), renderer.height(), t_sec, parsed, ui_st, hud, csnap_post, intr_ui);
    renderer.swap_buffers();
    if (pending_touch_down_ns > 0) {
      LP_PIPE_LOGI("Touch-to-swap latency (Onroad-post-inf): %.2f ms",
                   static_cast<double>(monotonic_ns() - pending_touch_down_ns) / 1e6);
      pending_touch_down_ns = 0;
    }
    const auto t_gl1 = std::chrono::steady_clock::now();

    const int64_t swap_ns = monotonic_ns();
    const double gl_ms = std::chrono::duration<double, std::milli>(t_gl1 - t_gl0).count();
    const double e2e_ms = static_cast<double>(swap_ns - held_frame_.acquired_ns) / 1e6;

    if (last_swap_ns > 0) {
      const double dt_s = static_cast<double>(swap_ns - last_swap_ns) / 1e9;
      if (dt_s > 0.001) {
        ema_fps = 0.85 * ema_fps + 0.15 * (1.0 / dt_s);
      }
    }
    last_swap_ns = swap_ns;
    ema_e2e_ms = (ema_e2e_ms == 0.0) ? e2e_ms : (0.85 * ema_e2e_ms + 0.15 * e2e_ms);
    ema_pre_ms = (ema_pre_ms == 0.0) ? step_t.preprocess_ms : (0.85 * ema_pre_ms + 0.15 * step_t.preprocess_ms);
    ema_inf_ms = (ema_inf_ms == 0.0) ? step_t.inference_ms : (0.85 * ema_inf_ms + 0.15 * step_t.inference_ms);
    ema_gl_ms = (ema_gl_ms == 0.0) ? gl_ms : (0.85 * ema_gl_ms + 0.15 * gl_ms);

    ++log_frames;
    if (swap_ns - last_log_ns >= 1000000000LL) {
      const double window_s = static_cast<double>(swap_ns - last_log_ns) / 1e9;
      const double meas_fps = static_cast<double>(log_frames) / window_s;
      LP_PIPE_LOGI("LP_BENCH fps=%.2f e2e_ms=%.2f pre_ms=%.2f inf_ms=%.2f gl_ms=%.2f cam=%dx%d mode=%s cal=%d%% drop=%llu lane_probs=[%.2f,%.2f,%.2f,%.2f]",
                   meas_fps, ema_e2e_ms, ema_pre_ms, ema_inf_ms, ema_gl_ms,
                   cam_w, cam_h, zero_copy_label, csnap_post.cal_perc,
                   static_cast<unsigned long long>(camera.dropped_frames()),
                   parsed.lane_line_probs[0], parsed.lane_line_probs[1],
                   parsed.lane_line_probs[2], parsed.lane_line_probs[3]);
      last_log_ns = swap_ns;
      log_frames = 0;
    }
  }

  {
    std::lock_guard lk(touch_mtx_);
    active_camera_ = nullptr;
  }
  if (held_frame_.image) {
    renderer.release_camera_ahb();
    CameraNdk::release_frame(held_frame_);
  }
  camera.stop();
  ui.destroy();
  renderer.destroy();
  ANativeWindow_release(window);
  LP_PIPE_LOGI("NativePipeline worker stopped cleanly");
}

}  // namespace lp
