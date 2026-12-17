#pragma once

#include <android/asset_manager.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "../core/camera_math.hpp"
#include "../core/intrinsic_calibrator.hpp"
#include "../core/live_calibration.hpp"
#include "../core/model_output.hpp"
#include "../core/params_store.hpp"
#include "../core/service_bus.hpp"
#include "camera_ndk.hpp"
#include "gl_renderer.hpp"
#include "ui_canvas.hpp"

namespace lp {

enum class UiScreen {
  Spinner,         // Stock spinner.cc boot/loading screen (comma + rotating track)
  HomeOnroad,      // Stock home.cc + sidebar.cc + onroad.cc (live 20 Hz camera + lane lines + HUD)
  HomeOffroad,     // Stock home.cc OffroadHome + sidebar.cc (Chill/Experimental banner + Drive stats)
  Settings,        // Stock offroad/settings.cc (Device / Camera / Toggles / Software)
  IntrinsicCalib,  // Live Checkerboard Camera Intrinsics Calibration Page + Board Guide
};

enum class SettingsTab {
  Device = 0,
  Camera = 1,
  Toggles = 2,
  Software = 3,
};

struct UiSettingsState {
  bool openpilot_enabled = true;
  bool is_metric = true;
  bool is_rhd = false;
  bool experimental_mode = false;
  bool show_perf_badge = true;

  // Camera & Intrinsics config (persisted)
  std::string camera_id;
  IntrinsicsPreset intrinsics_preset = IntrinsicsPreset::AutoSensor;

  // One-shot action flags consumed by NativePipeline
  bool reset_calibration_requested = false;
  bool camera_switch_requested = false;
  bool intrinsics_changed_requested = false;
  bool intrinsic_capture_requested = false;
  bool intrinsic_solve_requested = false;
  bool intrinsic_clear_requested = false;
  bool intrinsic_auto_capture = true;
};

struct UiDeviceInfo {
  std::string gpu_name = "OpenCL GPU";
  std::string zero_copy_mode = "ZC-EGL-IMG-CL";
  std::string active_camera_id = "0";
  std::string active_camera_label = "Cam 0 (Back)";
  std::vector<CameraInfo> cameras;
  int cam_w = 1280;
  int cam_h = 960;
  int kernel_count = 207;
  int cache_hits = 0;
  int program_count = 86;
  double init_ms = 0.0;
  Mat3 active_intrinsics = kEonFcamIntrinsics;
  IntrinsicCalibrationResult custom_intrinsics{};
};

struct IntrinsicCalibUiState {
  bool board_detected = false;
  int board_cols = IntrinsicCalibrator::kDefaultCols;
  int board_rows = IntrinsicCalibrator::kDefaultRows;
  std::vector<Vec2> live_corners;       // Detected corners in camera pixel space (cam_w x cam_h)
  std::vector<Vec2> captured_centers;   // Centroid of each captured view in camera pixel space
  int captured_views = 0;
  int recommended_views = IntrinsicCalibrator::kRecommendedViews;
  bool last_solve_ok = false;
  std::string status_msg = "Point camera at a 9x6 checkerboard";
  IntrinsicCalibrationResult solved{};
};

// Pure NDK C++23 implementation of the stock openpilot UI sequence & design:
//   Spinner -> HomeWindow (Sidebar + OnroadWindow / OffroadHome) <-> SettingsWindow <-> IntrinsicCalib
// Zero Java Views, zero Java Canvas, zero Python.
class StockUi {
 public:
  bool init(AAssetManager* mgr, const std::string& params_path, std::string* err_out = nullptr);
  void destroy();

  // Touch input forwarded from native surface (action: 0=DOWN, 1=UP, 3=CANCEL)
  void on_touch(int action, float x, float y);

  // Transitions out of boot spinner once camera & DrivingEngine are ready
  void set_boot_progress(float progress_01, const std::string& status_text);
  void show_home(const UiDeviceInfo& info);
  void set_started(bool started);
  void update_device_info(const UiDeviceInfo& info);
  void on_intrinsics_solved(const UiDeviceInfo& info);

  // Computes the active camera viewport rectangle (for Onroad or IntrinsicCalib page)
  UiRect get_onroad_camera_rect(int fb_w, int fb_h) const noexcept;
  UiRect get_intrinsic_camera_rect(int fb_w, int fb_h) const noexcept;

  // Renders stock boot spinner (called at 60 FPS during engine/camera init)
  void render_spinner(int fb_w, int fb_h, double time_sec);

  // Renders the active stock UI screen on top of (or instead of) the live camera & lane lines
  void render_overlay(int fb_w, int fb_h,
                      double time_sec,
                      const ParsedDrivingOutput& model_out,
                      const ScreenTransform& st,
                      const HudMetrics& hud,
                      const LiveCalibrator::Snapshot& calib_snap,
                      const IntrinsicCalibUiState& intr_state,
                      const ControlsStateMsg& controls,
                      const DeviceStateMsg& device_state,
                      const RadarStateMsg& radar_state,
                      const ManagerStateMsg& manager_state,
                      const PandaStateMsg& panda_state);

  UiScreen screen() const noexcept { return screen_; }
  bool needs_camera_render() const noexcept { return screen_ == UiScreen::HomeOnroad; }
  bool needs_intrinsic_calib_camera() const noexcept { return screen_ == UiScreen::IntrinsicCalib; }
  UiSettingsState& settings() noexcept { return settings_; }
  const UiSettingsState& settings() const noexcept { return settings_; }

 private:
  void load_settings();
  void save_settings() const;
  void trigger_alert(const std::string& title, const std::string& sub, UiColor bg, double duration_sec);

  void draw_sidebar(int fb_w, int fb_h, float s, const HudMetrics& hud,
                    const DeviceStateMsg& device_state,
                    const PandaStateMsg& panda_state, bool onroad);
  void draw_onroad_hud(const UiRect& cam_rect, float s, double time_sec,
                       const ParsedDrivingOutput& model_out, const ScreenTransform& st,
                       const HudMetrics& hud, const LiveCalibrator::Snapshot& calib,
                       const ControlsStateMsg& controls, const RadarStateMsg& radar_state);
  void draw_lead_chevron(const UiRect& cam_rect, float s, float d_rel, float v_rel, const Vec2& pt);
  void draw_offroad_home(int fb_w, int fb_h, float s, const HudMetrics& hud,
                         const LiveCalibrator::Snapshot& calib);
  void draw_settings(int fb_w, int fb_h, float s, const HudMetrics& hud,
                     const LiveCalibrator::Snapshot& calib,
                     const ControlsStateMsg& controls,
                     const DeviceStateMsg& device_state,
                     const ManagerStateMsg& manager_state,
                     const PandaStateMsg& panda_state);
  void draw_camera_tab(const UiRect& panel, float s);
  void draw_intrinsic_calib_page(int fb_w, int fb_h, float s,
                                 const ScreenTransform& st,
                                 const IntrinsicCalibUiState& intr_state);
  void draw_checkerboard_diagram(const UiRect& r, int inner_cols, int inner_rows, bool highlight_corners);
  void draw_toggle_row(const UiRect& row, float s, const UiTexture& icon,
                       const char* title, const char* subtitle, bool value);

  void handle_tap(float x, float y);

  UiCanvas canvas_;
  std::string params_path_;

  // Real stock openpilot PNG textures (loaded via NDK AImageDecoder)
  UiTexture tex_spinner_comma_{};
  UiTexture tex_spinner_track_{};
  UiTexture tex_btn_settings_{};
  UiTexture tex_btn_home_{};
  UiTexture tex_btn_flag_{};
  UiTexture tex_wheel_{};
  UiTexture tex_driver_face_{};
  UiTexture tex_icon_openpilot_{};
  UiTexture tex_icon_rhd_{};
  UiTexture tex_icon_metric_{};
  UiTexture tex_icon_ai_{};
  UiTexture tex_icon_road_{};
  UiTexture tex_icon_settings_{};

  UiScreen screen_ = UiScreen::Spinner;
  bool started_ = false;
  SettingsTab settings_tab_ = SettingsTab::Device;
  bool sidebar_visible_ = false;
  bool cam_dropdown_open_ = false;
  bool intr_dropdown_open_ = false;
  bool dmonitoring_active_ = false;
  bool show_board_guide_ = false;
  bool show_calib_desc_ = true;

  float boot_progress_ = 0.08f;
  std::string boot_status_ = "Loading openpilot...";

  UiDeviceInfo dev_info_{};
  UiSettingsState settings_{};

  // Cached screen size for hit testing
  int last_fb_w_ = 2590;
  int last_fb_h_ = 1220;
  double last_time_sec_ = 0.0;

  // Touch press tracking
  bool touch_down_ = false;
  float touch_down_x_ = 0.0f;
  float touch_down_y_ = 0.0f;

  // Stock OnroadAlerts temporary banner
  std::string alert_text1_;
  std::string alert_text2_;
  UiColor alert_color_ = UiColor::hex(0x173349);
  double alert_until_sec_ = 0.0;
};

}  // namespace lp
