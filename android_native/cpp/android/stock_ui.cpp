#include "stock_ui.hpp"

#include "../core/radar_service.hpp"

#include <android/log.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <numbers>

#define LP_SUI_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_UI", __VA_ARGS__)

namespace lp {

namespace {

// Exact stock openpilot palette (selfdrive/ui/qt/onroad.h, sidebar.h, home.cc, settings.cc)
constexpr UiColor kColBlack        = UiColor::hex(0x000000);
constexpr UiColor kColWhite        = UiColor::hex(0xFFFFFF);
constexpr UiColor kColSidebarBg    = UiColor::rgba8(57, 57, 57);      // QColor(57, 57, 57)
constexpr UiColor kColGood         = UiColor::rgba8(255, 255, 255);   // sidebar good_color
constexpr UiColor kColWarning      = UiColor::rgba8(218, 202, 37);    // sidebar warning_color
constexpr UiColor kColDanger       = UiColor::rgba8(201, 34, 49);     // sidebar danger_color
constexpr UiColor kColDisengaged   = UiColor::hex(0x173349);          // bg_colors[STATUS_DISENGAGED]
constexpr UiColor kColEngaged      = UiColor::hex(0x178644);          // bg_colors[STATUS_ENGAGED]
constexpr UiColor kColCardBg       = UiColor::hex(0x1B1B1B);          // OffroadHome card
constexpr UiColor kColSettingsBg   = UiColor::hex(0x292929);          // SettingsWindow panel
constexpr UiColor kColBluePrimary  = UiColor::hex(0x465BEA);          // Stock openpilot primary blue
constexpr UiColor kColToggleOn     = UiColor::hex(0x33AB4C);          // Stock Toggle green
constexpr UiColor kColToggleOff    = UiColor::hex(0x393939);          // Stock Toggle dark
constexpr UiColor kColChillA       = UiColor::rgba8(20, 255, 171);    // ExperimentalModeButton chill
constexpr UiColor kColChillB       = UiColor::rgba8(35, 149, 255);
constexpr UiColor kColExpA         = UiColor::rgba8(255, 155, 63);    // ExperimentalModeButton exp
constexpr UiColor kColExpB         = UiColor::rgba8(219, 56, 34);

constexpr float kRefHeight = 1080.0f;
constexpr float kSidebarWRef = 300.0f;
constexpr float kBorderRef = 30.0f;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;

}  // namespace

bool StockUi::init(AAssetManager* mgr, const std::string& params_path, std::string* err_out) {
  params_path_ = params_path;
  load_settings();

  if (!canvas_.init(mgr, err_out)) return false;

  if (mgr) {
    tex_spinner_comma_  = canvas_.load_png_asset(mgr, "ui/img_spinner_comma.png");
    tex_spinner_track_  = canvas_.load_png_asset(mgr, "ui/img_spinner_track.png");
    tex_btn_settings_   = canvas_.load_png_asset(mgr, "ui/button_settings.png");
    tex_btn_home_       = canvas_.load_png_asset(mgr, "ui/button_home.png");
    tex_btn_flag_       = canvas_.load_png_asset(mgr, "ui/button_flag.png");
    tex_wheel_          = canvas_.load_png_asset(mgr, "ui/img_chffr_wheel.png");
    tex_driver_face_    = canvas_.load_png_asset(mgr, "ui/img_driver_face.png");
    tex_icon_openpilot_ = canvas_.load_png_asset(mgr, "ui/icon_openpilot.png");
    tex_icon_rhd_       = canvas_.load_png_asset(mgr, "ui/icon_openpilot_mirrored.png");
    tex_icon_metric_    = canvas_.load_png_asset(mgr, "ui/icon_metric.png");
    tex_icon_ai_        = canvas_.load_png_asset(mgr, "ui/icon_ai.png");
    tex_icon_road_      = canvas_.load_png_asset(mgr, "ui/icon_road.png");
    tex_icon_settings_  = canvas_.load_png_asset(mgr, "ui/icon_settings.png");
  }

  screen_ = UiScreen::Spinner;
  sidebar_visible_ = false;
  return true;
}

void StockUi::destroy() {
  canvas_.destroy();
}

void StockUi::load_settings() {
  if (params_path_.empty()) return;
  std::ifstream ifs(params_path_);
  if (!ifs.is_open()) return;
  std::string line;
  while (std::getline(ifs, line)) {
    const auto eq = line.find('=');
    if (eq == std::string::npos) continue;
    const std::string k = line.substr(0, eq);
    const std::string val = line.substr(eq + 1);
    const bool v = (val == "1");
    if (k == "OpenpilotEnabledToggle") settings_.openpilot_enabled = v;
    else if (k == "IsMetric") settings_.is_metric = v;
    else if (k == "IsRhdDetected") settings_.is_rhd = v;
    else if (k == "ExperimentalMode") settings_.experimental_mode = v;
    else if (k == "ShowPerfBadge") settings_.show_perf_badge = v;
    else if (k == "CameraId") settings_.camera_id = val;
    else if (k == "IntrinsicsPreset") {
      const int idx = std::atoi(val.c_str());
      if (idx >= 0 && idx < static_cast<int>(IntrinsicsPreset::Count)) {
        settings_.intrinsics_preset = static_cast<IntrinsicsPreset>(idx);
      }
    }
  }
}

void StockUi::save_settings() const {
  if (params_path_.empty()) return;
  std::ofstream ofs(params_path_, std::ios::trunc);
  if (!ofs.is_open()) return;
  ofs << "OpenpilotEnabledToggle=" << (settings_.openpilot_enabled ? 1 : 0) << "\n";
  ofs << "IsMetric=" << (settings_.is_metric ? 1 : 0) << "\n";
  ofs << "IsRhdDetected=" << (settings_.is_rhd ? 1 : 0) << "\n";
  ofs << "ExperimentalMode=" << (settings_.experimental_mode ? 1 : 0) << "\n";
  ofs << "ShowPerfBadge=" << (settings_.show_perf_badge ? 1 : 0) << "\n";
  ofs << "CameraId=" << settings_.camera_id << "\n";
  ofs << "IntrinsicsPreset=" << static_cast<int>(settings_.intrinsics_preset) << "\n";
}

void StockUi::trigger_alert(const std::string& title, const std::string& sub, UiColor bg, double duration_sec) {
  alert_text1_ = title;
  alert_text2_ = sub;
  alert_color_ = bg;
  alert_until_sec_ = last_time_sec_ + duration_sec;
}

void StockUi::set_boot_progress(float progress_01, const std::string& status_text) {
  boot_progress_ = std::clamp(progress_01, 0.05f, 1.0f);
  boot_status_ = status_text;
}

void StockUi::show_home(const UiDeviceInfo& info) {
  dev_info_ = info;
  if (settings_.camera_id.empty()) {
    settings_.camera_id = info.active_camera_id;
  }
  boot_progress_ = 1.0f;
  screen_ = started_ ? UiScreen::HomeOnroad : UiScreen::HomeOffroad;
  sidebar_visible_ = false;
}

void StockUi::set_started(bool started) {
  if (started == started_) return;
  started_ = started;
  if (screen_ == UiScreen::HomeOnroad || screen_ == UiScreen::HomeOffroad) {
    screen_ = started ? UiScreen::HomeOnroad : UiScreen::HomeOffroad;
    sidebar_visible_ = false;
  }
}

void StockUi::update_device_info(const UiDeviceInfo& info) {
  dev_info_ = info;
}

void StockUi::on_intrinsics_solved(const UiDeviceInfo& info) {
  dev_info_ = info;
  settings_.intrinsics_preset = IntrinsicsPreset::CustomCalibrated;
  save_settings();
  screen_ = UiScreen::Settings;
  settings_tab_ = SettingsTab::Camera;
  cam_dropdown_open_ = false;
  intr_dropdown_open_ = false;
  show_board_guide_ = false;
}

UiRect StockUi::get_onroad_camera_rect(int fb_w, int fb_h) const noexcept {
  const float s = static_cast<float>(fb_h) / kRefHeight;
  const float sb_w = sidebar_visible_ ? (kSidebarWRef * s) : 0.0f;
  const float border = kBorderRef * s;
  return {
      sb_w + border,
      border,
      std::max(1.0f, static_cast<float>(fb_w) - sb_w - 2.0f * border),
      std::max(1.0f, static_cast<float>(fb_h) - 2.0f * border),
  };
}

UiRect StockUi::get_intrinsic_camera_rect(int fb_w, int fb_h) const noexcept {
  const float s = static_cast<float>(fb_h) / kRefHeight;
  const float pad = 24.0f * s;
  const float panel_w = std::min(760.0f * s, static_cast<float>(fb_w) * 0.34f);
  return {
      pad,
      pad,
      std::max(1.0f, static_cast<float>(fb_w) - panel_w - 3.0f * pad),
      std::max(1.0f, static_cast<float>(fb_h) - 2.0f * pad),
  };
}

// ---------------------------------------------------------------------------
// STAGE 1: Stock Spinner (selfdrive/ui/qt/spinner.cc)
// ---------------------------------------------------------------------------

void StockUi::render_spinner(int fb_w, int fb_h, double time_sec) {
  last_fb_w_ = fb_w;
  last_fb_h_ = fb_h;
  last_time_sec_ = time_sec;

  const float s = static_cast<float>(fb_h) / kRefHeight;
  canvas_.begin(fb_w, fb_h);
  canvas_.fill_rect({0, 0, static_cast<float>(fb_w), static_cast<float>(fb_h)}, kColBlack);

  const float sp_sz = 360.0f * s;
  const UiRect sp_rect{
      fb_w * 0.5f - sp_sz * 0.5f,
      fb_h * 0.44f - sp_sz * 0.5f,
      sp_sz,
      sp_sz,
  };
  canvas_.draw_texture(tex_spinner_comma_, sp_rect, kColWhite, 0.0f);
  const float angle = static_cast<float>(std::fmod(time_sec, 1.0) * 2.0 * std::numbers::pi);
  canvas_.draw_texture(tex_spinner_track_, sp_rect, kColWhite, angle);

  const float bar_w = std::min(1000.0f * s, fb_w * 0.7f);
  const float bar_h = 20.0f * s;
  const UiRect bar_rect{fb_w * 0.5f - bar_w * 0.5f, fb_h * 0.74f, bar_w, bar_h};
  canvas_.fill_rounded_rect(bar_rect, bar_h * 0.5f, UiColor::hex(0x373737));
  canvas_.fill_rounded_rect({bar_rect.x, bar_rect.y, bar_w * boot_progress_, bar_h},
                            bar_h * 0.5f, kColWhite);

  canvas_.draw_text(FontStyle::InterRegular, 48.0f * s, fb_w * 0.5f, bar_rect.y + 62.0f * s,
                    boot_status_, kColWhite.with_alpha(0.85f), TextAlign::Center, true);
  canvas_.end();
}

// ---------------------------------------------------------------------------
// STAGE 2A: Stock Sidebar (selfdrive/ui/qt/sidebar.cc, exact 300px ref layout)
// ---------------------------------------------------------------------------

void StockUi::draw_sidebar(int fb_w, int fb_h, float s, const HudMetrics& hud,
                           const DeviceStateMsg& device_state,
                           const PandaStateMsg& panda_state, bool onroad) {
  (void)fb_w;
  (void)hud;
  const float sb_w = kSidebarWRef * s;
  canvas_.fill_rect({0, 0, sb_w, static_cast<float>(fb_h)}, kColSidebarBg);

  // Settings gear button (50, 35, 200, 117)
  canvas_.draw_texture(tex_btn_settings_, {50.0f * s, 35.0f * s, 200.0f * s, 117.0f * s}, kColWhite);

  // 5 signal dots (x=58, step=37, y=196, d=27)
  const UiColor dim_dot = UiColor::rgba8(0x54, 0x54, 0x54);
  for (int i = 0; i < 5; ++i) {
    const float cx = (58.0f + i * 37.0f + 13.5f) * s;
    const float cy = (196.0f + 13.5f) * s;
    canvas_.fill_circle(cx, cy, 13.5f * s, (i < 4) ? kColWhite : dim_dot);
  }
  canvas_.draw_text_in_rect(FontStyle::InterRegular, 35.0f * s,
                            {50.0f * s, 247.0f * s, 100.0f * s, 50.0f * s},
                            "Wi-Fi", kColWhite, TextAlign::Center);

  auto draw_metric = [&](float y_ref, const char* l1, const char* l2, UiColor accent) {
    const UiRect rect{30.0f * s, y_ref * s, 240.0f * s, 126.0f * s};
    canvas_.push_clip({rect.x + 4.0f * s, rect.y, 18.0f * s, rect.h});
    canvas_.fill_rounded_rect({rect.x + 4.0f * s, rect.y + 4.0f * s, 100.0f * s, 118.0f * s},
                              18.0f * s, accent);
    canvas_.pop_clip();
    canvas_.fill_rounded_rect(rect, 20.0f * s, {0, 0, 0, 0},
                              2.0f * s, UiColor::rgba8(0xFF, 0xFF, 0xFF, 0x55));
    const UiRect text_rect{rect.x + 22.0f * s, rect.y, rect.w - 22.0f * s, rect.h};
    std::string combined = std::string(l1) + "\n" + l2;
    canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 35.0f * s, text_rect, combined, kColWhite, TextAlign::Center);
  };

  // Exact stock Sidebar 3 metrics driven by live thermald DeviceStateMsg (selfdrive/ui/qt/sidebar.cc:93-108)
  const char* temp_txt = "HIGH";
  UiColor temp_col = kColDanger;
  if (device_state.thermal_status == ThermalStatus::Green) {
    temp_txt = "GOOD";
    temp_col = kColGood;
  } else if (device_state.thermal_status == ThermalStatus::Yellow) {
    temp_txt = "OK";
    temp_col = kColWarning;
  }
  draw_metric(338.0f, "TEMP", temp_txt, temp_col);
  if (!panda_state.connected || panda_state.panda_type == 0) {
    draw_metric(496.0f, "NO", "PANDA", kColDanger);
  } else if (panda_state.bootstub) {
    draw_metric(496.0f, "PANDA", "BOOTSTUB", kColWarning);
  } else {
    draw_metric(496.0f, "VEHICLE", "ONLINE", kColGood);
  }
  draw_metric(654.0f, "CONNECT", "OFFLINE", kColWarning);

  // Bottom button (60, 860, 180, 180)
  const UiRect home_btn{60.0f * s, 860.0f * s, 180.0f * s, 180.0f * s};
  canvas_.draw_texture(onroad ? tex_btn_flag_ : tex_btn_home_, home_btn, kColWhite);
}

// ---------------------------------------------------------------------------
// STAGE 2B: Stock OnroadWindow HUD (selfdrive/ui/qt/onroad.cc)
// ---------------------------------------------------------------------------

void StockUi::draw_lead_chevron(const UiRect& cam_rect, float s, float d_rel, float v_rel, const Vec2& pt) {
  const float speed_buff = 10.0f;
  const float lead_buff = 40.0f;
  float fill_alpha = 0.0f;
  if (d_rel < lead_buff) {
    fill_alpha = 1.0f - (d_rel / lead_buff);
    if (v_rel < 0.0f) {
      fill_alpha += (-1.0f * (v_rel / speed_buff));
    }
    fill_alpha = std::clamp(fill_alpha, 0.0f, 1.0f);
  }
  const float sz = std::clamp((25.0f * 30.0f) / (d_rel / 3.0f + 30.0f), 15.0f, 30.0f) * 2.35f * s;
  const float x = std::clamp(pt.x, cam_rect.x + sz, cam_rect.right() - sz);
  const float y = std::clamp(pt.y, cam_rect.y + sz, cam_rect.bottom() - sz);
  canvas_.fill_rounded_rect({x - sz * 0.9f, y - sz * 0.25f, sz * 1.8f, sz * 0.55f},
                            sz * 0.25f, UiColor::rgba8(218, 202, 37, 230));
  if (fill_alpha > 0.05f) {
    canvas_.fill_rounded_rect({x - sz * 0.72f, y - sz * 0.16f, sz * 1.44f, sz * 0.36f},
                              sz * 0.16f, kColDanger.with_alpha(fill_alpha));
  }
}

void StockUi::draw_onroad_hud(const UiRect& cam_rect, float s, double time_sec,
                              const ParsedDrivingOutput& model_out, const ScreenTransform& st,
                              const HudMetrics& hud, const LiveCalibrator::Snapshot& calib,
                              const ControlsStateMsg& controls, const RadarStateMsg& radar_state) {
  (void)model_out;
  // 1) Stock outer status border (UI_BORDER_SIZE = 30px)
  const UiColor border_col = controls.enabled ? kColEngaged
                                              : (settings_.openpilot_enabled ? kColDisengaged : kColBlack);
  const float b = kBorderRef * s;
  const float sb_x = sidebar_visible_ ? (kSidebarWRef * s) : 0.0f;
  canvas_.fill_rect({sb_x, 0, static_cast<float>(last_fb_w_) - sb_x, b}, border_col);
  canvas_.fill_rect({sb_x, static_cast<float>(last_fb_h_) - b, static_cast<float>(last_fb_w_) - sb_x, b}, border_col);
  canvas_.fill_rect({sb_x, b, b, static_cast<float>(last_fb_h_) - 2.0f * b}, border_col);
  canvas_.fill_rect({static_cast<float>(last_fb_w_) - b, b, b, static_cast<float>(last_fb_h_) - 2.0f * b}, border_col);

  // 2) Stock header gradient
  canvas_.fill_gradient_rounded_rect(
      {cam_rect.x, cam_rect.y, cam_rect.w, 420.0f * s}, 0.0f,
      UiColor{0, 0, 0, 0.45f}, UiColor{0, 0, 0, 0.0f}, false);

  // 3) Lead vehicle marker driven by radard RadarStateMsg::lead_one (exact stock onroad.cc)
  if (radar_state.lead_one.status && radar_state.lead_one.d_rel > 1.0 && radar_state.lead_one.d_rel < 100.0) {
    Vec2 lead_pt{};
    const float lead_x = static_cast<float>(radar_state.lead_one.d_rel + RadarD::kRadarToCamera);
    const float lead_y = static_cast<float>(-radar_state.lead_one.y_rel);
    if (calib_frame_to_screen(st, lead_x, lead_y, 1.22f, lead_pt)) {
      draw_lead_chevron(cam_rect, s, static_cast<float>(radar_state.lead_one.d_rel),
                        static_cast<float>(radar_state.lead_one.v_rel), lead_pt);
    }
  }

  // 4) Top-left MAX set-speed box
  const float box_w = (settings_.is_metric ? 200.0f : 172.0f) * s;
  const float box_h = 204.0f * s;
  const UiRect max_rect{cam_rect.x + 60.0f * s, cam_rect.y + 45.0f * s, box_w, box_h};
  canvas_.fill_rounded_rect(max_rect, 32.0f * s,
                            UiColor::rgba8(0, 0, 0, 166),
                            6.0f * s, UiColor::rgba8(255, 255, 255, 75));
  canvas_.draw_text(FontStyle::InterSemiBold, 40.0f * s,
                    max_rect.cx(), max_rect.y + 46.0f * s,
                    "MAX", UiColor::hex(0xA6A6A6), TextAlign::Center, true);
  canvas_.draw_text(FontStyle::InterBold, 90.0f * s,
                    max_rect.cx(), max_rect.y + 132.0f * s,
                    "\xe2\x80\x93", UiColor::hex(0x727272), TextAlign::Center, true);

  // 5) Top-center current speed readout (exact stock onroad.cc:299-300, 432-436: real v_ego only, 0 when no CAN)
  const float v_ego_ms = std::max(0.0f, static_cast<float>(calib.v_ego_ms));
  const float disp_speed = v_ego_ms * (settings_.is_metric ? 3.6f : 2.23694f);
  char spd_buf[16];
  std::snprintf(spd_buf, sizeof(spd_buf), "%d", static_cast<int>(std::nearbyint(disp_speed)));
  canvas_.draw_text(FontStyle::InterBold, 176.0f * s,
                    cam_rect.cx(), cam_rect.y + 140.0f * s,
                    spd_buf, kColWhite, TextAlign::Center, true);
  canvas_.draw_text(FontStyle::InterRegular, 66.0f * s,
                    cam_rect.cx(), cam_rect.y + 258.0f * s,
                    settings_.is_metric ? "km/h" : "mph",
                    kColWhite.with_alpha(200.0f / 255.0f), TextAlign::Center, true);

  // 6) Top-right Engage / Experimental Wheel button
  const float btn_sz = 192.0f * s;
  const float img_sz = 144.0f * s;
  const float margin = 30.0f * s;
  const float wheel_cx = cam_rect.right() - margin - btn_sz * 0.5f;
  const float wheel_cy = cam_rect.y + margin + btn_sz * 0.5f;
  canvas_.fill_circle(wheel_cx, wheel_cy, btn_sz * 0.5f,
                      settings_.experimental_mode ? kColExpB.with_alpha(0.75f) : UiColor::rgba8(0, 0, 0, 166));
  canvas_.draw_texture(tex_wheel_,
                       {wheel_cx - img_sz * 0.5f, wheel_cy - img_sz * 0.5f, img_sz, img_sz},
                       kColWhite.with_alpha(settings_.openpilot_enabled ? 1.0f : 0.6f));

  // Determine active stock OnroadAlerts strictly from controlsd ControlsStateMsg (or transient UI bookmark alert)
  const bool temp_alert = (time_sec < alert_until_sec_ && !alert_text1_.empty());
  const bool ctrl_alert = (!temp_alert && controls.valid && controls.alert_size != AlertSize::None && !controls.alert_text1.empty());
  const bool any_alert = temp_alert || ctrl_alert;

  // 7) Bottom-left Driver Monitoring face icon (driven by live dmonitoring state when available)
  if (!any_alert) {
    const float dm_cx = settings_.is_rhd ? (cam_rect.right() - margin - btn_sz * 0.5f)
                                         : (cam_rect.x + margin + btn_sz * 0.5f);
    const float dm_cy = cam_rect.bottom() - margin - btn_sz * 0.5f;
    const UiColor dm_bg = dmonitoring_active_ ? UiColor::rgba8(0, 140, 60, 140)
                                              : UiColor::rgba8(0, 0, 0, 70);
    canvas_.fill_circle(dm_cx, dm_cy, btn_sz * 0.5f, dm_bg);
    canvas_.draw_texture(tex_driver_face_,
                         {dm_cx - img_sz * 0.5f, dm_cy - img_sz * 0.5f, img_sz, img_sz},
                         kColWhite.with_alpha(dmonitoring_active_ ? 0.95f : 0.35f));
  }

  // 8) Exact stock OnroadAlerts driven by controlsd (selfdrive/ui/qt/onroad.cc:143-198)
  if (temp_alert) {
    const float ah = alert_text2_.empty() ? (271.0f * s) : (420.0f * s);
    const float am = 40.0f * s;
    const UiRect ar{cam_rect.x + am, cam_rect.bottom() - ah + am, cam_rect.w - 2.0f * am, ah - 2.0f * am};
    canvas_.fill_gradient_rounded_rect(ar, 30.0f * s, alert_color_, alert_color_.with_alpha(0.95f), false);
    if (alert_text2_.empty()) {
      canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 74.0f * s, ar, alert_text1_, kColWhite, TextAlign::Center);
    } else {
      canvas_.draw_text(FontStyle::InterBold, 88.0f * s, ar.cx(), ar.cy() - 50.0f * s,
                        alert_text1_, kColWhite, TextAlign::Center, true);
      canvas_.draw_text(FontStyle::InterRegular, 66.0f * s, ar.cx(), ar.cy() + 66.0f * s,
                        alert_text2_, kColWhite, TextAlign::Center, true);
    }
  } else if (ctrl_alert) {
    const float ah = (controls.alert_size == AlertSize::Small) ? (271.0f * s) : (420.0f * s);
    const float am = 40.0f * s;
    const UiRect ar{cam_rect.x + am, cam_rect.bottom() - ah + am, cam_rect.w - 2.0f * am, ah - 2.0f * am};
    UiColor base_col = UiColor::rgba8(0x15, 0x15, 0x15, 0xF1);
    UiColor bot_col  = UiColor::rgba8(0x0D, 0x0D, 0x0D, 0xF1);
    if (controls.alert_status == AlertStatus::Critical) {
      base_col = UiColor::rgba8(0xC9, 0x22, 0x31, 0xF1);
      bot_col  = UiColor::rgba8(0x96, 0x18, 0x24, 0xF1);
    } else if (controls.alert_status == AlertStatus::UserPrompt) {
      base_col = UiColor::rgba8(0xDA, 0x6F, 0x25, 0xF1);
      bot_col  = UiColor::rgba8(0xA4, 0x52, 0x1A, 0xF1);
    }
    canvas_.fill_gradient_rounded_rect(ar, 30.0f * s, base_col, bot_col, false);

    if (controls.alert_size == AlertSize::Small) {
      canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 74.0f * s, ar, controls.alert_text1, kColWhite, TextAlign::Center);
    } else {
      canvas_.draw_text(FontStyle::InterBold, 88.0f * s, ar.cx(), ar.cy() - 50.0f * s,
                        controls.alert_text1, kColWhite, TextAlign::Center, true);
      canvas_.draw_text(FontStyle::InterRegular, 66.0f * s, ar.cx(), ar.cy() + 66.0f * s,
                        controls.alert_text2, kColWhite, TextAlign::Center, true);
    }
  }

  // 9) Optional subtle bottom-right live 20 Hz telemetry pill (placed above alert or bottom-right)
  if (settings_.show_perf_badge) {
    char perf[160];
    std::snprintf(perf, sizeof(perf), "%.1f Hz | E2E %.1fms | INF %.1fms | %s",
                  hud.fps, hud.e2e_ms, hud.inference_ms, hud.zero_copy_mode);
    const float pw = canvas_.measure_text(FontStyle::Mono, 23.0f * s, perf) + 32.0f * s;
    const float ph = 46.0f * s;
    const float px = settings_.is_rhd ? (cam_rect.x + 28.0f * s) : (cam_rect.right() - 28.0f * s - pw);
    const float py = any_alert ? (cam_rect.bottom() - 420.0f * s - 16.0f * s)
                               : (cam_rect.bottom() - 28.0f * s - ph);
    const UiRect pr{px, py, pw, ph};
    canvas_.fill_rounded_rect(pr, 14.0f * s, UiColor::rgba8(12, 16, 22, 175),
                              1.5f * s, UiColor::rgba8(255, 255, 255, 55));
    canvas_.draw_text_in_rect(FontStyle::Mono, 23.0f * s, pr, perf,
                              UiColor::hex(0x80D8A6), TextAlign::Center);
  }
}

// ---------------------------------------------------------------------------
// STAGE 3: Stock OffroadHome (selfdrive/ui/qt/home.cc + drive_stats.cc)
// ---------------------------------------------------------------------------

void StockUi::draw_offroad_home(int fb_w, int fb_h, float s, const HudMetrics& hud,
                                const LiveCalibrator::Snapshot& calib) {
  const float sb_w = kSidebarWRef * s;
  canvas_.fill_rect({sb_w, 0, static_cast<float>(fb_w) - sb_w, static_cast<float>(fb_h)}, kColBlack);

  const float pad = 40.0f * s;
  const float content_x = sb_w + pad;
  const float content_w = static_cast<float>(fb_w) - sb_w - 2.0f * pad;

  canvas_.draw_text(FontStyle::InterRegular, 48.0f * s,
                    content_x + content_w - 42.0f * s, pad + 32.0f * s,
                    "openpilot 0.9.x native-android", kColWhite.with_alpha(0.85f),
                    TextAlign::Right, true);

  const float body_y = pad + 90.0f * s;
  const float body_h = static_cast<float>(fb_h) - body_y - pad;
  const float right_w = std::min(750.0f * s, content_w * 0.44f);
  const float gap = 30.0f * s;
  const float left_w = content_w - right_w - gap;

  const UiRect left_card{content_x, body_y, left_w, body_h};
  canvas_.fill_rounded_rect(left_card, 10.0f * s, UiColor::hex(0x333333));

  const float lx = left_card.x + 50.0f * s;
  const float col_w = (left_card.w - 100.0f * s) / 3.0f;

  canvas_.draw_text(FontStyle::InterMedium, 51.0f * s, lx, left_card.y + 82.0f * s,
                    "LIVE PIPELINE", kColWhite, TextAlign::Left, true);

  char num_fps[16], num_e2e[16], num_cal[16];
  std::snprintf(num_fps, sizeof(num_fps), "%.1f", hud.fps > 1.0 ? hud.fps : 20.0);
  std::snprintf(num_e2e, sizeof(num_e2e), "%.0f", hud.e2e_ms > 0.1 ? hud.e2e_ms : 26.0);
  std::snprintf(num_cal, sizeof(num_cal), "%d%%", calib.cal_perc);

  const float r1_num_y = left_card.y + 195.0f * s;
  const float r1_unit_y = left_card.y + 275.0f * s;
  canvas_.draw_text(FontStyle::InterMedium, 78.0f * s, lx + 0 * col_w, r1_num_y, num_fps, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterMedium, 78.0f * s, lx + 1 * col_w, r1_num_y, num_e2e, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterMedium, 78.0f * s, lx + 2 * col_w, r1_num_y, num_cal, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterLight, 46.0f * s, lx + 0 * col_w, r1_unit_y, "Hz", UiColor::hex(0xA0A0A0), TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterLight, 46.0f * s, lx + 1 * col_w, r1_unit_y, "E2E ms", UiColor::hex(0xA0A0A0), TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterLight, 46.0f * s, lx + 2 * col_w, r1_unit_y, "Calib", UiColor::hex(0xA0A0A0), TextAlign::Left, true);

  const float s2_y = left_card.y + left_card.h * 0.54f;
  canvas_.draw_text(FontStyle::InterMedium, 51.0f * s, lx, s2_y,
                    "NATIVE NDK ENGINE", kColWhite, TextAlign::Left, true);
  char cam_line[128], gpu_line[128];
  std::snprintf(gpu_line, sizeof(gpu_line), "%s  |  FP16 (%d kernels)", dev_info_.gpu_name.c_str(), dev_info_.kernel_count);
  std::snprintf(cam_line, sizeof(cam_line), "%s  %dx%d  |  %s",
                dev_info_.active_camera_label.c_str(), dev_info_.cam_w, dev_info_.cam_h,
                intrinsics_preset_name(settings_.intrinsics_preset));
  canvas_.draw_text(FontStyle::InterRegular, 36.0f * s, lx, s2_y + 88.0f * s, gpu_line, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterRegular, 32.0f * s, lx, s2_y + 150.0f * s, cam_line, UiColor::hex(0xA0A0A0), TextAlign::Left, true);

  // ExperimentalModeButton
  const UiRect exp_btn{content_x + left_w + gap, body_y, right_w, 125.0f * s};
  canvas_.fill_gradient_rounded_rect(
      exp_btn, 10.0f * s,
      settings_.experimental_mode ? kColExpA : kColChillA,
      settings_.experimental_mode ? kColExpB : kColChillB,
      true);
  canvas_.draw_text(FontStyle::Mono, 42.0f * s, exp_btn.x + 36.0f * s, exp_btn.cy(),
                    settings_.experimental_mode ? "EXPERIMENTAL MODE ON" : "CHILL MODE ON",
                    kColBlack, TextAlign::Left, true);

  // Ready to Drive / Offroad Alerts card (reads live ParamsStore Offroad_* alerts from thermald)
  const UiRect setup_card{exp_btn.x, exp_btn.bottom() + gap, right_w, body_h - exp_btn.h - gap};
  canvas_.fill_rounded_rect(setup_card, 10.0f * s, kColCardBg);
  std::string offroad_banner;
  if (!params_path_.empty()) {
    const size_t slash = params_path_.find_last_of('/');
    const std::string pdir = (slash != std::string::npos) ? (params_path_.substr(0, slash) + "/params") : "";
    if (!pdir.empty()) {
      ParamsStore ps_ro(pdir);
      if (auto v = ps_ro.get("Offroad_TemperatureTooHigh"); v && !v->empty()) {
        offroad_banner = "Offroad_TemperatureTooHigh: " + *v;
      } else if (auto v2 = ps_ro.get("Offroad_StorageMissing"); v2 && !v2->empty()) {
        offroad_banner = "Offroad_StorageMissing: " + *v2;
      }
    }
  }
  if (!offroad_banner.empty()) {
    const UiRect ab{setup_card.x + 32.0f * s, setup_card.y + 32.0f * s, setup_card.w - 64.0f * s, 96.0f * s};
    canvas_.fill_rounded_rect(ab, 14.0f * s, kColDanger);
    canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 30.0f * s, ab, offroad_banner, kColWhite, TextAlign::Center);
  } else {
    canvas_.draw_text(FontStyle::InterMedium, 54.0f * s, setup_card.x + 48.0f * s, setup_card.y + 84.0f * s,
                      "Ready to Drive", kColWhite, TextAlign::Left, true);
    canvas_.draw_text(FontStyle::InterRegular, 34.0f * s, setup_card.x + 48.0f * s, setup_card.y + 168.0f * s,
                      "Zero-copy GPU inference & lane lines", UiColor::hex(0xB8B8B8), TextAlign::Left, true);
    canvas_.draw_text(FontStyle::InterRegular, 34.0f * s, setup_card.x + 48.0f * s, setup_card.y + 216.0f * s,
                      "running natively in NDK C++23.", UiColor::hex(0xB8B8B8), TextAlign::Left, true);
  }

  const UiRect start_btn{setup_card.x + 48.0f * s, setup_card.bottom() - 150.0f * s,
                         setup_card.w - 96.0f * s, 105.0f * s};
  canvas_.fill_rounded_rect(start_btn, 10.0f * s, kColBluePrimary);
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 42.0f * s, start_btn,
                            "Camera Preview", kColWhite, TextAlign::Center);
}

// ---------------------------------------------------------------------------
// STAGE 4: Stock SettingsWindow (Device / Camera / Toggles / Software)
// ---------------------------------------------------------------------------

void StockUi::draw_toggle_row(const UiRect& row, float s, const UiTexture& icon,
                              const char* title, const char* subtitle, bool value) {
  const float ic_sz = 80.0f * s;
  canvas_.draw_texture(icon, {row.x, row.cy() - ic_sz * 0.5f, ic_sz, ic_sz}, kColWhite);

  const float tx = row.x + 112.0f * s;
  canvas_.draw_text(FontStyle::InterRegular, 50.0f * s, tx, row.y + row.h * 0.36f,
                    title, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterRegular, 31.0f * s, tx, row.y + row.h * 0.72f,
                    subtitle, UiColor::hex(0x9A9A9A), TextAlign::Left, true);

  const float tw = 150.0f * s;
  const float th = 66.0f * s;
  const UiRect t_rect{row.right() - tw - 10.0f * s, row.cy() - th * 0.5f, tw, th};
  canvas_.fill_rounded_rect(t_rect, th * 0.5f, value ? kColToggleOn : kColToggleOff);
  const float knob_r = 25.0f * s;
  const float knob_x = value ? (t_rect.right() - knob_r - 8.0f * s) : (t_rect.x + knob_r + 8.0f * s);
  canvas_.fill_circle(knob_x, t_rect.cy(), knob_r, kColWhite);

  canvas_.fill_rect({row.x, row.bottom() - 2.0f * s, row.w, 2.0f * s}, UiColor::rgba8(255, 255, 255, 35));
}

void StockUi::draw_camera_tab(const UiRect& panel, float s) {
  const float inner_x = panel.x + 50.0f * s;
  const float inner_w = panel.w - 100.0f * s;
  const float dd_w = std::min(760.0f * s, inner_w * 0.58f);
  const float dd_x = inner_x + inner_w - dd_w;
  const float dd_h = 84.0f * s;

  // Row 1: Internal Camera Selector (Dropdown)
  const float r1_y = panel.y + 52.0f * s;
  canvas_.draw_text(FontStyle::InterRegular, 46.0f * s, inner_x, r1_y + dd_h * 0.5f,
                    "Internal Camera", kColWhite, TextAlign::Left, true);
  const UiRect cam_box{dd_x, r1_y, dd_w, dd_h};
  canvas_.fill_rounded_rect(cam_box, 16.0f * s, UiColor::hex(0x1D1D1D),
                            2.5f * s, cam_dropdown_open_ ? kColBluePrimary : UiColor::rgba8(255, 255, 255, 70));
  canvas_.draw_text(FontStyle::InterRegular, 34.0f * s, cam_box.x + 28.0f * s, cam_box.cy(),
                    dev_info_.active_camera_label, kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterSemiBold, 32.0f * s, cam_box.right() - 34.0f * s, cam_box.cy(),
                    cam_dropdown_open_ ? "^" : "v", UiColor::hex(0xAAAAAA), TextAlign::Center, true);

  // Row 2: Camera Intrinsics Dropdown (Stock Presets + Auto + Custom Calibrated)
  const float r2_y = r1_y + 124.0f * s;
  canvas_.draw_text(FontStyle::InterRegular, 46.0f * s, inner_x, r2_y + dd_h * 0.5f,
                    "Camera Intrinsics", kColWhite, TextAlign::Left, true);
  const UiRect intr_box{dd_x, r2_y, dd_w, dd_h};
  canvas_.fill_rounded_rect(intr_box, 16.0f * s, UiColor::hex(0x1D1D1D),
                            2.5f * s, intr_dropdown_open_ ? kColBluePrimary : UiColor::rgba8(255, 255, 255, 70));
  canvas_.draw_text(FontStyle::InterRegular, 32.0f * s, intr_box.x + 28.0f * s, intr_box.cy(),
                    intrinsics_preset_name(settings_.intrinsics_preset), kColWhite, TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterSemiBold, 32.0f * s, intr_box.right() - 34.0f * s, intr_box.cy(),
                    intr_dropdown_open_ ? "^" : "v", UiColor::hex(0xAAAAAA), TextAlign::Center, true);

  // Active Intrinsic Matrix Readout Card
  const UiRect info_card{inner_x, r2_y + 124.0f * s, inner_w, 330.0f * s};
  canvas_.fill_rounded_rect(info_card, 20.0f * s, UiColor::hex(0x1E1E1E),
                            1.5f * s, UiColor::rgba8(255, 255, 255, 35));
  const float ix = info_card.x + 36.0f * s;
  canvas_.draw_text(FontStyle::InterMedium, 36.0f * s, ix, info_card.y + 48.0f * s,
                    "Active Camera Intrinsic Matrix (K)", kColWhite, TextAlign::Left, true);

  const Mat3& K = dev_info_.active_intrinsics;
  char k_row1[128], k_row2[128], k_row3[128];
  std::snprintf(k_row1, sizeof(k_row1), "fx = %.2f px    fy = %.2f px    (%dx%d)",
                K(0, 0), K(1, 1), dev_info_.cam_w, dev_info_.cam_h);
  std::snprintf(k_row2, sizeof(k_row2), "cx = %.2f px    cy = %.2f px", K(0, 2), K(1, 2));
  if (dev_info_.custom_intrinsics.valid) {
    std::snprintf(k_row3, sizeof(k_row3), "Custom Board Cal: k1=%.4f  k2=%.4f  RMSE=%.2f px (%d views)",
                  dev_info_.custom_intrinsics.k1, dev_info_.custom_intrinsics.k2,
                  dev_info_.custom_intrinsics.reproj_rmse_px, dev_info_.custom_intrinsics.num_views);
  } else {
    std::snprintf(k_row3, sizeof(k_row3), "Custom Board Cal: Not yet calibrated (tap button below)");
  }
  canvas_.draw_text(FontStyle::Mono, 30.0f * s, ix, info_card.y + 122.0f * s, k_row1, UiColor::hex(0x80D8A6), TextAlign::Left, true);
  canvas_.draw_text(FontStyle::Mono, 30.0f * s, ix, info_card.y + 178.0f * s, k_row2, UiColor::hex(0x80D8A6), TextAlign::Left, true);
  canvas_.draw_text(FontStyle::InterRegular, 28.0f * s, ix, info_card.y + 252.0f * s, k_row3, UiColor::hex(0xB8B8B8), TextAlign::Left, true);

  // Primary action button: Open Interactive Checkerboard Intrinsics Calibration Page
  const UiRect btn_cal{inner_x, panel.bottom() - 150.0f * s, inner_w, 102.0f * s};
  canvas_.fill_rounded_rect(btn_cal, 20.0f * s, kColBluePrimary);
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 38.0f * s, btn_cal,
                            "Calibrate Internal Camera Intrinsics (9x6 Board)", kColWhite, TextAlign::Center);

  // Floating Dropdown Overlays (drawn LAST so they render cleanly above info_card!)
  if (cam_dropdown_open_ && !dev_info_.cameras.empty()) {
    const float item_h = 74.0f * s;
    const size_t n = std::min<size_t>(dev_info_.cameras.size(), 7);
    const UiRect menu{dd_x, cam_box.bottom() + 8.0f * s, dd_w, item_h * static_cast<float>(n) + 12.0f * s};
    canvas_.fill_rounded_rect(menu, 16.0f * s, UiColor::hex(0x181818), 2.0f * s, kColBluePrimary);
    for (size_t i = 0; i < n; ++i) {
      const auto& ci = dev_info_.cameras[i];
      const bool sel = (ci.id == dev_info_.active_camera_id);
      const UiRect ir{menu.x + 8.0f * s, menu.y + 6.0f * s + static_cast<float>(i) * item_h,
                      menu.w - 16.0f * s, item_h - 4.0f * s};
      if (sel) canvas_.fill_rounded_rect(ir, 10.0f * s, kColBluePrimary.with_alpha(0.35f));
      canvas_.draw_text(FontStyle::InterRegular, 32.0f * s, ir.x + 22.0f * s, ir.cy(),
                        ci.label, sel ? kColWhite : UiColor::hex(0xCCCCCC), TextAlign::Left, true);
    }
  } else if (intr_dropdown_open_) {
    const float item_h = 74.0f * s;
    const int n = static_cast<int>(IntrinsicsPreset::Count);
    const UiRect menu{dd_x, intr_box.bottom() + 8.0f * s, dd_w, item_h * static_cast<float>(n) + 12.0f * s};
    canvas_.fill_rounded_rect(menu, 16.0f * s, UiColor::hex(0x181818), 2.0f * s, kColBluePrimary);
    for (int i = 0; i < n; ++i) {
      const auto p = static_cast<IntrinsicsPreset>(i);
      const bool sel = (p == settings_.intrinsics_preset);
      const UiRect ir{menu.x + 8.0f * s, menu.y + 6.0f * s + static_cast<float>(i) * item_h,
                      menu.w - 16.0f * s, item_h - 4.0f * s};
      if (sel) canvas_.fill_rounded_rect(ir, 10.0f * s, kColBluePrimary.with_alpha(0.35f));
      std::string label = intrinsics_preset_name(p);
      if (p == IntrinsicsPreset::CustomCalibrated && dev_info_.custom_intrinsics.valid) {
        char rb[32];
        std::snprintf(rb, sizeof(rb), " (%.2fpx)", dev_info_.custom_intrinsics.reproj_rmse_px);
        label += rb;
      }
      canvas_.draw_text(FontStyle::InterRegular, 30.0f * s, ir.x + 22.0f * s, ir.cy(),
                        label, sel ? kColWhite : UiColor::hex(0xCCCCCC), TextAlign::Left, true);
    }
  }
}

void StockUi::draw_settings(int fb_w, int fb_h, float s, const HudMetrics& hud,
                            const LiveCalibrator::Snapshot& calib,
                            const ControlsStateMsg& controls,
                            const DeviceStateMsg& device_state,
                            const ManagerStateMsg& manager_state,
                            const PandaStateMsg& panda_state) {
  canvas_.fill_rect({0, 0, static_cast<float>(fb_w), static_cast<float>(fb_h)}, kColBlack);

  // Stock settings.cc: 500px left sidebar rail, circular '×' close button
  const float rail_w = 500.0f * s;
  const float close_cx = 225.0f * s;
  const float close_cy = 130.0f * s;
  canvas_.fill_circle(close_cx, close_cy, 92.0f * s, UiColor::hex(0x292929));
  canvas_.draw_text(FontStyle::InterRegular, 130.0f * s, close_cx, close_cy - 6.0f * s,
                    "\xc3\x97", kColWhite, TextAlign::Center, true);

  // 4 Navigation tabs: Device, Camera, Toggles, Software (stock 62px InterMedium)
  const char* tabs[4] = {"Device", "Camera", "Toggles", "Software"};
  for (int i = 0; i < 4; ++i) {
    const bool active = (static_cast<int>(settings_tab_) == i);
    const UiRect tr{50.0f * s, (290.0f + i * 130.0f) * s, rail_w - 150.0f * s, 100.0f * s};
    canvas_.draw_text_in_rect(FontStyle::InterMedium, 62.0f * s, tr, tabs[i],
                              active ? kColWhite : UiColor::hex(0x808080), TextAlign::Right);
  }

  const float pad = 40.0f * s;
  const UiRect panel{rail_w, pad, static_cast<float>(fb_w) - rail_w - pad,
                     static_cast<float>(fb_h) - 2.0f * pad};
  canvas_.fill_rounded_rect(panel, 30.0f * s, kColSettingsBg);

  const float inner_x = panel.x + 50.0f * s;
  const float inner_w = panel.w - 100.0f * s;

  auto draw_label_row = [&](float y_pos, float h_row, const char* key, const char* val) {
    const UiRect r{inner_x, y_pos, inner_w, h_row};
    canvas_.draw_text_in_rect(FontStyle::InterRegular, 42.0f * s, r, key, kColWhite, TextAlign::Left);
    canvas_.draw_text_in_rect(FontStyle::InterRegular, 36.0f * s, r, val, UiColor::hex(0xAAAAAA), TextAlign::Right);
    canvas_.fill_rect({r.x, r.bottom(), r.w, 2.0f * s}, UiColor::rgba8(255, 255, 255, 30));
  };

  if (settings_tab_ == SettingsTab::Camera) {
    draw_camera_tab(panel, s);
  } else if (settings_tab_ == SettingsTab::Toggles) {
    const float row_h = 166.0f * s;
    const float start_y = panel.y + 35.0f * s;
    draw_toggle_row({inner_x, start_y + 0 * row_h, inner_w, row_h}, s, tex_icon_openpilot_,
                    "Enable openpilot", "Use openpilot vision driving model & HUD", settings_.openpilot_enabled);
    draw_toggle_row({inner_x, start_y + 1 * row_h, inner_w, row_h}, s, tex_icon_metric_,
                    "Use Metric System", "Display speed in km/h instead of mph", settings_.is_metric);
    draw_toggle_row({inner_x, start_y + 2 * row_h, inner_w, row_h}, s, tex_icon_rhd_,
                    "Enable Right-Hand Drive", "Use left-hand traffic convention for supercombo", settings_.is_rhd);
    draw_toggle_row({inner_x, start_y + 3 * row_h, inner_w, row_h}, s, tex_icon_ai_,
                    "Experimental Mode", "Use experimental path styling and banner", settings_.experimental_mode);
    draw_toggle_row({inner_x, start_y + 4 * row_h, inner_w, row_h}, s, tex_icon_road_,
                    "Show Live 20 Hz Telemetry", "Display compact FPS and latency badge onroad", settings_.show_perf_badge);
  } else if (settings_tab_ == SettingsTab::Device) {
    // Exact stock DevicePanel (selfdrive/ui/qt/offroad/settings.cc:229-346)
    char perf_v[128], cam_v[96];
    std::snprintf(cam_v, sizeof(cam_v), "%s  %dx%d (%s)",
                  dev_info_.active_camera_label.c_str(), dev_info_.cam_w, dev_info_.cam_h,
                  dev_info_.zero_copy_mode.c_str());
    std::snprintf(perf_v, sizeof(perf_v), "%.1f Hz | INF %.1fms | Temp %.1fC | Bat %d%%",
                  hud.fps, hud.inference_ms, device_state.max_temp_c, device_state.battery_percent);

    float y = panel.y + 42.0f * s;
    draw_label_row(y, 112.0f * s, "Dongle ID", "native-android");
    y += 118.0f * s;
    draw_label_row(y, 112.0f * s, "GPU / Camera", cam_v);
    y += 118.0f * s;

    // Exact stock ButtonControl: "Reset Calibration" + "RESET" pill (250x100, radius=50, #393939)
    const UiRect row_cal{inner_x, y, inner_w, 120.0f * s};
    canvas_.draw_text_in_rect(FontStyle::InterRegular, 50.0f * s, row_cal, "Reset Calibration", kColWhite, TextAlign::Left);
    const UiRect btn_reset{row_cal.right() - 250.0f * s, row_cal.cy() - 50.0f * s, 250.0f * s, 100.0f * s};
    canvas_.fill_rounded_rect(btn_reset, 50.0f * s, UiColor::hex(0x393939));
    canvas_.draw_text_in_rect(FontStyle::InterMedium, 35.0f * s, btn_reset,
                              "RESET", UiColor::hex(0xE4E4E4), TextAlign::Center);
    y += 126.0f * s;

    // Exact stock DevicePanel::updateCalibDescription() text + live captured calibrationd data
    if (show_calib_desc_) {
      const float dx = inner_x + 36.0f * s;
      canvas_.draw_text(FontStyle::InterRegular, 31.0f * s, dx, y + 20.0f * s,
                        "openpilot requires the device to be mounted within 4 deg left or right and within",
                        UiColor::hex(0x9A9A9A), TextAlign::Left, true);
      canvas_.draw_text(FontStyle::InterRegular, 31.0f * s, dx, y + 62.0f * s,
                        "5 deg up or 8 deg down. openpilot is continuously calibrating, resetting is rarely required.",
                        UiColor::hex(0x9A9A9A), TextAlign::Left, true);

      const double pitch_deg = calib.smooth_rpy[1] * kRadToDeg;
      const double yaw_deg = calib.smooth_rpy[2] * kRadToDeg;
      char dline1[160], dline2[160];
      if (calib.status != LiveCalibrator::Status::Uncalibrated) {
        std::snprintf(dline1, sizeof(dline1),
                      "Your device is pointed %.1f deg %s and %.1f deg %s.  (%s %d%%, blocks %d/5)",
                      std::abs(pitch_deg), pitch_deg > 0 ? "down" : "up",
                      std::abs(yaw_deg), yaw_deg > 0 ? "left" : "right",
                      LiveCalibrator::status_name(calib.status), calib.cal_perc, calib.valid_blocks);
      } else {
        std::snprintf(dline1, sizeof(dline1),
                      "Status: %s (%d%%)  |  Blocks: %d/5 (sample %d/100)  |  v_ego: %.1f m/s (%s)",
                      LiveCalibrator::status_name(calib.status), calib.cal_perc,
                      calib.valid_blocks, calib.block_sample_idx, calib.v_ego_ms, calib.reject_reason);
      }
      std::snprintf(dline2, sizeof(dline2),
                    "Captured pose: v=(%.2f, %.2f, %.2f) m/s  rotZ=%.2f deg/s  std=%.2f deg  h=%.2fm",
                    calib.last_trans[0], calib.last_trans[1], calib.last_trans[2],
                    calib.last_rot[2] * kRadToDeg, calib.last_vel_angle_std * kRadToDeg, calib.height);
      canvas_.draw_text(FontStyle::InterRegular, 30.0f * s, dx, y + 114.0f * s, dline1, UiColor::hex(0xD0D0D0), TextAlign::Left, true);
      canvas_.draw_text(FontStyle::Mono, 24.0f * s, dx, y + 158.0f * s, dline2, UiColor::hex(0x80D8A6), TextAlign::Left, true);
      y += 196.0f * s;
    }
    canvas_.fill_rect({inner_x, y, inner_w, 2.0f * s}, UiColor::rgba8(255, 255, 255, 30));
    y += 14.0f * s;

    draw_label_row(y, 112.0f * s, "Live Performance", perf_v);
    y += 124.0f * s;

    // Stock ButtonControl: Offroad Home
    const UiRect row_off{inner_x, y, inner_w, 118.0f * s};
    canvas_.draw_text_in_rect(FontStyle::InterRegular, 50.0f * s, row_off, "Offroad Home", kColWhite, TextAlign::Left);
    const UiRect btn_offroad{row_off.right() - 250.0f * s, row_off.cy() - 50.0f * s, 250.0f * s, 100.0f * s};
    canvas_.fill_rounded_rect(btn_offroad, 50.0f * s, kColBluePrimary);
    canvas_.draw_text_in_rect(FontStyle::InterMedium, 35.0f * s, btn_offroad, "OPEN", kColWhite, TextAlign::Center);
  } else {
    // Software tab + live Panda, Safety Model & Managed Threads (managerd) status table
    char safety_v[128];
    std::snprintf(safety_v, sizeof(safety_v), "%s | %s | Health: %s",
                  controls.safety_mode_name.c_str(),
                  controls_state_name(controls.state),
                  controls.core_services_healthy ? "OK" : controls.fault_summary.c_str());
    char panda_v[192];
    if (panda_state.connected) {
      std::snprintf(panda_v, sizeof(panda_v), "%s | %.2fV | SAF:%u | IGN:%s | RX:%.0f/s (%llu)",
                    panda_state.panda_type_str.c_str(),
                    static_cast<double>(panda_state.voltage_mv) / 1000.0,
                    static_cast<unsigned>(panda_state.safety_model),
                    (panda_state.ignition_line || panda_state.ignition_can) ? "ON" : "OFF",
                    panda_state.rx_fps,
                    static_cast<unsigned long long>(panda_state.total_rx_frames));
    } else {
      std::snprintf(panda_v, sizeof(panda_v), "Not Connected (Plug comma Panda USB)");
    }
    const std::pair<const char*, const char*> rows[3] = {
        {"Branch", "native-android (NDK C++23, Zero Python)"},
        {"Panda", panda_v},
        {"Safety Model", safety_v},
    };
    float y = panel.y + 28.0f * s;
    for (int i = 0; i < 3; ++i) {
      draw_label_row(y, 82.0f * s, rows[i].first, rows[i].second);
      y += 86.0f * s;
    }

    // Live service status from managerState.
    const UiRect pcard{inner_x, y + 14.0f * s, inner_w, panel.bottom() - (y + 36.0f * s)};
    canvas_.fill_rounded_rect(pcard, 20.0f * s, UiColor::hex(0x1E1E1E),
                              1.5f * s, UiColor::rgba8(255, 255, 255, 35));
    canvas_.draw_text(FontStyle::InterMedium, 30.0f * s, pcard.x + 30.0f * s, pcard.y + 32.0f * s,
                      "Managed Driving Service Threads (managerd)", kColWhite, TextAlign::Left, true);

    const size_t n_procs = manager_state.processes.size();
    const size_t rows_per_col = std::max<size_t>(1, (n_procs + 1) / 2);
    const float col_w = (pcard.w - 60.0f * s) * 0.5f;
    const float avail_h = std::max(120.0f * s, pcard.h - 76.0f * s);
    const float row_step = std::min(56.0f * s, avail_h / static_cast<float>(rows_per_col));
    for (size_t i = 0; i < n_procs; ++i) {
      const auto& p = manager_state.processes[i];
      const int col = static_cast<int>(i / rows_per_col);
      const int row = static_cast<int>(i % rows_per_col);
      const float rx = pcard.x + 30.0f * s + col * col_w;
      const float ry = pcard.y + 74.0f * s + row * row_step;

      const bool healthy = p.running && p.watchdog_ok;
      const bool failed = !p.starting && (p.running || p.should_be_running) && !healthy;
      const UiColor dot_col = healthy ? kColToggleOn : (failed ? kColDanger : UiColor::hex(0x666666));
      canvas_.fill_circle(rx + 10.0f * s, ry, 8.0f * s, dot_col);
      canvas_.draw_text(FontStyle::InterMedium, 25.0f * s, rx + 30.0f * s, ry,
                        p.name, kColWhite, TextAlign::Left, true);

      char stat[64];
      if (p.starting) {
        std::snprintf(stat, sizeof(stat), "STARTING");
      } else if (failed) {
        std::snprintf(stat, sizeof(stat), "UNHEALTHY (rst:%u)", p.restarts);
      } else if (healthy) {
        std::snprintf(stat, sizeof(stat), "%.1f Hz (rst:%u)", p.hz, p.restarts);
      } else {
        std::snprintf(stat, sizeof(stat), "STOPPED (rst:%u)", p.restarts);
      }
      canvas_.draw_text(FontStyle::Mono, 20.0f * s, rx + col_w - 24.0f * s, ry,
                        stat, healthy ? UiColor::hex(0x80D8A6) : (failed ? kColDanger : UiColor::hex(0x999999)),
                        TextAlign::Right, true);
    }
  }
}

// ---------------------------------------------------------------------------
// STAGE 5: Checkerboard Camera Intrinsics Calibration Page + Board Guide
// ---------------------------------------------------------------------------

void StockUi::draw_checkerboard_diagram(const UiRect& r, int inner_cols, int inner_rows, bool highlight_corners) {
  const int sq_c = inner_cols + 1;
  const int sq_r = inner_rows + 1;
  // Crisp white border margin around board
  canvas_.fill_rounded_rect(r, 10.0f, kColWhite);
  const float m = std::min(r.w, r.h) * 0.08f;
  const float cell = std::min((r.w - 2.0f * m) / sq_c, (r.h - 2.0f * m) / sq_r);
  const float ox = r.cx() - (cell * sq_c) * 0.5f;
  const float oy = r.cy() - (cell * sq_r) * 0.5f;

  for (int rr = 0; rr < sq_r; ++rr) {
    for (int cc = 0; cc < sq_c; ++cc) {
      if (((rr + cc) & 1) == 0) {
        canvas_.fill_rect({ox + cc * cell, oy + rr * cell, cell, cell}, UiColor::hex(0x141414));
      }
    }
  }
  if (highlight_corners) {
    const float dot_r = std::max(3.5f, cell * 0.14f);
    for (int rr = 1; rr < sq_r; ++rr) {
      for (int cc = 1; cc < sq_c; ++cc) {
        canvas_.fill_circle(ox + cc * cell, oy + rr * cell, dot_r, kColDanger);
      }
    }
  }
}

void StockUi::draw_intrinsic_calib_page(int fb_w, int fb_h, float s,
                                        const ScreenTransform& st,
                                        const IntrinsicCalibUiState& intr_state) {
  const UiRect cam_r = get_intrinsic_camera_rect(fb_w, fb_h);
  const float pad = 24.0f * s;
  const UiRect panel{cam_r.right() + pad, pad,
                     static_cast<float>(fb_w) - cam_r.right() - 2.0f * pad,
                     static_cast<float>(fb_h) - 2.0f * pad};

  // Frame border around live camera viewport
  canvas_.fill_rounded_rect(cam_r, 16.0f * s, {0, 0, 0, 0},
                            3.0f * s, intr_state.board_detected ? kColToggleOn : UiColor::rgba8(255, 255, 255, 60));

  // Map camera pixel (u, v) -> screen pixel inside cam_r
  auto cam_to_scr = [&](const Vec2& p) -> Vec2 {
    return {cam_r.x + st.sx_scale * p.x + st.sx_bias,
            cam_r.y + st.sy_scale * p.y + st.sy_bias};
  };

  // Draw previously captured view coverage centroids (green translucent dots)
  for (const auto& c : intr_state.captured_centers) {
    const Vec2 sp = cam_to_scr(c);
    if (cam_r.contains(sp.x, sp.y)) {
      canvas_.fill_circle(sp.x, sp.y, 14.0f * s, kColToggleOn.with_alpha(0.55f),
                          2.0f * s, kColWhite.with_alpha(0.8f));
    }
  }

  // Draw real-time detected 9x6 checkerboard corners & rainbow row lines (OpenCV style!)
  static constexpr UiColor kRowCols[6] = {
      UiColor::hex(0xFF3B30), UiColor::hex(0xFF9500), UiColor::hex(0xFFCC00),
      UiColor::hex(0x34C759), UiColor::hex(0x00C7BE), UiColor::hex(0x0A84FF),
  };
  const int cols = intr_state.board_cols;
  const int rows = intr_state.board_rows;
  if (intr_state.board_detected && static_cast<int>(intr_state.live_corners.size()) == cols * rows) {
    for (int r = 0; r < rows; ++r) {
      const UiColor rc = kRowCols[r % 6];
      for (int c = 0; c < cols; ++c) {
        const Vec2 p0 = cam_to_scr(intr_state.live_corners[r * cols + c]);
        if (c + 1 < cols) {
          const Vec2 p1 = cam_to_scr(intr_state.live_corners[r * cols + c + 1]);
          canvas_.draw_line(p0.x, p0.y, p1.x, p1.y, 3.5f * s, rc);
        } else if (r + 1 < rows) {
          const Vec2 p1 = cam_to_scr(intr_state.live_corners[(r + 1) * cols]);
          canvas_.draw_line(p0.x, p0.y, p1.x, p1.y, 2.5f * s, rc.with_alpha(0.65f));
        }
        canvas_.fill_circle(p0.x, p0.y, 7.0f * s, rc, 1.5f * s, kColWhite);
      }
    }
  }

  // Live detection badge top-left of camera viewport
  const char* badge_txt = intr_state.board_detected
                              ? "9x6 CHECKERBOARD LOCKED"
                              : "POINT AT 9x6 CHECKERBOARD (10x7 SQUARES)";
  const float bw = canvas_.measure_text(FontStyle::InterSemiBold, 28.0f * s, badge_txt) + 44.0f * s;
  const UiRect br{cam_r.x + 22.0f * s, cam_r.y + 22.0f * s, bw, 54.0f * s};
  canvas_.fill_rounded_rect(br, 14.0f * s,
                            intr_state.board_detected ? kColToggleOn.with_alpha(0.90f)
                                                      : UiColor::rgba8(16, 18, 24, 210));
  canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 28.0f * s, br, badge_txt, kColWhite, TextAlign::Center);

  // Right Control & User Guide Panel
  canvas_.fill_rounded_rect(panel, 26.0f * s, UiColor::hex(0x1E1E1E));
  const float px = panel.x + 30.0f * s;
  const float pw = panel.w - 60.0f * s;

  // Header + Close '×' button
  canvas_.draw_text(FontStyle::InterMedium, 40.0f * s, px, panel.y + 52.0f * s,
                    "Camera Intrinsics", kColWhite, TextAlign::Left, true);
  const float x_cx = panel.right() - 52.0f * s;
  const float x_cy = panel.y + 52.0f * s;
  canvas_.fill_circle(x_cx, x_cy, 38.0f * s, UiColor::hex(0x333333));
  canvas_.draw_text(FontStyle::InterRegular, 56.0f * s, x_cx, x_cy - 3.0f * s,
                    "\xc3\x97", kColWhite, TextAlign::Center, true);

  // Active camera subtitle
  canvas_.draw_text(FontStyle::InterRegular, 26.0f * s, px, panel.y + 98.0f * s,
                    dev_info_.active_camera_label, UiColor::hex(0x9A9A9A), TextAlign::Left, true);

  // Visual 9x6 Checkerboard Reference Diagram
  const UiRect diag_r{px, panel.y + 128.0f * s, pw, 220.0f * s};
  draw_checkerboard_diagram(diag_r, cols, rows, true);
  canvas_.draw_text(FontStyle::InterRegular, 24.0f * s, diag_r.cx(), diag_r.bottom() + 24.0f * s,
                    "Target: 9x6 inner corners (10x7 squares)", UiColor::hex(0xBDBDBD), TextAlign::Center, true);

  // Views progress + Auto-capture toggle
  const float prog_y = diag_r.bottom() + 62.0f * s;
  char vbuf[64];
  std::snprintf(vbuf, sizeof(vbuf), "Captured Views: %d / %d",
                intr_state.captured_views, intr_state.recommended_views);
  canvas_.draw_text(FontStyle::InterSemiBold, 30.0f * s, px, prog_y + 20.0f * s,
                    vbuf, kColWhite, TextAlign::Left, true);

  const UiRect auto_pill{panel.right() - 185.0f * s, prog_y - 2.0f * s, 155.0f * s, 46.0f * s};
  canvas_.fill_rounded_rect(auto_pill, 23.0f * s,
                            settings_.intrinsic_auto_capture ? kColToggleOn : UiColor::hex(0x393939));
  canvas_.draw_text_in_rect(FontStyle::InterSemiBold, 24.0f * s, auto_pill,
                            settings_.intrinsic_auto_capture ? "AUTO ON" : "AUTO OFF",
                            kColWhite, TextAlign::Center);

  const UiRect vtrack{px, prog_y + 56.0f * s, pw, 16.0f * s};
  canvas_.fill_rounded_rect(vtrack, 8.0f * s, UiColor::hex(0x383838));
  const float vfrac = std::clamp(
      static_cast<float>(intr_state.captured_views) / static_cast<float>(intr_state.recommended_views),
      0.0f, 1.0f);
  if (vfrac > 0.005f) {
    canvas_.fill_rounded_rect({vtrack.x, vtrack.y, pw * vfrac, 16.0f * s}, 8.0f * s, kColToggleOn);
  }

  // Status / Solved Result Box
  const UiRect res_box{px, vtrack.bottom() + 22.0f * s, pw, 180.0f * s};
  canvas_.fill_rounded_rect(res_box, 14.0f * s, UiColor::hex(0x141414));
  canvas_.draw_text(FontStyle::InterRegular, 25.0f * s, res_box.x + 18.0f * s, res_box.y + 34.0f * s,
                    intr_state.status_msg, intr_state.last_solve_ok ? kColToggleOn : UiColor::hex(0xD0D0D0),
                    TextAlign::Left, true);

  const auto& sr = intr_state.solved.valid ? intr_state.solved : dev_info_.custom_intrinsics;
  if (sr.valid) {
    char m1[96], m2[96], m3[96];
    std::snprintf(m1, sizeof(m1), "fx=%.1f  fy=%.1f", sr.fx, sr.fy);
    std::snprintf(m2, sizeof(m2), "cx=%.1f  cy=%.1f", sr.cx, sr.cy);
    std::snprintf(m3, sizeof(m3), "k1=%.4f k2=%.4f RMSE=%.2fpx", sr.k1, sr.k2, sr.reproj_rmse_px);
    canvas_.draw_text(FontStyle::Mono, 24.0f * s, res_box.x + 18.0f * s, res_box.y + 82.0f * s, m1, UiColor::hex(0x80D8A6), TextAlign::Left, true);
    canvas_.draw_text(FontStyle::Mono, 24.0f * s, res_box.x + 18.0f * s, res_box.y + 116.0f * s, m2, UiColor::hex(0x80D8A6), TextAlign::Left, true);
    canvas_.draw_text(FontStyle::Mono, 22.0f * s, res_box.x + 18.0f * s, res_box.y + 150.0f * s, m3, UiColor::hex(0xAAAAAA), TextAlign::Left, true);
  } else {
    canvas_.draw_text(FontStyle::InterRegular, 24.0f * s, res_box.x + 18.0f * s, res_box.y + 92.0f * s,
                      "Move board to corners, center & tilt.", UiColor::hex(0x909090), TextAlign::Left, true);
    canvas_.draw_text(FontStyle::InterRegular, 24.0f * s, res_box.x + 18.0f * s, res_box.y + 132.0f * s,
                      "Need >= 6 views (12 recommended).", UiColor::hex(0x909090), TextAlign::Left, true);
  }

  // Action Buttons at bottom of right panel
  const float btn_h = 78.0f * s;
  const float gap = 14.0f * s;
  const float b3_y = panel.bottom() - 28.0f * s - btn_h;
  const float b2_y = b3_y - gap - btn_h;
  const float b1_y = b2_y - gap - btn_h;

  // Row 1: Capture View
  const UiRect btn_cap{px, b1_y, pw, btn_h};
  canvas_.fill_rounded_rect(btn_cap, 16.0f * s, intr_state.board_detected ? kColToggleOn : UiColor::hex(0x363636));
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 32.0f * s, btn_cap,
                            "Capture View", intr_state.board_detected ? kColWhite : UiColor::hex(0x888888),
                            TextAlign::Center);

  // Row 2: Solve & Apply Intrinsics
  const bool can_solve = (intr_state.captured_views >= IntrinsicCalibrator::kMinViews);
  const UiRect btn_solve{px, b2_y, pw, btn_h};
  canvas_.fill_rounded_rect(btn_solve, 16.0f * s, can_solve ? kColBluePrimary : UiColor::hex(0x363636));
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 32.0f * s, btn_solve,
                            "Solve & Apply", can_solve ? kColWhite : UiColor::hex(0x888888),
                            TextAlign::Center);

  // Row 3: Clear & Board Guide
  const float hw = (pw - gap) * 0.5f;
  const UiRect btn_clr{px, b3_y, hw, btn_h};
  const UiRect btn_guide{px + hw + gap, b3_y, hw, btn_h};
  canvas_.fill_rounded_rect(btn_clr, 16.0f * s, UiColor::hex(0x393939));
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 30.0f * s, btn_clr, "Clear", kColWhite, TextAlign::Center);
  canvas_.fill_rounded_rect(btn_guide, 16.0f * s, UiColor::hex(0x393939));
  canvas_.draw_text_in_rect(FontStyle::InterMedium, 30.0f * s, btn_guide, "Board Guide", kColWhite, TextAlign::Center);

  // Full-Screen Calibration Board User Guide Modal
  if (show_board_guide_) {
    canvas_.fill_rect({0, 0, static_cast<float>(fb_w), static_cast<float>(fb_h)}, UiColor::rgba8(0, 0, 0, 215));
    const float mw = std::min(1900.0f * s, fb_w * 0.88f);
    const float mh = std::min(920.0f * s, fb_h * 0.88f);
    const UiRect modal{(fb_w - mw) * 0.5f, (fb_h - mh) * 0.5f, mw, mh};
    canvas_.fill_rounded_rect(modal, 28.0f * s, UiColor::hex(0x222222), 2.0f * s, UiColor::rgba8(255, 255, 255, 50));

    canvas_.draw_text(FontStyle::InterMedium, 48.0f * s, modal.x + 54.0f * s, modal.y + 66.0f * s,
                      "Calibration Board Guide (9x6 Inner Corners)", kColWhite, TextAlign::Left, true);

    // Large reference checkerboard on left side of modal
    const UiRect big_board{modal.x + 54.0f * s, modal.y + 130.0f * s, modal.w * 0.44f, modal.h - 290.0f * s};
    draw_checkerboard_diagram(big_board, cols, rows, true);
    canvas_.draw_text(FontStyle::InterRegular, 26.0f * s, big_board.cx(), big_board.bottom() + 30.0f * s,
                      "10x7 squares = 9x6 red inner corners (54 pts)", UiColor::hex(0xCCCCCC), TextAlign::Center, true);

    // Step-by-step instructions on right side of modal
    const float tx = big_board.right() + 54.0f * s;
    const char* steps[6] = {
        "1. Display or print a flat 9x6 inner-corner checkerboard",
        "   (10x7 alternating squares, e.g. calib.io / OpenCV 9x6).",
        "2. Keep the board flat with even lighting, filling 30-60%.",
        "3. Cover center, all 4 frame corners, and 30 deg tilts.",
        "4. Auto-Capture grabs diverse views (or tap Capture View).",
        "5. After 6-12 views, tap Solve & Apply to save K & k1/k2.",
    };
    for (int i = 0; i < 6; ++i) {
      canvas_.draw_text(FontStyle::InterRegular, 30.0f * s, tx, modal.y + (165.0f + i * 74.0f) * s,
                        steps[i], (i == 1) ? UiColor::hex(0xAAAAAA) : kColWhite, TextAlign::Left, true);
    }

    const UiRect ok_btn{modal.cx() - 280.0f * s, modal.bottom() - 120.0f * s, 560.0f * s, 86.0f * s};
    canvas_.fill_rounded_rect(ok_btn, 18.0f * s, kColBluePrimary);
    canvas_.draw_text_in_rect(FontStyle::InterMedium, 36.0f * s, ok_btn,
                              "Got It — Start Calibrating", kColWhite, TextAlign::Center);
  }
}

void StockUi::render_overlay(int fb_w, int fb_h,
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
                             const PandaStateMsg& panda_state) {
  last_fb_w_ = fb_w;
  last_fb_h_ = fb_h;
  last_time_sec_ = time_sec;
  const float s = static_cast<float>(fb_h) / kRefHeight;

  canvas_.begin(fb_w, fb_h);
  switch (screen_) {
    case UiScreen::Spinner:
      canvas_.end();
      render_spinner(fb_w, fb_h, time_sec);
      return;
    case UiScreen::HomeOnroad: {
      const UiRect cam_rect = get_onroad_camera_rect(fb_w, fb_h);
      if (device_state.started) {
        draw_onroad_hud(cam_rect, s, time_sec, model_out, st, hud, calib_snap, controls, radar_state);
      }
      if (sidebar_visible_) {
        draw_sidebar(fb_w, fb_h, s, hud, device_state, panda_state, device_state.started);
      }
      break;
    }
    case UiScreen::HomeOffroad:
      draw_offroad_home(fb_w, fb_h, s, hud, calib_snap);
      draw_sidebar(fb_w, fb_h, s, hud, device_state, panda_state, false);
      break;
    case UiScreen::Settings:
      draw_settings(fb_w, fb_h, s, hud, calib_snap, controls, device_state, manager_state, panda_state);
      break;
    case UiScreen::IntrinsicCalib:
      draw_intrinsic_calib_page(fb_w, fb_h, s, st, intr_state);
      break;
  }
  canvas_.end();
}

// ---------------------------------------------------------------------------
// Native C++ Touch Hit-Testing (instant ACTION_DOWN trigger)
// ---------------------------------------------------------------------------

void StockUi::on_touch(int action, float x, float y) {
  if (action == 0) {  // ACTION_DOWN
    touch_down_ = true;
    touch_down_x_ = x;
    touch_down_y_ = y;
    handle_tap(x, y);
  } else if (action == 1 || action == 3) {  // ACTION_UP / ACTION_CANCEL
    touch_down_ = false;
  }
}

void StockUi::handle_tap(float x, float y) {
  const float s = static_cast<float>(last_fb_h_) / kRefHeight;
  const float sb_w = kSidebarWRef * s;

  if (screen_ == UiScreen::Spinner) return;

  if (screen_ == UiScreen::HomeOnroad) {
    if (sidebar_visible_ && x <= sb_w) {
      const UiRect settings_btn{50.0f * s, 35.0f * s, 200.0f * s, 117.0f * s};
      const UiRect flag_btn{60.0f * s, 860.0f * s, 180.0f * s, 180.0f * s};
      if (settings_btn.contains(x, y)) {
        screen_ = UiScreen::Settings;
        cam_dropdown_open_ = false;
        intr_dropdown_open_ = false;
        return;
      }
      if (flag_btn.contains(x, y)) {
        trigger_alert("User Flagged", "Bookmark recorded", kColEngaged, 2.0);
        return;
      }
      return;
    }

    const UiRect cam_rect = get_onroad_camera_rect(last_fb_w_, last_fb_h_);
    const float btn_sz = 192.0f * s;
    const float margin = 30.0f * s;
    const UiRect wheel_btn{cam_rect.right() - margin - btn_sz, cam_rect.y + margin, btn_sz, btn_sz};
    if (wheel_btn.contains(x, y)) {
      settings_.experimental_mode = !settings_.experimental_mode;
      save_settings();
      trigger_alert(settings_.experimental_mode ? "Experimental Mode" : "Chill Mode",
                    "", settings_.experimental_mode ? kColExpB : kColDisengaged, 1.5);
      return;
    }

    sidebar_visible_ = !sidebar_visible_;
    return;
  }

  if (screen_ == UiScreen::HomeOffroad) {
    if (x <= sb_w) {
      const UiRect settings_btn{50.0f * s, 35.0f * s, 200.0f * s, 117.0f * s};
      const UiRect home_btn{60.0f * s, 860.0f * s, 180.0f * s, 180.0f * s};
      if (settings_btn.contains(x, y)) {
        screen_ = UiScreen::Settings;
        cam_dropdown_open_ = false;
        intr_dropdown_open_ = false;
        return;
      }
      if (home_btn.contains(x, y)) {
        screen_ = UiScreen::HomeOnroad;
        sidebar_visible_ = false;
        return;
      }
      return;
    }

    const float pad = 40.0f * s;
    const float content_x = sb_w + pad;
    const float content_w = static_cast<float>(last_fb_w_) - sb_w - 2.0f * pad;
    const float body_y = pad + 90.0f * s;
    const float body_h = static_cast<float>(last_fb_h_) - body_y - pad;
    const float right_w = std::min(750.0f * s, content_w * 0.44f);
    const float gap = 30.0f * s;
    const float left_w = content_w - right_w - gap;

    const UiRect exp_btn{content_x + left_w + gap, body_y, right_w, 125.0f * s};
    if (exp_btn.contains(x, y)) {
      settings_.experimental_mode = !settings_.experimental_mode;
      save_settings();
      return;
    }

    const UiRect setup_card{exp_btn.x, exp_btn.bottom() + gap, right_w, body_h - exp_btn.h - gap};
    const UiRect start_btn{setup_card.x + 48.0f * s, setup_card.bottom() - 150.0f * s,
                           setup_card.w - 96.0f * s, 105.0f * s};
    if (start_btn.contains(x, y)) {
      screen_ = UiScreen::HomeOnroad;
      sidebar_visible_ = false;
      return;
    }
    return;
  }

  if (screen_ == UiScreen::Settings) {
    const float rail_w = 500.0f * s;
    const UiRect close_btn{133.0f * s, 38.0f * s, 184.0f * s, 184.0f * s};
    if (close_btn.contains(x, y)) {
      cam_dropdown_open_ = false;
      intr_dropdown_open_ = false;
      screen_ = started_ ? UiScreen::HomeOnroad : UiScreen::HomeOffroad;
      sidebar_visible_ = false;
      return;
    }

    for (int i = 0; i < 4; ++i) {
      const UiRect tr{50.0f * s, (290.0f + i * 130.0f) * s, rail_w - 100.0f * s, 100.0f * s};
      if (tr.contains(x, y)) {
        settings_tab_ = static_cast<SettingsTab>(i);
        cam_dropdown_open_ = false;
        intr_dropdown_open_ = false;
        return;
      }
    }

    const float pad = 40.0f * s;
    const UiRect panel{rail_w, pad, static_cast<float>(last_fb_w_) - rail_w - pad,
                       static_cast<float>(last_fb_h_) - 2.0f * pad};
    const float inner_x = panel.x + 50.0f * s;
    const float inner_w = panel.w - 100.0f * s;

    if (settings_tab_ == SettingsTab::Camera) {
      const float dd_w = std::min(760.0f * s, inner_w * 0.58f);
      const float dd_x = inner_x + inner_w - dd_w;
      const float dd_h = 84.0f * s;
      const float r1_y = panel.y + 52.0f * s;
      const float r2_y = r1_y + 124.0f * s;
      const UiRect cam_box{dd_x, r1_y, dd_w, dd_h};
      const UiRect intr_box{dd_x, r2_y, dd_w, dd_h};

      // Handle open dropdown selection first
      if (cam_dropdown_open_ && !dev_info_.cameras.empty()) {
        const float item_h = 74.0f * s;
        const size_t n = std::min<size_t>(dev_info_.cameras.size(), 7);
        const UiRect menu{dd_x, cam_box.bottom() + 8.0f * s, dd_w, item_h * static_cast<float>(n) + 12.0f * s};
        if (menu.contains(x, y)) {
          const int idx = std::clamp(static_cast<int>((y - (menu.y + 6.0f * s)) / item_h), 0, static_cast<int>(n) - 1);
          const std::string new_id = dev_info_.cameras[idx].id;
          cam_dropdown_open_ = false;
          if (new_id != settings_.camera_id) {
            settings_.camera_id = new_id;
            settings_.camera_switch_requested = true;
            save_settings();
          }
          return;
        }
        cam_dropdown_open_ = false;
        return;
      }

      if (intr_dropdown_open_) {
        const float item_h = 74.0f * s;
        const int n = static_cast<int>(IntrinsicsPreset::Count);
        const UiRect menu{dd_x, intr_box.bottom() + 8.0f * s, dd_w, item_h * static_cast<float>(n) + 12.0f * s};
        if (menu.contains(x, y)) {
          const int idx = std::clamp(static_cast<int>((y - (menu.y + 6.0f * s)) / item_h), 0, n - 1);
          intr_dropdown_open_ = false;
          settings_.intrinsics_preset = static_cast<IntrinsicsPreset>(idx);
          settings_.intrinsics_changed_requested = true;
          save_settings();
          return;
        }
        intr_dropdown_open_ = false;
        return;
      }

      if (cam_box.contains(x, y)) {
        cam_dropdown_open_ = !cam_dropdown_open_;
        intr_dropdown_open_ = false;
        return;
      }
      if (intr_box.contains(x, y)) {
        intr_dropdown_open_ = !intr_dropdown_open_;
        cam_dropdown_open_ = false;
        return;
      }

      const UiRect btn_cal{inner_x, panel.bottom() - 150.0f * s, inner_w, 102.0f * s};
      if (btn_cal.contains(x, y)) {
        screen_ = UiScreen::IntrinsicCalib;
        show_board_guide_ = false;
        return;
      }
      return;
    }

    if (settings_tab_ == SettingsTab::Toggles) {
      const float row_h = 166.0f * s;
      const float start_y = panel.y + 35.0f * s;
      bool* ptrs[5] = {
          &settings_.openpilot_enabled,
          &settings_.is_metric,
          &settings_.is_rhd,
          &settings_.experimental_mode,
          &settings_.show_perf_badge,
      };
      for (int i = 0; i < 5; ++i) {
        const UiRect rr{inner_x, start_y + i * row_h, inner_w, row_h};
        if (rr.contains(x, y)) {
          *ptrs[i] = !(*ptrs[i]);
          save_settings();
          return;
        }
      }
    } else if (settings_tab_ == SettingsTab::Device) {
      float row_y = panel.y + 42.0f * s + 118.0f * s + 118.0f * s;
      const UiRect row_cal{inner_x, row_y, inner_w, 120.0f * s};
      const UiRect btn_reset{row_cal.right() - 250.0f * s, row_cal.cy() - 50.0f * s, 250.0f * s, 100.0f * s};
      if (btn_reset.contains(x, y)) {
        settings_.reset_calibration_requested = true;
        return;
      }
      if (row_cal.contains(x, y)) {
        show_calib_desc_ = !show_calib_desc_;
        return;
      }
      row_y += 126.0f * s + (show_calib_desc_ ? 196.0f * s : 0.0f) + 14.0f * s + 124.0f * s;
      const UiRect row_off{inner_x, row_y, inner_w, 118.0f * s};
      const UiRect btn_offroad{row_off.right() - 250.0f * s, row_off.cy() - 50.0f * s, 250.0f * s, 100.0f * s};
      if (btn_offroad.contains(x, y)) {
        screen_ = UiScreen::HomeOffroad;
        return;
      }
    }
    return;
  }

  if (screen_ == UiScreen::IntrinsicCalib) {
    if (show_board_guide_) {
      show_board_guide_ = false;
      return;
    }

    const UiRect cam_r = get_intrinsic_camera_rect(last_fb_w_, last_fb_h_);
    const float pad = 24.0f * s;
    const UiRect panel{cam_r.right() + pad, pad,
                       static_cast<float>(last_fb_w_) - cam_r.right() - 2.0f * pad,
                       static_cast<float>(last_fb_h_) - 2.0f * pad};
    const float px = panel.x + 30.0f * s;
    const float pw = panel.w - 60.0f * s;

    // Close '×' button top-right of panel
    const UiRect close_r{panel.right() - 96.0f * s, panel.y + 8.0f * s, 88.0f * s, 88.0f * s};
    if (close_r.contains(x, y)) {
      screen_ = UiScreen::Settings;
      settings_tab_ = SettingsTab::Camera;
      return;
    }

    // Auto-capture pill
    const UiRect diag_r{px, panel.y + 128.0f * s, pw, 220.0f * s};
    const float prog_y = diag_r.bottom() + 62.0f * s;
    const UiRect auto_pill{panel.right() - 185.0f * s, prog_y - 2.0f * s, 155.0f * s, 46.0f * s};
    if (auto_pill.contains(x, y)) {
      settings_.intrinsic_auto_capture = !settings_.intrinsic_auto_capture;
      return;
    }

    // Tapping the checkerboard diagram opens Board Guide too
    if (diag_r.contains(x, y)) {
      show_board_guide_ = true;
      return;
    }

    const float btn_h = 78.0f * s;
    const float gap = 14.0f * s;
    const float b3_y = panel.bottom() - 28.0f * s - btn_h;
    const float b2_y = b3_y - gap - btn_h;
    const float b1_y = b2_y - gap - btn_h;
    const float hw = (pw - gap) * 0.5f;

    const UiRect btn_cap{px, b1_y, pw, btn_h};
    const UiRect btn_solve{px, b2_y, pw, btn_h};
    const UiRect btn_clr{px, b3_y, hw, btn_h};
    const UiRect btn_guide{px + hw + gap, b3_y, hw, btn_h};

    if (btn_cap.contains(x, y)) {
      settings_.intrinsic_capture_requested = true;
      return;
    }
    if (btn_solve.contains(x, y)) {
      settings_.intrinsic_solve_requested = true;
      return;
    }
    if (btn_clr.contains(x, y)) {
      settings_.intrinsic_clear_requested = true;
      return;
    }
    if (btn_guide.contains(x, y)) {
      show_board_guide_ = true;
      return;
    }
  }
}

}  // namespace lp
