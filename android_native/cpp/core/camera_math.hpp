#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace lp {

struct Vec2 {
  float x = 0.0f;
  float y = 0.0f;
};

struct Vec3 {
  std::array<float, 3> v{0.0f, 0.0f, 0.0f};
  constexpr float& operator[](size_t i) noexcept { return v[i]; }
  constexpr float operator[](size_t i) const noexcept { return v[i]; }
};

struct Vec3d {
  std::array<double, 3> v{0.0, 0.0, 0.0};
  constexpr double& operator[](size_t i) noexcept { return v[i]; }
  constexpr double operator[](size_t i) const noexcept { return v[i]; }
};

struct Quatd {
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Row-major 3x3 float matrix (identical memory layout to stock common/mat.h mat3)
struct Mat3 {
  std::array<float, 9> v{
      1.0f, 0.0f, 0.0f,
      0.0f, 1.0f, 0.0f,
      0.0f, 0.0f, 1.0f,
  };
  constexpr float& operator()(int r, int c) noexcept { return v[r * 3 + c]; }
  constexpr float operator()(int r, int c) const noexcept { return v[r * 3 + c]; }
};

struct Mat3d {
  std::array<double, 9> v{
      1.0, 0.0, 0.0,
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0,
  };
  constexpr double& operator()(int r, int c) noexcept { return v[r * 3 + c]; }
  constexpr double operator()(int r, int c) const noexcept { return v[r * 3 + c]; }
};

// Row-major 4x4 float matrix (identical memory layout to stock common/mat.h mat4)
struct Mat4 {
  std::array<float, 16> v{
      1.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 1.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 1.0f, 0.0f,
      0.0f, 0.0f, 0.0f, 1.0f,
  };
  constexpr float& operator()(int r, int c) noexcept { return v[r * 4 + c]; }
  constexpr float operator()(int r, int c) const noexcept { return v[r * 4 + c]; }
};

// ---------------------------------------------------------------------------
// Basic matrix / vector operations
// ---------------------------------------------------------------------------

constexpr Mat3 matmul3(const Mat3& a, const Mat3& b) noexcept {
  Mat3 out{};
  out.v.fill(0.0f);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      float sum = 0.0f;
      for (int k = 0; k < 3; ++k) {
        sum += a(r, k) * b(k, c);
      }
      out(r, c) = sum;
    }
  }
  return out;
}

constexpr Mat3d matmul3d(const Mat3d& a, const Mat3d& b) noexcept {
  Mat3d out{};
  out.v.fill(0.0);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) {
        sum += a(r, k) * b(k, c);
      }
      out(r, c) = sum;
    }
  }
  return out;
}

constexpr Vec3 matvecmul3(const Mat3& a, const Vec3& b) noexcept {
  Vec3 out{};
  for (int r = 0; r < 3; ++r) {
    out[r] = a(r, 0) * b[0] + a(r, 1) * b[1] + a(r, 2) * b[2];
  }
  return out;
}

constexpr Mat3 cast_mat3f(const Mat3d& d) noexcept {
  Mat3 out{};
  for (size_t i = 0; i < 9; ++i) {
    out.v[i] = static_cast<float>(d.v[i]);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Stock openpilot orientation math (ports common/transformations/orientation.cc & .py)
// ZYX intrinsic Euler convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
// ---------------------------------------------------------------------------

inline Quatd ensure_unique(const Quatd& q) noexcept {
  if (q.w > 0.0) {
    return q;
  }
  return {-q.w, -q.x, -q.y, -q.z};
}

inline Quatd quat_mul(const Quatd& a, const Quatd& b) noexcept {
  return {
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

inline Quatd euler2quat(const Vec3d& euler) noexcept {
  const double hr = euler[0] * 0.5;
  const double hp = euler[1] * 0.5;
  const double hy = euler[2] * 0.5;

  const Quatd qz{std::cos(hy), 0.0, 0.0, std::sin(hy)};
  const Quatd qy{std::cos(hp), 0.0, std::sin(hp), 0.0};
  const Quatd qx{std::cos(hr), std::sin(hr), 0.0, 0.0};
  return ensure_unique(quat_mul(quat_mul(qz, qy), qx));
}

inline Vec3d quat2euler(const Quatd& q) noexcept {
  const double gamma = std::atan2(
      2.0 * (q.w * q.x + q.y * q.z),
      1.0 - 2.0 * (q.x * q.x + q.y * q.y));
  const double asin_arg = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
  const double theta = std::asin(asin_arg);
  const double psi = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  return {{gamma, theta, psi}};
}

inline Mat3d quat2rot(const Quatd& q) noexcept {
  const double xx = q.x * q.x;
  const double yy = q.y * q.y;
  const double zz = q.z * q.z;
  const double xy = q.x * q.y;
  const double xz = q.x * q.z;
  const double yz = q.y * q.z;
  const double wx = q.w * q.x;
  const double wy = q.w * q.y;
  const double wz = q.w * q.z;

  return {{
      1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
      2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
      2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy),
  }};
}

inline Quatd rot2quat(const Mat3d& m) noexcept {
  const double trace = m(0, 0) + m(1, 1) + m(2, 2);
  Quatd q{};
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (m(2, 1) - m(1, 2)) / s;
    q.y = (m(0, 2) - m(2, 0)) / s;
    q.z = (m(1, 0) - m(0, 1)) / s;
  } else if (m(0, 0) > m(1, 1) && m(0, 0) > m(2, 2)) {
    const double s = std::sqrt(1.0 + m(0, 0) - m(1, 1) - m(2, 2)) * 2.0;
    q.w = (m(2, 1) - m(1, 2)) / s;
    q.x = 0.25 * s;
    q.y = (m(0, 1) + m(1, 0)) / s;
    q.z = (m(0, 2) + m(2, 0)) / s;
  } else if (m(1, 1) > m(2, 2)) {
    const double s = std::sqrt(1.0 + m(1, 1) - m(0, 0) - m(2, 2)) * 2.0;
    q.w = (m(0, 2) - m(2, 0)) / s;
    q.x = (m(0, 1) + m(1, 0)) / s;
    q.y = 0.25 * s;
    q.z = (m(1, 2) + m(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + m(2, 2) - m(0, 0) - m(1, 1)) * 2.0;
    q.w = (m(1, 0) - m(0, 1)) / s;
    q.x = (m(0, 2) + m(2, 0)) / s;
    q.y = (m(1, 2) + m(2, 1)) / s;
    q.z = 0.25 * s;
  }
  return ensure_unique(q);
}

inline Mat3d euler2rot(const Vec3d& euler) noexcept {
  return quat2rot(euler2quat(euler));
}

inline Vec3d rot2euler(const Mat3d& rot) noexcept {
  return quat2euler(rot2quat(rot));
}

// ---------------------------------------------------------------------------
// Stock openpilot camera & model constants (ports camera.py, model.py, hybrid_modeldata.h)
// ---------------------------------------------------------------------------

inline constexpr int kModelWidth = 512;
inline constexpr int kModelHeight = 256;
inline constexpr int kModelFrameSize = kModelWidth * kModelHeight * 3 / 2;  // 196608
inline constexpr int kModelInputBufSize = kModelFrameSize * 2;              // 393216 (12 x 128 x 256)

inline constexpr int kEonRoadWidth = 1164;
inline constexpr int kEonRoadHeight = 874;
inline constexpr int kTiciRoadWidth = 1928;
inline constexpr int kTiciRoadHeight = 1208;

// Stock Comma 2 (EON) road camera intrinsics (1164 x 874, focal = 910)
inline constexpr Mat3 kEonFcamIntrinsics{{
    910.0f, 0.0f,   kEonRoadWidth / 2.0f,
    0.0f,   910.0f, kEonRoadHeight / 2.0f,
    0.0f,   0.0f,   1.0f,
}};

// Measured Infinix GT 20 Pro (X6871) road camera intrinsics at 1164 x 874
inline constexpr Mat3 kInfinixRoadIntrinsics{{
    795.5601f, 0.0f,      581.4416f,
    0.0f,      796.7172f, 427.8513f,
    0.0f,      0.0f,      1.0f,
}};

// Stock Comma 3 (TICI) narrow road camera intrinsics (1928 x 1208, focal = 2648)
inline constexpr Mat3 kTiciFcamIntrinsics{{
    2648.0f, 0.0f,    kTiciRoadWidth / 2.0f,
    0.0f,    2648.0f, kTiciRoadHeight / 2.0f,
    0.0f,    0.0f,    1.0f,
}};

// Stock Comma 3 (TICI) wide road camera intrinsics (1928 x 1208, focal = 567)
inline constexpr Mat3 kTiciEcamIntrinsics{{
    567.0f, 0.0f,   kTiciRoadWidth / 2.0f,
    0.0f,   567.0f, kTiciRoadHeight / 2.0f,
    0.0f,   0.0f,   1.0f,
}};

// Scale camera intrinsics when Android Camera2 delivers a different resolution than reference
inline constexpr Mat3 scale_intrinsics(const Mat3& base,
                                       int base_w, int base_h,
                                       int dst_w, int dst_h) noexcept {
  const float sx = static_cast<float>(dst_w) / static_cast<float>(base_w);
  const float sy = static_cast<float>(dst_h) / static_cast<float>(base_h);
  return {{
      base(0, 0) * sx, 0.0f,            base(0, 2) * sx,
      0.0f,            base(1, 1) * sy, base(1, 2) * sy,
      0.0f,            0.0f,            1.0f,
  }};
}

// Compute camera intrinsics directly from Android Camera2 sensor physical metadata
// (LENS_INFO_AVAILABLE_FOCAL_LENGTHS & SENSOR_INFO_PHYSICAL_SIZE)
inline constexpr Mat3 intrinsics_from_sensor(float focal_mm,
                                             float sensor_w_mm, float sensor_h_mm,
                                             int frame_w, int frame_h) noexcept {
  const float fx = (focal_mm / sensor_w_mm) * static_cast<float>(frame_w);
  const float fy = (focal_mm / sensor_h_mm) * static_cast<float>(frame_h);
  return {{
      fx,   0.0f, frame_w * 0.5f,
      0.0f, fy,   frame_h * 0.5f,
      0.0f, 0.0f, 1.0f,
  }};
}

// Exact match to stock common/mat.h transform_scale_buffer
constexpr Mat3 transform_scale_buffer(const Mat3& in, float s) noexcept {
  const Mat3 transform_out{{
      1.0f / s, 0.0f,     0.5f,
      0.0f,     1.0f / s, 0.5f,
      0.0f,     0.0f,     1.0f,
  }};
  const Mat3 transform_in{{
      s,    0.0f, -0.5f * s,
      0.0f, s,    -0.5f * s,
      0.0f, 0.0f, 1.0f,
  }};
  return matmul3(transform_in, matmul3(in, transform_out));
}

// Exact match to stock common/transformations/model.py::get_warp_matrix & legacy_modeld/modeld.cc::update_calibration
inline Mat3 compute_model_warp_matrix(const Vec3d& device_from_calib_euler,
                                      const Mat3& cam_intrinsics,
                                      bool bigmodel_frame = false,
                                      float yuv_buffer_scale = 1.0f) noexcept {
  // Exact double-precision inv(medmodel_frame_from_calib_frame[:, :3])
  static constexpr Mat3d kCalibFromMedmodel{{
      0.0,         0.0,         1.0,
      1.0 / 910.0, 0.0,        -256.0 / 910.0,
      0.0,         1.0 / 910.0, -47.6 / 910.0,
  }};

  // Exact double-precision inv(sbigmodel_frame_from_calib_frame[:, :3])
  static constexpr Mat3d kCalibFromSbigmodel{{
      0.0,         0.0,         1.0,
      1.0 / 455.0, 0.0,        -256.0 / 455.0,
      0.0,         1.0 / 455.0, -(256.0 + 47.6) * 0.5 / 455.0,
  }};

  static constexpr Mat3d kViewFromDevice{{
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0,
      1.0, 0.0, 0.0,
  }};

  Mat3d K{};
  for (size_t i = 0; i < 9; ++i) K.v[i] = static_cast<double>(cam_intrinsics.v[i]);

  const Mat3d device_from_calib = euler2rot(device_from_calib_euler);
  const Mat3d& calib_from_model = bigmodel_frame ? kCalibFromSbigmodel : kCalibFromMedmodel;
  const Mat3d view_from_calib = matmul3d(kViewFromDevice, device_from_calib);
  const Mat3d camera_from_calib = matmul3d(K, view_from_calib);
  const Mat3 warp = cast_mat3f(matmul3d(camera_from_calib, calib_from_model));

  if (yuv_buffer_scale == 1.0f) {
    return warp;
  }
  const Mat3 yuv_transform = transform_scale_buffer(Mat3{}, yuv_buffer_scale);
  return matmul3(yuv_transform, warp);
}

inline Mat3 compute_view_from_calib(const Vec3d& device_from_calib_euler) noexcept {
  static constexpr Mat3d kViewFromDevice{{
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0,
      1.0, 0.0, 0.0,
  }};
  return cast_mat3f(matmul3d(kViewFromDevice, euler2rot(device_from_calib_euler)));
}

// ---------------------------------------------------------------------------
// Stock openpilot UI camera view + 3D car-space -> 2D screen projection
// (ports selfdrive/ui/qt/widgets/cameraview.cc + selfdrive/ui/ui.cc)
// ---------------------------------------------------------------------------

struct ScreenTransform {
  int fb_w = 0;
  int fb_h = 0;
  int cam_w = 0;
  int cam_h = 0;
  float zoom = 1.0f;
  float x_offset = 0.0f;
  float y_offset = 0.0f;
  Mat3 intrinsics{};
  Mat3 view_from_calib{};
  // Maps full-frame camera pixel (u, v) -> screen pixel (sx, sy) with top-left origin:
  // sx = sx_scale * u + sx_bias, sy = sy_scale * v + sy_bias
  float sx_scale = 1.0f;
  float sy_scale = 1.0f;
  float sx_bias = 0.0f;
  float sy_bias = 0.0f;
  // OpenGL NDC quad transform for displaying the camera frame
  Mat4 gl_frame_mat{};
};

inline ScreenTransform compute_screen_transform(int fb_w, int fb_h,
                                                int cam_w, int cam_h,
                                                const Mat3& intrinsics,
                                                const Vec3d& rpy_calib,
                                                bool zoomed_fill = true) noexcept {
  ScreenTransform st{};
  st.fb_w = fb_w;
  st.fb_h = fb_h;
  st.cam_w = cam_w;
  st.cam_h = cam_h;
  st.intrinsics = intrinsics;
  st.view_from_calib = compute_view_from_calib(rpy_calib);

  const float fw = static_cast<float>(fb_w);
  const float fh = static_cast<float>(fb_h);
  const float cw = static_cast<float>(cam_w);
  const float ch = static_cast<float>(cam_h);

  if (zoomed_fill && fw > 0.0f && fh > 0.0f && cw > 0.0f && ch > 0.0f) {
    // Aspect-preserving cover zoom (fills landscape screen, centers horizon cleanly)
    const float cover_zoom = std::max(fw / cw, fh / ch);
    st.zoom = cover_zoom;

    const Vec3 inf{{1000.0f, 0.0f, 0.0f}};
    const Vec3 ep = matvecmul3(st.view_from_calib, inf);
    const Vec3 kep = matvecmul3(intrinsics, ep);

    const float raw_x_off = (kep[0] / kep[2] - intrinsics(0, 2)) * st.zoom;
    const float raw_y_off = (kep[1] / kep[2] - intrinsics(1, 2)) * st.zoom;
    const float max_x_off = std::max(0.0f, (cw * 0.5f) * st.zoom - fw * 0.5f);
    const float max_y_off = std::max(0.0f, (ch * 0.5f) * st.zoom - fh * 0.5f);

    st.x_offset = std::clamp(raw_x_off, -max_x_off, max_x_off);
    st.y_offset = std::clamp(raw_y_off, -max_y_off, max_y_off);

    // Camera pixel -> Screen pixel (top-left origin):
    // screen_x = (fw/2 - x_offset) + zoom * (cam_x - cw/2)
    // screen_y = (fh/2 - y_offset) + zoom * (cam_y - ch/2)
    st.sx_scale = st.zoom;
    st.sy_scale = st.zoom;
    st.sx_bias = (fw * 0.5f - st.x_offset) - st.zoom * (cw * 0.5f);
    st.sy_bias = (fh * 0.5f - st.y_offset) - st.zoom * (ch * 0.5f);

    const float zx = (cw * st.zoom) / fw;
    const float zy = (ch * st.zoom) / fh;
    const float tx = -st.x_offset / fw * 2.0f;
    const float ty = st.y_offset / fh * 2.0f;  // OpenGL Y points up
    st.gl_frame_mat = {{
        zx,   0.0f, 0.0f, tx,
        0.0f, zy,   0.0f, ty,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    }};
  } else if (fw > 0.0f && fh > 0.0f && cw > 0.0f && ch > 0.0f) {
    // Letterboxed fit
    const float fit_zoom = std::min(fw / cw, fh / ch);
    st.zoom = fit_zoom;
    st.sx_scale = fit_zoom;
    st.sy_scale = fit_zoom;
    st.sx_bias = (fw - cw * fit_zoom) * 0.5f;
    st.sy_bias = (fh - ch * fit_zoom) * 0.5f;
    const float zx = (cw * fit_zoom) / fw;
    const float zy = (ch * fit_zoom) / fh;
    st.gl_frame_mat = {{
        zx,   0.0f, 0.0f, 0.0f,
        0.0f, zy,   0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    }};
  }
  return st;
}

// Exact stock selfdrive/ui/ui.cc::calib_frame_to_full_frame projection
inline bool calib_frame_to_screen(const ScreenTransform& st,
                                  float in_x, float in_y, float in_z,
                                  Vec2& out) noexcept {
  constexpr float kMargin = 500.0f;
  const Vec3 pt{{in_x, in_y, in_z}};
  const Vec3 ep = matvecmul3(st.view_from_calib, pt);
  if (ep[2] <= 0.1f) {
    return false;
  }
  const Vec3 kep = matvecmul3(st.intrinsics, ep);
  const float u = kep[0] / kep[2];
  const float v = kep[1] / kep[2];

  const float sx = st.sx_scale * u + st.sx_bias;
  const float sy = st.sy_scale * v + st.sy_bias;

  if (sx >= -kMargin && sx <= static_cast<float>(st.fb_w) + kMargin &&
      sy >= -kMargin && sy <= static_cast<float>(st.fb_h) + kMargin) {
    out = {sx, sy};
    return true;
  }
  return false;
}

// Exact stock selfdrive/ui/ui.cc::update_line_data polygon builder.
// Produces a closed ribbon polygon: [left_0 .. left_k, right_k .. right_0]
// AND optional triangle-strip pairs (left_i, right_i) directly consumable by GL_TRIANGLE_STRIP!
struct RibbonGeometry {
  std::vector<Vec2> polygon;         // Stock Qt polygon order (for exact comparison testing)
  std::vector<Vec2> triangle_strip;  // Direct GL_TRIANGLE_STRIP pairs [L0, R0, L1, R1, ...]
};

inline RibbonGeometry build_line_ribbon(const ScreenTransform& st,
                                        std::span<const float> xs,
                                        std::span<const float> ys,
                                        std::span<const float> zs,
                                        float y_off, float z_off,
                                        int max_idx,
                                        bool allow_invert = true) {
  RibbonGeometry geom;
  const int count = std::min<int>(max_idx + 1, static_cast<int>(xs.size()));
  std::vector<Vec2> left_pts;
  std::vector<Vec2> right_pts;
  left_pts.reserve(count);
  right_pts.reserve(count);
  geom.triangle_strip.reserve(count * 2);

  for (int i = 0; i < count; ++i) {
    if (xs[i] < 0.0f) continue;
    Vec2 left{}, right{};
    const bool ok_l = calib_frame_to_screen(st, xs[i], ys[i] - y_off, zs[i] + z_off, left);
    const bool ok_r = calib_frame_to_screen(st, xs[i], ys[i] + y_off, zs[i] + z_off, right);
    if (ok_l && ok_r) {
      if (!allow_invert && !left_pts.empty() && left.y > left_pts.back().y) {
        continue;
      }
      left_pts.push_back(left);
      right_pts.push_back(right);
      geom.triangle_strip.push_back(left);
      geom.triangle_strip.push_back(right);
    }
  }

  geom.polygon.reserve(left_pts.size() + right_pts.size());
  for (const auto& p : left_pts) geom.polygon.push_back(p);
  for (auto it = right_pts.rbegin(); it != right_pts.rend(); ++it) geom.polygon.push_back(*it);
  return geom;
}

// ---------------------------------------------------------------------------
// Remaining stock common/transformations/camera.py helpers:
//   get_view_frame_from_calib_frame, get_view_frame_from_road_frame,
//   vp_from_ke, roll_from_ke, denormalize, get_calib_from_vp, img_from_device
// ---------------------------------------------------------------------------
inline Mat3d get_view_frame_from_calib_frame(double roll, double pitch, double yaw, double height) noexcept {
  const Mat3d device_from_calib = euler2rot({{roll, pitch, yaw}});
  const Mat3d view_from_device{{
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0,
      1.0, 0.0, 0.0,
  }};
  (void)height;
  return matmul3d(view_from_device, device_from_calib);
}

inline Mat3d get_view_frame_from_road_frame(double roll, double pitch, double yaw, double height) noexcept {
  return get_view_frame_from_calib_frame(roll, pitch, yaw, height);
}

inline Vec2 vp_from_ke(const Mat3& k_intr, const Mat3& extrinsic_device_from_calib) noexcept {
  // Vanishing point = K * view_from_device * device_from_calib * [1, 0, 0]^T
  const Vec3 v_dev{{extrinsic_device_from_calib(0, 0),
                    extrinsic_device_from_calib(1, 0),
                    extrinsic_device_from_calib(2, 0)}};
  const Vec3 v_view{{v_dev[1], v_dev[2], v_dev[0]}};
  const float x = k_intr(0, 0) * v_view[0] + k_intr(0, 2) * v_view[2];
  const float y = k_intr(1, 1) * v_view[1] + k_intr(1, 2) * v_view[2];
  const float z = std::max(1e-6f, v_view[2]);
  return {x / z, y / z};
}

inline double roll_from_ke(const Mat3d& device_from_calib) noexcept {
  return rot2euler(device_from_calib)[0];
}

inline Vec2 denormalize(const Vec2& norm_pt, int width, int height) noexcept {
  return {0.5f * (norm_pt.x + 1.0f) * static_cast<float>(width),
          0.5f * (norm_pt.y + 1.0f) * static_cast<float>(height)};
}

inline Vec3d get_calib_from_vp(const Vec2& vp, const Mat3& k_intr) noexcept {
  const double yaw = std::atan2(static_cast<double>(vp.x - k_intr(0, 2)), static_cast<double>(k_intr(0, 0)));
  const double pitch = -std::atan2(static_cast<double>(vp.y - k_intr(1, 2)), static_cast<double>(k_intr(1, 1)));
  return {{0.0, pitch, yaw}};
}

inline Vec2 img_from_device(const Vec3& pt_dev, const Mat3& k_intr) noexcept {
  const float z = std::max(1e-5f, pt_dev[0]);
  return {(k_intr(0, 0) * pt_dev[1] + k_intr(0, 2) * z) / z,
          (k_intr(1, 1) * pt_dev[2] + k_intr(1, 2) * z) / z};
}

}  // namespace lp
