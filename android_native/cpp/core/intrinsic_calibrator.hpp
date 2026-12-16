#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <queue>
#include <span>
#include <string>
#include <vector>

#include "camera_math.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Stock & Custom Camera Intrinsics Preset Selector
// ---------------------------------------------------------------------------
enum class IntrinsicsPreset : int {
  AutoSensor = 0,       // Android Camera2 LENS_FOCAL_LENGTH / SENSOR_PHYSICAL_SIZE
  CustomCalibrated = 1, // Measured via built-in Checkerboard Calibration Page
  StockEonFcam = 2,     // Stock Comma 2 / EON (910 px @ 1164x874)
  StockInfinix = 3,     // Measured Infinix GT 20 Pro / LegacyPilot (796 px @ 1164x874)
  StockTiciFcam = 4,    // Stock Comma 3 / TICI narrow fcam (2648 px @ 1928x1208)
  StockTiciEcam = 5,    // Stock Comma 3 / TICI wide ecam (567 px @ 1928x1208)
  Count = 6,
};

inline constexpr const char* intrinsics_preset_name(IntrinsicsPreset p) noexcept {
  switch (p) {
    case IntrinsicsPreset::AutoSensor: return "Auto (Android Sensor)";
    case IntrinsicsPreset::CustomCalibrated: return "Custom Calibrated (Board)";
    case IntrinsicsPreset::StockEonFcam: return "Stock Comma 2 / EON (910px)";
    case IntrinsicsPreset::StockInfinix: return "Stock Infinix / LegacyPilot (796px)";
    case IntrinsicsPreset::StockTiciFcam: return "Stock Comma 3 Narrow (2648px)";
    case IntrinsicsPreset::StockTiciEcam: return "Stock Comma 3 Wide (567px)";
    default: return "Auto (Android Sensor)";
  }
}

struct IntrinsicCalibrationResult {
  bool valid = false;
  int img_w = 0;
  int img_h = 0;
  int board_cols = 9;
  int board_rows = 6;
  int num_views = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double k1 = 0.0;
  double k2 = 0.0;
  double reproj_rmse_px = 0.0;

  Mat3 to_mat3(int target_w, int target_h) const noexcept {
    if (!valid || img_w <= 0 || img_h <= 0) return kEonFcamIntrinsics;
    const Mat3 base{{
        static_cast<float>(fx), 0.0f, static_cast<float>(cx),
        0.0f, static_cast<float>(fy), static_cast<float>(cy),
        0.0f, 0.0f, 1.0f,
    }};
    if (target_w == img_w && target_h == img_h) return base;
    return scale_intrinsics(base, img_w, img_h, target_w, target_h);
  }

  bool save_to_file(const std::string& path) const {
    if (path.empty() || !valid) return false;
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open()) return false;
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "valid=1\nimg=%d %d\nboard=%d %d\nviews=%d\n"
                  "fx=%.12g\nfy=%.12g\ncx=%.12g\ncy=%.12g\n"
                  "k1=%.12g\nk2=%.12g\nrmse=%.8g\n",
                  img_w, img_h, board_cols, board_rows, num_views,
                  fx, fy, cx, cy, k1, k2, reproj_rmse_px);
    ofs << buf;
    return ofs.good();
  }

  bool load_from_file(const std::string& path) {
    if (path.empty()) return false;
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    IntrinsicCalibrationResult r{};
    int vflag = 0;
    std::string line;
    while (std::getline(ifs, line)) {
      if (line.rfind("valid=", 0) == 0) vflag = std::atoi(line.c_str() + 6);
      else if (line.rfind("img=", 0) == 0) std::sscanf(line.c_str() + 4, "%d %d", &r.img_w, &r.img_h);
      else if (line.rfind("board=", 0) == 0) std::sscanf(line.c_str() + 6, "%d %d", &r.board_cols, &r.board_rows);
      else if (line.rfind("views=", 0) == 0) r.num_views = std::atoi(line.c_str() + 6);
      else if (line.rfind("fx=", 0) == 0) r.fx = std::atof(line.c_str() + 3);
      else if (line.rfind("fy=", 0) == 0) r.fy = std::atof(line.c_str() + 3);
      else if (line.rfind("cx=", 0) == 0) r.cx = std::atof(line.c_str() + 3);
      else if (line.rfind("cy=", 0) == 0) r.cy = std::atof(line.c_str() + 3);
      else if (line.rfind("k1=", 0) == 0) r.k1 = std::atof(line.c_str() + 3);
      else if (line.rfind("k2=", 0) == 0) r.k2 = std::atof(line.c_str() + 3);
      else if (line.rfind("rmse=", 0) == 0) r.reproj_rmse_px = std::atof(line.c_str() + 5);
    }
    if (vflag == 1 && r.img_w > 0 && r.img_h > 0 && r.fx > 10.0 && r.fy > 10.0) {
      r.valid = true;
      *this = r;
      return true;
    }
    return false;
  }
};

inline Mat3 resolve_camera_intrinsics(IntrinsicsPreset preset,
                                      const Mat3& auto_sensor_k,
                                      const IntrinsicCalibrationResult& custom_cal,
                                      int cam_w, int cam_h) noexcept {
  switch (preset) {
    case IntrinsicsPreset::AutoSensor:
      return auto_sensor_k;
    case IntrinsicsPreset::CustomCalibrated:
      return custom_cal.valid ? custom_cal.to_mat3(cam_w, cam_h) : auto_sensor_k;
    case IntrinsicsPreset::StockEonFcam:
      return scale_intrinsics(kEonFcamIntrinsics, kEonRoadWidth, kEonRoadHeight, cam_w, cam_h);
    case IntrinsicsPreset::StockInfinix:
      return scale_intrinsics(kInfinixRoadIntrinsics, kEonRoadWidth, kEonRoadHeight, cam_w, cam_h);
    case IntrinsicsPreset::StockTiciFcam:
      return scale_intrinsics(kTiciFcamIntrinsics, kTiciRoadWidth, kTiciRoadHeight, cam_w, cam_h);
    case IntrinsicsPreset::StockTiciEcam:
      return scale_intrinsics(kTiciEcamIntrinsics, kTiciRoadWidth, kTiciRoadHeight, cam_w, cam_h);
    default:
      return auto_sensor_k;
  }
}

// ---------------------------------------------------------------------------
// Pure C++23 Linear Algebra Helpers (Jacobi Eigensolver, Small LU, Rodrigues)
// ---------------------------------------------------------------------------
namespace calib_detail {

// Symmetric N x N Jacobi eigensolver: returns eigenvalues sorted ascending and eigenvectors as columns
template <int N>
void symmetric_eigen(const double A_in[N][N], double evals[N], double evecs[N][N]) noexcept {
  double A[N][N];
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      A[i][j] = A_in[i][j];
      evecs[i][j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int iter = 0; iter < 120; ++iter) {
    int p = 0, q = 1;
    double max_off = 0.0;
    for (int i = 0; i < N; ++i) {
      for (int j = i + 1; j < N; ++j) {
        const double v = std::abs(A[i][j]);
        if (v > max_off) {
          max_off = v;
          p = i;
          q = j;
        }
      }
    }
    if (max_off < 1e-14) break;

    const double app = A[p][p];
    const double aqq = A[q][q];
    const double apq = A[p][q];
    const double tau = (aqq - app) / (2.0 * apq);
    const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                  : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
    const double c = 1.0 / std::sqrt(1.0 + t * t);
    const double s = t * c;

    A[p][p] = app - t * apq;
    A[q][q] = aqq + t * apq;
    A[p][q] = A[q][p] = 0.0;
    for (int k = 0; k < N; ++k) {
      if (k == p || k == q) continue;
      const double akp = A[k][p];
      const double akq = A[k][q];
      A[k][p] = A[p][k] = c * akp - s * akq;
      A[k][q] = A[q][k] = s * akp + c * akq;
    }
    for (int k = 0; k < N; ++k) {
      const double vkp = evecs[k][p];
      const double vkq = evecs[k][q];
      evecs[k][p] = c * vkp - s * vkq;
      evecs[k][q] = s * vkp + c * vkq;
    }
  }
  for (int i = 0; i < N; ++i) evals[i] = A[i][i];

  // Sort eigenvalues ascending (and permute eigenvector columns)
  for (int i = 0; i < N; ++i) {
    int best = i;
    for (int j = i + 1; j < N; ++j) {
      if (evals[j] < evals[best]) best = j;
    }
    if (best != i) {
      std::swap(evals[i], evals[best]);
      for (int r = 0; r < N; ++r) std::swap(evecs[r][i], evecs[r][best]);
    }
  }
}

template <int N>
bool solve_linear(double A[N][N], double b[N], double x[N]) noexcept {
  double M[N][N + 1];
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) M[i][j] = A[i][j];
    M[i][N] = b[i];
  }
  for (int col = 0; col < N; ++col) {
    int piv = col;
    double best = std::abs(M[col][col]);
    for (int r = col + 1; r < N; ++r) {
      if (std::abs(M[r][col]) > best) {
        best = std::abs(M[r][col]);
        piv = r;
      }
    }
    if (best < 1e-14) return false;
    if (piv != col) {
      for (int c = col; c <= N; ++c) std::swap(M[col][c], M[piv][c]);
    }
    const double inv = 1.0 / M[col][col];
    for (int c = col; c <= N; ++c) M[col][c] *= inv;
    for (int r = 0; r < N; ++r) {
      if (r == col) continue;
      const double f = M[r][col];
      for (int c = col; c <= N; ++c) M[r][c] -= f * M[col][c];
    }
  }
  for (int i = 0; i < N; ++i) x[i] = M[i][N];
  return true;
}

template <int N>
bool invert_matrix(const double A[N][N], double invA[N][N]) noexcept {
  double M[N][2 * N];
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      M[i][j] = A[i][j];
      M[i][N + j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int col = 0; col < N; ++col) {
    int piv = col;
    double best = std::abs(M[col][col]);
    for (int r = col + 1; r < N; ++r) {
      if (std::abs(M[r][col]) > best) {
        best = std::abs(M[r][col]);
        piv = r;
      }
    }
    if (best < 1e-14) return false;
    if (piv != col) {
      for (int c = 0; c < 2 * N; ++c) std::swap(M[col][c], M[piv][c]);
    }
    const double inv = 1.0 / M[col][col];
    for (int c = 0; c < 2 * N; ++c) M[col][c] *= inv;
    for (int r = 0; r < N; ++r) {
      if (r == col) continue;
      const double f = M[r][col];
      for (int c = 0; c < 2 * N; ++c) M[r][c] -= f * M[col][c];
    }
  }
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) invA[i][j] = M[i][N + j];
  return true;
}

inline Mat3d rodrigues_to_mat(const Vec3d& r) noexcept {
  const double th = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
  if (th < 1e-12) {
    return {{
        1.0, -r[2], r[1],
        r[2], 1.0, -r[0],
        -r[1], r[0], 1.0,
    }};
  }
  const double kx = r[0] / th, ky = r[1] / th, kz = r[2] / th;
  const double c = std::cos(th), s = std::sin(th), omc = 1.0 - c;
  return {{
      c + kx * kx * omc,      kx * ky * omc - kz * s, kx * kz * omc + ky * s,
      ky * kx * omc + kz * s, c + ky * ky * omc,      ky * kz * omc - kx * s,
      kz * kx * omc - ky * s, kz * ky * omc + kx * s, c + kz * kz * omc,
  }};
}

inline Vec3d mat_to_rodrigues(const Mat3d& R) noexcept {
  const double tr = std::clamp((R(0, 0) + R(1, 1) + R(2, 2) - 1.0) * 0.5, -1.0, 1.0);
  const double th = std::acos(tr);
  if (th < 1e-8) {
    return {{0.5 * (R(2, 1) - R(1, 2)), 0.5 * (R(0, 2) - R(2, 0)), 0.5 * (R(1, 0) - R(0, 1))}};
  }
  const double s = 2.0 * std::sin(th);
  if (std::abs(s) < 1e-8) {
    // Near 180 deg fallback via quaternion
    const Quatd q = rot2quat(R);
    const double vn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vn < 1e-12) return {{0.0, 0.0, 0.0}};
    return {{th * q.x / vn, th * q.y / vn, th * q.z / vn}};
  }
  return {{
      th * (R(2, 1) - R(1, 2)) / s,
      th * (R(0, 2) - R(2, 0)) / s,
      th * (R(1, 0) - R(0, 1)) / s,
  }};
}

// Orthonormalize an approximate 3x3 rotation matrix R via polar decomposition R * (R^T R)^{-1/2}
inline Mat3d orthonormalize_rot(const Mat3d& R) noexcept {
  double RtR[3][3]{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) RtR[i][j] += R(k, i) * R(k, j);
  double evals[3]{}, V[3][3]{};
  symmetric_eigen<3>(RtR, evals, V);
  double inv_sqrt[3][3]{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double s = 0.0;
      for (int k = 0; k < 3; ++k) {
        const double inv_l = (evals[k] > 1e-12) ? (1.0 / std::sqrt(evals[k])) : 1.0;
        s += V[i][k] * inv_l * V[j][k];
      }
      inv_sqrt[i][j] = s;
    }
  }
  Mat3d out{};
  out.v.fill(0.0);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) out(i, j) += R(i, k) * inv_sqrt[k][j];
  // Enforce det = +1
  const double det = out(0, 0) * (out(1, 1) * out(2, 2) - out(1, 2) * out(2, 1)) -
                     out(0, 1) * (out(1, 0) * out(2, 2) - out(1, 2) * out(2, 0)) +
                     out(0, 2) * (out(1, 0) * out(2, 1) - out(1, 1) * out(2, 0));
  if (det < 0.0) {
    for (double& v : out.v) v = -v;
  }
  return out;
}

// Normalized DLT planar homography H: [u, v, 1]^T ~ H * [X, Y, 1]^T
inline bool compute_homography(const std::vector<Vec2>& obj_pts,
                               const std::vector<Vec2>& img_pts,
                               Mat3d& H_out) noexcept {
  const size_t n = obj_pts.size();
  if (n < 4 || img_pts.size() != n) return false;

  auto norm_2d = [&](const std::vector<Vec2>& pts, double& mx, double& my, double& s) {
    mx = my = 0.0;
    for (const auto& p : pts) { mx += p.x; my += p.y; }
    mx /= static_cast<double>(n);
    my /= static_cast<double>(n);
    double d = 0.0;
    for (const auto& p : pts) {
      d += std::hypot(static_cast<double>(p.x) - mx, static_cast<double>(p.y) - my);
    }
    d /= static_cast<double>(n);
    s = (d > 1e-9) ? (std::numbers::sqrt2 / d) : 1.0;
  };

  double omx, omy, os, imx, imy, is;
  norm_2d(obj_pts, omx, omy, os);
  norm_2d(img_pts, imx, imy, is);

  double AtA[9][9]{};
  for (size_t i = 0; i < n; ++i) {
    const double X = (obj_pts[i].x - omx) * os;
    const double Y = (obj_pts[i].y - omy) * os;
    const double u = (img_pts[i].x - imx) * is;
    const double v = (img_pts[i].y - imy) * is;

    const double r1[9] = {-X, -Y, -1.0, 0.0, 0.0, 0.0, u * X, u * Y, u};
    const double r2[9] = {0.0, 0.0, 0.0, -X, -Y, -1.0, v * X, v * Y, v};
    for (int a = 0; a < 9; ++a) {
      for (int b = a; b < 9; ++b) {
        AtA[a][b] += r1[a] * r1[b] + r2[a] * r2[b];
      }
    }
  }
  for (int a = 0; a < 9; ++a)
    for (int b = 0; b < a; ++b) AtA[a][b] = AtA[b][a];

  double evals[9]{}, evecs[9][9]{};
  symmetric_eigen<9>(AtA, evals, evecs);

  Mat3d Hn{};
  for (int i = 0; i < 9; ++i) Hn.v[i] = evecs[i][0];

  const Mat3d T_obj{{os, 0.0, -os * omx, 0.0, os, -os * omy, 0.0, 0.0, 1.0}};
  const Mat3d T_img_inv{{1.0 / is, 0.0, imx, 0.0, 1.0 / is, imy, 0.0, 0.0, 1.0}};
  H_out = matmul3d(T_img_inv, matmul3d(Hn, T_obj));
  if (std::abs(H_out(2, 2)) > 1e-12) {
    const double inv = 1.0 / H_out(2, 2);
    for (double& v : H_out.v) v *= inv;
  }
  return true;
}

inline void project_point(const double intr[6],  // fx, fy, cx, cy, k1, k2
                          const double ext[6],   // rx, ry, rz, tx, ty, tz
                          double X, double Y,
                          double& u_out, double& v_out) noexcept {
  const Mat3d R = rodrigues_to_mat({{ext[0], ext[1], ext[2]}});
  const double xc = R(0, 0) * X + R(0, 1) * Y + ext[3];
  const double yc = R(1, 0) * X + R(1, 1) * Y + ext[4];
  const double zc = R(2, 0) * X + R(2, 1) * Y + ext[5];
  const double inv_z = (std::abs(zc) > 1e-9) ? (1.0 / zc) : 1e9;
  const double xn = xc * inv_z;
  const double yn = yc * inv_z;
  const double r2 = xn * xn + yn * yn;
  const double radial = 1.0 + intr[4] * r2 + intr[5] * r2 * r2;
  u_out = intr[0] * xn * radial + intr[2];
  v_out = intr[1] * yn * radial + intr[3];
}

}  // namespace calib_detail

// ---------------------------------------------------------------------------
// Pure C++23 Checkerboard Detector (ChESS + Subpixel + Directional Grid Growth)
// ---------------------------------------------------------------------------
class CheckerboardDetector {
 public:
  struct Candidate {
    float x = 0.0f;
    float y = 0.0f;
    float score = 0.0f;
    float ax1_x = 1.0f, ax1_y = 0.0f;  // First edge axis unit vector
    float ax2_x = 0.0f, ax2_y = 1.0f;  // Second edge axis unit vector
    int parity = 1;                    // +1 or -1 checkerboard quadrant sign
  };

  // Detects an exact cols x rows checkerboard of inner corners in a grayscale image.
  // Returns corners in row-major order (size == cols * rows) on success.
  static bool detect(const uint8_t* gray, int w, int h,
                     int board_cols, int board_rows,
                     std::vector<Vec2>& corners_out) {
    corners_out.clear();
    if (!gray || w < 64 || h < 64 || board_cols < 3 || board_rows < 3) return false;

    // Try full resolution first; if not found (e.g. very large close-up squares), try half scale
    if (detect_single_scale(gray, w, h, board_cols, board_rows, corners_out)) {
      return true;
    }

    const int hw = w / 2;
    const int hh = h / 2;
    if (hw >= 120 && hh >= 90) {
      std::vector<uint8_t> half(static_cast<size_t>(hw * hh));
      for (int y = 0; y < hh; ++y) {
        const uint8_t* r0 = gray + (2 * y) * w;
        const uint8_t* r1 = gray + (2 * y + 1) * w;
        for (int x = 0; x < hw; ++x) {
          half[y * hw + x] = static_cast<uint8_t>((r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]) >> 2);
        }
      }
      if (detect_single_scale(half.data(), hw, hh, board_cols, board_rows, corners_out)) {
        // Map back to full scale and run high-precision subpixel refinement on original image
        for (auto& p : corners_out) {
          p.x = p.x * 2.0f + 0.5f;
          p.y = p.y * 2.0f + 0.5f;
          refine_subpixel(gray, w, h, p.x, p.y, 5);
        }
        return true;
      }
    }
    return false;
  }

 private:
  static inline float sample_bilinear(const uint8_t* img, int w, int h, float fx, float fy) noexcept {
    const int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, w - 2);
    const int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, h - 2);
    const float tx = std::clamp(fx - x0, 0.0f, 1.0f);
    const float ty = std::clamp(fy - y0, 0.0f, 1.0f);
    const float v00 = img[y0 * w + x0];
    const float v10 = img[y0 * w + x0 + 1];
    const float v01 = img[(y0 + 1) * w + x0];
    const float v11 = img[(y0 + 1) * w + x0 + 1];
    return (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) + (v01 * (1.0f - tx) + v11 * tx) * ty;
  }

  // Exact OpenCV cornerSubPix gradient-orthogonality refinement
  static void refine_subpixel(const uint8_t* img, int w, int h, float& cx, float& cy, int win) noexcept {
    const float orig_x = cx;
    const float orig_y = cy;
    const float inv_2s2 = 1.0f / (2.0f * (win * 0.6f) * (win * 0.6f));
    for (int iter = 0; iter < 6; ++iter) {
      if (cx < win + 2 || cx >= w - win - 2 || cy < win + 2 || cy >= h - win - 2) break;
      double a = 0.0, b = 0.0, c = 0.0, bb1 = 0.0, bb2 = 0.0;
      for (int dy = -win; dy <= win; ++dy) {
        for (int dx = -win; dx <= win; ++dx) {
          const float px = cx + dx;
          const float py = cy + dy;
          const float gx = 0.5f * (sample_bilinear(img, w, h, px + 1.0f, py) - sample_bilinear(img, w, h, px - 1.0f, py));
          const float gy = 0.5f * (sample_bilinear(img, w, h, px, py + 1.0f) - sample_bilinear(img, w, h, px, py - 1.0f));
          const float wt = std::exp(-(dx * dx + dy * dy) * inv_2s2);
          const double gxx = wt * gx * gx;
          const double gxy = wt * gx * gy;
          const double gyy = wt * gy * gy;
          a += gxx;
          b += gxy;
          c += gyy;
          bb1 += gxx * dx + gxy * dy;
          bb2 += gxy * dx + gyy * dy;
        }
      }
      const double det = a * c - b * b;
      if (std::abs(det) < 1e-6) break;
      const float step_x = static_cast<float>((c * bb1 - b * bb2) / det);
      const float step_y = static_cast<float>((a * bb2 - b * bb1) / det);
      cx += step_x;
      cy += step_y;
      if (std::abs(cx - orig_x) > 3.0f || std::abs(cy - orig_y) > 3.0f) {
        cx = orig_x;
        cy = orig_y;
        break;
      }
      if (step_x * step_x + step_y * step_y < 1e-4f) break;
    }
  }

  // Extract 2 crossing edge axes + checkerboard quadrant polarity from a 24-sample circle around (cx, cy)
  static bool extract_axes(const uint8_t* img, int w, int h, Candidate& cand) noexcept {
    constexpr int kSamples = 24;
    constexpr float kRadius = 6.0f;
    if (cand.x < kRadius + 2 || cand.x >= w - kRadius - 2 || cand.y < kRadius + 2 || cand.y >= h - kRadius - 2) {
      return false;
    }
    float vals[kSamples];
    float mean = 0.0f;
    for (int k = 0; k < kSamples; ++k) {
      const float ang = static_cast<float>(k) * (2.0f * std::numbers::pi_v<float> / kSamples);
      vals[k] = sample_bilinear(img, w, h, cand.x + kRadius * std::cos(ang), cand.y + kRadius * std::sin(ang));
      mean += vals[k];
    }
    mean /= kSamples;

    float min_v = vals[0], max_v = vals[0];
    for (float v : vals) { min_v = std::min(min_v, v); max_v = std::max(max_v, v); }
    if (max_v - min_v < 22.0f) return false;

    float crossings[8];
    int n_cross = 0;
    for (int k = 0; k < kSamples; ++k) {
      const float v0 = vals[k] - mean;
      const float v1 = vals[(k + 1) % kSamples] - mean;
      if ((v0 <= 0.0f && v1 > 0.0f) || (v0 >= 0.0f && v1 < 0.0f)) {
        const float frac = (std::abs(v1 - v0) > 1e-5f) ? (-v0 / (v1 - v0)) : 0.5f;
        const float ang = (static_cast<float>(k) + std::clamp(frac, 0.0f, 1.0f)) *
                          (2.0f * std::numbers::pi_v<float> / kSamples);
        if (n_cross < 8) crossings[n_cross++] = ang;
      }
    }
    if (n_cross != 4) return false;

    // Opposite crossings (0 vs 2) and (1 vs 3) should be ~pi apart
    auto wrap_pi = [](float a) {
      while (a > std::numbers::pi_v<float>) a -= 2.0f * std::numbers::pi_v<float>;
      while (a < -std::numbers::pi_v<float>) a += 2.0f * std::numbers::pi_v<float>;
      return a;
    };
    const float opp1 = std::abs(std::abs(wrap_pi(crossings[2] - crossings[0])) - std::numbers::pi_v<float>);
    const float opp2 = std::abs(std::abs(wrap_pi(crossings[3] - crossings[1])) - std::numbers::pi_v<float>);
    if (opp1 > 0.42f || opp2 > 0.42f) return false;

    // Average opposite angles for each of the 2 edge lines
    auto avg_axis = [&](float a0, float a1) -> float {
      const float a1_flip = a1 - std::numbers::pi_v<float>;
      const float d = wrap_pi(a1_flip - a0);
      return a0 + 0.5f * d;
    };
    const float th1 = avg_axis(crossings[0], crossings[2]);
    const float th2 = avg_axis(crossings[1], crossings[3]);
    float sep = std::abs(wrap_pi(th2 - th1));
    if (sep > std::numbers::pi_v<float> * 0.5f) sep = std::numbers::pi_v<float> - sep;
    if (sep < 0.35f) return false;  // < 20 deg is too degenerate

    cand.ax1_x = std::cos(th1);
    cand.ax1_y = std::sin(th1);
    cand.ax2_x = std::cos(th2);
    cand.ax2_y = std::sin(th2);
    // Parity: sign of sample halfway between crossings[0] and crossings[1]
    const float mid_ang = crossings[0] + 0.5f * (crossings[1] - crossings[0]);
    const float mid_v = sample_bilinear(img, w, h, cand.x + kRadius * std::cos(mid_ang), cand.y + kRadius * std::sin(mid_ang));
    cand.parity = (mid_v >= mean) ? 1 : -1;
    return true;
  }

  // Verify the midpoint between corner A and corner B lies on a black/white edge
  static bool edge_has_contrast(const uint8_t* img, int w, int h,
                                float x0, float y0, float x1, float y1) noexcept {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::hypot(dx, dy);
    if (len < 6.0f) return false;
    const float nx = -dy / len;
    const float ny = dx / len;
    const float off = std::clamp(len * 0.22f, 2.5f, 8.0f);
    float diff_sum = 0.0f;
    int sign_ok = 0;
    const float ts[3] = {0.32f, 0.50f, 0.68f};
    float first_diff = 0.0f;
    for (int i = 0; i < 3; ++i) {
      const float mx = x0 + dx * ts[i];
      const float my = y0 + dy * ts[i];
      const float vl = sample_bilinear(img, w, h, mx + nx * off, my + ny * off);
      const float vr = sample_bilinear(img, w, h, mx - nx * off, my - ny * off);
      const float d = vl - vr;
      if (i == 0) first_diff = d;
      if (d * first_diff > 0.0f) ++sign_ok;
      diff_sum += std::abs(d);
    }
    return (sign_ok == 3) && (diff_sum / 3.0f > 18.0f);
  }

  static bool detect_single_scale(const uint8_t* gray, int w, int h,
                                  int board_cols, int board_rows,
                                  std::vector<Vec2>& corners_out) {
    // 1) Fast 3x3 Gaussian-like box blur
    std::vector<uint8_t> blur(static_cast<size_t>(w * h));
    for (int y = 1; y < h - 1; ++y) {
      const uint8_t* r0 = gray + (y - 1) * w;
      const uint8_t* r1 = gray + y * w;
      const uint8_t* r2 = gray + (y + 1) * w;
      uint8_t* dst = blur.data() + y * w;
      for (int x = 1; x < w - 1; ++x) {
        const int s = r0[x - 1] + 2 * r0[x] + r0[x + 1] +
                      2 * r1[x - 1] + 4 * r1[x] + 2 * r1[x + 1] +
                      r2[x - 1] + 2 * r2[x] + r2[x + 1];
        dst[x] = static_cast<uint8_t>(s >> 4);
      }
    }

    // 2) ChESS response on 16-point radius-5 Bresenham ring
    static constexpr int kRingDx[16] = { 0,  2,  4,  5,  5,  5,  4,  2,  0, -2, -4, -5, -5, -5, -4, -2};
    static constexpr int kRingDy[16] = {-5, -5, -4, -2,  0,  2,  4,  5,  5,  5,  4,  2,  0, -2, -4, -5};

    std::vector<float> resp(static_cast<size_t>(w * h), 0.0f);
    float max_r = 0.0f;
    for (int y = 7; y < h - 7; ++y) {
      for (int x = 7; x < w - 7; ++x) {
        int p[16];
        int ring_sum = 0;
        for (int k = 0; k < 16; ++k) {
          p[k] = blur[(y + kRingDy[k]) * w + (x + kRingDx[k])];
          ring_sum += p[k];
        }
        int sr = 0;
        for (int k = 0; k < 4; ++k) {
          sr += std::abs((p[k] + p[k + 8]) - (p[k + 4] + p[k + 12]));
        }
        int dr = 0;
        for (int k = 0; k < 8; ++k) {
          dr += std::abs(p[k] - p[k + 8]);
        }
        const int center_sum = blur[y * w + x] + blur[(y - 1) * w + x] + blur[(y + 1) * w + x] +
                               blur[y * w + x - 1] + blur[y * w + x + 1];
        const float mr = std::abs(ring_sum * (1.0f / 16.0f) - center_sum * 0.2f);
        const float r = static_cast<float>(sr - dr) - 16.0f * mr;
        if (r > 0.0f) {
          resp[y * w + x] = r;
          if (r > max_r) max_r = r;
        }
      }
    }

    if (max_r < 80.0f) return false;
    const float thresh = std::max(55.0f, max_r * 0.14f);

    // 3) 9x9 Non-Maximum Suppression
    std::vector<Candidate> cands;
    cands.reserve(256);
    for (int y = 8; y < h - 8; ++y) {
      for (int x = 8; x < w - 8; ++x) {
        const float v = resp[y * w + x];
        if (v < thresh) continue;
        bool is_max = true;
        for (int dy = -4; dy <= 4 && is_max; ++dy) {
          const float* row = resp.data() + (y + dy) * w;
          for (int dx = -4; dx <= 4; ++dx) {
            if (row[x + dx] > v) {
              is_max = false;
              break;
            }
          }
        }
        if (is_max) {
          Candidate c{};
          c.x = static_cast<float>(x);
          c.y = static_cast<float>(y);
          c.score = v;
          cands.push_back(c);
        }
      }
    }

    if (cands.size() < static_cast<size_t>(board_cols * board_rows)) return false;
    if (cands.size() > 260) {
      std::partial_sort(cands.begin(), cands.begin() + 260, cands.end(),
                        [](const Candidate& a, const Candidate& b) { return a.score > b.score; });
      cands.resize(260);
    }

    // 4) Subpixel refinement + checkerboard X-junction axis verification
    std::vector<Candidate> valid;
    valid.reserve(cands.size());
    for (auto& c : cands) {
      refine_subpixel(gray, w, h, c.x, c.y, 4);
      if (extract_axes(blur.data(), w, h, c)) {
        valid.push_back(c);
      }
    }

    const int n_valid = static_cast<int>(valid.size());
    if (n_valid < board_cols * board_rows) return false;

    // 5) Build 4-directional neighbor graph (along +ax1, -ax1, +ax2, -ax2)
    auto find_dir_neighbor = [&](int idx, float dir_x, float dir_y, float min_d, float max_d) -> int {
      const auto& ci = valid[idx];
      int best = -1;
      float best_score = std::numeric_limits<float>::max();
      for (int j = 0; j < n_valid; ++j) {
        if (j == idx) continue;
        const float dx = valid[j].x - ci.x;
        const float dy = valid[j].y - ci.y;
        const float dist = std::hypot(dx, dy);
        if (dist < min_d || dist > max_d) continue;
        const float ux = dx / dist;
        const float uy = dy / dist;
        const float align = ux * dir_x + uy * dir_y;
        if (align < 0.88f) continue;  // within ~28 deg
        // Neighbor must also have an edge axis aligned with (ux, uy)
        const float a1 = std::abs(valid[j].ax1_x * ux + valid[j].ax1_y * uy);
        const float a2 = std::abs(valid[j].ax2_x * ux + valid[j].ax2_y * uy);
        if (std::max(a1, a2) < 0.84f) continue;
        const float cost = dist * (1.5f - align);
        if (cost < best_score) {
          if (edge_has_contrast(blur.data(), w, h, ci.x, ci.y, valid[j].x, valid[j].y)) {
            best_score = cost;
            best = j;
          }
        }
      }
      return best;
    };

    // Sort candidate seeds by ChESS score (top interior corners first)
    std::vector<int> seed_order(n_valid);
    for (int i = 0; i < n_valid; ++i) seed_order[i] = i;
    std::sort(seed_order.begin(), seed_order.end(),
              [&](int a, int b) { return valid[a].score > valid[b].score; });

    const float max_step = static_cast<float>(std::min(w, h)) * 0.28f;
    const int max_seeds = std::min(n_valid, 24);

    // 6) Try growing a clean 2D lattice from top seeds
    for (int si = 0; si < max_seeds; ++si) {
      const int seed = seed_order[si];
      const auto& cs = valid[seed];
      const int n_px = find_dir_neighbor(seed, cs.ax1_x, cs.ax1_y, 8.0f, max_step);
      const int n_py = find_dir_neighbor(seed, cs.ax2_x, cs.ax2_y, 8.0f, max_step);
      if (n_px < 0 || n_py < 0) continue;

      // Ensure right-handed screen basis (ax1 x ax2 > 0)
      const float vx = valid[n_px].x - cs.x, vy = valid[n_px].y - cs.y;
      const float ux = valid[n_py].x - cs.x, uy = valid[n_py].y - cs.y;
      const float step_x = std::hypot(vx, vy);
      const float step_y = std::hypot(ux, uy);
      if (step_x > step_y * 2.2f || step_y > step_x * 2.2f) continue;

      std::map<std::pair<int, int>, int> grid;
      std::vector<uint8_t> used(static_cast<size_t>(n_valid), 0);
      grid[{0, 0}] = seed;
      used[seed] = 1;
      grid[{1, 0}] = n_px;
      used[n_px] = 1;
      if (used[n_py]) continue;
      grid[{0, 1}] = n_py;
      used[n_py] = 1;

      auto find_nearest_unused = [&](float px, float py, float tol, int ref_idx) -> int {
        int best = -1;
        float best_d = tol;
        for (int j = 0; j < n_valid; ++j) {
          if (used[j]) continue;
          const float d = std::hypot(valid[j].x - px, valid[j].y - py);
          if (d < best_d) {
            if (edge_has_contrast(blur.data(), w, h, valid[ref_idx].x, valid[ref_idx].y, valid[j].x, valid[j].y)) {
              best_d = d;
              best = j;
            }
          }
        }
        return best;
      };

      // Iterative parallelogram + linear extrapolation growth
      bool grew = true;
      for (int pass = 0; pass < 30 && grew; ++pass) {
        grew = false;
        std::vector<std::pair<int, int>> frontier;
        for (const auto& [rc, idx] : grid) {
          const int c = rc.first, r = rc.second;
          const int dc[4] = {1, -1, 0, 0};
          const int dr[4] = {0, 0, 1, -1};
          for (int k = 0; k < 4; ++k) {
            const std::pair<int, int> nb{c + dc[k], r + dr[k]};
            if (grid.find(nb) == grid.end()) {
              frontier.push_back(nb);
            }
          }
        }
        std::sort(frontier.begin(), frontier.end());
        frontier.erase(std::unique(frontier.begin(), frontier.end()), frontier.end());

        for (const auto& cell : frontier) {
          const int c = cell.first, r = cell.second;
          if (grid.count(cell)) continue;
          float px = 0.0f, py = 0.0f, local_step = 0.5f * (step_x + step_y);
          int ref_idx = -1;
          bool have_pred = false;

          // 1st priority: parallelogram prediction from 3 corners of an adjacent quad
          const int quad_dirs[4][2] = {{-1, -1}, {1, -1}, {-1, 1}, {1, 1}};
          for (const auto& qd : quad_dirs) {
            auto it_a = grid.find({c + qd[0], r});
            auto it_b = grid.find({c, r + qd[1]});
            auto it_ab = grid.find({c + qd[0], r + qd[1]});
            if (it_a != grid.end() && it_b != grid.end() && it_ab != grid.end()) {
              const auto& A = valid[it_a->second];
              const auto& B = valid[it_b->second];
              const auto& AB = valid[it_ab->second];
              px = A.x + B.x - AB.x;
              py = A.y + B.y - AB.y;
              local_step = 0.5f * (std::hypot(A.x - AB.x, A.y - AB.y) + std::hypot(B.x - AB.x, B.y - AB.y));
              ref_idx = it_a->second;
              have_pred = true;
              break;
            }
          }

          // 2nd priority: 2-point linear extrapolation along row or column
          if (!have_pred) {
            const int lin_dirs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
            for (const auto& ld : lin_dirs) {
              auto it1 = grid.find({c + ld[0], r + ld[1]});
              auto it2 = grid.find({c + 2 * ld[0], r + 2 * ld[1]});
              if (it1 != grid.end() && it2 != grid.end()) {
                const auto& P1 = valid[it1->second];
                const auto& P2 = valid[it2->second];
                px = 2.0f * P1.x - P2.x;
                py = 2.0f * P1.y - P2.y;
                local_step = std::hypot(P1.x - P2.x, P1.y - P2.y);
                ref_idx = it1->second;
                have_pred = true;
                break;
              }
            }
          }

          // 3rd priority: bootstrap (-1, 0) and (0, -1) from initial seed basis
          if (!have_pred && grid.size() < 9) {
            if (c == -1 && r == 0) {
              px = cs.x - vx; py = cs.y - vy; local_step = step_x; ref_idx = seed; have_pred = true;
            } else if (c == 0 && r == -1) {
              px = cs.x - ux; py = cs.y - uy; local_step = step_y; ref_idx = seed; have_pred = true;
            }
          }

          if (!have_pred) continue;
          const int hit = find_nearest_unused(px, py, local_step * 0.36f, ref_idx);
          if (hit >= 0) {
            grid[cell] = hit;
            used[hit] = 1;
            grew = true;
          }
        }
      }

      if (static_cast<int>(grid.size()) < board_cols * board_rows) continue;

      // Extract bounding box and check for complete board_cols x board_rows (or transposed) sub-rectangle
      int min_c = 1e9, max_c = -1e9, min_r = 1e9, max_r = -1e9;
      for (const auto& [rc, idx] : grid) {
        min_c = std::min(min_c, rc.first);
        max_c = std::max(max_c, rc.first);
        min_r = std::min(min_r, rc.second);
        max_r = std::max(max_r, rc.second);
      }

      auto try_extract = [&](int target_c, int target_r, bool transpose) -> bool {
        for (int r0 = min_r; r0 + target_r - 1 <= max_r; ++r0) {
          for (int c0 = min_c; c0 + target_c - 1 <= max_c; ++c0) {
            bool full = true;
            for (int dr = 0; dr < target_r && full; ++dr) {
              for (int dc = 0; dc < target_c; ++dc) {
                if (!grid.count({c0 + dc, r0 + dr})) {
                  full = false;
                  break;
                }
              }
            }
            if (!full) continue;

            std::vector<Vec2> pts;
            pts.reserve(static_cast<size_t>(board_cols * board_rows));
            if (!transpose) {
              for (int dr = 0; dr < board_rows; ++dr)
                for (int dc = 0; dc < board_cols; ++dc) {
                  const auto& v = valid[grid[{c0 + dc, r0 + dr}]];
                  pts.push_back({v.x, v.y});
                }
            } else {
              for (int dc = 0; dc < board_rows; ++dc)
                for (int dr = 0; dr < board_cols; ++dr) {
                  const auto& v = valid[grid[{c0 + dc, r0 + dr}]];
                  pts.push_back({v.x, v.y});
                }
            }

            // Canonicalize orientation: ensure row vector goes roughly left->right and col vector goes top->bottom
            const Vec2& tl = pts[0];
            const Vec2& tr = pts[board_cols - 1];
            const Vec2& bl = pts[(board_rows - 1) * board_cols];
            const float cross = (tr.x - tl.x) * (bl.y - tl.y) - (tr.y - tl.y) * (bl.x - tl.x);
            if (cross < 0.0f) {
              // Flip rows to restore right-handed image orientation
              for (int r = 0; r < board_rows / 2; ++r) {
                for (int c = 0; c < board_cols; ++c) {
                  std::swap(pts[r * board_cols + c], pts[(board_rows - 1 - r) * board_cols + c]);
                }
              }
            }
            if (pts[board_cols - 1].x < pts[0].x) {
              // Rotate 180 degrees so (0,0) is top-left-most
              std::reverse(pts.begin(), pts.end());
            }

            // Planar homography consistency check (rejects false random grids)
            std::vector<Vec2> obj;
            obj.reserve(pts.size());
            for (int r = 0; r < board_rows; ++r)
              for (int c = 0; c < board_cols; ++c)
                obj.push_back({static_cast<float>(c), static_cast<float>(r)});

            Mat3d H{};
            if (!calib_detail::compute_homography(obj, pts, H)) continue;
            double max_err = 0.0;
            for (size_t k = 0; k < pts.size(); ++k) {
              const double denom = H(2, 0) * obj[k].x + H(2, 1) * obj[k].y + H(2, 2);
              const double pu = (H(0, 0) * obj[k].x + H(0, 1) * obj[k].y + H(0, 2)) / denom;
              const double pv = (H(1, 0) * obj[k].x + H(1, 1) * obj[k].y + H(1, 2)) / denom;
              max_err = std::max(max_err, std::hypot(pu - pts[k].x, pv - pts[k].y));
            }
            if (max_err < 12.0) {  // Allows moderate radial lens distortion while killing false grids
              corners_out = std::move(pts);
              return true;
            }
          }
        }
        return false;
      };

      if (try_extract(board_cols, board_rows, false)) return true;
      if (board_cols != board_rows && try_extract(board_rows, board_cols, true)) return true;
    }

    return false;
  }
};

// ---------------------------------------------------------------------------
// Pure C++23 Zhang's Camera Calibration + Schur-Complement Levenberg-Marquardt
// ---------------------------------------------------------------------------
class IntrinsicCalibrator {
 public:
  static constexpr int kDefaultCols = 9;
  static constexpr int kDefaultRows = 6;
  static constexpr int kMinViews = 6;
  static constexpr int kRecommendedViews = 12;

  void reset(int img_w, int img_h, int board_cols = kDefaultCols, int board_rows = kDefaultRows) {
    img_w_ = img_w;
    img_h_ = img_h;
    board_cols_ = board_cols;
    board_rows_ = board_rows;
    views_.clear();
    last_result_ = {};
  }

  // Returns true if candidate corners are sufficiently diverse from already captured views
  bool is_view_diverse(const std::vector<Vec2>& corners, float min_mean_disp_px = 35.0f) const noexcept {
    if (static_cast<int>(corners.size()) != board_cols_ * board_rows_) return false;
    for (const auto& prev : views_) {
      double disp = 0.0;
      for (size_t i = 0; i < corners.size(); ++i) {
        disp += std::hypot(corners[i].x - prev[i].x, corners[i].y - prev[i].y);
      }
      disp /= static_cast<double>(corners.size());
      if (disp < min_mean_disp_px) return false;
    }
    return true;
  }

  bool add_view(const std::vector<Vec2>& corners) {
    if (static_cast<int>(corners.size()) != board_cols_ * board_rows_) return false;
    views_.push_back(corners);
    return true;
  }

  int view_count() const noexcept { return static_cast<int>(views_.size()); }
  int board_cols() const noexcept { return board_cols_; }
  int board_rows() const noexcept { return board_rows_; }
  const std::vector<std::vector<Vec2>>& views() const noexcept { return views_; }
  const IntrinsicCalibrationResult& last_result() const noexcept { return last_result_; }

  // Solves camera intrinsics [fx, fy, cx, cy] + radial distortion [k1, k2] via
  // Zhang's closed-form initialization followed by Schur-complement Levenberg-Marquardt.
  bool solve(IntrinsicCalibrationResult& out, std::string* err_out = nullptr) {
    const int n_views = static_cast<int>(views_.size());
    const int n_pts = board_cols_ * board_rows_;
    if (n_views < kMinViews) {
      if (err_out) *err_out = "Need at least 6 diverse checkerboard views";
      return false;
    }

    std::vector<Vec2> obj_pts;
    obj_pts.reserve(n_pts);
    for (int r = 0; r < board_rows_; ++r) {
      for (int c = 0; c < board_cols_; ++c) {
        obj_pts.push_back({static_cast<float>(c), static_cast<float>(r)});
      }
    }

    // 1) Compute planar homography H_k for every view
    std::vector<Mat3d> Hs(n_views);
    for (int k = 0; k < n_views; ++k) {
      if (!calib_detail::compute_homography(obj_pts, views_[k], Hs[k])) {
        if (err_out) *err_out = "Homography computation failed";
        return false;
      }
    }

    // 2) Zhang's closed-form absolute conic V * b = 0 (6 unknowns: B11, B12, B22, B13, B23, B33)
    auto v_ij = [](const Mat3d& H, int i, int j, double v[6]) {
      v[0] = H(0, i) * H(0, j);
      v[1] = H(0, i) * H(1, j) + H(1, i) * H(0, j);
      v[2] = H(1, i) * H(1, j);
      v[3] = H(2, i) * H(0, j) + H(0, i) * H(2, j);
      v[4] = H(2, i) * H(1, j) + H(1, i) * H(2, j);
      v[5] = H(2, i) * H(2, j);
    };

    double VtV[6][6]{};
    for (int k = 0; k < n_views; ++k) {
      double v12[6], v11[6], v22[6], diff[6];
      v_ij(Hs[k], 0, 1, v12);
      v_ij(Hs[k], 0, 0, v11);
      v_ij(Hs[k], 1, 1, v22);
      for (int i = 0; i < 6; ++i) diff[i] = v11[i] - v22[i];
      for (int a = 0; a < 6; ++a) {
        for (int b = a; b < 6; ++b) {
          VtV[a][b] += v12[a] * v12[b] + diff[a] * diff[b];
        }
      }
    }
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < a; ++b) VtV[a][b] = VtV[b][a];

    double evals[6]{}, evecs[6][6]{};
    calib_detail::symmetric_eigen<6>(VtV, evals, evecs);

    double b[6];
    for (int i = 0; i < 6; ++i) b[i] = evecs[i][0];
    if (b[0] < 0.0) {
      for (double& v : b) v = -v;
    }

    // Extract closed-form fx, fy, cx, cy (with fallback if views are nearly coplanar)
    double intr[6] = {
        img_w_ * 0.85,
        img_w_ * 0.85,
        img_w_ * 0.5,
        img_h_ * 0.5,
        0.0,
        0.0,
    };

    const double denom = b[0] * b[2] - b[1] * b[1];
    if (std::abs(denom) > 1e-18 && b[0] > 1e-18) {
      const double v0 = (b[1] * b[3] - b[0] * b[4]) / denom;
      const double lam = b[5] - (b[3] * b[3] + v0 * (b[1] * b[3] - b[0] * b[4])) / b[0];
      if (lam > 0.0 && lam * b[0] / denom > 0.0) {
        const double alpha = std::sqrt(lam / b[0]);
        const double beta = std::sqrt(lam * b[0] / denom);
        const double gamma = -b[1] * alpha * alpha * beta / lam;
        const double u0 = gamma * v0 / beta - b[3] * alpha * alpha / lam;
        if (std::isfinite(alpha) && std::isfinite(beta) && std::isfinite(u0) && std::isfinite(v0) &&
            alpha > img_w_ * 0.25 && alpha < img_w_ * 4.0 &&
            beta > img_h_ * 0.25 && beta < img_h_ * 4.0 &&
            u0 > 0.1 * img_w_ && u0 < 0.9 * img_w_ &&
            v0 > 0.1 * img_h_ && v0 < 0.9 * img_h_) {
          intr[0] = alpha;
          intr[1] = beta;
          intr[2] = u0;
          intr[3] = v0;
        }
      }
    }

    // 3) Closed-form per-view extrinsics (rvec_k, tvec_k)
    std::vector<std::array<double, 6>> exts(n_views);
    const Mat3d K_inv{{
        1.0 / intr[0], 0.0, -intr[2] / intr[0],
        0.0, 1.0 / intr[1], -intr[3] / intr[1],
        0.0, 0.0, 1.0,
    }};
    for (int k = 0; k < n_views; ++k) {
      const Mat3d KH = matmul3d(K_inv, Hs[k]);
      const double n1 = std::sqrt(KH(0, 0) * KH(0, 0) + KH(1, 0) * KH(1, 0) + KH(2, 0) * KH(2, 0));
      const double n2 = std::sqrt(KH(0, 1) * KH(0, 1) + KH(1, 1) * KH(1, 1) + KH(2, 1) * KH(2, 1));
      double lam = 2.0 / std::max(1e-9, n1 + n2);
      if (KH(2, 2) * lam < 0.0) lam = -lam;  // Ensure board sits in front of camera (tz > 0)

      const Vec3d r1{{KH(0, 0) * lam, KH(1, 0) * lam, KH(2, 0) * lam}};
      const Vec3d r2{{KH(0, 1) * lam, KH(1, 1) * lam, KH(2, 1) * lam}};
      const Vec3d r3{{
          r1[1] * r2[2] - r1[2] * r2[1],
          r1[2] * r2[0] - r1[0] * r2[2],
          r1[0] * r2[1] - r1[1] * r2[0],
      }};
      const Mat3d R_raw{{
          r1[0], r2[0], r3[0],
          r1[1], r2[1], r3[1],
          r1[2], r2[2], r3[2],
      }};
      const Mat3d R = calib_detail::orthonormalize_rot(R_raw);
      const Vec3d rv = calib_detail::mat_to_rodrigues(R);
      exts[k] = {rv[0], rv[1], rv[2], KH(0, 2) * lam, KH(1, 2) * lam, KH(2, 2) * lam};
    }

    // 4) Schur-Complement Levenberg-Marquardt Bundle Adjustment over [fx, fy, cx, cy, k1, k2] + 6*N extrinsics
    auto eval_cost = [&](const double in_intr[6], const std::vector<std::array<double, 6>>& in_exts) -> double {
      double sse = 0.0;
      for (int k = 0; k < n_views; ++k) {
        for (int i = 0; i < n_pts; ++i) {
          double pu, pv;
          calib_detail::project_point(in_intr, in_exts[k].data(), obj_pts[i].x, obj_pts[i].y, pu, pv);
          const double du = pu - views_[k][i].x;
          const double dv = pv - views_[k][i].y;
          sse += du * du + dv * dv;
        }
      }
      return sse;
    };

    double cost = eval_cost(intr, exts);
    double damping = 1e-3;

    for (int iter = 0; iter < 40; ++iter) {
      double U[6][6]{};
      double ga[6]{};
      std::vector<std::array<std::array<double, 6>, 6>> V_list(n_views);
      std::vector<std::array<std::array<double, 6>, 6>> W_list(n_views);
      std::vector<std::array<double, 6>> gb_list(n_views);

      for (int k = 0; k < n_views; ++k) {
        double Vk[6][6]{}, Wk[6][6]{}, gbk[6]{};
        for (int i = 0; i < n_pts; ++i) {
          double u0, v0;
          calib_detail::project_point(intr, exts[k].data(), obj_pts[i].x, obj_pts[i].y, u0, v0);
          const double ru = u0 - views_[k][i].x;
          const double rv = v0 - views_[k][i].y;

          // Finite-difference Jacobians wrt 6 intrinsics (Ja) and 6 extrinsics (Jb)
          double Ja[2][6]{}, Jb[2][6]{};
          for (int p = 0; p < 6; ++p) {
            const double eps = (p < 4) ? 1e-4 : 1e-6;
            double intr_p[6];
            for (int q = 0; q < 6; ++q) intr_p[q] = intr[q];
            intr_p[p] += eps;
            double up, vp;
            calib_detail::project_point(intr_p, exts[k].data(), obj_pts[i].x, obj_pts[i].y, up, vp);
            Ja[0][p] = (up - u0) / eps;
            Ja[1][p] = (vp - v0) / eps;
          }
          for (int p = 0; p < 6; ++p) {
            const double eps = 1e-6;
            double ext_p[6];
            for (int q = 0; q < 6; ++q) ext_p[q] = exts[k][q];
            ext_p[p] += eps;
            double up, vp;
            calib_detail::project_point(intr, ext_p, obj_pts[i].x, obj_pts[i].y, up, vp);
            Jb[0][p] = (up - u0) / eps;
            Jb[1][p] = (vp - v0) / eps;
          }

          for (int a = 0; a < 6; ++a) {
            ga[a] -= Ja[0][a] * ru + Ja[1][a] * rv;
            gbk[a] -= Jb[0][a] * ru + Jb[1][a] * rv;
            for (int b_i = 0; b_i < 6; ++b_i) {
              U[a][b_i] += Ja[0][a] * Ja[0][b_i] + Ja[1][a] * Ja[1][b_i];
              Vk[a][b_i] += Jb[0][a] * Jb[0][b_i] + Jb[1][a] * Jb[1][b_i];
              Wk[a][b_i] += Ja[0][a] * Jb[0][b_i] + Ja[1][a] * Jb[1][b_i];
            }
          }
        }
        for (int a = 0; a < 6; ++a) {
          gb_list[k][a] = gbk[a];
          for (int b_i = 0; b_i < 6; ++b_i) {
            V_list[k][a][b_i] = Vk[a][b_i];
            W_list[k][a][b_i] = Wk[a][b_i];
          }
        }
      }

      // Form Schur complement S = U_damped - sum_k W_k * V_k_damped^{-1} * W_k^T
      double S[6][6]{};
      double rhs[6]{};
      for (int a = 0; a < 6; ++a) {
        rhs[a] = ga[a];
        for (int b_i = 0; b_i < 6; ++b_i) {
          S[a][b_i] = U[a][b_i];
        }
        S[a][a] += damping * std::max(1.0, U[a][a]);
      }

      std::vector<std::array<std::array<double, 6>, 6>> Vinv_list(n_views);
      bool ok_inv = true;
      for (int k = 0; k < n_views; ++k) {
        double Vd[6][6]{}, Vinv[6][6]{};
        for (int a = 0; a < 6; ++a) {
          for (int b_i = 0; b_i < 6; ++b_i) Vd[a][b_i] = V_list[k][a][b_i];
          Vd[a][a] += damping * std::max(1.0, Vd[a][a]);
        }
        if (!calib_detail::invert_matrix<6>(Vd, Vinv)) {
          ok_inv = false;
          break;
        }
        for (int a = 0; a < 6; ++a)
          for (int b_i = 0; b_i < 6; ++b_i) Vinv_list[k][a][b_i] = Vinv[a][b_i];

        // Y = W_k * Vinv (6x6)
        double Y[6][6]{};
        for (int a = 0; a < 6; ++a)
          for (int b_i = 0; b_i < 6; ++b_i)
            for (int c = 0; c < 6; ++c) Y[a][b_i] += W_list[k][a][c] * Vinv[c][b_i];

        for (int a = 0; a < 6; ++a) {
          for (int c = 0; c < 6; ++c) rhs[a] -= Y[a][c] * gb_list[k][c];
          for (int b_i = 0; b_i < 6; ++b_i)
            for (int c = 0; c < 6; ++c) S[a][b_i] -= Y[a][c] * W_list[k][b_i][c];
        }
      }

      double da[6]{};
      if (!ok_inv || !calib_detail::solve_linear<6>(S, rhs, da)) {
        damping *= 10.0;
        if (damping > 1e8) break;
        continue;
      }

      // Back-substitute db_k = Vinv_k * (gb_k - W_k^T * da)
      double cand_intr[6];
      for (int i = 0; i < 6; ++i) cand_intr[i] = intr[i] + da[i];
      std::vector<std::array<double, 6>> cand_exts = exts;
      for (int k = 0; k < n_views; ++k) {
        double tmp[6]{};
        for (int a = 0; a < 6; ++a) {
          tmp[a] = gb_list[k][a];
          for (int c = 0; c < 6; ++c) tmp[a] -= W_list[k][c][a] * da[c];
        }
        for (int a = 0; a < 6; ++a) {
          double db = 0.0;
          for (int c = 0; c < 6; ++c) db += Vinv_list[k][a][c] * tmp[c];
          cand_exts[k][a] += db;
        }
      }

      const double cand_cost = eval_cost(cand_intr, cand_exts);
      if (std::isfinite(cand_cost) && cand_cost < cost && cand_intr[0] > 50.0 && cand_intr[1] > 50.0) {
        const double rel_improv = (cost - cand_cost) / std::max(1e-9, cost);
        for (int i = 0; i < 6; ++i) intr[i] = cand_intr[i];
        exts = std::move(cand_exts);
        cost = cand_cost;
        damping = std::max(1e-6, damping * 0.35);
        if (rel_improv < 1e-8) break;
      } else {
        damping *= 5.0;
        if (damping > 1e8) break;
      }
    }

    const double rmse = std::sqrt(cost / static_cast<double>(n_views * n_pts));
    out = {};
    out.valid = std::isfinite(rmse) && intr[0] > 50.0 && intr[1] > 50.0 && rmse < 15.0;
    out.img_w = img_w_;
    out.img_h = img_h_;
    out.board_cols = board_cols_;
    out.board_rows = board_rows_;
    out.num_views = n_views;
    out.fx = intr[0];
    out.fy = intr[1];
    out.cx = intr[2];
    out.cy = intr[3];
    out.k1 = intr[4];
    out.k2 = intr[5];
    out.reproj_rmse_px = rmse;
    last_result_ = out;
    if (!out.valid && err_out) {
      *err_out = "Calibration did not converge (capture more tilted angles)";
    }
    return out.valid;
  }

 private:
  int img_w_ = 1280;
  int img_h_ = 960;
  int board_cols_ = kDefaultCols;
  int board_rows_ = kDefaultRows;
  std::vector<std::vector<Vec2>> views_;
  IntrinsicCalibrationResult last_result_{};
};

}  // namespace lp
