#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <vector>

#include "../cpp/core/intrinsic_calibrator.hpp"
#include "../cpp/core/live_calibration.hpp"

namespace {

// Render an anti-aliased synthetic 9x6 inner-corner (10x7 square) checkerboard with exact
// pinhole projection + radial distortion (k1, k2) + slight Gaussian sensor noise.
std::vector<uint8_t> render_checkerboard(int w, int h,
                                         int board_cols, int board_rows,
                                         const double intr[6],
                                         const double ext[6],
                                         double noise_std,
                                         std::mt19937& rng) {
  std::vector<uint8_t> img(static_cast<size_t>(w * h), 140);
  const lp::Mat3d R = lp::calib_detail::rodrigues_to_mat({{ext[0], ext[1], ext[2]}});
  // Plane normal in camera coords is R * [0, 0, 1]^T; plane point is tvec
  const double nx = R(0, 2), ny = R(1, 2), nz = R(2, 2);
  const double tx = ext[3], ty = ext[4], tz = ext[5];
  const double d_plane = nx * tx + ny * ty + nz * tz;

  std::normal_distribution<double> nd(0.0, noise_std);

  // 2x2 supersampling for realistic anti-aliased checkerboard edges
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double acc = 0.0;
      for (int sy = 0; sy < 2; ++sy) {
        for (int sx = 0; sx < 2; ++sx) {
          const double u = x + 0.25 + 0.5 * sx;
          const double v = y + 0.25 + 0.5 * sy;
          // Invert distortion iteratively (3 fixed-point steps)
          const double xd = (u - intr[2]) / intr[0];
          const double yd = (v - intr[3]) / intr[1];
          double xn = xd, yn = yd;
          for (int it = 0; it < 5; ++it) {
            const double r2 = xn * xn + yn * yn;
            const double rad = 1.0 + intr[4] * r2 + intr[5] * r2 * r2;
            xn = xd / rad;
            yn = yd / rad;
          }
          // Ray in camera frame: s * [xn, yn, 1]^T hits plane n . p = d_plane
          const double denom = nx * xn + ny * yn + nz;
          if (denom <= 1e-6) {
            acc += 130.0;
            continue;
          }
          const double s = d_plane / denom;
          if (s <= 0.1) {
            acc += 130.0;
            continue;
          }
          const double px = s * xn - tx;
          const double py = s * yn - ty;
          const double pz = s - tz;
          // Board local coords: X = r1 . (p - t), Y = r2 . (p - t)
          const double X = R(0, 0) * px + R(1, 0) * py + R(2, 0) * pz;
          const double Y = R(0, 1) * px + R(1, 1) * py + R(2, 1) * pz;
          // Board squares span [-1 .. board_cols] x [-1 .. board_rows] with white border around it
          if (X >= -1.6 && X <= board_cols + 0.6 && Y >= -1.6 && Y <= board_rows + 0.6) {
            if (X >= -1.0 && X <= board_cols && Y >= -1.0 && Y <= board_rows) {
              const int cx = static_cast<int>(std::floor(X));
              const int cy = static_cast<int>(std::floor(Y));
              const bool dark = (((cx + cy) & 1) == 0);
              acc += dark ? 24.0 : 234.0;
            } else {
              acc += 238.0;  // white margin around checkerboard
            }
          } else {
            acc += 125.0;  // neutral background
          }
        }
      }
      const double val = std::clamp(acc * 0.25 + nd(rng), 0.0, 255.0);
      img[y * w + x] = static_cast<uint8_t>(std::lround(val));
    }
  }
  return img;
}

}  // namespace

int main() {
  // -------------------------------------------------------------------------
  // Test 1: Checkerboard Detector + Zhang + Schur-Complement LM Accuracy
  // -------------------------------------------------------------------------
  constexpr int kDetW = 640;
  constexpr int kDetH = 480;
  constexpr int kFullW = 1280;
  constexpr int kFullH = 960;
  constexpr int kCols = 9;
  constexpr int kRows = 6;

  // Ground-truth intrinsics at 640x480 (equivalent to POCO X6 5G 1280x960 scaled by 0.5)
  const double gt_intr_det[6] = {
      478.5, 481.2, 316.4, 244.8, -0.11, 0.045
  };
  const double gt_intr_full[6] = {
      gt_intr_det[0] * 2.0, gt_intr_det[1] * 2.0,
      gt_intr_det[2] * 2.0, gt_intr_det[3] * 2.0,
      gt_intr_det[4], gt_intr_det[5]
  };

  // 12 diverse tilted/rotated/translated views covering all 4 quadrants + center
  const double poses[12][6] = {
      { 0.05,  0.04,  0.02, -4.0, -2.5, 13.5},
      { 0.32, -0.22,  0.08, -4.5, -2.8, 14.0},
      {-0.30,  0.26, -0.10, -3.5, -2.2, 13.8},
      { 0.28,  0.28,  0.15, -5.2, -3.2, 15.0},
      {-0.26, -0.30, -0.14, -2.8, -1.8, 14.5},
      { 0.40,  0.05, -0.22, -4.2, -2.6, 14.2},
      {-0.38, -0.06,  0.20, -3.8, -2.4, 13.2},
      { 0.06,  0.42,  0.12, -4.8, -2.0, 14.8},
      {-0.08, -0.40, -0.18, -3.2, -3.0, 14.4},
      { 0.22, -0.32,  0.25, -4.0, -2.5, 12.6},
      {-0.24,  0.34, -0.24, -4.3, -2.3, 15.6},
      { 0.14,  0.18, -0.35, -3.9, -2.7, 13.6},
  };

  std::mt19937 rng(42);
  lp::IntrinsicCalibrator calib;
  calib.reset(kFullW, kFullH, kCols, kRows);

  int detected = 0;
  double max_corner_err = 0.0;
  double sum_corner_err = 0.0;
  int total_corners = 0;

  for (int k = 0; k < 12; ++k) {
    auto img = render_checkerboard(kDetW, kDetH, kCols, kRows, gt_intr_det, poses[k], 1.5, rng);
    std::vector<lp::Vec2> corners;
    const bool ok = lp::CheckerboardDetector::detect(img.data(), kDetW, kDetH, kCols, kRows, corners);
    if (!ok) {
      std::printf("  View %2d: FAILED to detect %dx%d checkerboard!\n", k, kCols, kRows);
      continue;
    }
    ++detected;

    // Verify detected subpixel corners against exact projected ground truth (either normal or 180-deg rotated)
    auto err_for_order = [&](bool rev) {
      double e = 0.0;
      for (int r = 0; r < kRows; ++r) {
        for (int c = 0; c < kCols; ++c) {
          const int idx = rev ? ((kRows * kCols - 1) - (r * kCols + c)) : (r * kCols + c);
          double gu, gv;
          lp::calib_detail::project_point(gt_intr_det, poses[k], c, r, gu, gv);
          e += std::hypot(corners[idx].x - gu, corners[idx].y - gv);
        }
      }
      return e / static_cast<double>(kCols * kRows);
    };
    const double e_fwd = err_for_order(false);
    const double e_rev = err_for_order(true);
    const double mean_e = std::min(e_fwd, e_rev);
    max_corner_err = std::max(max_corner_err, mean_e);
    sum_corner_err += mean_e;
    ++total_corners;

    // Scale corners to full resolution (1280x960) and feed calibrator
    for (auto& p : corners) {
      p.x *= 2.0f;
      p.y *= 2.0f;
    }
    calib.add_view(corners);
  }

  std::printf("Checkerboard detection: %d / 12 views, avg corner err = %.3f px, max view err = %.3f px\n",
              detected, total_corners ? (sum_corner_err / total_corners) : 999.0, max_corner_err);

  lp::IntrinsicCalibrationResult res{};
  std::string err;
  if (!calib.solve(res, &err)) {
    std::printf("FAIL: IntrinsicCalibrator::solve failed: %s\n", err.c_str());
    return 1;
  }

  const double fx_err_pct = 100.0 * std::abs(res.fx - gt_intr_full[0]) / gt_intr_full[0];
  const double fy_err_pct = 100.0 * std::abs(res.fy - gt_intr_full[1]) / gt_intr_full[1];
  const double cx_err_px = std::abs(res.cx - gt_intr_full[2]);
  const double cy_err_px = std::abs(res.cy - gt_intr_full[3]);

  std::printf("Solved Intrinsics (1280x960):\n");
  std::printf("  GT:     fx=%.2f fy=%.2f cx=%.2f cy=%.2f k1=%.4f k2=%.4f\n",
              gt_intr_full[0], gt_intr_full[1], gt_intr_full[2], gt_intr_full[3], gt_intr_full[4], gt_intr_full[5]);
  std::printf("  Solved: fx=%.2f fy=%.2f cx=%.2f cy=%.2f k1=%.4f k2=%.4f  reproj_rmse=%.3f px\n",
              res.fx, res.fy, res.cx, res.cy, res.k1, res.k2, res.reproj_rmse_px);
  std::printf("  Errors: fx=%.2f%% fy=%.2f%% cx=%.2fpx cy=%.2fpx\n",
              fx_err_pct, fy_err_pct, cx_err_px, cy_err_px);

  // Test save/load roundtrip
  const std::string tmp_cal = "/tmp/test_intrinsics.cfg";
  if (!res.save_to_file(tmp_cal)) {
    std::printf("FAIL: save_to_file failed\n");
    return 1;
  }
  lp::IntrinsicCalibrationResult loaded{};
  if (!loaded.load_from_file(tmp_cal) || std::abs(loaded.fx - res.fx) > 1e-6) {
    std::printf("FAIL: load_from_file mismatch\n");
    return 1;
  }

  // Test LiveCalibrator persistence roundtrip + snapshot
  lp::LiveCalibrator lc;
  for (int i = 0; i < 550; ++i) {
    lc.handle_v_ego(20.0);
    lc.handle_cam_odom({{20.0, 0.3, -0.4}}, {{0.0, 0.0, 0.002}}, {{0.01, 0.01, 0.01}}, 1.25, 0.01, {{0.001, -0.002, 0.003}});
  }
  const auto snap = lc.snapshot();
  std::printf("LiveCalibrator snapshot: status=%s perc=%d%% blocks=%d rpy=[%.5f,%.5f,%.5f] h=%.3f\n",
              lp::LiveCalibrator::status_name(snap.status), snap.cal_perc, snap.valid_blocks,
              snap.smooth_rpy[0], snap.smooth_rpy[1], snap.smooth_rpy[2], snap.height);

  const std::string tmp_lc = "/tmp/test_live_calib.cfg";
  lc.save_to_file(tmp_lc);
  lp::LiveCalibrator lc2;
  lc2.load_from_file(tmp_lc);
  if (lc2.valid_blocks() != lc.valid_blocks() ||
      std::abs(lc2.get_smooth_rpy()[1] - lc.get_smooth_rpy()[1]) > 1e-12) {
    std::printf("FAIL: LiveCalibrator save/load roundtrip mismatch\n");
    return 1;
  }

  if (detected < 11 || fx_err_pct > 1.5 || fy_err_pct > 1.5 || cx_err_px > 5.0 || cy_err_px > 5.0 || res.reproj_rmse_px > 1.0) {
    std::printf("FAIL: Accuracy threshold exceeded!\n");
    return 1;
  }
  std::printf("ALL CHECKERBOARD + ZHANG + LIVECALIBRATOR TESTS PASSED!\n");
  return 0;
}
