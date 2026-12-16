#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "camera_math.hpp"
#include "driving_engine.hpp"
#include "live_calibration.hpp"

namespace {

template <typename T>
bool write_bin(const std::string& path, const T* data, size_t count) {
  std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
  if (!ofs.is_open()) return false;
  ofs.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(count * sizeof(T)));
  return ofs.good();
}

template <typename T>
bool read_bin(const std::string& path, std::vector<T>& out) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) return false;
  const auto sz = static_cast<size_t>(ifs.tellg());
  out.resize(sz / sizeof(T));
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(sz));
  return ifs.good();
}

int cmd_math(const std::string& out_dir) {
  // Test multiple Euler rpy calibrations matching stock Python model.py & orientation.py
  const std::vector<lp::Vec3d> rpys = {
      {{0.0, 0.0, 0.0}},
      {{0.015, -0.025, 0.032}},
      {{-0.04, 0.06, -0.05}},
      {{0.02, 0.08, 0.01}},
      {{-0.01, -0.04, 0.025}},
  };

  std::vector<double> rots;
  std::vector<double> roundtrip_eulers;
  std::vector<float> warps_eon;
  std::vector<float> warps_tici;
  std::vector<float> warps_infinix;

  for (const auto& rpy : rpys) {
    const auto R = lp::euler2rot(rpy);
    for (double v : R.v) rots.push_back(v);
    const auto rt = lp::rot2euler(R);
    for (double v : rt.v) roundtrip_eulers.push_back(v);

    const auto w_eon = lp::compute_model_warp_matrix(rpy, lp::kEonFcamIntrinsics, false, 1.0f);
    for (float v : w_eon.v) warps_eon.push_back(v);

    const auto w_tici = lp::compute_model_warp_matrix(rpy, lp::kTiciFcamIntrinsics, false, 1.0f);
    for (float v : w_tici.v) warps_tici.push_back(v);

    const auto w_inf = lp::compute_model_warp_matrix(rpy, lp::kInfinixRoadIntrinsics, false, 1.0f);
    for (float v : w_inf.v) warps_infinix.push_back(v);
  }

  write_bin(out_dir + "/cpp_rots.bin", rots.data(), rots.size());
  write_bin(out_dir + "/cpp_roundtrip_eulers.bin", roundtrip_eulers.data(), roundtrip_eulers.size());
  write_bin(out_dir + "/cpp_warps_eon.bin", warps_eon.data(), warps_eon.size());
  write_bin(out_dir + "/cpp_warps_tici.bin", warps_tici.data(), warps_tici.size());
  write_bin(out_dir + "/cpp_warps_infinix.bin", warps_infinix.data(), warps_infinix.size());

  // Also test LiveCalibrator (C++23 port of selfdrive/locationd/calibrationd.py)
  lp::LiveCalibrator cal;
  std::vector<double> cal_trace;
  for (int i = 0; i < 620; ++i) {
    cal.handle_v_ego(20.0);
    // Synthetic straight highway motion with slight mounting pitch/yaw offset
    const double vx = 20.0 + 0.1 * std::sin(i * 0.05);
    const double vy = 0.28 + 0.02 * std::cos(i * 0.03);
    const double vz = -0.35 + 0.015 * std::sin(i * 0.02);
    cal.handle_cam_odom({{vx, vy, vz}}, {{0.0, 0.0, 0.002}}, {{0.05, 0.02, 0.02}}, 1.24, 0.01);
    const auto r = cal.get_smooth_rpy();
    cal_trace.push_back(r[0]);
    cal_trace.push_back(r[1]);
    cal_trace.push_back(r[2]);
    cal_trace.push_back(static_cast<double>(cal.valid_blocks()));
    cal_trace.push_back(static_cast<double>(cal.cal_perc()));
    cal_trace.push_back(static_cast<double>(static_cast<int>(cal.status())));
  }
  write_bin(out_dir + "/cpp_calib_trace.bin", cal_trace.data(), cal_trace.size());
  return 0;
}

int cmd_infer(const std::string& thneed_path,
              const std::string& cache_dir,
              const std::string& frames_dir,
              const std::string& out_dir,
              int num_frames,
              const std::string& fmt_mode) {
  std::string err;
  lp::DrivingEngine engine;
  const auto t0 = std::chrono::steady_clock::now();
  if (!engine.init_from_file(thneed_path, cache_dir, false, false, &err)) {
    std::cerr << "DrivingEngine init failed: " << err << "\n";
    return 1;
  }
  const double init_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "[C++23] Engine init: " << init_ms << " ms, device=" << engine.cl().device_name
            << ", kernels=" << engine.runner().kernel_count()
            << ", cache_hits=" << engine.runner().cached_program_hits()
            << "/" << engine.runner().program_count() << "\n";

  const int cam_w = lp::kEonRoadWidth;
  const int cam_h = lp::kEonRoadHeight;
  const lp::Vec3d rpy{{0.0, -0.015, 0.01}};
  const lp::Mat3 warp = lp::compute_model_warp_matrix(rpy, lp::kEonFcamIntrinsics, false, 1.0f);
  const lp::ScreenTransform st = lp::compute_screen_transform(
      2436, 1080, cam_w, cam_h, lp::kEonFcamIntrinsics, rpy, true);

  const size_t yuv_bytes = static_cast<size_t>(cam_w) * cam_h * 3 / 2;
  cl_int cl_err = CL_SUCCESS;
  cl_mem yuv_cl = engine.cl().api.clCreateBuffer(
      engine.cl().context, CL_MEM_READ_WRITE, yuv_bytes, nullptr, &cl_err);
  if (cl_err != CL_SUCCESS || !yuv_cl) {
    std::cerr << "clCreateBuffer(yuv) failed\n";
    return 1;
  }

  lp::YuvBufferLayout layout{};
  if (fmt_mode == "nv12") {
    layout = lp::YuvBufferLayout::semi_planar_nv12(cam_w, cam_h);
  } else if (fmt_mode == "nv21") {
    layout = lp::YuvBufferLayout::semi_planar_nv21(cam_w, cam_h);
  } else {
    layout = lp::YuvBufferLayout::planar_i420(cam_w, cam_h);
  }

  std::vector<float> all_outputs;
  std::vector<float> all_lane_probs;
  std::vector<float> last_input_imgs(lp::kModelInputBufSize);
  double total_pre_ms = 0.0;
  double total_inf_ms = 0.0;

  for (int f = 0; f < num_frames; ++f) {
    std::vector<uint8_t> yuv_host;
    const std::string fpath = frames_dir + "/frame_" + std::to_string(f) + "_" + fmt_mode + ".yuv";
    if (!read_bin(fpath, yuv_host) || yuv_host.size() != yuv_bytes) {
      std::cerr << "Failed to read frame: " << fpath << " (got " << yuv_host.size() << " bytes)\n";
      engine.cl().api.clReleaseMemObject(yuv_cl);
      return 1;
    }

    engine.cl().api.clEnqueueWriteBuffer(
        engine.cl().queue, yuv_cl, CL_FALSE, 0, yuv_bytes, yuv_host.data(), 0, nullptr, nullptr);

    lp::ParsedDrivingOutput parsed{};
    lp::StepTimingsMs timings{};
    if (!engine.step_yuv_cl(yuv_cl, layout, warp, parsed, &timings, 0, false, &err)) {
      std::cerr << "step_yuv_cl failed at frame " << f << ": " << err << "\n";
      engine.cl().api.clReleaseMemObject(yuv_cl);
      return 1;
    }

    total_pre_ms += timings.preprocess_ms;
    total_inf_ms += timings.inference_ms;
    for (float v : engine.raw_output()) all_outputs.push_back(v);
    for (float p : parsed.lane_line_probs) all_lane_probs.push_back(p);

    if (f == num_frames - 1) {
      engine.cl().api.clEnqueueReadBuffer(
          engine.cl().queue, engine.input_imgs_cl(), CL_TRUE, 0,
          lp::kModelInputBufSize * sizeof(float), last_input_imgs.data(), 0, nullptr, nullptr);

      // Also dump projected 2D lane-line screen polygons for UI parity check
      const int max_idx = lp::get_path_length_idx(parsed.lane_lines[0], parsed.max_draw_distance);
      std::vector<float> proj_pts;
      for (int li = 0; li < 4; ++li) {
        const auto geom = lp::build_line_ribbon(
            st, parsed.lane_lines[li].x, parsed.lane_lines[li].y, parsed.lane_lines[li].z,
            0.025f * parsed.lane_line_probs[li], 0.0f, max_idx, true);
        proj_pts.push_back(static_cast<float>(geom.polygon.size()));
        for (const auto& pt : geom.polygon) {
          proj_pts.push_back(pt.x);
          proj_pts.push_back(pt.y);
        }
      }
      write_bin(out_dir + "/cpp_proj_lanes_" + fmt_mode + ".bin", proj_pts.data(), proj_pts.size());
    }
  }

  engine.cl().api.clReleaseMemObject(yuv_cl);

  write_bin(out_dir + "/cpp_outputs_" + fmt_mode + ".bin", all_outputs.data(), all_outputs.size());
  write_bin(out_dir + "/cpp_lane_probs_" + fmt_mode + ".bin", all_lane_probs.data(), all_lane_probs.size());
  write_bin(out_dir + "/cpp_last_input_imgs_" + fmt_mode + ".bin", last_input_imgs.data(), last_input_imgs.size());

  std::cout << "[C++23] Ran " << num_frames << " frames (" << fmt_mode << "): avg_pre="
            << (total_pre_ms / num_frames) << " ms, avg_inf=" << (total_inf_ms / num_frames) << " ms\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "Usage:\n"
              << "  test_core_parity math <out_dir>\n"
              << "  test_core_parity infer <thneed_path> <cache_dir> <frames_dir> <out_dir> <num_frames> <i420|nv12|nv21>\n";
    return 1;
  }
  const std::string cmd = argv[1];
  if (cmd == "math") {
    return cmd_math(argv[2]);
  }
  if (cmd == "infer" && argc >= 8) {
    return cmd_infer(argv[2], argv[3], argv[4], argv[5], std::atoi(argv[6]), argv[7]);
  }
  std::cerr << "Invalid arguments\n";
  return 1;
}
