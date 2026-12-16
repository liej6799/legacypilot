// Extensive C++23 parity test runner — builds identically for BOTH Ubuntu x86_64 AND Android arm64-v8a!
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

int cmd_orient(const std::string& in_eulers_path, const std::string& out_path) {
  std::vector<double> eulers;
  if (!read_bin(in_eulers_path, eulers)) return 2;
  const size_t n = eulers.size() / 3;
  std::vector<double> out_rots;
  std::vector<double> out_rt;
  out_rots.reserve(n * 9);
  out_rt.reserve(n * 3);

  for (size_t i = 0; i < n; ++i) {
    const lp::Vec3d e{{eulers[i * 3 + 0], eulers[i * 3 + 1], eulers[i * 3 + 2]}};
    const auto R = lp::euler2rot(e);
    for (double v : R.v) out_rots.push_back(v);
    const auto rt = lp::rot2euler(R);
    for (double v : rt.v) out_rt.push_back(v);
  }

  std::ofstream ofs(out_path, std::ios::binary | std::ios::trunc);
  ofs.write(reinterpret_cast<const char*>(out_rots.data()), static_cast<std::streamsize>(out_rots.size() * sizeof(double)));
  ofs.write(reinterpret_cast<const char*>(out_rt.data()), static_cast<std::streamsize>(out_rt.size() * sizeof(double)));
  return ofs.good() ? 0 : 3;
}

// Runs 4 comprehensive LiveCalibrator scenarios from a binary stimulus stream:
// each step is 10 doubles: [v_ego, tx, ty, tz, rx, ry, rz, std_x, std_y, std_z]
int cmd_calib(const std::string& in_stim_path, const std::string& out_trace_path) {
  std::vector<double> stim;
  if (!read_bin(in_stim_path, stim)) return 2;
  const size_t steps = stim.size() / 10;

  lp::LiveCalibrator cal;
  std::vector<double> trace;
  trace.reserve(steps * 6);
  for (size_t i = 0; i < steps; ++i) {
    const double* s = &stim[i * 10];
    cal.handle_v_ego(s[0]);
    cal.handle_cam_odom({{s[1], s[2], s[3]}}, {{s[4], s[5], s[6]}}, {{s[7], s[8], s[9]}}, 1.24, 0.01);
    const auto r = cal.get_smooth_rpy();
    trace.push_back(r[0]);
    trace.push_back(r[1]);
    trace.push_back(r[2]);
    trace.push_back(static_cast<double>(cal.valid_blocks()));
    trace.push_back(static_cast<double>(cal.cal_perc()));
    trace.push_back(static_cast<double>(static_cast<int>(cal.status())));
  }
  return write_bin(out_trace_path, trace.data(), trace.size()) ? 0 : 3;
}

// Runs one multi-frame driving scenario on OpenCL GPU (Adreno 710 or PC PoCL).
// Supports both direct YUV420 (i420/nv21) AND pre-warped 512x256 RGBA (exact GLES3 kWarpFs output)!
struct ScenarioHeader {
  int32_t num_frames;
  int32_t cam_w;
  int32_t cam_h;
  int32_t is_rhd;
  int32_t input_mode;  // 0 = planar I420, 1 = semi-planar NV21, 2 = warped 512x256 RGBA(Y,U,V)
  float fx, fy, cx, cy;
  double roll, pitch, yaw;
};

int cmd_scenario(const std::string& thneed_path,
                 const std::string& cache_dir,
                 const std::string& scenario_dir,
                 const std::string& out_dir) {
  std::vector<uint8_t> hdr_bytes;
  if (!read_bin(scenario_dir + "/header.bin", hdr_bytes) || hdr_bytes.size() < sizeof(ScenarioHeader)) {
    std::cerr << "Failed reading header.bin\n";
    return 1;
  }
  ScenarioHeader hdr{};
  std::memcpy(&hdr, hdr_bytes.data(), sizeof(ScenarioHeader));

  std::vector<int32_t> desires;
  if (!read_bin(scenario_dir + "/desires.bin", desires) || static_cast<int32_t>(desires.size()) < hdr.num_frames) {
    desires.assign(hdr.num_frames, 0);
  }

  std::string err;
  lp::DrivingEngine engine;
  const auto t0 = std::chrono::steady_clock::now();
  if (!engine.init_from_file(thneed_path, cache_dir, hdr.is_rhd != 0, true, &err)) {
    std::cerr << "Engine init failed: " << err << "\n";
    return 1;
  }
  const double init_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  const lp::Mat3 K{{hdr.fx, 0.0f, hdr.cx, 0.0f, hdr.fy, hdr.cy, 0.0f, 0.0f, 1.0f}};
  const lp::Vec3d rpy{{hdr.roll, hdr.pitch, hdr.yaw}};
  const lp::Mat3 warp = lp::compute_model_warp_matrix(rpy, K, false, 1.0f);
  const lp::ScreenTransform st = lp::compute_screen_transform(2590, 1220, hdr.cam_w, hdr.cam_h, K, rpy, true);

  const size_t frame_bytes = (hdr.input_mode == 2)
                                 ? (static_cast<size_t>(lp::kModelWidth) * lp::kModelHeight * 4)
                                 : (static_cast<size_t>(hdr.cam_w) * hdr.cam_h * 3 / 2);

  cl_int cl_err = CL_SUCCESS;
  cl_mem src_cl = engine.cl().api.clCreateBuffer(
      engine.cl().context, CL_MEM_READ_WRITE, frame_bytes, nullptr, &cl_err);
  if (cl_err != CL_SUCCESS || !src_cl) {
    std::cerr << "clCreateBuffer failed\n";
    return 1;
  }

  const lp::YuvBufferLayout layout = (hdr.input_mode == 1)
                                         ? lp::YuvBufferLayout::semi_planar_nv21(hdr.cam_w, hdr.cam_h)
                                         : lp::YuvBufferLayout::planar_i420(hdr.cam_w, hdr.cam_h);

  std::vector<float> all_outputs;
  all_outputs.reserve(static_cast<size_t>(hdr.num_frames) * lp::kNetOutputSize);
  std::vector<float> last_input_imgs(lp::kModelInputBufSize);
  std::vector<float> proj_lanes_flat;

  double sum_pre = 0.0, sum_inf = 0.0;
  for (int f = 0; f < hdr.num_frames; ++f) {
    std::vector<uint8_t> frame_host;
    if (!read_bin(scenario_dir + "/frame_" + std::to_string(f) + ".bin", frame_host) ||
        frame_host.size() != frame_bytes) {
      std::cerr << "Failed reading frame " << f << "\n";
      engine.cl().api.clReleaseMemObject(src_cl);
      return 1;
    }

    engine.cl().api.clEnqueueWriteBuffer(
        engine.cl().queue, src_cl, CL_FALSE, 0, frame_bytes, frame_host.data(), 0, nullptr, nullptr);

    lp::ParsedDrivingOutput parsed{};
    lp::StepTimingsMs t{};
    bool ok = false;
    if (hdr.input_mode == 2) {
      ok = engine.step_warped_rgba_cl(src_cl, lp::kModelWidth * 4, parsed, &t, desires[f], &err);
    } else {
      ok = engine.step_yuv_cl(src_cl, layout, warp, parsed, &t, desires[f], false, &err);
    }
    if (!ok) {
      std::cerr << "Inference failed at frame " << f << ": " << err << "\n";
      engine.cl().api.clReleaseMemObject(src_cl);
      return 1;
    }
    sum_pre += t.preprocess_ms;
    sum_inf += t.inference_ms;

    for (float v : engine.raw_output()) all_outputs.push_back(v);

    if (f == hdr.num_frames - 1) {
      engine.cl().api.clEnqueueReadBuffer(
          engine.cl().queue, engine.input_imgs_cl(), CL_TRUE, 0,
          lp::kModelInputBufSize * sizeof(float), last_input_imgs.data(), 0, nullptr, nullptr);

      const int max_idx = lp::get_path_length_idx(parsed.lane_lines[0], parsed.max_draw_distance);
      for (int li = 0; li < 4; ++li) {
        const auto geom = lp::build_line_ribbon(
            st, parsed.lane_lines[li].x, parsed.lane_lines[li].y, parsed.lane_lines[li].z,
            0.025f * parsed.lane_line_probs[li], 0.0f, max_idx, true);
        proj_lanes_flat.push_back(static_cast<float>(geom.polygon.size()));
        for (const auto& pt : geom.polygon) {
          proj_lanes_flat.push_back(pt.x);
          proj_lanes_flat.push_back(pt.y);
        }
      }
    }
  }

  engine.cl().api.clReleaseMemObject(src_cl);
  write_bin(out_dir + "/outputs.bin", all_outputs.data(), all_outputs.size());
  write_bin(out_dir + "/last_input_imgs.bin", last_input_imgs.data(), last_input_imgs.size());
  write_bin(out_dir + "/proj_lanes.bin", proj_lanes_flat.data(), proj_lanes_flat.size());

  std::cout << "[MOBILE_GPU] dev=" << engine.cl().device_name
            << " init=" << init_ms << "ms frames=" << hdr.num_frames
            << " avg_pre=" << (sum_pre / hdr.num_frames) << "ms"
            << " avg_inf=" << (sum_inf / hdr.num_frames) << "ms\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 1;
  const std::string cmd = argv[1];
  if (cmd == "orient" && argc >= 4) return cmd_orient(argv[2], argv[3]);
  if (cmd == "calib" && argc >= 4) return cmd_calib(argv[2], argv[3]);
  if (cmd == "scenario" && argc >= 6) return cmd_scenario(argv[2], argv[3], argv[4], argv[5]);
  return 1;
}
