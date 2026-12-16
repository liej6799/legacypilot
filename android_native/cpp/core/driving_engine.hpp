#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <unordered_map>

#include "camera_math.hpp"
#include "cl_loader.hpp"
#include "cl_preprocess.hpp"
#include "live_calibration.hpp"
#include "model_output.hpp"
#include "thneed_runner.hpp"

namespace lp {

struct StepTimingsMs {
  double preprocess_ms = 0.0;
  double inference_ms = 0.0;
  double total_ms = 0.0;
};

// Complete zero-copy C++23 driving model engine (no Python, no Java).
// Matches stock openpilot legacy_modeld end-to-end:
//   Camera GPU cl_mem -> warpPerspective + loadyuv -> Thneed FP16 supercombo -> ModelOutput -> Lane lines
class DrivingEngine {
 public:
  bool init_from_file(const std::string& thneed_path,
                      const std::string& cache_dir = {},
                      bool is_rhd = false,
                      bool prefer_gpu = true,
                      std::string* err_out = nullptr) {
    if (!cl_.init(prefer_gpu, err_out)) return false;
    if (!pre_.init(cl_, err_out)) return false;
    if (!runner_.load_from_file(cl_, thneed_path, cache_dir, err_out)) return false;
    return finish_init(is_rhd, err_out);
  }

  bool init_from_memory(std::span<const uint8_t> thneed_bytes,
                        const std::string& cache_dir = {},
                        bool is_rhd = false,
                        bool prefer_gpu = true,
                        std::string* err_out = nullptr) {
    if (!cl_.init(prefer_gpu, err_out)) return false;
    if (!pre_.init(cl_, err_out)) return false;
    if (!runner_.load_from_memory(cl_, thneed_bytes, cache_dir, err_out)) return false;
    return finish_init(is_rhd, err_out);
  }

  void reset_temporal_state() {
    raw_output_.fill(0.0f);
    prev_desire_.fill(0.0f);
    pulse_desire_.fill(0.0f);
    frame_count_ = 0;
  }

  void set_rhd(bool is_rhd) noexcept {
    traffic_convention_.fill(0.0f);
    traffic_convention_[is_rhd ? 1 : 0] = 1.0f;
  }

  // Runs one zero-copy frame from an OpenCL YUV420 buffer (I420 / NV12 / NV21 imported from AHardwareBuffer).
  bool step_yuv_cl(cl_mem src_yuv_cl,
                   const YuvBufferLayout& layout,
                   const Mat3& warp_matrix,
                   ParsedDrivingOutput& parsed_out,
                   StepTimingsMs* timings = nullptr,
                   int desire_idx = 0,
                   bool prepare_only = false,
                   std::string* err_out = nullptr) {
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();

    update_desire(desire_idx);

    if (!pre_.enqueue_yuv(src_yuv_cl, layout, warp_matrix, input_imgs_cl_, true, err_out)) {
      return false;
    }
    const auto t1 = Clock::now();

    if (prepare_only) {
      cl_.api.clFinish(cl_.queue);
      ++frame_count_;
      if (timings) {
        timings->preprocess_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        timings->inference_ms = 0.0;
        timings->total_ms = timings->preprocess_ms;
      }
      return true;
    }

    if (!run_inference(parsed_out, err_out)) return false;
    const auto t2 = Clock::now();

    ++frame_count_;
    if (timings) {
      timings->preprocess_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      timings->inference_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      timings->total_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();
    }
    return true;
  }

  // Zero-copy step when GLES3 already warped External-OES (AFBC) camera frame into a 512x256 RGBA(Y,U,V) AHB.
  bool step_warped_rgba_cl(cl_mem warped_rgba_cl,
                           int row_stride_bytes,
                           ParsedDrivingOutput& parsed_out,
                           StepTimingsMs* timings = nullptr,
                           int desire_idx = 0,
                           std::string* err_out = nullptr) {
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();

    update_desire(desire_idx);

    if (!pre_.enqueue_warped_yuv_rgba(warped_rgba_cl, row_stride_bytes, input_imgs_cl_, true, err_out)) {
      return false;
    }
    const auto t1 = Clock::now();

    if (!run_inference(parsed_out, err_out)) return false;
    const auto t2 = Clock::now();

    ++frame_count_;
    if (timings) {
      timings->preprocess_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      timings->inference_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      timings->total_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();
    }
    return true;
  }

  // Zero-copy step via cl_khr_egl_image (works on BOTH Qualcomm Adreno & ARM Mali!)
  bool step_warped_egl_image_cl(cl_mem warped_egl_image2d_cl,
                                ParsedDrivingOutput& parsed_out,
                                StepTimingsMs* timings = nullptr,
                                int desire_idx = 0,
                                std::string* err_out = nullptr) {
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();

    update_desire(desire_idx);

    if (!pre_.enqueue_warped_yuv_egl_image(warped_egl_image2d_cl, input_imgs_cl_, true, err_out)) {
      return false;
    }
    const auto t1 = Clock::now();

    if (!run_inference(parsed_out, err_out)) return false;
    const auto t2 = Clock::now();

    ++frame_count_;
    if (timings) {
      timings->preprocess_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      timings->inference_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      timings->total_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();
    }
    return true;
  }

  ClDeviceContext& cl() noexcept { return cl_; }
  const ClDeviceContext& cl() const noexcept { return cl_; }
  ThneedRunner& runner() noexcept { return runner_; }
  LiveCalibrator& calibrator() noexcept { return calibrator_; }
  std::span<const float, kNetOutputSize> raw_output() const noexcept { return raw_output_; }
  cl_mem input_imgs_cl() const noexcept { return input_imgs_cl_; }
  uint64_t frame_count() const noexcept { return frame_count_; }

 private:
  bool finish_init(bool is_rhd, std::string* err_out) {
    input_imgs_cl_ = runner_.get_input_clmem("input_imgs");
    if (!input_imgs_cl_) {
      if (err_out) *err_out = "Thneed model missing 'input_imgs' input buffer";
      return false;
    }
    traffic_convention_.fill(0.0f);
    traffic_convention_[is_rhd ? 1 : 0] = 1.0f;
    reset_temporal_state();
    return true;
  }

  void update_desire(int desire_idx) noexcept {
    std::array<float, kDesireLen> desire_in{};
    if (desire_idx >= 0 && desire_idx < kDesireLen) {
      desire_in[desire_idx] = 1.0f;
    }
    for (int i = 1; i < kDesireLen; ++i) {
      if (desire_in[i] - prev_desire_[i] > 0.99f) {
        pulse_desire_[i] = desire_in[i];
      } else {
        pulse_desire_[i] = 0.0f;
      }
      prev_desire_[i] = desire_in[i];
    }
  }

  bool run_inference(ParsedDrivingOutput& parsed_out, std::string* err_out) {
    // Stock legacy_modeld feeds &output[OUTPUT_SIZE] (512 floats) as initial_state
    const std::unordered_map<std::string, const float*> host_inputs = {
        {"input_imgs", nullptr},  // Zero-copy: already populated on GPU by ClPreprocessor!
        {"desire", pulse_desire_.data()},
        {"traffic_convention", traffic_convention_.data()},
        {"initial_state", &raw_output_[kOutputSize]},
    };

    if (!runner_.execute(host_inputs, raw_output_, false, kOutputSize, err_out)) {
      return false;
    }
    parsed_out = parse_model_output(raw_output_);
    return true;
  }

  ClDeviceContext cl_;
  ClPreprocessor pre_;
  ThneedRunner runner_;
  LiveCalibrator calibrator_;

  cl_mem input_imgs_cl_ = nullptr;
  std::array<float, kNetOutputSize> raw_output_{};
  std::array<float, kDesireLen> prev_desire_{};
  std::array<float, kDesireLen> pulse_desire_{};
  std::array<float, kTrafficConventionLen> traffic_convention_{};
  uint64_t frame_count_ = 0;
};

}  // namespace lp
