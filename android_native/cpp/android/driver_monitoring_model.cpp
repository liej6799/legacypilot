#include "driver_monitoring_model.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace lp {
namespace {

constexpr int kWidth = DMonitoringModelParser::kModelWidth;
constexpr int kHeight = DMonitoringModelParser::kModelHeight;
constexpr int kPixels = kWidth * kHeight;

using Asset = std::unique_ptr<AAsset, decltype(&AAsset_close)>;

void resize_plane(const uint8_t* source, int src_width, int src_height,
                  const DMonitoringModelParser::Rect& crop, int rotation, bool mirror,
                  uint8_t* output, int stride, int width, int height) {
  auto pixel = [&](int x, int y) {
    x = crop.x + (mirror ? crop.w - 1 - x : x);
    y += crop.y;
    switch (rotation) {
      case 90: return source[(src_height - 1 - x) * src_width + y];
      case 180: return source[(src_height - 1 - y) * src_width + src_width - 1 - x];
      case 270: return source[x * src_width + src_width - 1 - y];
      default: return source[y * src_width + x];
    }
  };

  for (int y = 0; y < height; ++y) {
    const float fy = std::clamp((y + 0.5f) * crop.h / height - 0.5f, 0.0f, static_cast<float>(crop.h - 1));
    const int y0 = static_cast<int>(fy);
    const int y1 = std::min(y0 + 1, crop.h - 1);
    for (int x = 0; x < width; ++x) {
      const float fx = std::clamp((x + 0.5f) * crop.w / width - 0.5f, 0.0f, static_cast<float>(crop.w - 1));
      const int x0 = static_cast<int>(fx);
      const int x1 = std::min(x0 + 1, crop.w - 1);
      const float top = std::lerp(pixel(x0, y0), pixel(x1, y0), fx - x0);
      const float bottom = std::lerp(pixel(x0, y1), pixel(x1, y1), fx - x0);
      output[y * stride + x] = static_cast<uint8_t>(std::lerp(top, bottom, fy - y0) + 0.5f);
    }
  }
}

}  // namespace

std::shared_ptr<const DriverCameraFrame> copy_driver_frame(const CameraFrame& frame, int rotation_degrees) {
  if (frame.width < 2 || frame.height < 2 || frame.width % 2 || frame.height % 2) return {};
  auto result = std::make_shared<DriverCameraFrame>();
  result->width = frame.width;
  result->height = frame.height;
  result->rotation_degrees = rotation_degrees;
  result->frame_id = static_cast<uint32_t>(frame.frame_id);
  result->acquired_ns = frame.acquired_ns;
  result->i420.resize(static_cast<size_t>(frame.width) * frame.height * 3 / 2);
  auto* output = result->i420.data();
  for (int plane = 0; plane < 3; ++plane) {
    uint8_t* data = nullptr;
    int length = 0, row_stride = 0, pixel_stride = 0;
    const int width = plane == 0 ? frame.width : frame.width / 2;
    const int height = plane == 0 ? frame.height : frame.height / 2;
    if (AImage_getPlaneData(frame.image, plane, &data, &length) != AMEDIA_OK || !data ||
        AImage_getPlaneRowStride(frame.image, plane, &row_stride) != AMEDIA_OK ||
        AImage_getPlanePixelStride(frame.image, plane, &pixel_stride) != AMEDIA_OK ||
        row_stride <= 0 || pixel_stride <= 0 ||
        (height - 1) * static_cast<int64_t>(row_stride) + (width - 1) * static_cast<int64_t>(pixel_stride) >= length) {
      return {};
    }
    for (int y = 0; y < height; ++y) {
      if (pixel_stride == 1) {
        std::memcpy(output, data + y * row_stride, width);
      } else {
        for (int x = 0; x < width; ++x) output[x] = data[y * row_stride + x * pixel_stride];
      }
      output += width;
    }
  }
  return result;
}

struct DriverMonitoringModel::Runtime {
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "LP_DMON"};
  Ort::Session session{nullptr};
  Ort::MemoryInfo memory{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
  DMonitoringModelParser parser;
  std::vector<uint8_t> resized = std::vector<uint8_t>(kPixels * 3 / 2, 128);
  std::vector<float> tensor = std::vector<float>(kPixels * 3 / 2);
};

DriverMonitoringModel::DriverMonitoringModel(AAssetManager* assets) : runtime_(std::make_unique<Runtime>()) {
  Asset model(AAssetManager_open(assets, "dmonitoring_model.onnx", AASSET_MODE_BUFFER), AAsset_close);
  if (!model) throw std::runtime_error("Driver monitoring model asset is unavailable");
  const auto* bytes = AAsset_getBuffer(model.get());
  if (!bytes) throw std::runtime_error("Driver monitoring model asset could not be mapped");

  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(2);
  options.SetInterOpNumThreads(1);
  runtime_->session = Ort::Session(runtime_->env, bytes, AAsset_getLength64(model.get()), options);
  std::fill_n(runtime_->resized.begin(), kPixels, uint8_t{16});
}

DriverMonitoringModel::~DriverMonitoringModel() = default;

DriverStateMsg DriverMonitoringModel::evaluate(const DriverCameraFrame& frame, bool is_rhd,
                                               const std::array<float, 3>& calibration) {
  const auto started = std::chrono::steady_clock::now();
  const bool sideways = frame.rotation_degrees == 90 || frame.rotation_degrees == 270;
  const int width = sideways ? frame.height : frame.width;
  const int height = sideways ? frame.width : frame.height;
  auto crop = DMonitoringModelParser::compute_crop_rect(width, height, is_rhd);
  // Keep the chroma crop aligned with the 4:2:0 luma crop.
  crop.x &= ~1;
  crop.y &= ~1;
  crop.w &= ~1;
  crop.h &= ~1;
  if (crop.x < 0 || crop.y < 0 || crop.w == 0 || crop.h == 0 ||
      crop.x + crop.w > width || crop.y + crop.h > height) return {};

  constexpr int source_height = kHeight * 7 / 10;
  constexpr int source_width = (kWidth + source_height / 2) / 2;
  constexpr int top = (kHeight - source_height) / 2;
  const size_t pixels = static_cast<size_t>(frame.width) * frame.height;
  const auto* source = frame.i420.data();
  auto* y = runtime_->resized.data();
  auto* u = y + kPixels;
  auto* v = u + kPixels / 4;
  resize_plane(source, frame.width, frame.height, crop, frame.rotation_degrees, is_rhd,
               y + top * kWidth, kWidth, source_width, source_height);
  const DMonitoringModelParser::Rect chroma{crop.x / 2, crop.y / 2, crop.w / 2, crop.h / 2};
  resize_plane(source + pixels, frame.width / 2, frame.height / 2, chroma, frame.rotation_degrees,
               is_rhd, u + top * kWidth / 4, kWidth / 2, source_width / 2, source_height / 2);
  resize_plane(source + pixels * 5 / 4, frame.width / 2, frame.height / 2, chroma, frame.rotation_degrees,
               is_rhd, v + top * kWidth / 4, kWidth / 2, source_width / 2, source_height / 2);
  runtime_->parser.yuv_to_tensor(y, u, v, runtime_->tensor.data());

  constexpr std::array<int64_t, 4> image_shape{1, 6, kHeight / 2, kWidth / 2};
  constexpr std::array<int64_t, 2> calibration_shape{1, 3};
  auto calib = calibration;
  const std::array<Ort::Value, 2> inputs{
      Ort::Value::CreateTensor(runtime_->memory, runtime_->tensor.data(), runtime_->tensor.size(),
                               image_shape.data(), image_shape.size()),
      Ort::Value::CreateTensor(runtime_->memory, calib.data(), calib.size(),
                               calibration_shape.data(), calibration_shape.size()),
  };
  constexpr std::array<const char*, 2> input_names{"input_img", "calib"};
  constexpr std::array<const char*, 1> output_names{"outputs"};
  const auto outputs = runtime_->session.Run(Ort::RunOptions{nullptr}, input_names.data(), inputs.data(),
                                             inputs.size(), output_names.data(), output_names.size());
  const auto& output = outputs.front();
  if (!output.IsTensor() || output.GetTensorTypeAndShapeInfo().GetElementCount() != 45) {
    throw std::runtime_error("Unexpected driver monitoring model output");
  }

  const auto* raw = output.GetTensorData<float>();
  if (!std::all_of(raw, raw + 45, [](float value) { return std::isfinite(value); })) return {};
  const float elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
  DriverStateMsg state = DMonitoringModelParser::parse_output(raw, frame.frame_id, elapsed);
  state.frame_mono_time_ns = frame.acquired_ns;
  state.is_rhd = is_rhd;
  // The v0.8.14 ONNX export stores scaled regression values and probability logits.
  for (auto& angle : state.face_orientation) angle *= 0.25f;
  for (auto& position : state.face_position) position *= 0.25f;
  for (size_t i = 0; i < state.face_orientation_std.size(); ++i) state.face_orientation_std[i] = std::exp(raw[6 + i]);
  for (size_t i = 0; i < state.face_position_std.size(); ++i) state.face_position_std[i] = std::exp(raw[9 + i]);
  for (auto* probability : {&state.face_prob, &state.left_eye_prob, &state.right_eye_prob, &state.left_blink_prob,
                            &state.right_blink_prob, &state.sunglasses_prob, &state.poor_vision, &state.partial_face,
                            &state.distracted_pose, &state.distracted_eyes, &state.occluded_prob}) {
    *probability = 1.0f / (1.0f + std::exp(-*probability));
  }
  return state;
}

}  // namespace lp
