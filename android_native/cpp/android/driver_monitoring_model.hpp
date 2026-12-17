#pragma once

#include <android/asset_manager.h>

#include <memory>

#include "../core/dmonitoring_service.hpp"
#include "camera_ndk.hpp"

namespace lp {

struct DriverCameraFrame {
  std::vector<uint8_t> i420;
  int width = 0;
  int height = 0;
  int rotation_degrees = 0;
  uint32_t frame_id = 0;
  int64_t acquired_ns = 0;
};

std::shared_ptr<const DriverCameraFrame> copy_driver_frame(const CameraFrame& frame, int rotation_degrees);

class DriverMonitoringModel {
 public:
  explicit DriverMonitoringModel(AAssetManager* assets);
  ~DriverMonitoringModel();

  DriverStateMsg evaluate(const DriverCameraFrame& frame, bool is_rhd,
                          const std::array<float, 3>& calibration);

 private:
  struct Runtime;
  std::unique_ptr<Runtime> runtime_;
};

}  // namespace lp
