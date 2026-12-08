#pragma once

#include "common/mat.h"

constexpr int COMMA_TWO_ROAD_WIDTH = 1164;
constexpr int COMMA_TWO_ROAD_HEIGHT = 874;
constexpr mat3 COMMA_TWO_ROAD_INTRINSICS = {{910.0f, 0.0f, COMMA_TWO_ROAD_WIDTH / 2.0f,
                                            0.0f, 910.0f, COMMA_TWO_ROAD_HEIGHT / 2.0f,
                                            0.0f, 0.0f, 1.0f}};

// Infinix X6871 CAMSV at 1164 x 874, measured with the checkerboard at focus DAC 384.
constexpr mat3 INFINIX_ROAD_INTRINSICS = {{795.5601f, 0.0f, 581.4416f,
                                          0.0f, 796.7172f, 427.8513f,
                                          0.0f, 0.0f, 1.0f}};

inline const mat3 &road_camera_intrinsics(int width, int height, const mat3 &default_intrinsics) {
  if (width != COMMA_TWO_ROAD_WIDTH || height != COMMA_TWO_ROAD_HEIGHT) {
    return default_intrinsics;
  }
  // CAMSV is the camera backend on ARM64 Linux outside EON and AGNOS builds.
#if defined(__aarch64__) && defined(__linux__) && !defined(QCOM) && !defined(QCOM2)
  return INFINIX_ROAD_INTRINSICS;
#else
  return COMMA_TWO_ROAD_INTRINSICS;
#endif
}
