#pragma once

#include "common/mat.h"

constexpr int COMMA_TWO_ROAD_WIDTH = 1164;
constexpr int COMMA_TWO_ROAD_HEIGHT = 874;
constexpr mat3 COMMA_TWO_ROAD_INTRINSICS = {{910.0f, 0.0f, COMMA_TWO_ROAD_WIDTH / 2.0f,
                                            0.0f, 910.0f, COMMA_TWO_ROAD_HEIGHT / 2.0f,
                                            0.0f, 0.0f, 1.0f}};

inline const mat3 &road_camera_intrinsics(int width, int height, const mat3 &default_intrinsics) {
  return width == COMMA_TWO_ROAD_WIDTH && height == COMMA_TWO_ROAD_HEIGHT
         ? COMMA_TWO_ROAD_INTRINSICS : default_intrinsics;
}
