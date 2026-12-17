#pragma once

#include <deque>
#include <memory>

#include <media/NdkMediaCodec.h>

#include "gl_renderer.hpp"
#include "service_bus.hpp"

namespace lp {

class RoadEncoder {
 public:
  RoadEncoder(int width, int height, int fps);

  void submit(AHardwareBuffer* frame, uint64_t frame_id, int64_t timestamp_eof_ns);
  void drain(TopicChannel<RoadEncodeMsg>& output);
  void finish(TopicChannel<RoadEncodeMsg>& output);

  bool matches(int width, int height) const { return source_width_ == width && source_height_ == height; }

 private:
  struct InputFrame {
    int64_t presentation_time_us;
    int64_t timestamp_eof_ns;
    uint64_t frame_id;
  };

  enum class OutputStatus { Again, Progress, End };
  OutputStatus read_output(TopicChannel<RoadEncodeMsg>& output, int64_t timeout_us);

  std::unique_ptr<AMediaCodec, decltype(&AMediaCodec_delete)> codec_{nullptr, AMediaCodec_delete};
  std::unique_ptr<ANativeWindow, decltype(&ANativeWindow_release)> window_{nullptr, ANativeWindow_release};
  GlRenderer renderer_;
  std::deque<InputFrame> input_frames_;
  std::vector<uint8_t> parameter_sets_;
  uint64_t stream_id_;
  uint32_t packet_index_ = 0;
  int source_width_;
  int source_height_;
  int64_t last_timestamp_ns_ = 0;
};

}  // namespace lp
