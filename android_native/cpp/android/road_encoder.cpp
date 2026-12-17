#include "road_encoder.hpp"

#include <algorithm>
#include <chrono>
#include <span>
#include <stdexcept>

namespace lp {
namespace {

constexpr char kMime[] = "video/hevc";
constexpr int32_t kColorFormatSurface = 0x7f000789;
constexpr int32_t kRoadBitrate = 5'000'000;
constexpr size_t kMaxPendingFrames = 128;

void check_codec(media_status_t status, const char* operation) {
  if (status != AMEDIA_OK) {
    throw std::runtime_error(std::string(operation) + ": " + std::to_string(status));
  }
}

std::vector<uint8_t> annex_b(std::span<const uint8_t> data) {
  const bool start_code = data.size() >= 4 && data[0] == 0 && data[1] == 0 &&
                          (data[2] == 1 || (data[2] == 0 && data[3] == 1));
  if (start_code) return {data.begin(), data.end()};

  std::vector<uint8_t> result;
  while (data.size() >= 4) {
    const size_t length = (static_cast<uint32_t>(data[0]) << 24) |
                          (static_cast<uint32_t>(data[1]) << 16) |
                          (static_cast<uint32_t>(data[2]) << 8) | data[3];
    data = data.subspan(4);
    if (length < 2 || length > data.size()) return {};
    result.insert(result.end(), {0, 0, 0, 1});
    result.insert(result.end(), data.begin(), data.begin() + length);
    data = data.subspan(length);
  }
  if (!data.empty()) return {};
  return result;
}

struct OutputBuffer {
  AMediaCodec* codec;
  size_t index;
  ~OutputBuffer() { AMediaCodec_releaseOutputBuffer(codec, index, false); }
};

}  // namespace

RoadEncoder::RoadEncoder(int width, int height, int fps)
    : codec_(AMediaCodec_createEncoderByType(kMime), AMediaCodec_delete),
      stream_id_(monotonic_time_ns()),
      source_width_(width),
      source_height_(height) {
  if (!codec_) throw std::runtime_error("HEVC encoder is unavailable");
  std::unique_ptr<AMediaFormat, decltype(&AMediaFormat_delete)> format(AMediaFormat_new(), AMediaFormat_delete);
  if (!format) throw std::runtime_error("could not allocate HEVC format");

  AMediaFormat_setString(format.get(), AMEDIAFORMAT_KEY_MIME, kMime);
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_WIDTH, std::max(16, width & ~15));
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_HEIGHT, std::max(16, height & ~15));
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_FRAME_RATE, std::max(1, fps));
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_COLOR_FORMAT, kColorFormatSurface);
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_BIT_RATE, kRoadBitrate);
  AMediaFormat_setInt32(format.get(), AMEDIAFORMAT_KEY_I_FRAME_INTERVAL, 1);
  AMediaFormat_setInt32(format.get(), "max-bframes", 0);

  check_codec(AMediaCodec_configure(codec_.get(), format.get(), nullptr, nullptr, AMEDIACODEC_CONFIGURE_FLAG_ENCODE),
              "configure HEVC encoder");

  ANativeWindow* surface = nullptr;
  check_codec(AMediaCodec_createInputSurface(codec_.get(), &surface), "create HEVC input surface");
  window_.reset(surface);
  check_codec(AMediaCodec_start(codec_.get()), "start HEVC encoder");

  std::string error;
  if (!renderer_.init_egl(window_.get(), &error, true)) {
    throw std::runtime_error("setup HEVC EGL surface: " + error);
  }
}

void RoadEncoder::submit(AHardwareBuffer* frame, uint64_t frame_id, int64_t timestamp_eof_ns) {
  if (!renderer_.bind_camera_ahb(frame)) throw std::runtime_error("could not import road frame into encoder EGL context");
  renderer_.render_camera_only(0, 0, renderer_.width(), renderer_.height(), ScreenTransform{});

  const int64_t timestamp_ns = std::max(timestamp_eof_ns, last_timestamp_ns_ + 1000);
  const bool swapped = renderer_.swap_recording_buffer(timestamp_ns);
  renderer_.release_camera_ahb();
  if (!swapped) throw std::runtime_error("could not submit road frame to encoder");

  last_timestamp_ns_ = timestamp_ns;
  input_frames_.push_back({timestamp_ns / 1000, timestamp_eof_ns, frame_id});
  if (input_frames_.size() > kMaxPendingFrames) input_frames_.pop_front();
}

void RoadEncoder::drain(TopicChannel<RoadEncodeMsg>& output) {
  // Bound each call to keep the supervisor able to stop the service.
  for (int i = 0; i < 16; ++i) {
    if (read_output(output, 0) != OutputStatus::Progress) break;
  }
}

void RoadEncoder::finish(TopicChannel<RoadEncodeMsg>& output) {
  if (AMediaCodec_signalEndOfInputStream(codec_.get()) != AMEDIA_OK) return;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
  while (std::chrono::steady_clock::now() < deadline) {
    if (read_output(output, 10'000) == OutputStatus::End) return;
  }
}

RoadEncoder::OutputStatus RoadEncoder::read_output(TopicChannel<RoadEncodeMsg>& output, int64_t timeout_us) {
  AMediaCodecBufferInfo info{};
  const ssize_t index = AMediaCodec_dequeueOutputBuffer(codec_.get(), &info, timeout_us);
  if (index == AMEDIACODEC_INFO_OUTPUT_FORMAT_CHANGED) {
    std::unique_ptr<AMediaFormat, decltype(&AMediaFormat_delete)> format(
        AMediaCodec_getOutputFormat(codec_.get()), AMediaFormat_delete);
    void* csd = nullptr;
    size_t size = 0;
    if (format && AMediaFormat_getBuffer(format.get(), AMEDIAFORMAT_KEY_CSD_0, &csd, &size) && csd && size != 0) {
      parameter_sets_ = annex_b({static_cast<const uint8_t*>(csd), size});
    }
    return OutputStatus::Progress;
  }
  if (index == AMEDIACODEC_INFO_TRY_AGAIN_LATER) return OutputStatus::Again;
  if (index == AMEDIACODEC_INFO_OUTPUT_BUFFERS_CHANGED) return OutputStatus::Progress;
  if (index < 0) throw std::runtime_error("could not dequeue HEVC output");

  const OutputBuffer buffer{codec_.get(), static_cast<size_t>(index)};
  const auto status = (info.flags & AMEDIACODEC_BUFFER_FLAG_END_OF_STREAM) != 0
                          ? OutputStatus::End : OutputStatus::Progress;
  if (info.size <= 0) return status;

  size_t capacity = 0;
  const uint8_t* bytes = AMediaCodec_getOutputBuffer(codec_.get(), buffer.index, &capacity);
  // The NDK output pointer already addresses the data for this buffer.
  if (!bytes || static_cast<size_t>(info.size) > capacity) throw std::runtime_error("invalid HEVC output buffer");
  auto data = annex_b({bytes, static_cast<size_t>(info.size)});
  if (info.flags & AMEDIACODEC_BUFFER_FLAG_CODEC_CONFIG) {
    if (!data.empty()) parameter_sets_ = std::move(data);
    return status;
  }

  const uint32_t packet_index = packet_index_++;
  const auto frame = std::find_if(input_frames_.begin(), input_frames_.end(), [&](const InputFrame& input) {
    return input.presentation_time_us == info.presentationTimeUs;
  });
  if (frame != input_frames_.end()) {
    if (!data.empty()) {
      RoadEncodeMsg packet{};
      packet.stream_id = stream_id_;
      packet.packet_index = packet_index;
      packet.frame_id = frame->frame_id;
      packet.timestamp_eof_ns = frame->timestamp_eof_ns;
      packet.keyframe = (info.flags & AMEDIACODEC_BUFFER_FLAG_KEY_FRAME) != 0;
      if (packet.keyframe) packet.parameter_sets = parameter_sets_;
      packet.data = std::move(data);
      output.publish(packet);
    }
    input_frames_.erase(frame);
  }
  return status;
}

}  // namespace lp
