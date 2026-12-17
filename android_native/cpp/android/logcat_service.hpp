#pragma once

#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include "service_bus.hpp"

namespace lp {

class ThreadContext;

// Decoder for the Android logger_entry records emitted by logcat -B.
class LogcatDecoder {
 public:
  std::vector<AndroidLogMsg> feed(std::span<const uint8_t> bytes) {
    buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
    std::vector<AndroidLogMsg> messages;
    size_t offset = 0;
    while (buffer_.size() - offset >= 4) {
      const auto* record = buffer_.data() + offset;
      const size_t payload_size = read_word(record, 2);
      const size_t header_size = read_word(record + 2, 2);
      if (header_size < 28 || header_size + payload_size > 5 * 1024) {
        throw std::runtime_error("invalid logcat record length");
      }
      if (buffer_.size() - offset < header_size + payload_size) break;
      offset += header_size + payload_size;
      if (payload_size < 2) continue;

      const auto* payload = record + header_size;
      const auto* tag_end = std::find(payload + 1, payload + payload_size, 0);
      if (tag_end == payload + payload_size) continue;
      const auto* message_begin = tag_end + 1;
      const auto* message_end = std::find(message_begin, payload + payload_size, 0);
      AndroidLogMsg message{};
      message.id = static_cast<uint8_t>(read_word(record + 20, 4));
      message.pid = static_cast<int32_t>(read_word(record + 4, 4));
      message.tid = static_cast<int32_t>(read_word(record + 8, 4));
      message.wall_time_ns = static_cast<uint64_t>(read_word(record + 12, 4)) * 1'000'000'000ULL +
                             read_word(record + 16, 4);
      message.priority = payload[0];
      message.tag.assign(payload + 1, tag_end);
      message.message.assign(message_begin, message_end);
      messages.push_back(std::move(message));
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + offset);
    return messages;
  }

 private:
  static uint32_t read_word(const uint8_t* data, size_t width) {
    uint32_t value = 0;
    for (size_t i = 0; i < width; ++i) value |= static_cast<uint32_t>(data[i]) << (i * 8);
    return value;
  }

  std::vector<uint8_t> buffer_;
};

void run_logcat(ServiceBus& bus, ThreadContext& ctx);

}  // namespace lp
