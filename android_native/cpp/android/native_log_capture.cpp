#include "native_log_capture.hpp"

#include <android/log.h>
#include <unistd.h>

#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string_view>

#include "logmessage_service.hpp"

namespace lp {
namespace {

using NativeLogInput = TopicChannel<NativeLogRecord>;
std::mutex capture_mutex;
std::shared_ptr<NativeLogInput> capture;

int native_log_level(int priority) {
  switch (priority) {
    case ANDROID_LOG_FATAL: return 50;
    case ANDROID_LOG_ERROR: return 40;
    case ANDROID_LOG_WARN: return 30;
    case ANDROID_LOG_INFO: return 20;
    default: return 10;
  }
}

void forward_and_capture(const __android_log_message* message) noexcept {
  __android_log_logd_logger(message);
  if (!message->tag || !std::string_view(message->tag).starts_with("LP_")) return;

  try {
    std::shared_ptr<NativeLogInput> input;
    {
      std::lock_guard lock(capture_mutex);
      input = capture;
    }
    if (!input) return;

    NativeLogRecord record{};
    record.level = native_log_level(message->priority);
    record.pid = getpid();
    record.tid = gettid();
    record.line = message->file ? message->line : 0;
    record.created = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    record.tag = message->tag;
    if (message->file) record.file = message->file;
    if (message->message) record.message.assign(message->message, strnlen(message->message, 4096));
    input->publish(record);
  } catch (...) {
    // Diagnostics must not throw back into liblog or interrupt their sender.
  }
}

class CaptureSession {
 public:
  explicit CaptureSession(const std::shared_ptr<NativeLogInput>& input) {
    std::lock_guard lock(capture_mutex);
    if (capture) throw std::runtime_error("a native log collector is already active");
    capture = input;
    __android_log_set_logger(forward_and_capture);
  }

  ~CaptureSession() {
    std::lock_guard lock(capture_mutex);
    __android_log_set_logger(__android_log_logd_logger);
    capture.reset();
  }
  CaptureSession(const CaptureSession&) = delete;
  CaptureSession& operator=(const CaptureSession&) = delete;
};

}  // namespace

void run_native_log_capture(ServiceBus& bus, const std::filesystem::path& directory, ThreadContext& ctx) {
  auto input = std::make_shared<NativeLogInput>();
  auto recording = input->record(512);
  const CaptureSession session(input);
  run_logmessage_service(bus, *recording, directory, ctx);
}

}  // namespace lp
