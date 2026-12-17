#include "logmessage_service.hpp"

#include <charconv>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string_view>

#include "json11.hpp"
#include "process_manager.hpp"

namespace lp {
namespace {

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

constexpr std::string_view kLogPrefix = "swaglog.";
constexpr size_t kSequenceWidth = 10;
constexpr int kInfo = 20;
constexpr int kError = 40;

class RotatingSwagLog {
 public:
  RotatingSwagLog(const fs::path& directory, SwagLogLimits limits)
      : directory_(directory), limits_(limits) {
    fs::create_directories(directory_);
    for (const auto& entry : fs::directory_iterator(directory_)) {
      const std::string name = entry.path().filename().string();
      if (!name.starts_with(kLogPrefix) || name.size() != kLogPrefix.size() + kSequenceWidth ||
          !fs::is_regular_file(entry.symlink_status())) continue;
      const std::string_view number = std::string_view(name).substr(kLogPrefix.size());
      uint64_t index = 0;
      const auto parsed = std::from_chars(number.data(), number.data() + number.size(), index);
      if (parsed.ec != std::errc{} || parsed.ptr != number.data() + number.size()) continue;
      files_.push_back(name);
      next_index_ = std::max(next_index_, index + 1);
    }
    std::sort(files_.begin(), files_.end());
  }

  void write(const std::string& record) {
    const auto now = Clock::now();
    if (!stream_.is_open() || bytes_ >= limits_.max_bytes || now - opened_ >= limits_.interval) {
      rotate(now);
    }
    stream_ << record << '\n';
    if (!stream_) throw std::runtime_error("could not write swaglog");
    bytes_ += record.size() + 1;
  }

  void flush() {
    if (!stream_.is_open()) return;
    stream_.flush();
    if (!stream_) throw std::runtime_error("could not flush swaglog");
  }

 private:
  void rotate(Clock::time_point now) {
    if (stream_.is_open()) {
      stream_.close();
      if (!stream_) throw std::runtime_error("could not close swaglog");
    }
    char suffix[kSequenceWidth + 1]{};
    const int size = std::snprintf(suffix, sizeof(suffix), "%010llu",
                                   static_cast<unsigned long long>(next_index_));
    if (size != static_cast<int>(kSequenceWidth)) throw std::runtime_error("swaglog file index exhausted");

    std::string name = std::string(kLogPrefix) + suffix;
    stream_.open(directory_ / name, std::ios::out | std::ios::app);
    if (!stream_) throw std::runtime_error("could not open swaglog");
    files_.push_back(std::move(name));
    ++next_index_;
    opened_ = now;
    bytes_ = 0;

    while (limits_.retained_files > 0 && files_.size() > limits_.retained_files) {
      fs::remove(directory_ / files_.front());
      files_.pop_front();
    }
  }

  fs::path directory_;
  SwagLogLimits limits_;
  std::deque<std::string> files_;
  std::ofstream stream_;
  Clock::time_point opened_{};
  size_t bytes_ = 0;
  uint64_t next_index_ = 0;
};

const char* level_name(int level) {
  if (level >= 50) return "CRITICAL";
  if (level >= kError) return "ERROR";
  if (level >= 30) return "WARNING";
  if (level >= kInfo) return "INFO";
  return "DEBUG";
}

json11::Json::object record_fields(const NativeLogRecord& record) {
  return {
    {"created", record.created},
    {"ctx", json11::Json::object{}},
    {"filename", std::filesystem::path(record.file).filename().string()},
    {"level", level_name(record.level)},
    {"levelnum", record.level},
    {"lineno", record.line},
    {"name", record.tag},
    {"pathname", record.file},
    {"process", record.pid},
    {"thread", record.tid},
  };
}

void drain_log_messages(ServiceBus& bus, TopicChannel<NativeLogRecord>::Recording& input, RotatingSwagLog& file) {
  auto batch = input.drain();
  for (const auto& sample : batch.samples) {
    const auto& record = sample.message;
    auto fields = record_fields(record);
    fields["msg"] = record.message;
    const auto json = json11::Json(fields).dump();
    bus.log_message.publish(json);
    if (record.level >= kError) bus.error_log_message.publish(json);
    if (record.level >= kInfo) {
      fields.erase("msg");
      fields["msg$s"] = record.message;
      file.write(json11::Json(std::move(fields)).dump());
    }
  }
  if (batch.dropped > 0) LP_MGR_LOGW("logmessaged dropped %zu queued records", batch.dropped);
}

}  // namespace

void run_logmessage_service(ServiceBus& bus, TopicChannel<NativeLogRecord>::Recording& input,
                            const fs::path& directory, ThreadContext& ctx, SwagLogLimits limits) {
  RotatingSwagLog file(directory, limits);
  auto last_flush = Clock::now();
  while (ctx.running()) {
    drain_log_messages(bus, input, file);
    const auto now = Clock::now();
    if (now - last_flush >= std::chrono::seconds(1)) {
      file.flush();
      last_flush = now;
    }
    ctx.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  drain_log_messages(bus, input, file);
  file.flush();
}

}  // namespace lp
