#pragma once

#include <chrono>
#include <filesystem>

#include "service_bus.hpp"

namespace lp {

class ThreadContext;

struct NativeLogRecord {
  int level = 20;
  int pid = 0;
  int tid = 0;
  int line = 0;
  double created = 0.0;
  std::string tag;
  std::string file;
  std::string message;
};

struct SwagLogLimits {
  std::chrono::milliseconds interval = std::chrono::seconds(60);
  size_t max_bytes = 256 * 1024;
  size_t retained_files = 2500;
};

void run_logmessage_service(ServiceBus& bus, TopicChannel<NativeLogRecord>::Recording& input,
                            const std::filesystem::path& directory, ThreadContext& ctx,
                            SwagLogLimits limits = {});

}  // namespace lp
