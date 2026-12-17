#pragma once

#include <filesystem>

namespace lp {

class ThreadContext;
struct ServiceBus;

void run_native_log_capture(ServiceBus& bus, const std::filesystem::path& directory, ThreadContext& ctx);

}  // namespace lp
