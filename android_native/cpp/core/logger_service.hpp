#pragma once

#include <chrono>
#include <filesystem>

namespace lp {

class ThreadContext;
struct ServiceBus;

void run_route_logger(ServiceBus& bus, const std::filesystem::path& root, ThreadContext& ctx,
                      std::chrono::milliseconds segment_duration = std::chrono::seconds(60));

}  // namespace lp
