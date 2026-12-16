#pragma once

#include <atomic>
#include <functional>

#include "../core/service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Native Android NDK AAudio port of stock selfdrive/ui/soundd/sound.cc
// Plays stock openpilot audible chimes/warnings driven by ControlsStateMsg
// with ZERO Java audio calls and graceful silent fallback.
// ---------------------------------------------------------------------------
class SoundNdk {
 public:
  void run_loop(const std::atomic<bool>& running,
                const std::function<void()>& heartbeat,
                ServiceBus& bus);
};

}  // namespace lp
