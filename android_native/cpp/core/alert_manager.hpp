#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "service_bus.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/alertmanager.py
// Manages frame-duration alert queueing, clearing by EventType mask,
// and exact (priority, start_frame) arbitration.
// ---------------------------------------------------------------------------
enum class AlertPriority : int {
  Lowest = 0,
  Lower = 1,
  Low = 2,
  Mid = 3,
  High = 4,
  Highest = 5,
};

struct Alert {
  std::string alert_type;
  std::string alert_text_1;
  std::string alert_text_2;
  AlertStatus alert_status = AlertStatus::Normal;
  AlertSize alert_size = AlertSize::None;
  AlertPriority priority = AlertPriority::Lowest;
  uint32_t event_type = 0;  // lp::et::* bit
  int64_t duration = 1;     // frames @ 100 Hz
  VisualAlert visual_alert = VisualAlert::None;
  AudibleAlert audible_alert = AudibleAlert::None;
  double alert_rate = 0.0;
};

struct AlertEntry {
  std::optional<Alert> alert;
  int64_t start_frame = -1;
  int64_t end_frame = -1;

  bool active(int64_t frame) const noexcept { return frame <= end_frame; }
};

class AlertManager {
 public:
  void reset() { alerts_.clear(); }

  void add_many(int64_t frame, const std::vector<Alert>& alerts) {
    for (const auto& a : alerts) {
      auto& entry = alerts_[a.alert_type];
      if (!entry.active(frame)) {
        entry.start_frame = frame;
      }
      entry.alert = a;
      const int64_t min_end_frame = entry.start_frame + a.duration;
      entry.end_frame = std::max(frame + 1, min_end_frame);
    }
  }

  std::optional<Alert> process_alerts(int64_t frame, uint32_t clear_event_types_mask) {
    const AlertEntry* current = nullptr;
    for (auto& [key, entry] : alerts_) {
      if (!entry.alert.has_value()) continue;

      if ((entry.alert->event_type & clear_event_types_mask) != 0) {
        entry.end_frame = -1;
      }

      if (!entry.active(frame)) continue;

      const bool greater =
          (current == nullptr) ||
          (entry.alert->priority > current->alert->priority) ||
          (entry.alert->priority == current->alert->priority && entry.start_frame > current->start_frame);
      if (greater) {
        current = &entry;
      }
    }
    return current ? current->alert : std::nullopt;
  }

 private:
  std::unordered_map<std::string, AlertEntry> alerts_;
};

}  // namespace lp
