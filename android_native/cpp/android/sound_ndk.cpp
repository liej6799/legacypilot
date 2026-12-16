#include "sound_ndk.hpp"

#include <aaudio/AAudio.h>
#include <android/log.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <thread>
#include <vector>

#define LP_SND_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_SND", __VA_ARGS__)
#define LP_SND_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_SND", __VA_ARGS__)

namespace lp {

namespace {

constexpr int32_t kSampleRate = 48000;

std::vector<int16_t> synth_tone(double f1_hz, double f2_hz, int dur_ms, double gain = 0.25) {
  const int n = std::max(1, (kSampleRate * dur_ms) / 1000);
  std::vector<int16_t> pcm(static_cast<size_t>(n), 0);
  const int half = n / 2;
  double phase = 0.0;
  for (int i = 0; i < n; ++i) {
    const double f = (i < half) ? f1_hz : f2_hz;
    phase += 2.0 * std::numbers::pi * f / static_cast<double>(kSampleRate);
    // Smooth attack/release envelope to avoid clicks
    const double env_a = std::min(1.0, static_cast<double>(i) / 240.0);
    const double env_r = std::min(1.0, static_cast<double>(n - 1 - i) / 480.0);
    const double sample = std::sin(phase) * gain * env_a * env_r;
    pcm[static_cast<size_t>(i)] = static_cast<int16_t>(std::clamp(sample, -1.0, 1.0) * 32000.0);
  }
  return pcm;
}

void play_alert_aaudio(AudibleAlert alert) {
  if (alert == AudibleAlert::None) return;

  std::vector<int16_t> pcm;
  switch (alert) {
    case AudibleAlert::Engage:           pcm = synth_tone(880.0, 1174.66, 180, 0.22); break;
    case AudibleAlert::Disengage:        pcm = synth_tone(880.0, 587.33, 180, 0.22); break;
    case AudibleAlert::Refuse:           pcm = synth_tone(440.0, 392.0, 140, 0.22); break;
    case AudibleAlert::Prompt:
    case AudibleAlert::PromptSingle:
    case AudibleAlert::PromptRepeat:     pcm = synth_tone(659.25, 880.0, 160, 0.24); break;
    case AudibleAlert::WarningSoft:      pcm = synth_tone(987.77, 987.77, 220, 0.30); break;
    case AudibleAlert::WarningImmediate: pcm = synth_tone(1318.5, 1046.5, 160, 0.38); break;
    case AudibleAlert::None:
    default: return;
  }

  AAudioStreamBuilder* builder = nullptr;
  if (AAudio_createStreamBuilder(&builder) != AAUDIO_OK || !builder) return;
  AAudioStreamBuilder_setDirection(builder, AAUDIO_DIRECTION_OUTPUT);
  AAudioStreamBuilder_setSampleRate(builder, kSampleRate);
  AAudioStreamBuilder_setChannelCount(builder, 1);
  AAudioStreamBuilder_setFormat(builder, AAUDIO_FORMAT_PCM_I16);
  AAudioStreamBuilder_setPerformanceMode(builder, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
  AAudioStreamBuilder_setUsage(builder, AAUDIO_USAGE_ASSISTANCE_SONIFICATION);

  AAudioStream* stream = nullptr;
  if (AAudioStreamBuilder_openStream(builder, &stream) == AAUDIO_OK && stream) {
    if (AAudioStream_requestStart(stream) == AAUDIO_OK) {
      AAudioStream_write(stream, pcm.data(), static_cast<int32_t>(pcm.size()), 300'000'000LL);
      AAudioStream_requestStop(stream);
    }
    AAudioStream_close(stream);
  }
  AAudioStreamBuilder_delete(builder);
}

}  // namespace

void SoundNdk::run_loop(const std::atomic<bool>& running,
                        const std::function<void()>& heartbeat,
                        ServiceBus& bus) {
  LP_SND_LOGI("soundd native AAudio engine started");
  AudibleAlert last_alert = AudibleAlert::None;
  int64_t last_play_ns = 0;

  while (running.load(std::memory_order_acquire)) {
    ControlsStateMsg ctrl{};
    if (bus.controls_state.latest(ctrl) && ctrl.valid) {
      const int64_t now_ns = monotonic_time_ns();
      const bool repeating = (ctrl.audible_alert == AudibleAlert::WarningImmediate ||
                              ctrl.audible_alert == AudibleAlert::WarningSoft ||
                              ctrl.audible_alert == AudibleAlert::PromptRepeat);
      const bool edge = (ctrl.audible_alert != AudibleAlert::None && ctrl.audible_alert != last_alert);
      const bool repeat_due = repeating && (now_ns - last_play_ns >= 800'000'000LL);
      if (edge || repeat_due) {
        play_alert_aaudio(ctrl.audible_alert);
        last_play_ns = monotonic_time_ns();
      }
      last_alert = ctrl.audible_alert;
    }
    heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // 20 Hz
  }
  LP_SND_LOGI("soundd native AAudio engine stopped");
}

}  // namespace lp
