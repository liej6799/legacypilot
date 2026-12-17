#include "logcat_service.hpp"
#include "logmessage_service.hpp"
#include "logger_service.hpp"
#include "process_manager.hpp"

#include <array>

namespace {

using namespace std::chrono_literals;

bool wait_until(const std::function<bool()>& predicate) {
  for (int i = 0; i < 300; ++i) {
    if (predicate()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) return 1;
  const std::filesystem::path root(argv[1]);
  lp::TopicChannel<int> channel;
  const auto recording = channel.record(2);
  channel.publish(1);
  channel.publish(2);
  channel.publish(3);
  const auto batch = recording->drain();
  if (batch.dropped != 1 || batch.samples.size() != 2 || batch.samples.front().message != 2 ||
      batch.samples.back().message != 3) return 2;

  lp::ServiceBus bus;
  lp::TopicChannel<lp::NativeLogRecord> log_input;
  const auto log_read = log_input.record(32);
  lp::ProcessManager manager(bus, 10);
  manager.register_thread("loggerd", lp::ThreadPolicy::OnlyOnroad, [&](lp::ThreadContext& ctx) {
    lp::run_route_logger(bus, root / "routes", ctx, 400ms);
  }, 1.0);
  manager.register_thread("logmessaged", lp::ThreadPolicy::AlwaysRun, [&](lp::ThreadContext& ctx) {
    lp::run_logmessage_service(bus, *log_read, root / "log", ctx, {60s, 1, 2});
  }, 1.0);
  lp::DeviceStateMsg device{};
  device.started = false;
  bus.device_state.publish(device);
  manager.start();
  if (manager.snapshot().front().running) return 3;
  lp::NativeLogRecord diagnostic{};
  diagnostic.tag = "LP_TEST";
  diagnostic.message = "off-road info";
  log_input.publish(diagnostic);
  if (!wait_until([&] { return std::filesystem::exists(root / "log" / "swaglog.0000000000"); })) return 9;

  device.started = true;
  bus.device_state.publish(device);
  if (!wait_until([&] {
        const auto state = manager.snapshot().front();
        return state.running && state.watchdog_ok;
      })) return 4;

  const auto publish_video = [&](uint32_t packet, bool keyframe) {
    lp::RoadEncodeMsg video{};
    video.stream_id = 123;
    video.packet_index = packet;
    video.frame_id = 100 + packet;
    video.timestamp_eof_ns = lp::monotonic_time_ns();
    video.keyframe = keyframe;
    if (keyframe) video.parameter_sets = {0, 0, 0, 1, 0x40, 1};
    video.data = {0, 0, 0, 1, static_cast<uint8_t>(keyframe ? 0x26 : 0x02), static_cast<uint8_t>(packet)};
    bus.road_encode.publish(video);
  };
  publish_video(0, true);
  publish_video(1, false);

  lp::CanBatchMsg can{};
  lp::CanFrameMsg frame{};
  frame.address = 0x321;
  frame.len = 3;
  frame.dat = {0xab, 0xcd, 0xef};
  can.frames.push_back(frame);
  bus.can_rx.publish(can);

  lp::CarStateMsg car{};
  car.can_valid = true;
  for (int i = 0; i < 12; ++i) {
    car.v_ego = i;
    bus.car_state.publish(car);
  }

  // A split logcat record with a v4 header, INFO priority, tag and message.
  const std::array<uint8_t, 41> logcat{
      13, 0, 28, 0, 17, 0, 0, 0, 19, 0, 0, 0, 2, 0, 0, 0,
      5, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0,
      4, 'T', 'E', 'S', 'T', 0, 'h', 'e', 'l', 'l', 'o', 0, 0};
  lp::LogcatDecoder decoder;
  if (!decoder.feed(std::span(logcat).first(15)).empty()) return 5;
  const auto messages = decoder.feed(std::span(logcat).subspan(15));
  if (messages.size() != 1 || messages[0].wall_time_ns != 2'000'000'005ULL ||
      messages[0].tag != "TEST" || messages[0].message != "hello") return 6;
  bus.android_log.publish(messages[0]);

  diagnostic.level = 10;
  diagnostic.message = "debug";
  log_input.publish(diagnostic);
  diagnostic.level = 20;
  diagnostic.message = "info";
  log_input.publish(diagnostic);
  diagnostic.level = 30;
  diagnostic.message = "warn";
  log_input.publish(diagnostic);
  diagnostic.level = 40;
  diagnostic.message = "error with \"quotes\"\nand a newline";
  log_input.publish(diagnostic);
  if (!wait_until([&] {
        std::string error;
        return bus.error_log_message.latest(error) && error.find("quotes") != std::string::npos;
      })) return 10;

  std::this_thread::sleep_for(450ms);
  for (const auto& dir : std::filesystem::directory_iterator(root / "routes")) {
    if (dir.path().filename().string().ends_with("--1")) return 11;
  }
  publish_video(2, false);
  publish_video(4, false);  // Packet 3 was lost. Skip dependent packets until the next keyframe.
  publish_video(5, true);
  publish_video(6, false);

  if (!wait_until([&] {
        for (const auto& dir : std::filesystem::directory_iterator(root / "routes")) {
          if (dir.path().filename().string().ends_with("--1") &&
              std::filesystem::exists(dir.path() / "rlog")) return true;
        }
        return false;
      })) return 7;

  device.started = false;
  bus.device_state.publish(device);
  if (!wait_until([&] { return !manager.snapshot().front().running; })) return 8;
  manager.stop_all();
}
