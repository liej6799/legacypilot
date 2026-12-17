#pragma once

#include <chrono>
#include <ctime>
#include <functional>
#include <string_view>
#include <thread>

#include "panda_service.hpp"
#include "ublox_service.hpp"

namespace lp {

class PigeonService {
 public:
  using Running = std::function<bool()>;
  using Heartbeat = std::function<void()>;

  explicit PigeonService(PandaDevice& device) : device_(device) {}

  bool start(const Running& running, const Heartbeat& heartbeat) {
    if (!PigeonUbx::set_power(device_, false) || !sleep(100, running, heartbeat) ||
        !PigeonUbx::set_baud(device_, 9600) || !PigeonUbx::set_power(device_, true) ||
        !sleep(500, running, heartbeat)) return false;

    constexpr std::string_view baud = "$PUBX,41,1,0007,0003,460800,0*15\r\n";
    if (!PigeonUbx::send_serial(device_, {reinterpret_cast<const uint8_t*>(baud.data()), baud.size()}) ||
        !sleep(100, running, heartbeat) || !PigeonUbx::set_baud(device_, 460800)) return false;

    // Set a 100 ms measurement period and enable the streams consumed by ubloxd.
    constexpr uint8_t rate[] = {0x06, 0x08, 0x06, 0x00, 100, 0, 1, 0, 0, 0};
    constexpr uint8_t nav5[40] = {0x06, 0x24, 0x24, 0, 0x05, 0, 0x04, 0x03};
    constexpr uint8_t odo[24] = {0x06, 0x1E, 0x14, 0, 0, 0, 0, 0, 0, 0x01, 0x03};
    if (!configure(rate, running, heartbeat) || !configure(nav5, running, heartbeat) ||
        !configure(odo, running, heartbeat)) return false;
    constexpr std::array<std::array<uint8_t, 2>, 6> messages{{
        {0x01, 0x07}, {0x02, 0x15}, {0x02, 0x13}, {0x0A, 0x09}, {0x0A, 0x0B}, {0x01, 0x35},
    }};
    for (const auto& message : messages) {
      const uint8_t cfg[] = {0x06, 0x01, 0x03, 0x00, message[0], message[1], 1};
      if (!configure(cfg, running, heartbeat)) return false;
    }

    // Restore status is informational. The receiver can start without a saved almanac.
    constexpr uint8_t restore[] = {0xB5, 0x62, 0x09, 0x14, 0, 0, 0x1D, 0x60};
    if (PigeonUbx::send_serial(device_, restore)) {
      const std::string_view response("\xB5\x62\x09\x14\x08\x00\x03", 7);
      wait_for_reply([&](const std::string& bytes) {
        const auto offset = bytes.find(response);
        return offset != std::string::npos && bytes.size() >= offset + 16;
      }, running, heartbeat);
    }
    if (!running()) return false;
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
    if (now >= 1622505600 && gmtime_r(&now, &utc) != nullptr) {
      (void)PigeonUbx::send_serial(device_, ublox::build_ubx_mga_ini_time_utc(utc));
    }
    return running() && device_.connected();
  }

  std::vector<uint8_t> read() {
    std::vector<uint8_t> bytes;
    for (int i = 0; i < 8; ++i) {
      const auto chunk = PigeonUbx::receive_serial(device_);
      bytes.insert(bytes.end(), chunk.begin(), chunk.end());
      if (chunk.size() < 64) break;
    }
    return bytes;
  }

  void stop(bool save_backup) {
    if (!device_.connected()) return;
    if (save_backup) {
      constexpr uint8_t gnss_stop[] = {0xB5, 0x62, 0x06, 0x04, 0x04, 0, 0, 0, 0x08, 0, 0x16, 0x74};
      constexpr uint8_t backup[] = {0xB5, 0x62, 0x09, 0x14, 0x04, 0, 0, 0, 0, 0, 0x21, 0xEC};
      const std::string_view response("\xB5\x62\x09\x14\x08\x00\x02\x00\x00\x00", 10);
      if (PigeonUbx::send_serial(device_, gnss_stop) && PigeonUbx::send_serial(device_, backup)) {
        wait_for_reply([&](const std::string& bytes) {
          const auto offset = bytes.find(response);
          return offset != std::string::npos && bytes.size() >= offset + 16;
        }, [&] { return device_.connected(); }, [] {});
      }
    }
    (void)PigeonUbx::set_power(device_, false);
  }

 private:
  bool configure(std::span<const uint8_t> payload, const Running& running, const Heartbeat& heartbeat) {
    const auto request = PigeonUbx::add_ubx_checksum(payload.data(), payload.size());
    if (!running() || !PigeonUbx::send_serial(device_, request)) return false;
    const uint8_t ack_body[] = {0x05, 0x01, 0x02, 0x00, payload[0], payload[1]};
    auto ack = PigeonUbx::add_ubx_checksum(ack_body, sizeof(ack_body));
    const uint8_t nack_body[] = {0x05, 0x00, 0x02, 0x00, payload[0], payload[1]};
    auto nack = PigeonUbx::add_ubx_checksum(nack_body, sizeof(nack_body));
    const auto reply = [](const auto& packet) {
      return std::string_view(reinterpret_cast<const char*>(packet.data()), packet.size());
    };
    bool accepted = false;
    wait_for_reply([&](const std::string& bytes) {
      accepted = bytes.find(reply(ack)) != std::string::npos;
      return accepted || bytes.find(reply(nack)) != std::string::npos;
    }, running, heartbeat);
    return accepted;
  }

  void wait_for_reply(const std::function<bool(const std::string&)>& complete, const Running& running,
                      const Heartbeat& heartbeat) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    std::string bytes;
    while (running() && std::chrono::steady_clock::now() < deadline) {
      bytes += PigeonUbx::receive_serial(device_);
      if (complete(bytes)) return;
      if (bytes.size() > 4096) bytes.erase(0, bytes.size() - 64);
      if (!sleep(10, running, heartbeat)) return;
    }
  }

  static bool sleep(int millis, const Running& running, const Heartbeat& heartbeat) {
    for (int elapsed = 0; elapsed < millis && running(); elapsed += 10) {
      heartbeat();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return running();
  }

  PandaDevice& device_;
};

}  // namespace lp
