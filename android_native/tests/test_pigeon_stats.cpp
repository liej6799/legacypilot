#include "pigeon_service.hpp"
#include "stats_service.hpp"

#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iostream>

namespace {

void require(bool condition, const char* description) {
  if (condition) return;
  std::cerr << description << '\n';
  std::exit(1);
}

class FakePanda : public lp::PandaCommsHandle {
 public:
  void cleanup() override {}

  int control_write(uint8_t request, uint16_t value, uint16_t index, unsigned) override {
    if (request == 0xd9) power.push_back(value);
    if (request == 0xe2) require(value == 1 && index == 0, "UART parity should be disabled");
    if (request == 0xe4) {
      require(value == 1, "Pigeon uses UART 1");
      baud.push_back(index * 300);
    }
    return 0;
  }

  int control_read(uint8_t request, uint16_t value, uint16_t, uint8_t* output,
                   uint16_t length, unsigned) override {
    if (request == 0xc1 && length > 0) {
      output[0] = static_cast<uint8_t>(lp::PandaType::GreyPanda);
      return 1;
    }
    if (request != 0xe0) return 0;
    require(value == 1, "read should select Pigeon UART");
    const auto size = std::min({size_t{3}, static_cast<size_t>(length), rx.size()});
    for (size_t i = 0; i < size; ++i) {
      output[i] = rx.front();
      rx.pop_front();
    }
    return static_cast<int>(size);
  }

  int bulk_write(uint8_t endpoint, uint8_t* bytes, int size, unsigned) override {
    require(endpoint == lp::kPandaEpSerialTx && size >= 2 && size <= 33 && bytes[0] == 1,
            "serial chunks require the UART prefix and 32-byte payload limit");
    if (receiving_nmea || (tx.empty() && bytes[1] == '$')) {
      receiving_nmea = bytes[size - 1] != '\n';
      saw_baud_message = !receiving_nmea;
      return size;
    }
    tx.insert(tx.end(), bytes + 1, bytes + size);
    if (tx.size() >= 6 && tx.size() == 8U + tx[4] + 256U * tx[5]) {
      require(tx[0] == 0xB5 && tx[1] == 0x62, "expected UBX packet");
      require(lp::PigeonUbx::add_ubx_checksum(tx.data() + 2, tx.size() - 4) == tx,
              "invalid UBX checksum");
      if (tx[2] == 0x06 && tx[3] != 0x04) {
        const uint8_t ack[] = {0x05, 0x01, 2, 0, tx[2], tx[3]};
        push(lp::PigeonUbx::add_ubx_checksum(ack, sizeof(ack)));
      }
      if (tx[2] == 0x09 && tx[3] == 0x14) {
        const uint8_t response[] = {0x09, 0x14, 8, 0, static_cast<uint8_t>(tx[4] == 0 ? 3 : 2),
                                    0, 0, 0, 1, 0, 0, 0};
        push(lp::PigeonUbx::add_ubx_checksum(response, sizeof(response)));
      }
      packets.push_back(std::exchange(tx, {}));
    }
    return size;
  }

  int bulk_read(uint8_t, uint8_t*, int, unsigned) override { return 0; }

  void push(const std::vector<uint8_t>& bytes) { rx.insert(rx.end(), bytes.begin(), bytes.end()); }

  bool saw_baud_message = false;
  std::vector<int> baud;
  std::vector<int> power;
  std::vector<std::vector<uint8_t>> packets;

 private:
  bool receiving_nmea = false;
  std::vector<uint8_t> tx;
  std::deque<uint8_t> rx;
};

void check_pigeon() {
  auto handle = std::make_unique<FakePanda>();
  auto& serial = *handle;
  lp::PandaDevice panda(std::move(handle));
  lp::PigeonService receiver(panda);
  require(receiver.start([] { return true; }, [] {}), "receiver init should accept fragmented ACKs");
  require(serial.saw_baud_message && serial.baud == std::vector<int>{9600, 460800}, "incorrect baud setup");
  require(serial.power == std::vector<int>{0, 1}, "receiver should power cycle before setup");
  require(std::ranges::any_of(serial.packets, [](const auto& packet) {
    return packet[2] == 0x06 && packet[3] == 0x01 && packet[6] == 0x01 && packet[7] == 0x07;
  }), "NAV-PVT should be configured");

  lp::ublox::NavPvtWire fix{};
  fix.year = 2026;
  fix.month = 1;
  fix.day = 1;
  fix.lat = 1'200'000;
  fix.flags = 1;
  std::vector<uint8_t> payload{0x01, 0x07, sizeof(fix), 0};
  const auto* bytes = reinterpret_cast<const uint8_t*>(&fix);
  payload.insert(payload.end(), bytes, bytes + sizeof(fix));
  serial.push(lp::PigeonUbx::add_ubx_checksum(payload.data(), payload.size()));
  lp::UbloxMsgParser parser;
  bool got_fix = false;
  for (int i = 0; i < 64 && !got_fix; ++i) {
    const auto chunk = receiver.read();
    for (const auto& packet : parser.feed_chunk(1.0f, chunk.data(), chunk.size())) {
      got_fix |= packet.type == lp::ublox::ParsedType::NavPvt && packet.gps_location.valid &&
                 std::abs(packet.gps_location.latitude - 0.12) < 1e-9;
    }
  }
  require(got_fix, "fragmented serial stream should decode to a valid fix");
  receiver.stop(true);
  require(serial.power == std::vector<int>{0, 1, 0}, "receiver must power off after backup");
}

void check_stats(const std::filesystem::path& root) {
  lp::StatsWindow metrics;
  metrics.gauge("battery_percent", 20);
  metrics.gauge("battery_percent", 30);
  for (double value : {4., 2., 1., 3.}) metrics.sample("latency", value);
  const auto lines = metrics.render(false, 1'000'000'000, "example");
  require(lines.find("gauge.battery_percent,started=False,deviceType=android value=30,") != std::string::npos,
          "gauge should retain the latest value");
  require(lines.find("count=4,min=1,max=4,mean=2.5,p5=1,p50=3,p95=4") != std::string::npos,
          "aggregation should match the stock statistics");
  require(lines.find("dongle_id=\"example\" 1000000000\n") != std::string::npos,
          "line should include the device field and nanosecond timestamp");
  require(lp::StatsStorage(root).persist(lines, 1'000'000'000), "first window should be persisted");
  require(lp::StatsStorage(root).persist(lines, 1'000'000'000), "a restart must preserve prior windows");
  require(std::filesystem::is_regular_file(root / "1_0") && std::filesystem::is_regular_file(root / "1_1"),
          "windows must use distinct filenames across restarts");
}

}  // namespace

int main(int argc, char** argv) {
  require(argc == 2, "provide an empty output directory");
  check_pigeon();
  check_stats(argv[1]);
  std::cout << "Pigeon UART, fragmented UBX, backup shutdown and stats aggregation passed\n";
}
