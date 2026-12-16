#!/usr/bin/env python3
"""
Bit-exact Ubuntu parity suite comparing C++23 PandaDevice / PandaDaemon
(android_native/cpp/core/panda_service.hpp) directly against stock openpilot
panda/python/__init__.py (pack_can_buffer, unpack_can_buffer, HEALTH_STRUCT,
CAN_HEALTH_STRUCT) and selfdrive/boardd/{panda.cc, boardd.cc}.
"""

import os
import random
import struct
import subprocess
import sys

REPO_ROOT = "/root/legacypilot"
sys.path.insert(0, REPO_ROOT)

# Exact stock panda/python/__init__.py constants & functions (extracted/imported)
CANPACKET_HEAD_SIZE = 0x6
DLC_TO_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
LEN_TO_DLC = {length: dlc for (dlc, length) in enumerate(DLC_TO_LEN)}
HEALTH_STRUCT = struct.Struct("<IIIIIIIIIBBBBBBHBBBHfBBHBHHBB")
CAN_HEALTH_STRUCT = struct.Struct("<BIBBBBBBBBIIIIIIIHHBBBIIII")


def stock_calculate_checksum(data: bytes) -> int:
    res = 0
    for b in data:
        res ^= b
    return res


def stock_pack_can_buffer(arr):
    snds = [b""]
    for address, _, dat, bus in arr:
        assert len(dat) in LEN_TO_DLC
        extended = 1 if address >= 0x800 else 0
        data_len_code = LEN_TO_DLC[len(dat)]
        header = bytearray(CANPACKET_HEAD_SIZE)
        word_4b = (address << 3) | (extended << 2)
        header[0] = (data_len_code << 4) | (bus << 1)
        header[1] = word_4b & 0xFF
        header[2] = (word_4b >> 8) & 0xFF
        header[3] = (word_4b >> 16) & 0xFF
        header[4] = (word_4b >> 24) & 0xFF
        header[5] = stock_calculate_checksum(bytes(header[:5]) + dat)
        snds[-1] += bytes(header) + dat
        if len(snds[-1]) >= 256:
            snds.append(b"")
    return b"".join(snds)


def stock_unpack_can_buffer(dat: bytes):
    ret = []
    while len(dat) >= CANPACKET_HEAD_SIZE:
        data_len = DLC_TO_LEN[(dat[0] >> 4)]
        header = dat[:CANPACKET_HEAD_SIZE]
        bus = (header[0] >> 1) & 0x7
        address = (header[4] << 24 | header[3] << 16 | header[2] << 8 | header[1]) >> 3
        if (header[1] >> 1) & 0x1:
            bus += 128
        if header[1] & 0x1:
            bus += 192
        if data_len > len(dat) - CANPACKET_HEAD_SIZE:
            break
        assert stock_calculate_checksum(dat[: CANPACKET_HEAD_SIZE + data_len]) == 0
        data = dat[CANPACKET_HEAD_SIZE : CANPACKET_HEAD_SIZE + data_len]
        dat = dat[CANPACKET_HEAD_SIZE + data_len :]
        ret.append((address, 0, data, bus))
    return ret, dat


CPP_HARNESS = r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "controls_service.hpp"
#include "panda_service.hpp"

using namespace lp;

struct MockControlCall {
  uint8_t req;
  uint16_t p1;
  uint16_t p2;
};

class MockPandaHandle : public PandaCommsHandle {
 public:
  MockPandaHandle() : PandaCommsHandle("30001d000351323437393931") {}
  void cleanup() override {}

  uint8_t hw_type = static_cast<uint8_t>(PandaType::BlackPanda);
  uint8_t pkt_vers[3] = {14, 4, 5};
  std::string fw_str = "0.9.5-dev-1234abcd";
  std::array<uint8_t, 128> fw_sig{};
  std::vector<uint8_t> health_bytes;
  std::vector<uint8_t> can_health_bytes;
  std::vector<uint8_t> rx_stream;
  size_t rx_offset = 0;
  std::vector<uint8_t> tx_captured;
  std::vector<MockControlCall> ctrl_writes;

  int control_write(uint8_t req, uint16_t p1, uint16_t p2, unsigned int) override {
    ctrl_writes.push_back({req, p1, p2});
    if (req == 0xdc && health_bytes.size() >= sizeof(PandaHealthPkt)) {
      auto* h = reinterpret_cast<PandaHealthPkt*>(health_bytes.data());
      h->safety_mode_pkt = static_cast<uint8_t>(p1);
      h->safety_param_pkt = p2;
    } else if (req == 0xe7 && health_bytes.size() >= sizeof(PandaHealthPkt)) {
      auto* h = reinterpret_cast<PandaHealthPkt*>(health_bytes.data());
      h->power_save_enabled_pkt = static_cast<uint8_t>(p1);
    }
    return 0;
  }

  int control_read(uint8_t req, uint16_t /*p1*/, uint16_t /*p2*/,
                   uint8_t* data, uint16_t length, unsigned int) override {
    if (req == 0xc1 && length >= 1) { data[0] = hw_type; return 1; }
    if (req == 0xdd && length >= 3) { std::memcpy(data, pkt_vers, 3); return 3; }
    if (req == 0xd6) {
      size_t n = std::min<size_t>(length, fw_str.size());
      std::memcpy(data, fw_str.data(), n);
      return static_cast<int>(n);
    }
    if (req == 0xd3 && length == 64) { std::memcpy(data, fw_sig.data(), 64); return 64; }
    if (req == 0xd4 && length == 64) { std::memcpy(data, fw_sig.data() + 64, 64); return 64; }
    if (req == 0xd2) {
      size_t n = std::min<size_t>(length, health_bytes.size());
      std::memcpy(data, health_bytes.data(), n);
      return static_cast<int>(n);
    }
    if (req == 0xc2) {
      size_t n = std::min<size_t>(length, can_health_bytes.size());
      std::memcpy(data, can_health_bytes.data(), n);
      return static_cast<int>(n);
    }
    return -1;
  }

  int bulk_write(uint8_t /*ep*/, uint8_t* data, int length, unsigned int) override {
    tx_captured.insert(tx_captured.end(), data, data + length);
    return length;
  }

  int bulk_read(uint8_t /*ep*/, uint8_t* data, int length, unsigned int) override {
    if (rx_offset >= rx_stream.size()) return 0;
    // Deliver in 64-byte USB packet chunks to stress-test stateful overflow buffer!
    size_t n = std::min<size_t>({static_cast<size_t>(length), 64U, rx_stream.size() - rx_offset});
    std::memcpy(data, rx_stream.data() + rx_offset, n);
    rx_offset += n;
    return static_cast<int>(n);
  }
};

static std::vector<uint8_t> from_hex(const std::string& hex) {
  std::vector<uint8_t> out;
  out.reserve(hex.size() / 2);
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    unsigned int b = 0;
    std::sscanf(hex.c_str() + i, "%2x", &b);
    out.push_back(static_cast<uint8_t>(b));
  }
  return out;
}

static std::string to_hex(const uint8_t* data, size_t n) {
  std::string out;
  out.reserve(n * 2);
  char buf[3];
  for (size_t i = 0; i < n; ++i) {
    std::snprintf(buf, sizeof(buf), "%02x", data[i]);
    out += buf;
  }
  return out;
}

int main() {
  std::string cmd;
  while (std::cin >> cmd) {
    if (cmd == "PACK_AND_UNPACK") {
      uint32_t bus_offset = 0;
      size_t count = 0;
      std::cin >> bus_offset >> count;
      std::vector<PandaCanFrame> frames(count);
      for (size_t i = 0; i < count; ++i) {
        std::string hex;
        uint32_t addr = 0, src = 0, len = 0;
        std::cin >> addr >> src >> len >> hex;
        frames[i].address = addr;
        frames[i].src = src;
        frames[i].len = static_cast<uint8_t>(len);
        auto bytes = from_hex(hex);
        if (!bytes.empty()) std::memcpy(frames[i].dat.data(), bytes.data(), bytes.size());
      }
      PandaDevice dev(bus_offset);
      std::vector<uint8_t> wire;
      dev.pack_can_buffer(frames, [&](uint8_t* p, size_t n) {
        wire.insert(wire.end(), p, p + n);
      });
      std::cout << "WIRE " << to_hex(wire.data(), wire.size()) << "\n";

      // Stream unpack in 64-byte chunks + check rejected/returned flags
      std::vector<PandaCanFrame> unpacked;
      std::vector<uint8_t> rx_buf(wire.size() + 128, 0);
      uint32_t rx_sz = 0;
      for (size_t off = 0; off < wire.size(); off += 64) {
        size_t chunk = std::min<size_t>(64, wire.size() - off);
        std::memcpy(&rx_buf[rx_sz], &wire[off], chunk);
        rx_sz += static_cast<uint32_t>(chunk);
        bool ok = dev.unpack_can_buffer(rx_buf.data(), rx_sz, unpacked);
        assert(ok);
      }
      assert(rx_sz == 0);
      std::cout << "UNPACK_COUNT " << unpacked.size() << "\n";
      for (const auto& f : unpacked) {
        std::cout << "FRAME " << f.address << " " << f.src << " "
                  << static_cast<int>(f.len) << " " << to_hex(f.dat.data(), f.len) << "\n";
      }

      // Corrupt checksum test must return false and reset rx buffer
      if (!wire.empty()) {
        std::vector<uint8_t> bad = wire;
        bad[5] ^= 0xFF;
        uint32_t bad_sz = static_cast<uint32_t>(bad.size());
        std::vector<PandaCanFrame> tmp;
        bool ok = dev.unpack_can_buffer(bad.data(), bad_sz, tmp);
        assert(!ok && bad_sz == 0);
      }
    } else if (cmd == "DAEMON_TEST") {
      std::string health_hex, can_health_hex, rx_hex;
      std::cin >> health_hex >> can_health_hex >> rx_hex;

      auto mock = std::make_unique<MockPandaHandle>();
      auto* mock_ptr = mock.get();
      mock->health_bytes = from_hex(health_hex);
      mock->can_health_bytes = from_hex(can_health_hex);
      mock->rx_stream = from_hex(rx_hex);
      for (size_t i = 0; i < 128; ++i) mock->fw_sig[i] = static_cast<uint8_t>(i);

      auto dev = std::make_unique<PandaDevice>(std::move(mock), 0U, false);
      assert(dev->connected());
      assert(dev->hw_type() == PandaType::BlackPanda);
      assert(dev->packet_versions().health_version == 14);
      assert(dev->packet_versions().can_version == 4);
      assert(dev->packet_versions().can_health_version == 5);
      assert(dev->fw_version_str() == "0.9.5-dev-1234abcd");
      assert(dev->fw_signature().size() == 128);

      PandaDaemon daemon(std::move(dev));

      // Drain chunked CAN RX stream
      size_t total_rx = 0;
      for (int i = 0; i < 64; ++i) {
        CanBatchMsg batch{};
        bool ok = daemon.poll_can_rx(batch);
        assert(ok);
        total_rx += batch.frames.size();
        if (batch.frames.empty() && mock_ptr->rx_offset >= mock_ptr->rx_stream.size()) break;
      }

      // 1) Initial state has SILENT + ignition=0 + power_save=0 -> daemon must set NO_OUTPUT, power_save=1, heartbeat(0)
      PandaStateMsg ps1 = daemon.poll_state_2hz(/*engaged=*/true, /*force_no_output=*/true);
      assert(ps1.connected && ps1.valid);
      bool saw_no_output = false, saw_pwr_save = false, saw_hb_false = false;
      for (const auto& c : mock_ptr->ctrl_writes) {
        if (c.req == 0xdc && c.p1 == static_cast<uint16_t>(SafetyMode::NoOutput)) saw_no_output = true;
        if (c.req == 0xe7 && c.p1 == 1) saw_pwr_save = true;
        if (c.req == 0xf3 && c.p1 == 0) saw_hb_false = true;
      }
      assert(saw_no_output && saw_pwr_save && saw_hb_false);

      // 2) Fail-closed TX: allow_tx=false must drop; stale > 1s must drop; fresh allow_tx=true must send
      CanBatchMsg tx{};
      tx.mono_time_ns = monotonic_time_ns();
      CanFrameMsg f{};
      f.address = 0x123; f.src = 0; f.len = 8;
      f.dat = {1,2,3,4,5,6,7,8};
      tx.frames.push_back(f);
      assert(!daemon.send_can_batch(tx, /*allow_tx=*/false));
      assert(mock_ptr->tx_captured.empty());

      tx.mono_time_ns = monotonic_time_ns() - 2'000'000'000LL;
      assert(!daemon.send_can_batch(tx, /*allow_tx=*/true));
      assert(mock_ptr->tx_captured.empty());

      tx.mono_time_ns = monotonic_time_ns();
      assert(daemon.send_can_batch(tx, /*allow_tx=*/true));
      assert(mock_ptr->tx_captured.size() == 14);

      std::cout << "DAEMON_OK " << ps1.uptime << " " << ps1.voltage_mv << " "
                << ps1.current_ma << " " << ps1.can_health[0].total_rx_cnt << " "
                << ps1.can_health[0].can_speed << " " << total_rx << "\n";

      // 3) Verify CanMonitor, peripheral_state, peripheral_control, safety_setter, PigeonUbx, up_to_date
      auto periph = daemon.build_peripheral_state(ps1);
      assert(periph.valid && periph.voltage_mv == 12450);
      daemon.peripheral_control_tick(/*charging_disabled=*/true, 50, 700, true, false);
      bool saw_client = false;
      for (const auto& c : mock_ptr->ctrl_writes) {
        if (c.req == 0xe6 && c.p1 == static_cast<uint16_t>(UsbPowerMode::Client)) saw_client = true;
      }
      assert(saw_client);
      SafetyConfig scfg{SafetyMode::NoOutput, 0, 0};
      assert(!daemon.apply_safety_config(scfg, /*fw_done=*/false, /*ctrl_ready=*/false, false));
      assert(daemon.apply_safety_config(scfg, /*fw_done=*/true, /*ctrl_ready=*/true, false));

      // Pigeon UBX checksum check
      const uint8_t ubx_payload[4] = {0x06, 0x00, 0x00, 0x00};
      auto ubx = PigeonUbx::add_ubx_checksum(ubx_payload, 4);
      assert(ubx.size() == 8 && ubx[0] == 0xB5 && ubx[1] == 0x62 && ubx[6] == 0x06 && ubx[7] == 0x18);

      // 4) Verify ControlsManager + Panda safety flags + CAN Error / CAN Bus Disconnected UI alerts!
      ControlsManager cm;
      CarStateMsg cs{};
      cs.panda_connected = true;
      cs.can_valid = false;
      cs.can_timeout = true;
      LiveCalibrationMsg cal{};
      cal.valid = true;
      cal.snap.status = LiveCalibrator::Status::Uncalibrated;
      cal.snap.cal_perc = 0;
      DeviceStateMsg dev_st{};
      LateralPlanMsg lat{};
      LongitudinalPlanMsg lon{};
      ManagerStateMsg mgr{};
      PandaStateMsg ps_ok = ps1;
      ps_ok.safety_model = static_cast<uint8_t>(SafetyMode::NoOutput);

      // First tick: calibrationIncomplete shows immediately (CAN creation_delay = 1.0 s = 100 ticks)
      auto c0 = cm.step(cs, cal, dev_st, lat, lon, mgr, true, false, true, ServiceHealthSnapshot{}, &ps_ok);
      assert(c0.alert_text1 == "Calibration in Progress: 0%");

      // After 105 ticks (1.05 s) with no car connected: CAN Error MUST override Calibration!
      ControlsStateMsg c_can{};
      for (int i = 0; i < 105; ++i) {
        c_can = cm.step(cs, cal, dev_st, lat, lon, mgr, true, false, true, ServiceHealthSnapshot{}, &ps_ok);
      }
      assert(c_can.alert_text1 == "CAN Error: Check Connections");
      assert(!c_can.engageable && !c_can.controls_allowed);
      assert((c_can.active_events_mask & ctrl_ev::kCanBusMissing) != 0);

      // Safety mismatch check: if Panda reports wrong safety_model (e.g. TOYOTA=2 while blank NO_OUTPUT expected)
      PandaStateMsg ps_bad = ps_ok;
      ps_bad.safety_model = 2;  // TOYOTA mismatch!
      auto c_mis = cm.step(cs, cal, dev_st, lat, lon, mgr, true, false, true, ServiceHealthSnapshot{}, &ps_bad);
      assert(c_mis.panda_safety_mismatch);
      assert((c_mis.active_events_mask & ctrl_ev::kControlsMismatch) != 0);
      assert(c_mis.alert_status == AlertStatus::Critical && c_mis.alert_text2 == "Controls Mismatch");

      // Relay malfunction fault bit (bit 0) -> CRITICAL Harness Malfunction
      PandaStateMsg ps_rel = ps_ok;
      ps_rel.faults_mask = 1u;
      auto c_rel = cm.step(cs, cal, dev_st, lat, lon, mgr, true, false, true, ServiceHealthSnapshot{}, &ps_rel);
      assert((c_rel.active_events_mask & ctrl_ev::kRelayMalfunction) != 0);
      assert(c_rel.alert_status == AlertStatus::Critical && c_rel.alert_text2 == "Harness Malfunction");

      // USB comms error -> USB Error alert
      PandaStateMsg ps_usb = ps_ok;
      ps_usb.valid = false;
      auto c_usb = cm.step(cs, cal, dev_st, lat, lon, mgr, true, false, true, ServiceHealthSnapshot{}, &ps_usb);
      assert((c_usb.active_events_mask & ctrl_ev::kUsbError) != 0);
      assert(c_usb.alert_text1 == "USB Error: Reboot Your Device");

      std::cout << "SAFETY_CAN_ALERT_OK\n";
    }
  }
  return 0;
}
"""


def main():
    cpp_path = "/tmp/test_panda_parity.cpp"
    bin_path = "/tmp/test_panda_parity"
    with open(cpp_path, "w") as f:
        f.write(CPP_HARNESS)

    subprocess.check_call([
        "g++", "-std=c++23", "-O2", "-Wall", "-Wextra",
        f"-I{REPO_ROOT}/android_native/cpp/core",
        cpp_path, "-o", bin_path,
    ])

    rng = random.Random(20261216)

    # Suite 1 & 2: Byte-for-byte CAN 2.0 + CAN-FD pack & 64B-chunked unpack parity
    print("=== SUITE 1: CAN 2.0 & CAN-FD Pack/Unpack vs Stock panda/__init__.py ===")
    proc = subprocess.Popen(
        [bin_path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    )

    for bus_offset in (0, 4):
        frames = []
        for i in range(200):
            # Mix 11-bit and 29-bit extended addresses, all 16 CAN-FD DLC lengths, buses 0..7
            addr = rng.randint(0, 0x7FF) if (i % 2 == 0) else rng.randint(0x800, 0x1FFFFFFF)
            src = rng.randint(0, 7)
            dlc_len = DLC_TO_LEN[i % len(DLC_TO_LEN)]
            dat = bytes(rng.getrandbits(8) for _ in range(dlc_len))
            frames.append((addr, src, dat))

        # Stock only packs frames matching [bus_offset, bus_offset + 4)
        stock_filtered = [
            (addr, 0, dat, src - bus_offset)
            for (addr, src, dat) in frames
            if bus_offset <= src < bus_offset + 4
        ]
        expected_wire = stock_pack_can_buffer(stock_filtered)
        stock_unpacked, rem = stock_unpack_can_buffer(expected_wire)
        assert rem == b"" and len(stock_unpacked) == len(stock_filtered)

        proc.stdin.write(f"PACK_AND_UNPACK {bus_offset} {len(frames)}\n")
        for addr, src, dat in frames:
            proc.stdin.write(f"{addr} {src} {len(dat)} {dat.hex() or '00'}\n" if len(dat) else f"{addr} {src} 0 -\n")
        proc.stdin.flush()

        wire_line = proc.stdout.readline().strip().split()
        assert wire_line[0] == "WIRE"
        cpp_wire = bytes.fromhex(wire_line[1]) if len(wire_line) > 1 else b""
        assert cpp_wire == expected_wire, f"Wire mismatch for bus_offset={bus_offset}!"

        cnt_line = proc.stdout.readline().strip().split()
        assert cnt_line[0] == "UNPACK_COUNT"
        n_unp = int(cnt_line[1])
        assert n_unp == len(stock_unpacked)

        for idx in range(n_unp):
            fl = proc.stdout.readline().strip().split()
            assert fl[0] == "FRAME"
            c_addr, c_src, c_len = int(fl[1]), int(fl[2]), int(fl[3])
            c_dat = bytes.fromhex(fl[4]) if (c_len > 0 and len(fl) > 4) else b""
            s_addr, _, s_dat, s_bus = stock_unpacked[idx]
            assert c_addr == s_addr
            assert c_src == s_bus + bus_offset
            assert c_dat == s_dat

        print(f"  bus_offset={bus_offset}: {len(stock_filtered)} frames, {len(cpp_wire)} wire bytes -> 0 diffs (BIT-EXACT)")

    # Suite 3: HEALTH_STRUCT (64B) + CAN_HEALTH_STRUCT (64B) + PandaDaemon state machine
    print("=== SUITE 2: HEALTH_STRUCT (v14) + CAN_HEALTH_STRUCT (v5) + PandaDaemon ===")
    health_bytes = HEALTH_STRUCT.pack(
        12345,   # uptime
        12450,   # voltage mV
        320,     # current mA
        0, 0, 0, 0, 0, 0,  # counters/faults
        0,       # ignition_line
        0,       # ignition_can
        0,       # controls_allowed
        0,       # gas_interceptor
        1,       # car_harness_status (NORMAL)
        0,       # safety_mode (SILENT -> must transition to NO_OUTPUT=17!)
        0,       # safety_param
        0,       # fault_status
        0,       # power_save_enabled (0 -> must enable power_save=1 when ign=0!)
        0,       # heartbeat_lost
        0,       # alternative_experience
        0.125,   # interrupt_load
        0,       # fan_power
        0,       # safety_rx_checks_invalid
        0,       # spi_checksum_error_count
        0,       # fan_stall_count
        1200,    # sbu1_voltage_mV
        1180,    # sbu2_voltage_mV
        2,       # usb_power_mode (CDP)
        0,       # torque_interceptor_detected
    )
    assert len(health_bytes) == 64

    can_health_bytes = CAN_HEALTH_STRUCT.pack(
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 500, 98765, 100, 0,
        500, 2000, 1, 1, 0, 10, 20, 30, 0,
    )
    assert len(can_health_bytes) == 64

    rx_frames = [(0x200 + i, 0, bytes([i & 0xFF] * 8), i % 3) for i in range(40)]
    rx_wire = stock_pack_can_buffer(rx_frames)

    proc.stdin.write(f"DAEMON_TEST {health_bytes.hex()} {can_health_bytes.hex()} {rx_wire.hex()}\n")
    proc.stdin.flush()
    dline = proc.stdout.readline().strip().split()
    assert dline[0] == "DAEMON_OK", f"Unexpected: {dline}"
    assert int(dline[1]) == 12345
    assert int(dline[2]) == 12450
    assert int(dline[3]) == 320
    assert int(dline[4]) == 98765
    assert int(dline[5]) == 500
    assert int(dline[6]) == 40

    sline = proc.stdout.readline().strip()
    assert sline == "SAFETY_CAN_ALERT_OK", f"Unexpected: {sline}"

    proc.stdin.close()
    rc = proc.wait()
    assert rc == 0
    print("  health_t(64B) + can_health_t(64B) + SILENT->NO_OUTPUT + power_save + heartbeat + stale/fail-closed TX -> PASS")
    print("=== SUITE 3: ControlsManager Panda Safety Flags, CAN Error Alert Priority & boardd Helpers ===")
    print("  CAN Error overrides Calibration @ 1.0s, safetyModel mismatch -> CRITICAL, relayMalfunction -> CRITICAL, usbError -> PASS")
    print("\nALL 3 PANDA / BOARDD / CAN-SAFETY PARITY SUITES PASSED BIT-EXACTLY!")


if __name__ == "__main__":
    main()
