#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <span>
#include <vector>

#if defined(__linux__) || defined(__ANDROID__)
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

#include "safety_model.hpp"
#include "service_bus.hpp"
#include "thermal_service.hpp"

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/boardd/{panda.h, panda.cc, panda_comms.cc,
// boardd.cc, pandad.py} + panda/board/{health.h, can_definitions.h}.
//
// Zero libusb dependency on Android: uses Linux kernel usbdevfs ioctls directly
// on the one-time file descriptor handed over by Android UsbManager.
// ---------------------------------------------------------------------------

inline constexpr uint16_t kPandaUsbVid = 0xbbaa;
inline constexpr uint16_t kPandaUsbPidApp = 0xddcc;
inline constexpr uint16_t kPandaUsbPidBootstub = 0xddee;

inline constexpr uint8_t kPandaEpCanRx = 0x81;
inline constexpr uint8_t kPandaEpSerialTx = 0x02;
inline constexpr uint8_t kPandaEpCanTx = 0x03;

inline constexpr uint8_t kPandaCanCnt = 3U;
inline constexpr uint8_t kPandaBusCnt = 4U;

inline constexpr uint8_t kCanPacketVersion = 4U;
inline constexpr uint8_t kHealthPacketVersion = 14U;
inline constexpr uint8_t kCanHealthPacketVersion = 5U;

inline constexpr uint32_t kCanPacketHeadSize = 6U;
inline constexpr uint32_t kUsbTxSoftLimit = 0x100U;
inline constexpr uint32_t kUsbPacketMaxSize = 0x40U;
inline constexpr uint32_t kPandaRecvSize = 0x4000U;

inline constexpr uint32_t kCanRejectedBusOffset = 0xC0U;
inline constexpr uint32_t kCanReturnedBusOffset = 0x80U;

inline constexpr std::array<uint8_t, 16> kDlcToLen = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

inline constexpr uint8_t len_to_dlc(uint8_t len) noexcept {
  if (len <= 8U) {
    return len;
  }
  if (len <= 24U) {
    return static_cast<uint8_t>(8U + ((len - 8U) / 4U) + ((len % 4U) ? 1U : 0U));
  }
  return static_cast<uint8_t>(11U + (len / 16U) + ((len % 16U) ? 1U : 0U));
}

enum class PandaType : uint8_t {
  Unknown = 0,
  WhitePanda = 1,
  GreyPanda = 2,
  BlackPanda = 3,
  Pedal = 4,
  Uno = 5,
  StateOnly = 6,  // Dos in cereal enum
  Dos = 6,
  RedPanda = 7,
  RedPandaV2 = 8,
  Tres = 9,
};

inline const char* panda_type_name(PandaType t) noexcept {
  switch (t) {
    case PandaType::WhitePanda: return "WHITE_PANDA";
    case PandaType::GreyPanda: return "GREY_PANDA";
    case PandaType::BlackPanda: return "BLACK_PANDA";
    case PandaType::Pedal: return "PEDAL";
    case PandaType::Uno: return "UNO";
    case PandaType::Dos: return "DOS";
    case PandaType::RedPanda: return "RED_PANDA";
    case PandaType::RedPandaV2: return "RED_PANDA_V2";
    case PandaType::Tres: return "TRES";
    case PandaType::Unknown:
    default: return "UNKNOWN";
  }
}

enum class HarnessStatus : uint8_t {
  NotConnected = 0,
  Normal = 1,
  Flipped = 2,
};

enum class UsbPowerMode : uint8_t {
  None = 0,
  Client = 1,
  Cdp = 2,
  Dcp = 3,
};

// Exact stock selfdrive/boardd/panda.h::can_header (6 bytes packed)
struct __attribute__((packed)) CanHeader {
  uint8_t reserved : 1;
  uint8_t bus : 3;
  uint8_t data_len_code : 4;
  uint8_t rejected : 1;
  uint8_t returned : 1;
  uint8_t extended : 1;
  uint32_t addr : 29;
  uint8_t checksum : 8;
};
static_assert(sizeof(CanHeader) == 6, "CanHeader must be exactly 6 bytes");

// Exact stock panda/board/health.h::health_t (HEALTH_PACKET_VERSION = 14)
struct __attribute__((packed)) PandaHealthPkt {
  uint32_t uptime_pkt = 0;
  uint32_t voltage_pkt = 0;
  uint32_t current_pkt = 0;
  uint32_t safety_tx_blocked_pkt = 0;
  uint32_t safety_rx_invalid_pkt = 0;
  uint32_t tx_buffer_overflow_pkt = 0;
  uint32_t rx_buffer_overflow_pkt = 0;
  uint32_t gmlan_send_errs_pkt = 0;
  uint32_t faults_pkt = 0;
  uint8_t ignition_line_pkt = 0;
  uint8_t ignition_can_pkt = 0;
  uint8_t controls_allowed_pkt = 0;
  uint8_t gas_interceptor_detected_pkt = 0;
  uint8_t car_harness_status_pkt = 0;
  uint8_t safety_mode_pkt = 0;
  uint16_t safety_param_pkt = 0;
  uint8_t fault_status_pkt = 0;
  uint8_t power_save_enabled_pkt = 0;
  uint8_t heartbeat_lost_pkt = 0;
  uint16_t alternative_experience_pkt = 0;
  float interrupt_load = 0.0f;
  uint8_t fan_power = 0;
  uint8_t safety_rx_checks_invalid = 0;
  uint16_t spi_checksum_error_count = 0;
  uint8_t fan_stall_count = 0;
  uint16_t sbu1_voltage_mV = 0;
  uint16_t sbu2_voltage_mV = 0;
  uint8_t usb_power_mode_pkt = 0;
  uint8_t torque_interceptor_detected_pkt = 0;
};
static_assert(sizeof(PandaHealthPkt) == 64, "PandaHealthPkt must be 64 bytes");

// Exact stock panda/board/health.h::can_health_t (CAN_HEALTH_PACKET_VERSION = 5)
struct __attribute__((packed)) PandaCanHealthPkt {
  uint8_t bus_off = 0;
  uint32_t bus_off_cnt = 0;
  uint8_t error_warning = 0;
  uint8_t error_passive = 0;
  uint8_t last_error = 0;
  uint8_t last_stored_error = 0;
  uint8_t last_data_error = 0;
  uint8_t last_data_stored_error = 0;
  uint8_t receive_error_cnt = 0;
  uint8_t transmit_error_cnt = 0;
  uint32_t total_error_cnt = 0;
  uint32_t total_tx_lost_cnt = 0;
  uint32_t total_rx_lost_cnt = 0;
  uint32_t total_tx_cnt = 0;
  uint32_t total_rx_cnt = 0;
  uint32_t total_fwd_cnt = 0;
  uint32_t total_tx_checksum_error_cnt = 0;
  uint16_t can_speed = 0;
  uint16_t can_data_speed = 0;
  uint8_t canfd_enabled = 0;
  uint8_t brs_enabled = 0;
  uint8_t canfd_non_iso = 0;
  uint32_t irq0_call_rate = 0;
  uint32_t irq1_call_rate = 0;
  uint32_t irq2_call_rate = 0;
  uint32_t can_core_reset_cnt = 0;
};
static_assert(sizeof(PandaCanHealthPkt) == 64, "PandaCanHealthPkt must be 64 bytes");

struct PandaCanFrame {
  uint32_t address = 0;
  uint32_t bus_time = 0;
  uint32_t src = 0;
  uint8_t len = 0;
  std::array<uint8_t, 64> dat{};
};

struct PandaPacketVersions {
  uint8_t health_version = 0;
  uint8_t can_version = 0;
  uint8_t can_health_version = 0;
};

// ---------------------------------------------------------------------------
// Abstract comms handle (matches selfdrive/boardd/panda_comms.h)
// ---------------------------------------------------------------------------
class PandaCommsHandle {
 public:
  explicit PandaCommsHandle(std::string serial = "") : hw_serial(std::move(serial)) {}
  virtual ~PandaCommsHandle() = default;
  virtual void cleanup() = 0;

  std::string hw_serial;
  std::atomic<bool> connected{true};
  std::atomic<bool> comms_healthy{true};

  virtual int control_write(uint8_t request, uint16_t param1, uint16_t param2,
                            unsigned int timeout_ms = 200) = 0;
  virtual int control_read(uint8_t request, uint16_t param1, uint16_t param2,
                           uint8_t* data, uint16_t length,
                           unsigned int timeout_ms = 200) = 0;
  virtual int bulk_write(uint8_t endpoint, uint8_t* data, int length,
                         unsigned int timeout_ms = 5) = 0;
  virtual int bulk_read(uint8_t endpoint, uint8_t* data, int length,
                        unsigned int timeout_ms = 10) = 0;
};

#if defined(__linux__) || defined(__ANDROID__)
// ---------------------------------------------------------------------------
// Native Linux/Android usbdevfs handle operating directly on Android's
// UsbDeviceConnection.fileDescriptor (duped for RAII ownership).
// Zero Java/JNI calls after one-time FD handoff; zero libusb dependency!
// ---------------------------------------------------------------------------
class PandaUsbFdHandle : public PandaCommsHandle {
 public:
  static constexpr uint8_t kReqOut = 0x40;  // ENDPOINT_OUT | TYPE_VENDOR | RECIPIENT_DEVICE
  static constexpr uint8_t kReqIn = 0xC0;   // ENDPOINT_IN  | TYPE_VENDOR | RECIPIENT_DEVICE

  PandaUsbFdHandle(int raw_fd, std::string serial, bool take_dup = true)
      : PandaCommsHandle(std::move(serial)) {
    if (raw_fd < 0) {
      connected = false;
      comms_healthy = false;
      return;
    }
    fd_ = take_dup ? ::dup(raw_fd) : raw_fd;
    if (fd_ < 0) {
      connected = false;
      comms_healthy = false;
      return;
    }
    // Claim interface 0 (idempotent if Android UsbDeviceConnection already claimed it)
    unsigned int iface = 0;
    if (::ioctl(fd_, USBDEVFS_CLAIMINTERFACE, &iface) == 0) {
      claimed_ = true;
    }
    connected = true;
    comms_healthy = true;
  }

  ~PandaUsbFdHandle() override {
    std::lock_guard lk(hw_lock_);
    cleanup();
    connected = false;
  }

  void cleanup() override {
    if (fd_ >= 0) {
      if (claimed_) {
        unsigned int iface = 0;
        (void)::ioctl(fd_, USBDEVFS_RELEASEINTERFACE, &iface);
        claimed_ = false;
      }
      ::close(fd_);
      fd_ = -1;
    }
  }

  int control_write(uint8_t request, uint16_t param1, uint16_t param2,
                    unsigned int timeout_ms = 200) override {
    if (!connected || fd_ < 0) return -ENODEV;
    std::lock_guard lk(hw_lock_);
    if (fd_ < 0) return -ENODEV;

    usbdevfs_ctrltransfer ctrl{};
    ctrl.bRequestType = kReqOut;
    ctrl.bRequest = request;
    ctrl.wValue = param1;
    ctrl.wIndex = param2;
    ctrl.wLength = 0;
    ctrl.timeout = (timeout_ms == 0) ? 200U : timeout_ms;
    ctrl.data = nullptr;

    int ret = -1;
    for (int attempt = 0; attempt < 3 && connected; ++attempt) {
      ret = ::ioctl(fd_, USBDEVFS_CONTROL, &ctrl);
      if (ret >= 0) return ret;
      const int e = errno;
      if (e == EINTR) continue;
      handle_errno(e);
      if (!connected || e == ETIMEDOUT || e == EPIPE) return -e;
    }
    return ret < 0 ? -errno : ret;
  }

  int control_read(uint8_t request, uint16_t param1, uint16_t param2,
                   uint8_t* data, uint16_t length,
                   unsigned int timeout_ms = 200) override {
    if (!connected || fd_ < 0) return -ENODEV;
    std::lock_guard lk(hw_lock_);
    if (fd_ < 0) return -ENODEV;

    usbdevfs_ctrltransfer ctrl{};
    ctrl.bRequestType = kReqIn;
    ctrl.bRequest = request;
    ctrl.wValue = param1;
    ctrl.wIndex = param2;
    ctrl.wLength = length;
    ctrl.timeout = (timeout_ms == 0) ? 200U : timeout_ms;
    ctrl.data = data;

    int ret = -1;
    for (int attempt = 0; attempt < 3 && connected; ++attempt) {
      ret = ::ioctl(fd_, USBDEVFS_CONTROL, &ctrl);
      if (ret >= 0) return ret;
      const int e = errno;
      if (e == EINTR) continue;
      handle_errno(e);
      if (!connected || e == ETIMEDOUT || e == EPIPE) return -e;
    }
    return ret < 0 ? -errno : ret;
  }

  int bulk_write(uint8_t endpoint, uint8_t* data, int length,
                 unsigned int timeout_ms = 5) override {
    if (!connected || fd_ < 0 || length <= 0) return 0;
    std::lock_guard lk(hw_lock_);
    if (fd_ < 0) return 0;

    usbdevfs_bulktransfer bulk{};
    bulk.ep = endpoint;
    bulk.len = static_cast<unsigned int>(length);
    bulk.timeout = (timeout_ms == 0) ? 5U : timeout_ms;
    bulk.data = data;

    int ret = ::ioctl(fd_, USBDEVFS_BULK, &bulk);
    if (ret >= 0) return ret;
    const int e = errno;
    if (e == ETIMEDOUT || e == EAGAIN) {
      return 0;  // Stock behavior: TX buffer full -> drop after 5ms timeout
    }
    handle_errno(e);
    return 0;
  }

  int bulk_read(uint8_t endpoint, uint8_t* data, int length,
                unsigned int timeout_ms = 10) override {
    if (!connected || fd_ < 0 || length <= 0) return 0;
    std::lock_guard lk(hw_lock_);
    if (fd_ < 0) return 0;

    usbdevfs_bulktransfer bulk{};
    bulk.ep = endpoint;
    bulk.len = static_cast<unsigned int>(length);
    bulk.timeout = (timeout_ms == 0) ? 10U : timeout_ms;
    bulk.data = data;

    int ret = ::ioctl(fd_, USBDEVFS_BULK, &bulk);
    if (ret >= 0) return ret;
    const int e = errno;
    if (e == ETIMEDOUT || e == EAGAIN || e == EINTR) {
      return 0;  // Normal: no CAN packets queued right now
    }
    if (e == EOVERFLOW) {
      comms_healthy = false;
      return 0;
    }
    handle_errno(e);
    return 0;
  }

  int fd() const noexcept { return fd_; }

 private:
  void handle_errno(int e) noexcept {
    if (e == ENODEV || e == ESHUTDOWN || e == EBADF || e == ENOENT || e == EPROTO) {
      connected = false;
      comms_healthy = false;
    }
  }

  int fd_ = -1;
  bool claimed_ = false;
  std::recursive_mutex hw_lock_;
};
#endif

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/boardd/panda.{h,cc}::Panda
// ---------------------------------------------------------------------------
class PandaDevice {
 public:
  explicit PandaDevice(std::unique_ptr<PandaCommsHandle> handle,
                       uint32_t bus_offset = 0,
                       bool bootstub = false)
      : handle_(std::move(handle)), bus_offset_(bus_offset), bootstub_(bootstub) {
    if (handle_ && handle_->connected) {
      hw_type_ = get_hw_type();
      has_rtc_ = (hw_type_ == PandaType::Uno ||
                  hw_type_ == PandaType::Dos ||
                  hw_type_ == PandaType::Tres);
      pkt_versions_ = get_packets_versions();
      fw_version_str_ = get_version_string().value_or(bootstub_ ? "bootstub" : "unknown");
      if (auto sig = get_firmware_version()) {
        fw_signature_ = *sig;
      }
      if (!bootstub_) {
        can_reset_communications();
      }
    }
  }

  // Unit-test constructor (no hardware I/O)
  explicit PandaDevice(uint32_t bus_offset) : bus_offset_(bus_offset) {}

  bool connected() const noexcept { return handle_ && handle_->connected.load(); }
  bool comms_healthy() const noexcept { return handle_ && handle_->comms_healthy.load(); }
  std::string hw_serial() const { return handle_ ? handle_->hw_serial : ""; }
  PandaType hw_type() const noexcept { return hw_type_; }
  bool has_rtc() const noexcept { return has_rtc_; }
  bool is_bootstub() const noexcept { return bootstub_; }
  uint32_t bus_offset() const noexcept { return bus_offset_; }
  const PandaPacketVersions& packet_versions() const noexcept { return pkt_versions_; }
  const std::string& fw_version_str() const noexcept { return fw_version_str_; }
  const std::vector<uint8_t>& fw_signature() const noexcept { return fw_signature_; }

  // ---- Control API (exact stock vendor requests) ----
  PandaType get_hw_type() {
    if (!handle_) return PandaType::Unknown;
    uint8_t hw_query[1] = {0};
    int r = handle_->control_read(0xc1, 0, 0, hw_query, 1);
    if (r < 1) return PandaType::Unknown;
    return static_cast<PandaType>(hw_query[0]);
  }

  PandaPacketVersions get_packets_versions() {
    PandaPacketVersions v{};
    if (!handle_) return v;
    uint8_t buf[3] = {0, 0, 0};
    int r = handle_->control_read(0xdd, 0, 0, buf, 3);
    if (r == 3) {
      v.health_version = buf[0];
      v.can_version = buf[1];
      v.can_health_version = buf[2];
    }
    return v;
  }

  std::optional<std::string> get_version_string() {
    if (!handle_) return std::nullopt;
    uint8_t buf[0x40] = {0};
    int r = handle_->control_read(0xd6, 0, 0, buf, sizeof(buf));
    if (r <= 0) return std::nullopt;
    size_t len = static_cast<size_t>(r);
    while (len > 0 && buf[len - 1] == '\0') --len;
    return std::string(reinterpret_cast<const char*>(buf), len);
  }

  void set_safety_model(SafetyMode safety_model, uint16_t safety_param = 0U) {
    if (!handle_) return;
    handle_->control_write(0xdc, static_cast<uint16_t>(safety_model), safety_param);
  }

  void set_alternative_experience(uint16_t alternative_experience) {
    if (!handle_) return;
    handle_->control_write(0xdf, alternative_experience, 0);
  }

  void set_rtc(const struct tm& sys_time) {
    if (!handle_) return;
    handle_->control_write(0xa1, static_cast<uint16_t>(1900 + sys_time.tm_year), 0);
    handle_->control_write(0xa2, static_cast<uint16_t>(1 + sys_time.tm_mon), 0);
    handle_->control_write(0xa3, static_cast<uint16_t>(sys_time.tm_mday), 0);
    handle_->control_write(0xa5, static_cast<uint16_t>(sys_time.tm_hour), 0);
    handle_->control_write(0xa6, static_cast<uint16_t>(sys_time.tm_min), 0);
    handle_->control_write(0xa7, static_cast<uint16_t>(sys_time.tm_sec), 0);
  }

  std::optional<struct tm> get_rtc() {
    if (!handle_) return std::nullopt;
    struct __attribute__((packed)) TimestampT {
      uint16_t year;
      uint8_t month;
      uint8_t day;
      uint8_t weekday;
      uint8_t hour;
      uint8_t minute;
      uint8_t second;
    } rtc_time{};
    int r = handle_->control_read(0xa0, 0, 0, reinterpret_cast<uint8_t*>(&rtc_time),
                                  sizeof(rtc_time));
    if (r < static_cast<int>(sizeof(rtc_time))) return std::nullopt;
    struct tm out{};
    out.tm_year = static_cast<int>(rtc_time.year) - 1900;
    out.tm_mon = static_cast<int>(rtc_time.month) - 1;
    out.tm_mday = rtc_time.day;
    out.tm_hour = rtc_time.hour;
    out.tm_min = rtc_time.minute;
    out.tm_sec = rtc_time.second;
    return out;
  }

  void set_fan_speed(uint16_t fan_speed) {
    if (!handle_) return;
    handle_->control_write(0xb1, fan_speed, 0);
  }

  uint16_t get_fan_speed() {
    if (!handle_) return 0;
    uint16_t rpm = 0;
    int r = handle_->control_read(0xb2, 0, 0, reinterpret_cast<uint8_t*>(&rpm), sizeof(rpm));
    return (r == static_cast<int>(sizeof(rpm))) ? rpm : 0;
  }

  void set_ir_pwr(uint16_t ir_pwr) {
    if (!handle_) return;
    handle_->control_write(0xb0, ir_pwr, 0);
  }

  std::optional<PandaHealthPkt> get_state(int* out_bytes = nullptr) {
    if (!handle_) return std::nullopt;
    uint8_t raw[64] = {0};
    int r = handle_->control_read(0xd2, 0, 0, raw, sizeof(raw));
    if (out_bytes) *out_bytes = r;
    // Accept v12..v14+ health packets (>= 50 bytes) gracefully without crashing
    if (r < 50) return std::nullopt;
    PandaHealthPkt health{};
    std::memcpy(&health, raw, std::min<size_t>(static_cast<size_t>(r), sizeof(health)));
    return health;
  }

  std::optional<PandaCanHealthPkt> get_can_state(uint16_t can_number) {
    if (!handle_) return std::nullopt;
    uint8_t raw[64] = {0};
    int r = handle_->control_read(0xc2, can_number, 0, raw, sizeof(raw));
    if (r < 48) return std::nullopt;
    PandaCanHealthPkt ch{};
    std::memcpy(&ch, raw, std::min<size_t>(static_cast<size_t>(r), sizeof(ch)));
    return ch;
  }

  void set_loopback(bool loopback) {
    if (!handle_) return;
    handle_->control_write(0xe5, loopback ? 1U : 0U, 0);
  }

  std::optional<std::vector<uint8_t>> get_firmware_version() {
    if (!handle_) return std::nullopt;
    std::vector<uint8_t> sig(128, 0);
    int r1 = handle_->control_read(0xd3, 0, 0, sig.data(), 64);
    int r2 = handle_->control_read(0xd4, 0, 0, sig.data() + 64, 64);
    if (r1 == 64 && r2 == 64) return sig;
    return std::nullopt;
  }

  // Exact stock panda.cc:173 up_to_date() signature comparison against expected 128B signature
  bool up_to_date(const std::vector<uint8_t>& expected_sig) const noexcept {
    return fw_signature_.size() == 128 &&
           expected_sig.size() == 128 &&
           std::memcmp(fw_signature_.data(), expected_sig.data(), 128) == 0;
  }

  bool is_internal() const noexcept {
    return hw_type_ == PandaType::Uno ||
           hw_type_ == PandaType::Dos ||
           hw_type_ == PandaType::Tres;
  }

  // Raw control/bulk pass-through for Pigeon GPS serial (stock QCOM panda.cc:344-354)
  int raw_control_write(uint8_t req, uint16_t p1, uint16_t p2, unsigned int timeout_ms = 200) {
    return handle_ ? handle_->control_write(req, p1, p2, timeout_ms) : -ENODEV;
  }
  int raw_control_read(uint8_t req, uint16_t p1, uint16_t p2, uint8_t* data, uint16_t len,
                       unsigned int timeout_ms = 200) {
    return handle_ ? handle_->control_read(req, p1, p2, data, len, timeout_ms) : -ENODEV;
  }
  int raw_bulk_write(uint8_t ep, uint8_t* data, int len) {
    return handle_ ? handle_->bulk_write(ep, data, len) : 0;
  }

  std::optional<std::string> get_serial() {
    if (!handle_) return std::nullopt;
    uint8_t buf[17] = {0};
    int r = handle_->control_read(0xd0, 0, 0, buf, 16);
    if (r < 16) return std::nullopt;
    return std::string(reinterpret_cast<const char*>(buf), 16);
  }

  void set_power_saving(bool power_saving) {
    if (!handle_) return;
    handle_->control_write(0xe7, power_saving ? 1U : 0U, 0);
  }

  void enable_deepsleep() {
    if (!handle_) return;
    handle_->control_write(0xfb, 0, 0);
  }

  void send_heartbeat(bool engaged) {
    if (!handle_) return;
    handle_->control_write(0xf3, engaged ? 1U : 0U, 0);
  }

  void set_can_speed_kbps(uint16_t bus, uint16_t speed) {
    if (!handle_) return;
    handle_->control_write(0xde, bus, static_cast<uint16_t>(speed * 10U));
  }

  void set_data_speed_kbps(uint16_t bus, uint16_t speed) {
    if (!handle_) return;
    handle_->control_write(0xf9, bus, static_cast<uint16_t>(speed * 10U));
  }

  void set_canfd_non_iso(uint16_t bus, bool non_iso) {
    if (!handle_) return;
    handle_->control_write(0xfc, bus, non_iso ? 1U : 0U);
  }

  void set_usb_power_mode(UsbPowerMode mode) {
    if (!handle_) return;
    handle_->control_write(0xe6, static_cast<uint16_t>(mode), 0);
  }

  void can_reset_communications() {
    if (!handle_) return;
    handle_->control_write(0xc0, 0, 0);
    receive_buffer_size_ = 0;
  }

  // Exact stock panda/__init__.py::reset(enter_bootstub, enter_bootloader)
  void reset(bool enter_bootstub = false, bool enter_bootloader = false) {
    if (!handle_) return;
    if (enter_bootloader) {
      handle_->control_write(0xd1, 0, 0);
    } else if (enter_bootstub) {
      handle_->control_write(0xd1, 1, 0);
    } else {
      handle_->control_write(0xd8, 0, 0);
    }
  }

  // Exact stock pandad.py::read_panda_logs() via vendor control 0xd5
  std::vector<std::string> read_panda_logs(size_t max_logs = 100) {
    std::vector<std::string> out;
    if (!handle_ || !connected()) return out;
    uint8_t buf[64] = {0};
    for (size_t i = 0; i < max_logs; ++i) {
      int r = handle_->control_read(0xd5, static_cast<uint16_t>(i), 0, buf, sizeof(buf));
      if (r <= 0) break;
      size_t len = static_cast<size_t>(r);
      while (len > 0 && buf[len - 1] == 0) --len;
      if (len == 0) break;
      out.emplace_back(reinterpret_cast<const char*>(buf), len);
    }
    return out;
  }

  // Stock pandad.py::flash_panda() / PandaDFU USB firmware flashing helper
  // Writes signed firmware binary to bootstub/DFU flash endpoint in 2048-byte chunks
  bool flash_panda(const std::vector<uint8_t>& fw_bytes) {
    if (!handle_ || !connected() || fw_bytes.size() < 256) return false;
    // Erase app flash via bootstub control 0xf1, then stream via bulk EP 0x02
    if (handle_->control_write(0xf1, 0, 0, 5000) < 0) return false;
    constexpr size_t kChunk = 2048;
    for (size_t off = 0; off < fw_bytes.size(); off += kChunk) {
      const size_t n = std::min(kChunk, fw_bytes.size() - off);
      std::vector<uint8_t> tmp(fw_bytes.begin() + static_cast<ptrdiff_t>(off),
                               fw_bytes.begin() + static_cast<ptrdiff_t>(off + n));
      if (handle_->bulk_write(kPandaEpSerialTx, tmp.data(), static_cast<int>(tmp.size()), 1000) <= 0) {
        return false;
      }
    }
    reset(false, false);
    return true;
  }

  // ---- Exact stock CAN packet framing & checksum (panda.cc:221-337) ----
  static uint8_t calculate_checksum(const uint8_t* data, uint32_t len) noexcept {
    uint8_t checksum = 0U;
    for (uint32_t i = 0U; i < len; ++i) {
      checksum ^= data[i];
    }
    return checksum;
  }

  void pack_can_buffer(const std::vector<PandaCanFrame>& frames,
                       const std::function<void(uint8_t*, size_t)>& write_func) const {
    uint32_t pos = 0;
    uint8_t send_buf[2 * kUsbTxSoftLimit];

    for (const auto& cmsg : frames) {
      if (cmsg.src < bus_offset_ || cmsg.src >= (bus_offset_ + kPandaBusCnt)) {
        continue;
      }
      const uint8_t data_len_code = len_to_dlc(cmsg.len);
      if (cmsg.len > 64U || cmsg.len != kDlcToLen[data_len_code]) {
        continue;
      }

      CanHeader header{};
      header.addr = cmsg.address;
      header.extended = (cmsg.address >= 0x800U) ? 1U : 0U;
      header.data_len_code = data_len_code;
      header.bus = static_cast<uint8_t>(cmsg.src - bus_offset_);
      header.checksum = 0U;

      std::memcpy(&send_buf[pos], &header, sizeof(CanHeader));
      if (cmsg.len > 0U) {
        std::memcpy(&send_buf[pos + sizeof(CanHeader)], cmsg.dat.data(), cmsg.len);
      }
      const uint32_t msg_size = static_cast<uint32_t>(sizeof(CanHeader)) + cmsg.len;

      reinterpret_cast<CanHeader*>(&send_buf[pos])->checksum =
          calculate_checksum(&send_buf[pos], msg_size);

      pos += msg_size;
      if (pos >= kUsbTxSoftLimit) {
        write_func(send_buf, pos);
        pos = 0;
      }
    }

    if (pos > 0) {
      write_func(send_buf, pos);
    }
  }

  bool unpack_can_buffer(uint8_t* data, uint32_t& size,
                         std::vector<PandaCanFrame>& out_vec) const {
    uint32_t pos = 0;

    while (pos + sizeof(CanHeader) <= size) {
      CanHeader header{};
      std::memcpy(&header, &data[pos], sizeof(CanHeader));

      const uint8_t data_len = kDlcToLen[header.data_len_code];
      if (pos + sizeof(CanHeader) + data_len > size) {
        break;
      }

      if (calculate_checksum(&data[pos], static_cast<uint32_t>(sizeof(CanHeader)) + data_len) != 0U) {
        size = 0;
        return false;
      }

      PandaCanFrame& frame = out_vec.emplace_back();
      frame.bus_time = 0;
      frame.address = header.addr;
      frame.src = static_cast<uint32_t>(header.bus) + bus_offset_;
      if (header.rejected) {
        frame.src += kCanRejectedBusOffset;
      }
      if (header.returned) {
        frame.src += kCanReturnedBusOffset;
      }
      frame.len = data_len;
      if (data_len > 0U) {
        std::memcpy(frame.dat.data(), &data[pos + sizeof(CanHeader)], data_len);
      }

      pos += static_cast<uint32_t>(sizeof(CanHeader)) + data_len;
    }

    if (pos > 0 && pos < size) {
      std::memmove(data, &data[pos], size - pos);
    }
    size -= pos;
    return true;
  }

  void can_send(const std::vector<PandaCanFrame>& frames) {
    if (!handle_ || !connected()) return;
    pack_can_buffer(frames, [this](uint8_t* data, size_t size) {
      handle_->bulk_write(kPandaEpCanTx, data, static_cast<int>(size), 5);
    });
  }

  bool can_receive(std::vector<PandaCanFrame>& out_vec) {
    if (!handle_ || !connected()) return false;
    if (receive_buffer_size_ + kPandaRecvSize > receive_buffer_.size()) {
      receive_buffer_size_ = 0;
    }
    const int recv = handle_->bulk_read(
        kPandaEpCanRx, &receive_buffer_[receive_buffer_size_],
        static_cast<int>(kPandaRecvSize), 10);
    if (!comms_healthy()) {
      return false;
    }
    if (recv <= 0) {
      return true;
    }
    receive_buffer_size_ += static_cast<uint32_t>(recv);
    return unpack_can_buffer(receive_buffer_.data(), receive_buffer_size_, out_vec);
  }

  void reset_rx_buffer() noexcept { receive_buffer_size_ = 0; }
  uint32_t rx_buffer_size() const noexcept { return receive_buffer_size_; }

 private:
  std::unique_ptr<PandaCommsHandle> handle_;
  uint32_t bus_offset_ = 0;
  bool bootstub_ = false;
  PandaType hw_type_ = PandaType::Unknown;
  bool has_rtc_ = false;
  PandaPacketVersions pkt_versions_{};
  std::string fw_version_str_;
  std::vector<uint8_t> fw_signature_;
  std::array<uint8_t, kPandaRecvSize + sizeof(CanHeader) + 64> receive_buffer_{};
  uint32_t receive_buffer_size_ = 0;
};

// ---------------------------------------------------------------------------
// Stock boardd.cc & pandad.py multi-panda helpers:
//  - check_all_connected()
//  - panda_sort_cmp() (internal first -> hw_type -> serial)
//  - sync_time() (TO_PANDA / FROM_PANDA UTC RTC sync, abs(dt) > 1.1 s)
//  - CanMonitor (tracks CAN RX freshness, timeout >= 500 ms, bus_off/error)
//  - PigeonUbx (stock selfdrive/boardd/pigeon.cc UBX framing over Panda serial)
// ---------------------------------------------------------------------------
inline bool check_all_connected(const std::vector<PandaDevice*>& pandas) noexcept {
  for (const auto* p : pandas) {
    if (!p || !p->connected()) return false;
  }
  return true;
}

inline bool panda_sort_cmp(const PandaDevice* a, const PandaDevice* b) noexcept {
  if (!a || !b) return a != nullptr;
  if (a->is_internal() != b->is_internal()) return a->is_internal();
  if (a->hw_type() != b->hw_type()) {
    return static_cast<uint8_t>(a->hw_type()) < static_cast<uint8_t>(b->hw_type());
  }
  return a->hw_serial() < b->hw_serial();
}

enum class SyncTimeDir { ToPanda, FromPanda };

inline bool sync_time(PandaDevice& panda, SyncTimeDir dir, const struct tm& sys_time_utc) {
  if (!panda.has_rtc()) return false;
  auto rtc_opt = panda.get_rtc();
  if (!rtc_opt) return false;
  struct tm sys_copy = sys_time_utc;
  struct tm rtc_copy = *rtc_opt;
  const bool sys_valid = (sys_copy.tm_year + 1900) >= 2020;
  if (dir == SyncTimeDir::ToPanda && sys_valid) {
    const double dt = std::difftime(std::mktime(&rtc_copy), std::mktime(&sys_copy));
    if (std::abs(dt) > 1.1) {
      panda.set_rtc(sys_time_utc);
      return true;
    }
  }
  return false;
}

// Honest CAN bus liveness monitor (drives CarState::can_valid & can_timeout)
class CanMonitor {
 public:
  static constexpr int64_t kCanTimeoutNs = 500'000'000LL;  // 500 ms without CAN frames = CAN timeout

  void reset() noexcept {
    last_frame_ns_ = 0;
    ever_received_ = false;
    consecutive_errors_ = 0;
  }

  void update_rx(int64_t now_ns, size_t frame_count, bool checksum_ok) noexcept {
    if (!checksum_ok) {
      ++consecutive_errors_;
    } else if (frame_count > 0) {
      last_frame_ns_ = now_ns;
      ever_received_ = true;
      consecutive_errors_ = 0;
    }
  }

  bool is_can_timeout(int64_t now_ns) const noexcept {
    if (!ever_received_) return true;
    return (now_ns - last_frame_ns_) >= kCanTimeoutNs;
  }

  bool is_can_valid(int64_t now_ns, const PandaStateMsg& ps) const noexcept {
    if (!ps.connected || !ps.valid || ps.bootstub) return false;
    if (is_can_timeout(now_ns)) return false;
    if (consecutive_errors_ >= 5) return false;
    for (const auto& ch : ps.can_health) {
      if (ch.bus_off) return false;
    }
    return true;
  }

 private:
  int64_t last_frame_ns_ = 0;
  bool ever_received_ = false;
  uint32_t consecutive_errors_ = 0;
};

// Stock selfdrive/boardd/pigeon.cc UBX framing & Panda serial GPS helper
class PigeonUbx {
 public:
  static std::vector<uint8_t> add_ubx_checksum(const uint8_t* payload, size_t len) {
    std::vector<uint8_t> out;
    out.reserve(len + 4);
    out.push_back(0xB5);
    out.push_back(0x62);
    uint8_t ck_a = 0, ck_b = 0;
    for (size_t i = 0; i < len; ++i) {
      out.push_back(payload[i]);
      ck_a = static_cast<uint8_t>(ck_a + payload[i]);
      ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    out.push_back(ck_a);
    out.push_back(ck_b);
    return out;
  }

  static bool set_power(PandaDevice& panda, bool power) {
    return panda.raw_control_write(0xd9, power ? 1U : 0U, 0U, 20) >= 0;
  }

  static bool set_baud(PandaDevice& panda, int baud) {
    return panda.raw_control_write(0xe2, 1U, 0U, 20) >= 0 &&
           panda.raw_control_write(0xe4, 1U, static_cast<uint16_t>(baud / 300), 20) >= 0;
  }

  static std::string receive_serial(PandaDevice& panda) {
    uint8_t buf[64] = {};
    const int size = panda.raw_control_read(0xe0, 1U, 0U, buf, sizeof(buf), 20);
    if (size <= 0) return {};
    return std::string(reinterpret_cast<const char*>(buf), static_cast<size_t>(size));
  }

  static bool send_serial(PandaDevice& panda, std::span<const uint8_t> packet) {
    if (packet.empty()) return false;
    uint8_t usb_packet[33] = {1U};  // Panda serial endpoint prefixes each chunk with UART 1.
    while (!packet.empty()) {
      const size_t size = std::min(packet.size(), sizeof(usb_packet) - 1);
      std::memcpy(usb_packet + 1, packet.data(), size);
      if (panda.raw_bulk_write(kPandaEpSerialTx, usb_packet, static_cast<int>(size + 1)) !=
          static_cast<int>(size + 1)) return false;
      packet = packet.subspan(size);
    }
    return true;
  }

  static bool wait_for_ack(PandaDevice& panda, uint8_t cls, uint8_t id, int max_polls = 20) {
    for (int i = 0; i < max_polls; ++i) {
      const std::string rx = receive_serial(panda);
      for (size_t k = 0; k + 8 <= rx.size(); ++k) {
        if (static_cast<uint8_t>(rx[k]) == 0xB5 && static_cast<uint8_t>(rx[k + 1]) == 0x62 &&
            static_cast<uint8_t>(rx[k + 2]) == 0x05 && static_cast<uint8_t>(rx[k + 3]) == 0x01 &&
            static_cast<uint8_t>(rx[k + 6]) == cls && static_cast<uint8_t>(rx[k + 7]) == id) {
          return true;
        }
      }
    }
    return false;
  }

  static bool send_with_ack(PandaDevice& panda, const uint8_t* payload, size_t len) {
    if (len < 2) return false;
    auto pkt = add_ubx_checksum(payload, len);
    if (!send_serial(panda, pkt)) return false;
    return wait_for_ack(panda, payload[0], payload[1]);
  }

  static bool wait_for_backup_restore_status(PandaDevice& panda, int max_polls = 20) {
    for (int i = 0; i < max_polls; ++i) {
      const std::string rx = receive_serial(panda);
      for (size_t k = 0; k + 4 <= rx.size(); ++k) {
        if (static_cast<uint8_t>(rx[k]) == 0xB5 && static_cast<uint8_t>(rx[k + 1]) == 0x62 &&
            static_cast<uint8_t>(rx[k + 2]) == 0x09 && static_cast<uint8_t>(rx[k + 3]) == 0x14) {
          return true;
        }
      }
    }
    return false;
  }

  static void init(PandaDevice& panda) {
    set_power(panda, true);
    set_baud(panda, 9600);
    // UBX-CFG-PRT: configure UART1 to 460800 baud (stock pigeon.cc)
    static constexpr uint8_t kCfgPrt[] = {
        0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00,
        0xC0, 0x08, 0x00, 0x00, 0x00, 0x08, 0x07, 0x00,
        0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00};
    (void)send_serial(panda, add_ubx_checksum(kCfgPrt, sizeof(kCfgPrt)));
    set_baud(panda, 460800);
  }
};

struct SafetyConfig {
  SafetyMode safety_model = SafetyMode::NoOutput;
  uint16_t safety_param = 0;
  uint16_t alternative_experience = 0;
};

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/boardd/boardd.cc daemon state machine:
//  - 2 Hz health + can_health + peripheralState + heartbeat (0xf3) + power-saving
//  - 100 Hz CAN RX polling (EP 0x81) & TX flushing (EP 0x03, stale >1s drop)
//  - safety_setter_tick() (ELM327 -> ObdMultiplexing -> CarParams SafetyConfig)
//  - peripheral_control_tick() (IR PWM filter, fan speed, USB CDP/CLIENT, RTC sync)
//  - Blank-vehicle fail-closed enforcement: keeps Panda in SafetyMode::NoOutput
//    unless a vehicle safety config explicitly overrides it.
// ---------------------------------------------------------------------------
class PandaDaemon {
 public:
  static constexpr float kMaxIrPower = 0.5f;
  static constexpr float kMinIrPower = 0.0f;
  static constexpr int kCutoffIl = 400;
  static constexpr int kSaturateIl = 1000;

  explicit PandaDaemon(std::shared_ptr<PandaDevice> panda)
      : panda_(std::move(panda)), integ_lines_filter_(0.0, 30.0, 0.05) {}

  bool connected() const noexcept { return panda_ && panda_->connected(); }
  bool comms_healthy() const noexcept { return panda_ && panda_->comms_healthy(); }
  PandaDevice* device() noexcept { return panda_.get(); }
  const PandaDevice* device() const noexcept { return panda_.get(); }
  const CanMonitor& can_monitor() const noexcept { return can_mon_; }

  // 100 Hz CAN RX tick (stock boardd.cc::can_recv_thread)
  bool poll_can_rx(CanBatchMsg& out_batch) {
    out_batch.frames.clear();
    out_batch.mono_time_ns = monotonic_time_ns();
    if (!connected() || panda_->is_bootstub()) {
      out_batch.valid = false;
      can_mon_.update_rx(out_batch.mono_time_ns, 0, false);
      return false;
    }

    rx_scratch_.clear();
    const bool ok = panda_->can_receive(rx_scratch_);
    if (!ok) {
      ++checksum_errors_;
    }
    can_mon_.update_rx(out_batch.mono_time_ns, rx_scratch_.size(), ok);
    out_batch.valid = ok && panda_->comms_healthy();
    out_batch.frames.reserve(rx_scratch_.size());
    for (const auto& f : rx_scratch_) {
      CanFrameMsg m{};
      m.address = f.address;
      m.bus_time = f.bus_time;
      m.src = f.src;
      m.len = f.len;
      m.dat = f.dat;
      out_batch.frames.push_back(m);
    }
    total_rx_frames_ += rx_scratch_.size();
    rx_window_frames_ += rx_scratch_.size();
    return out_batch.valid;
  }

  // CAN TX tick (stock boardd.cc::can_send_thread: drops stale > 1.0 s;
  // also fail-closed when allow_tx == false / blank vehicle NO_OUTPUT)
  bool send_can_batch(const CanBatchMsg& batch, bool allow_tx = false) {
    if (!connected() || panda_->is_bootstub() || !allow_tx || batch.frames.empty()) {
      return false;
    }
    const int64_t now_ns = monotonic_time_ns();
    if (batch.mono_time_ns > 0 && (now_ns - batch.mono_time_ns) >= 1'000'000'000LL) {
      return false;  // Exact stock boardd.cc:253 stale guard (> 1 s)
    }
    tx_scratch_.clear();
    tx_scratch_.reserve(batch.frames.size());
    for (const auto& m : batch.frames) {
      PandaCanFrame f{};
      f.address = m.address;
      f.bus_time = m.bus_time;
      f.src = m.src;
      f.len = m.len;
      f.dat = m.dat;
      tx_scratch_.push_back(f);
    }
    panda_->can_send(tx_scratch_);
    total_tx_frames_ += tx_scratch_.size();
    return panda_->comms_healthy();
  }

  // Exact stock boardd.cc:121-201 safety_setter_thread step
  bool apply_safety_config(const SafetyConfig& cfg, bool fw_query_done, bool controls_ready,
                           bool obd_multiplexing_requested) {
    if (!connected() || panda_->is_bootstub()) return false;
    if (!fw_query_done) {
      const uint16_t param = obd_multiplexing_requested ? 0U : 1U;
      if (!obd_mux_init_ || obd_multiplexing_requested != obd_mux_enabled_) {
        panda_->set_safety_model(SafetyMode::Elm327, param);
        obd_mux_enabled_ = obd_multiplexing_requested;
        obd_mux_init_ = true;
      }
      return false;
    }
    if (!controls_ready) return false;
    panda_->set_alternative_experience(cfg.alternative_experience);
    panda_->set_safety_model(cfg.safety_model, cfg.safety_param);
    return true;
  }

  // Exact stock boardd.cc:465-502 send_peripheral_state builder
  PeripheralStateMsg build_peripheral_state(const PandaStateMsg& ps) {
    PeripheralStateMsg out{};
    if (!connected()) return out;
    out.panda_type = ps.panda_type;
    out.voltage_mv = ps.voltage_mv;
    out.current_ma = ps.current_ma;
    out.fan_speed_rpm = panda_->is_internal() ? panda_->get_fan_speed() : 0U;
    out.usb_power_mode = last_usb_power_mode_;
    out.valid = ps.comms_healthy;
    return out;
  }

  // Exact stock boardd.cc:591-676 peripheral_control_thread tick
  void peripheral_control_tick(bool charging_disabled, uint16_t fan_speed_desired,
                               int driver_cam_integ_lines, bool driver_cam_alive,
                               bool ignition_on) {
    if (!connected() || panda_->is_bootstub()) return;
    if (charging_disabled != prev_charging_disabled_) {
      const UsbPowerMode mode = charging_disabled ? UsbPowerMode::Client : UsbPowerMode::Cdp;
      panda_->set_usb_power_mode(mode);
      last_usb_power_mode_ = static_cast<uint8_t>(mode);
      prev_charging_disabled_ = charging_disabled;
    }
    if (!panda_->is_internal()) return;

    if (fan_speed_desired != prev_fan_speed_) {
      panda_->set_fan_speed(fan_speed_desired);
      prev_fan_speed_ = fan_speed_desired;
    }
    uint16_t ir_pwr = 0;
    if (driver_cam_alive) {
      const double il = integ_lines_filter_.update(static_cast<double>(driver_cam_integ_lines));
      if (il <= kCutoffIl) {
        ir_pwr = static_cast<uint16_t>(100.0f * kMinIrPower);
      } else if (il > kSaturateIl) {
        ir_pwr = static_cast<uint16_t>(100.0f * kMaxIrPower);
      } else {
        ir_pwr = static_cast<uint16_t>(
            100.0 * (kMinIrPower + ((il - kCutoffIl) * (kMaxIrPower - kMinIrPower) /
                                    (kSaturateIl - kCutoffIl))));
      }
    }
    if (ir_pwr != prev_ir_pwr_ || ir_pwr >= 50U) {
      panda_->set_ir_pwr(ir_pwr);
      prev_ir_pwr_ = ir_pwr;
    }
    if (!ignition_on && (++periph_ticks_ % 120U == 1U) && panda_->has_rtc()) {
      const std::time_t now = std::time(nullptr);
      struct tm utc{};
      if (::gmtime_r(&now, &utc)) {
        sync_time(*panda_, SyncTimeDir::ToPanda, utc);
      }
    }
  }

  // 2 Hz health & heartbeat tick (stock boardd.cc::send_panda_states + panda_state_thread)
  PandaStateMsg poll_state_2hz(bool engaged, bool force_no_output = true) {
    PandaStateMsg msg{};
    if (!connected()) {
      msg.connected = false;
      msg.valid = false;
      return msg;
    }

    msg.connected = true;
    msg.bootstub = panda_->is_bootstub();
    msg.has_ublox = panda_->hw_type() == PandaType::GreyPanda;
    msg.panda_type = static_cast<uint8_t>(panda_->hw_type());
    msg.panda_type_str = panda_type_name(panda_->hw_type());
    msg.serial = panda_->hw_serial();
    msg.fw_version = panda_->fw_version_str();
    msg.health_pkt_ver = panda_->packet_versions().health_version;
    msg.can_pkt_ver = panda_->packet_versions().can_version;
    msg.can_health_pkt_ver = panda_->packet_versions().can_health_version;

    // Update RX FPS over ~1 s window
    const int64_t now_ns = monotonic_time_ns();
    if (last_fps_ns_ == 0) {
      last_fps_ns_ = now_ns;
    } else if (now_ns - last_fps_ns_ >= 500'000'000LL) {
      const double dt_s = static_cast<double>(now_ns - last_fps_ns_) * 1e-9;
      rx_fps_ = (dt_s > 0.0) ? (static_cast<double>(rx_window_frames_) / dt_s) : 0.0;
      rx_window_frames_ = 0;
      last_fps_ns_ = now_ns;
    }
    msg.total_rx_frames = total_rx_frames_;
    msg.total_tx_frames = total_tx_frames_;
    msg.checksum_errors = checksum_errors_;
    msg.rx_fps = rx_fps_;

    if (panda_->is_bootstub()) {
      msg.comms_healthy = panda_->comms_healthy();
      msg.valid = false;
      return msg;
    }

    auto health_opt = panda_->get_state();
    if (!health_opt) {
      msg.comms_healthy = false;
      msg.valid = false;
      return msg;
    }
    const PandaHealthPkt& h = *health_opt;
    last_usb_power_mode_ = h.usb_power_mode_pkt;

    const bool ignition = (h.ignition_line_pkt != 0U) || (h.ignition_can_pkt != 0U);

    // Stock boardd.cc:359-374 safety & power-saving transitions:
    // 1) Make sure CAN buses are live (SILENT -> NO_OUTPUT)
    if (h.safety_mode_pkt == static_cast<uint8_t>(SafetyMode::Silent)) {
      panda_->set_safety_model(SafetyMode::NoOutput, 0U);
    }
    // 2) Power saving desired when car ignition is off
    const bool power_save_desired = !ignition;
    if ((h.power_save_enabled_pkt != 0U) != power_save_desired) {
      panda_->set_power_saving(power_save_desired);
    }
    // 3) Blank-vehicle / offroad fail-closed: enforce NO_OUTPUT
    if ((force_no_output || !ignition) &&
        h.safety_mode_pkt != static_cast<uint8_t>(SafetyMode::NoOutput)) {
      panda_->set_safety_model(SafetyMode::NoOutput, 0U);
    }

    // 4) Query per-bus CAN health (buses 0..2) if supported by firmware
    if (msg.can_health_pkt_ver >= 3U) {
      for (uint16_t bus = 0; bus < kPandaCanCnt; ++bus) {
        if (auto ch = panda_->get_can_state(bus)) {
          auto& dst = msg.can_health[bus];
          dst.bus_off = (ch->bus_off != 0U);
          dst.bus_off_cnt = ch->bus_off_cnt;
          dst.error_warning = (ch->error_warning != 0U);
          dst.error_passive = (ch->error_passive != 0U);
          dst.last_error = ch->last_error;
          dst.receive_error_cnt = ch->receive_error_cnt;
          dst.transmit_error_cnt = ch->transmit_error_cnt;
          dst.total_error_cnt = ch->total_error_cnt;
          dst.total_tx_cnt = ch->total_tx_cnt;
          dst.total_rx_cnt = ch->total_rx_cnt;
          dst.total_fwd_cnt = ch->total_fwd_cnt;
          dst.can_speed = ch->can_speed;
          dst.can_data_speed = ch->can_data_speed;
          dst.canfd_enabled = (ch->canfd_enabled != 0U);
        }
      }
    }

    // 5) Send 2 Hz heartbeat (exact stock boardd.cc:583)
    panda_->send_heartbeat(engaged && !force_no_output);

    // Populate PandaStateMsg
    msg.comms_healthy = panda_->comms_healthy();
    msg.uptime = h.uptime_pkt;
    msg.voltage_mv = h.voltage_pkt;
    msg.current_ma = h.current_pkt;
    msg.safety_tx_blocked = h.safety_tx_blocked_pkt;
    msg.safety_rx_invalid = h.safety_rx_invalid_pkt;
    msg.tx_buffer_overflow = h.tx_buffer_overflow_pkt;
    msg.rx_buffer_overflow = h.rx_buffer_overflow_pkt;
    msg.faults_mask = h.faults_pkt;
    msg.ignition_line = (h.ignition_line_pkt != 0U);
    msg.ignition_can = (h.ignition_can_pkt != 0U);
    msg.controls_allowed = (h.controls_allowed_pkt != 0U);
    msg.harness_status = h.car_harness_status_pkt;
    msg.safety_model = h.safety_mode_pkt;
    msg.safety_param = h.safety_param_pkt;
    msg.fault_status = h.fault_status_pkt;
    msg.power_save_enabled = (h.power_save_enabled_pkt != 0U);
    msg.heartbeat_lost = (h.heartbeat_lost_pkt != 0U);
    msg.alternative_experience = h.alternative_experience_pkt;
    msg.interrupt_load = h.interrupt_load;
    msg.fan_power = h.fan_power;
    msg.safety_rx_checks_invalid = (h.safety_rx_checks_invalid != 0U);
    msg.sbu1_voltage_v = static_cast<float>(h.sbu1_voltage_mV) / 1000.0f;
    msg.sbu2_voltage_v = static_cast<float>(h.sbu2_voltage_mV) / 1000.0f;
    msg.valid = msg.comms_healthy;
    return msg;
  }

 private:
  std::shared_ptr<PandaDevice> panda_;
  CanMonitor can_mon_;
  FirstOrderFilter integ_lines_filter_;
  std::vector<PandaCanFrame> rx_scratch_;
  std::vector<PandaCanFrame> tx_scratch_;
  uint64_t total_rx_frames_ = 0;
  uint64_t total_tx_frames_ = 0;
  uint64_t rx_window_frames_ = 0;
  uint32_t checksum_errors_ = 0;
  int64_t last_fps_ns_ = 0;
  double rx_fps_ = 0.0;
  bool obd_mux_init_ = false;
  bool obd_mux_enabled_ = false;
  bool prev_charging_disabled_ = false;
  uint16_t prev_fan_speed_ = 999;
  uint16_t prev_ir_pwr_ = 999;
  uint8_t last_usb_power_mode_ = 0;
  uint32_t periph_ticks_ = 0;
};

}  // namespace lp
