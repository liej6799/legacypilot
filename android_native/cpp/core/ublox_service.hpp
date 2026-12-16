#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <string>
#include <unordered_map>
#include <vector>

#include "service_bus.hpp"

namespace lp {

// ============================================================================
// Exact zero-dependency C++23 port of system/ubloxd/{ublox_msg.h, ublox_msg.cc,
// ubx.ksy, gps.ksy, glonass.ksy}
// ============================================================================
namespace ublox {

inline constexpr uint8_t kPreamble1 = 0xB5;
inline constexpr uint8_t kPreamble2 = 0x62;
inline constexpr int kHeaderSize = 6;
inline constexpr int kChecksumSize = 2;
inline constexpr int kMaxMsgSize = 65536;
inline constexpr double kGpsPi = 3.1415926535898;

inline constexpr int kSecsInMin = 60;
inline constexpr int kSecsInHr = 60 * kSecsInMin;
inline constexpr int kSecsInDay = 24 * kSecsInHr;
inline constexpr int kSecsInWeek = 7 * kSecsInDay;

struct __attribute__((packed)) UbxMgaIniTimeUtc {
  uint8_t type;
  uint8_t version;
  uint8_t ref;
  int8_t leapSecs;
  uint16_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  uint8_t reserved1;
  uint32_t ns;
  uint16_t tAccS;
  uint16_t reserved2;
  uint32_t tAccNs;
};
static_assert(sizeof(UbxMgaIniTimeUtc) == 24);

inline std::vector<uint8_t> ubx_add_checksum(const std::vector<uint8_t>& msg) {
  std::vector<uint8_t> r = msg;
  if (r.size() <= 2) return r;
  uint8_t ck_a = 0, ck_b = 0;
  for (size_t i = 2; i < r.size(); ++i) {
    ck_a = static_cast<uint8_t>((ck_a + r[i]) & 0xFFU);
    ck_b = static_cast<uint8_t>((ck_b + ck_a) & 0xFFU);
  }
  r.push_back(ck_a);
  r.push_back(ck_b);
  return r;
}

inline std::vector<uint8_t> build_ubx_mga_ini_time_utc(const std::tm& t) {
  UbxMgaIniTimeUtc payload{};
  payload.type = 0x10;
  payload.version = 0x0;
  payload.ref = 0x0;
  payload.leapSecs = -128;
  payload.year = static_cast<uint16_t>(1900 + t.tm_year);
  payload.month = static_cast<uint8_t>(1 + t.tm_mon);
  payload.day = static_cast<uint8_t>(t.tm_mday);
  payload.hour = static_cast<uint8_t>(t.tm_hour);
  payload.minute = static_cast<uint8_t>(t.tm_min);
  payload.second = static_cast<uint8_t>(t.tm_sec);
  payload.tAccS = 30;

  std::vector<uint8_t> msg = {kPreamble1, kPreamble2, 0x13, 0x40, 0x18, 0x00};
  const auto* p = reinterpret_cast<const uint8_t*>(&payload);
  msg.insert(msg.end(), p, p + sizeof(payload));
  return ubx_add_checksum(msg);
}

// Big-endian bit-stream reader matching Kaitai Struct (gps.ksy / glonass.ksy)
class BitReaderBe {
 public:
  BitReaderBe(const uint8_t* data, size_t len) noexcept : data_(data), len_(len) {}

  uint64_t read_bits(int n) noexcept {
    uint64_t v = 0;
    for (int i = 0; i < n; ++i) {
      const size_t byte_idx = bit_pos_ >> 3;
      const int bit_idx = 7 - static_cast<int>(bit_pos_ & 7U);
      const uint8_t b = (byte_idx < len_) ? ((data_[byte_idx] >> bit_idx) & 1U) : 0U;
      v = (v << 1) | b;
      ++bit_pos_;
    }
    return v;
  }

  int64_t read_sbits(int n) noexcept {
    const uint64_t u = read_bits(n);
    const uint64_t sign_bit = 1ULL << (n - 1);
    if (u & sign_bit) {
      return static_cast<int64_t>(u) - static_cast<int64_t>(1ULL << n);
    }
    return static_cast<int64_t>(u);
  }

  int64_t read_sign_mag(int total_bits) noexcept {
    const uint64_t sign = read_bits(1);
    const int64_t mag = static_cast<int64_t>(read_bits(total_bits - 1));
    return sign ? -mag : mag;
  }

 private:
  const uint8_t* data_;
  size_t len_;
  size_t bit_pos_ = 0;
};

struct UbloxMeasurement {
  uint8_t sv_id = 0;
  uint8_t gnss_id = 0;
  uint8_t glonass_freq_idx = 0;
  uint16_t locktime = 0;
  uint8_t cno = 0;
  double pseudorange = 0.0;
  double carrier_cycles = 0.0;
  float doppler = 0.0f;
  double pseudorange_stdev = 0.0;
  double carrier_phase_stdev = 0.0;
  double doppler_stdev = 0.0;
  bool pr_valid = false;
  bool cp_valid = false;
  bool half_cycle_valid = false;
  bool half_cycle_subtracted = false;
};

struct UbloxMeasurementReport {
  double rcv_tow = 0.0;
  uint16_t gps_week = 0;
  int8_t leap_seconds = 0;
  bool leap_sec_valid = false;
  bool clk_reset = false;
  std::vector<UbloxMeasurement> measurements;
};

struct UbloxGpsEphemeris {
  uint8_t sv_id = 0;
  int toe_week = 0;
  int toc_week = 0;
  int iode = 0;
  int sv_health = 0;
  uint32_t tow_count = 0;
  double tgd = 0.0, toc = 0.0, af2 = 0.0, af1 = 0.0, af0 = 0.0;
  double crs = 0.0, delta_n = 0.0, m0 = 0.0, cuc = 0.0, ecc = 0.0;
  double cus = 0.0, a = 0.0, toe = 0.0;
  double cic = 0.0, omega0 = 0.0, cis = 0.0, i0 = 0.0, crc = 0.0;
  double omega = 0.0, omega_dot = 0.0, i_dot = 0.0;
};

struct UbloxGlonassEphemeris {
  uint8_t sv_id = 0;
  int freq_num = 0;
  int sv_health = 0;
  int p1 = 0, p2 = 0, p3 = 0, p4 = 0;
  int tb = 0, nt = 0, n4 = 0, age = 0, sv_type = 0, tk_seconds = 0;
  float sv_ura = 0.0f;
  double x = 0.0, x_vel = 0.0, x_accel = 0.0;
  double y = 0.0, y_vel = 0.0, y_accel = 0.0;
  double z = 0.0, z_vel = 0.0, z_accel = 0.0;
  double gamma_n = 0.0, tau_n = 0.0, delta_tau_n = 0.0;
};

struct UbloxSatEntry {
  uint8_t gnss_id = 0;
  uint8_t sv_id = 0;
  uint32_t flags = 0;
};

struct UbloxSatReport {
  uint32_t itow = 0;
  std::vector<UbloxSatEntry> svs;
};

struct UbloxHwStatus {
  uint16_t noise_per_ms = 0;
  uint16_t agc_cnt = 0;
  uint8_t a_status = 0;
  uint8_t a_power = 0;
  uint8_t flags = 0;
  uint8_t jam_ind = 0;
};

struct UbloxHwStatus2 {
  int8_t ofs_i = 0;
  uint8_t mag_i = 0;
  int8_t ofs_q = 0;
  uint8_t mag_q = 0;
  uint8_t cfg_source = 0;
  uint32_t low_lev_cfg = 0;
  uint32_t post_status = 0;
};

enum class ParsedType : uint8_t {
  None = 0,
  NavPvt,
  RxmRawx,
  GpsEphemeris,
  GlonassEphemeris,
  NavSat,
  MonHw,
  MonHw2,
};

struct ParsedUbloxPacket {
  ParsedType type = ParsedType::None;
  GpsLocationMsg gps_location{};
  UbloxMeasurementReport rawx{};
  UbloxGpsEphemeris gps_eph{};
  UbloxGlonassEphemeris glonass_eph{};
  UbloxSatReport nav_sat{};
  UbloxHwStatus mon_hw{};
  UbloxHwStatus2 mon_hw2{};
};

// Packed wire structs matching ubx.ksy (little-endian)
struct __attribute__((packed)) NavPvtWire {
  uint32_t i_tow;
  uint16_t year;
  uint8_t month, day, hour, min, sec, valid;
  uint32_t t_acc;
  int32_t nano;
  uint8_t fix_type, flags, flags2, num_sv;
  int32_t lon, lat, height, h_msl;
  uint32_t h_acc, v_acc;
  int32_t vel_n, vel_e, vel_d, g_speed, head_mot;
  uint32_t s_acc, head_acc;
  uint16_t p_dop;
  uint8_t flags3;
  uint8_t reserved1[5];
  int32_t head_veh;
  int16_t mag_dec;
  uint16_t mag_acc;
};
static_assert(sizeof(NavPvtWire) == 92);

struct __attribute__((packed)) RxmRawxHeaderWire {
  double rcv_tow;
  uint16_t week;
  int8_t leap_s;
  uint8_t num_meas;
  uint8_t rec_stat;
  uint8_t reserved1[3];
};
static_assert(sizeof(RxmRawxHeaderWire) == 16);

struct __attribute__((packed)) RxmRawxMeasWire {
  double pr_mes;
  double cp_mes;
  float do_mes;
  uint8_t gnss_id, sv_id, reserved2, freq_id;
  uint16_t lock_time;
  uint8_t cno, pr_stdev, cp_stdev, do_stdev, trk_stat, reserved3;
};
static_assert(sizeof(RxmRawxMeasWire) == 32);

struct __attribute__((packed)) MonHwWire {
  uint32_t pin_sel, pin_bank, pin_dir, pin_val;
  uint16_t noise_per_ms, agc_cnt;
  uint8_t a_status, a_power, flags, reserved1;
  uint32_t used_mask;
  uint8_t vp[17];
  uint8_t jam_ind;
  uint8_t reserved2[2];
  uint32_t pin_irq, pull_h, pull_l;
};
static_assert(sizeof(MonHwWire) == 60);

struct __attribute__((packed)) MonHw2Wire {
  int8_t ofs_i;
  uint8_t mag_i;
  int8_t ofs_q;
  uint8_t mag_q;
  uint8_t cfg_source;
  uint8_t reserved1[3];
  uint32_t low_lev_cfg;
  uint8_t reserved2[8];
  uint32_t post_status;
  uint8_t reserved3[4];
};
static_assert(sizeof(MonHw2Wire) == 28);

}  // namespace ublox

class UbloxMsgParser {
 public:
  void reset() noexcept { bytes_in_parse_buf_ = 0; }

  int needed_bytes() const noexcept {
    if (bytes_in_parse_buf_ < static_cast<size_t>(ublox::kHeaderSize)) {
      return ublox::kHeaderSize + ublox::kChecksumSize - static_cast<int>(bytes_in_parse_buf_);
    }
    uint16_t payload_len = 0;
    std::memcpy(&payload_len, msg_parse_buf_ + 4, sizeof(payload_len));
    const int needed = static_cast<int>(payload_len) + ublox::kHeaderSize + ublox::kChecksumSize;
    if (needed < static_cast<int>(bytes_in_parse_buf_)) return -1;
    return needed - static_cast<int>(bytes_in_parse_buf_);
  }

  bool add_data(float log_time, const uint8_t* incoming_data, uint32_t incoming_data_len,
                size_t& bytes_consumed) noexcept {
    last_log_time_ = log_time;
    const int needed = needed_bytes();
    if (needed > 0) {
      bytes_consumed = std::min(static_cast<uint32_t>(needed), incoming_data_len);
      if (bytes_in_parse_buf_ + bytes_consumed <= sizeof(msg_parse_buf_)) {
        std::memcpy(msg_parse_buf_ + bytes_in_parse_buf_, incoming_data, bytes_consumed);
        bytes_in_parse_buf_ += bytes_consumed;
      } else {
        bytes_in_parse_buf_ = 0;
      }
    } else {
      bytes_consumed = incoming_data_len;
    }

    while (!valid_so_far() && bytes_in_parse_buf_ != 0) {
      bytes_in_parse_buf_ -= 1;
      if (bytes_in_parse_buf_ > 0) {
        std::memmove(&msg_parse_buf_[0], &msg_parse_buf_[1], bytes_in_parse_buf_);
      }
    }
    if (needed_bytes() == -1) {
      bytes_in_parse_buf_ = 0;
    }
    return valid();
  }

  ublox::ParsedUbloxPacket gen_msg() {
    ublox::ParsedUbloxPacket out{};
    if (!valid()) return out;

    const uint16_t msg_type = (static_cast<uint16_t>(msg_parse_buf_[2]) << 8) | msg_parse_buf_[3];
    uint16_t payload_len = 0;
    std::memcpy(&payload_len, msg_parse_buf_ + 4, sizeof(payload_len));
    const uint8_t* body = msg_parse_buf_ + ublox::kHeaderSize;

    switch (msg_type) {
      case 0x0107:
        if (payload_len >= sizeof(ublox::NavPvtWire)) {
          out.type = ublox::ParsedType::NavPvt;
          out.gps_location = parse_nav_pvt(body);
        }
        break;
      case 0x0215:
        if (payload_len >= sizeof(ublox::RxmRawxHeaderWire)) {
          out.type = ublox::ParsedType::RxmRawx;
          out.rawx = parse_rxm_rawx(body, payload_len);
        }
        break;
      case 0x0213:
        if (payload_len >= 8) {
          parse_rxm_sfrbx(body, payload_len, out);
        }
        break;
      case 0x0135:
        if (payload_len >= 8) {
          out.type = ublox::ParsedType::NavSat;
          out.nav_sat = parse_nav_sat(body, payload_len);
        }
        break;
      case 0x0A09:
        if (payload_len >= sizeof(ublox::MonHwWire)) {
          out.type = ublox::ParsedType::MonHw;
          out.mon_hw = parse_mon_hw(body);
        }
        break;
      case 0x0A0B:
        if (payload_len >= sizeof(ublox::MonHw2Wire)) {
          out.type = ublox::ParsedType::MonHw2;
          out.mon_hw2 = parse_mon_hw2(body);
        }
        break;
      default:
        break;
    }
    return out;
  }

  // Convenience streaming helper: consume an entire raw serial buffer and emit all decoded packets
  std::vector<ublox::ParsedUbloxPacket> feed_chunk(float log_time, const uint8_t* data, size_t len) {
    std::vector<ublox::ParsedUbloxPacket> results;
    size_t offset = 0;
    while (offset < len) {
      size_t consumed = 0;
      if (add_data(log_time, data + offset, static_cast<uint32_t>(len - offset), consumed)) {
        auto pkt = gen_msg();
        if (pkt.type != ublox::ParsedType::None) {
          results.push_back(std::move(pkt));
        }
        reset();
      }
      if (consumed == 0) break;
      offset += consumed;
    }
    return results;
  }

 private:
  static bool bit_to_bool(uint8_t val, int shift) noexcept { return (val & (1U << shift)) != 0U; }

  bool valid_checksum() const noexcept {
    if (bytes_in_parse_buf_ < static_cast<size_t>(ublox::kHeaderSize + ublox::kChecksumSize)) {
      return false;
    }
    uint8_t ck_a = 0, ck_b = 0;
    for (size_t i = 2; i < bytes_in_parse_buf_ - ublox::kChecksumSize; ++i) {
      ck_a = static_cast<uint8_t>((ck_a + msg_parse_buf_[i]) & 0xFFU);
      ck_b = static_cast<uint8_t>((ck_b + ck_a) & 0xFFU);
    }
    return ck_a == msg_parse_buf_[bytes_in_parse_buf_ - 2] &&
           ck_b == msg_parse_buf_[bytes_in_parse_buf_ - 1];
  }

  bool valid() const noexcept {
    return bytes_in_parse_buf_ >= static_cast<size_t>(ublox::kHeaderSize + ublox::kChecksumSize) &&
           needed_bytes() == 0 && valid_checksum();
  }

  bool valid_so_far() const noexcept {
    if (bytes_in_parse_buf_ > 0 && msg_parse_buf_[0] != ublox::kPreamble1) return false;
    if (bytes_in_parse_buf_ > 1 && msg_parse_buf_[1] != ublox::kPreamble2) return false;
    if (needed_bytes() == 0 && !valid()) return false;
    return true;
  }

  static GpsLocationMsg parse_nav_pvt(const uint8_t* body) noexcept {
    ublox::NavPvtWire w{};
    std::memcpy(&w, body, sizeof(w));
    GpsLocationMsg g{};
    g.flags = w.flags;
    g.latitude = static_cast<double>(w.lat) * 1e-7;
    g.longitude = static_cast<double>(w.lon) * 1e-7;
    g.altitude = static_cast<double>(w.height) * 1e-3;
    g.speed = static_cast<double>(w.g_speed) * 1e-3;
    g.bearing_deg = static_cast<double>(w.head_mot) * 1e-5;
    g.accuracy = static_cast<double>(w.h_acc) * 1e-3;
    g.vertical_accuracy = static_cast<double>(w.v_acc) * 1e-3;
    g.speed_accuracy = static_cast<double>(w.s_acc) * 1e-3;
    g.bearing_accuracy_deg = static_cast<double>(w.head_acc) * 1e-5;
    g.v_ned = {{static_cast<double>(w.vel_n) * 1e-3,
                static_cast<double>(w.vel_e) * 1e-3,
                static_cast<double>(w.vel_d) * 1e-3}};
    std::tm tm_utc{};
    tm_utc.tm_year = static_cast<int>(w.year) - 1900;
    tm_utc.tm_mon = static_cast<int>(w.month) - 1;
    tm_utc.tm_mday = static_cast<int>(w.day);
    tm_utc.tm_hour = static_cast<int>(w.hour);
    tm_utc.tm_min = static_cast<int>(w.min);
    tm_utc.tm_sec = static_cast<int>(w.sec);
    const std::time_t utc_tt = timegm(&tm_utc);
    g.unix_timestamp_millis = static_cast<int64_t>(
        static_cast<double>(utc_tt) * 1e3 + static_cast<double>(w.nano) * 1e-6);
    g.valid = (w.flags % 2U) == 1U;
    return g;
  }

  static ublox::UbloxMeasurementReport parse_rxm_rawx(const uint8_t* body, uint16_t len) {
    ublox::RxmRawxHeaderWire h{};
    std::memcpy(&h, body, sizeof(h));
    ublox::UbloxMeasurementReport rep{};
    rep.rcv_tow = h.rcv_tow;
    rep.gps_week = h.week;
    rep.leap_seconds = h.leap_s;
    rep.leap_sec_valid = bit_to_bool(h.rec_stat, 0);
    rep.clk_reset = bit_to_bool(h.rec_stat, 2);

    const size_t max_meas = (len - sizeof(h)) / sizeof(ublox::RxmRawxMeasWire);
    const size_t n = std::min(static_cast<size_t>(h.num_meas), max_meas);
    rep.measurements.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      ublox::RxmRawxMeasWire mw{};
      std::memcpy(&mw, body + sizeof(h) + i * sizeof(mw), sizeof(mw));
      ublox::UbloxMeasurement m{};
      m.sv_id = mw.sv_id;
      m.gnss_id = mw.gnss_id;
      m.glonass_freq_idx = mw.freq_id;
      m.locktime = mw.lock_time;
      m.cno = mw.cno;
      m.pseudorange = mw.pr_mes;
      m.carrier_cycles = mw.cp_mes;
      m.doppler = mw.do_mes;
      m.pseudorange_stdev = 0.01 * std::pow(2.0, static_cast<double>(mw.pr_stdev & 15U));
      m.carrier_phase_stdev = 0.004 * static_cast<double>(mw.cp_stdev & 15U);
      m.doppler_stdev = 0.002 * std::pow(2.0, static_cast<double>(mw.do_stdev & 15U));
      m.pr_valid = bit_to_bool(mw.trk_stat, 0);
      m.cp_valid = bit_to_bool(mw.trk_stat, 1);
      m.half_cycle_valid = bit_to_bool(mw.trk_stat, 2);
      m.half_cycle_subtracted = bit_to_bool(mw.trk_stat, 3);
      rep.measurements.push_back(m);
    }
    return rep;
  }

  static ublox::UbloxSatReport parse_nav_sat(const uint8_t* body, uint16_t len) {
    ublox::UbloxSatReport rep{};
    std::memcpy(&rep.itow, body, 4);
    const uint8_t num_svs = body[5];
    const size_t n = std::min(static_cast<size_t>(num_svs), static_cast<size_t>((len - 8) / 12));
    rep.svs.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const uint8_t* e = body + 8 + i * 12;
      ublox::UbloxSatEntry sv{};
      sv.gnss_id = e[0];
      sv.sv_id = e[1];
      std::memcpy(&sv.flags, e + 8, 4);
      rep.svs.push_back(sv);
    }
    return rep;
  }

  static ublox::UbloxHwStatus parse_mon_hw(const uint8_t* body) noexcept {
    ublox::MonHwWire w{};
    std::memcpy(&w, body, sizeof(w));
    return {w.noise_per_ms, w.agc_cnt, w.a_status, w.a_power, w.flags, w.jam_ind};
  }

  static ublox::UbloxHwStatus2 parse_mon_hw2(const uint8_t* body) noexcept {
    ublox::MonHw2Wire w{};
    std::memcpy(&w, body, sizeof(w));
    return {w.ofs_i, w.mag_i, w.ofs_q, w.mag_q, w.cfg_source, w.low_lev_cfg, w.post_status};
  }

  void parse_rxm_sfrbx(const uint8_t* body, uint16_t len, ublox::ParsedUbloxPacket& out) {
    const uint8_t gnss_id = body[0];
    const uint8_t sv_id = body[1];
    const uint8_t freq_id = body[3];
    const uint8_t num_words = body[4];
    if (static_cast<size_t>(8 + num_words * 4) > len) return;

    if (gnss_id == 0 && num_words == 10) {
      parse_gps_ephemeris(sv_id, body + 8, out);
    } else if (gnss_id == 6 && num_words == 4) {
      parse_glonass_ephemeris(sv_id, freq_id, body + 8, out);
    }
  }

  void parse_gps_ephemeris(uint8_t sv_id, const uint8_t* words_ptr, ublox::ParsedUbloxPacket& out) {
    std::array<uint8_t, 30> sf{};
    for (int i = 0; i < 10; ++i) {
      uint32_t w = 0;
      std::memcpy(&w, words_ptr + i * 4, 4);
      w >>= 6;
      sf[static_cast<size_t>(i * 3 + 0)] = static_cast<uint8_t>((w >> 16) & 0xFFU);
      sf[static_cast<size_t>(i * 3 + 1)] = static_cast<uint8_t>((w >> 8) & 0xFFU);
      sf[static_cast<size_t>(i * 3 + 2)] = static_cast<uint8_t>(w & 0xFFU);
    }
    ublox::BitReaderBe br(sf.data(), sf.size());
    (void)br.read_bits(24);  // TLM
    (void)br.read_bits(17);  // tow_count
    (void)br.read_bits(2);   // alert + anti_spoof
    const int sf_id = static_cast<int>(br.read_bits(3));
    if (sf_id < 1 || sf_id > 3) return;
    gps_subframes_[sv_id][sf_id] = sf;

    if (gps_subframes_[sv_id].size() != 3) return;

    ublox::UbloxGpsEphemeris eph{};
    eph.sv_id = sv_id;
    int week = 0, iodc_lsb = 0, iode_s2 = 0, iode_s3 = 0;

    // Subframe 1 (gps.ksy)
    {
      const auto& d = gps_subframes_[sv_id][1];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(24);
      eph.tow_count = static_cast<uint32_t>(r.read_bits(17));
      (void)r.read_bits(7);
      week = static_cast<int>(r.read_bits(10)) + 1024;
      if (week < 1877) week += 1024;
      (void)r.read_bits(6);
      eph.sv_health = static_cast<int>(r.read_bits(6));
      (void)r.read_bits(2 + 24 + 24 + 24 + 16);
      eph.tgd = static_cast<double>(r.read_sbits(8)) * std::pow(2.0, -31);
      iodc_lsb = static_cast<int>(r.read_bits(8));
      eph.toc = static_cast<double>(r.read_bits(16)) * std::pow(2.0, 4);
      eph.af2 = static_cast<double>(r.read_sbits(8)) * std::pow(2.0, -55);
      eph.af1 = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -43);
      eph.af0 = static_cast<double>(r.read_sbits(22)) * std::pow(2.0, -31);
    }
    // Subframe 2 (gps.ksy)
    {
      const auto& d = gps_subframes_[sv_id][2];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(24);
      const uint32_t tow_cnt = static_cast<uint32_t>(r.read_bits(17));
      (void)r.read_bits(7);
      iode_s2 = static_cast<int>(r.read_bits(8));
      eph.crs = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -5);
      eph.delta_n = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -43) * ublox::kGpsPi;
      eph.m0 = static_cast<double>(r.read_sbits(32)) * std::pow(2.0, -31) * ublox::kGpsPi;
      eph.cuc = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -29);
      eph.ecc = static_cast<double>(r.read_bits(32)) * std::pow(2.0, -33);
      eph.cus = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -29);
      const double sqrt_a = static_cast<double>(r.read_bits(32)) * std::pow(2.0, -19);
      eph.a = sqrt_a * sqrt_a;
      const uint32_t t_oe = static_cast<uint32_t>(r.read_bits(16));
      if (t_oe == 0 && static_cast<int>(tow_cnt) * 6 >= (ublox::kSecsInWeek - 2 * ublox::kSecsInHr)) {
        week += 1;
      }
      eph.toe = static_cast<double>(t_oe) * std::pow(2.0, 4);
    }
    // Subframe 3 (gps.ksy)
    {
      const auto& d = gps_subframes_[sv_id][3];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(48);
      eph.cic = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -29);
      eph.omega0 = static_cast<double>(r.read_sbits(32)) * std::pow(2.0, -31) * ublox::kGpsPi;
      eph.cis = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -29);
      eph.i0 = static_cast<double>(r.read_sbits(32)) * std::pow(2.0, -31) * ublox::kGpsPi;
      eph.crc = static_cast<double>(r.read_sbits(16)) * std::pow(2.0, -5);
      eph.omega = static_cast<double>(r.read_sbits(32)) * std::pow(2.0, -31) * ublox::kGpsPi;
      eph.omega_dot = static_cast<double>(r.read_sbits(24)) * std::pow(2.0, -43) * ublox::kGpsPi;
      iode_s3 = static_cast<int>(r.read_bits(8));
      eph.iode = iode_s3;
      eph.i_dot = static_cast<double>(r.read_sbits(14)) * std::pow(2.0, -43) * ublox::kGpsPi;
    }

    eph.toe_week = week;
    eph.toc_week = week;
    gps_subframes_[sv_id].clear();
    if (iodc_lsb != iode_s2 || iodc_lsb != iode_s3) return;
    out.type = ublox::ParsedType::GpsEphemeris;
    out.gps_eph = eph;
  }

  void parse_glonass_ephemeris(uint8_t sv_id, uint8_t freq_id, const uint8_t* words_ptr,
                               ublox::ParsedUbloxPacket& out) {
    static constexpr std::array<float, 16> kGlonassUra = {
        1.f, 2.f, 2.5f, 4.f, 5.f, 7.f, 10.f, 12.f,
        14.f, 16.f, 32.f, 64.f, 128.f, 256.f, 512.f, 1024.f};
    std::array<uint8_t, 16> sdata{};
    for (int i = 0; i < 4; ++i) {
      uint32_t w = 0;
      std::memcpy(&w, words_ptr + i * 4, 4);
      sdata[static_cast<size_t>(i * 4 + 0)] = static_cast<uint8_t>((w >> 24) & 0xFFU);
      sdata[static_cast<size_t>(i * 4 + 1)] = static_cast<uint8_t>((w >> 16) & 0xFFU);
      sdata[static_cast<size_t>(i * 4 + 2)] = static_cast<uint8_t>((w >> 8) & 0xFFU);
      sdata[static_cast<size_t>(i * 4 + 3)] = static_cast<uint8_t>(w & 0xFFU);
    }
    ublox::BitReaderBe br(sdata.data(), sdata.size());
    const uint64_t idle_chip = br.read_bits(1);
    const int str_num = static_cast<int>(br.read_bits(4));
    if (str_num < 1 || str_num > 5 || idle_chip != 0) return;
    (void)br.read_bits(72 + 8 + 11);
    const int superframe = static_cast<int>(br.read_bits(16));

    bool needs_clear = false;
    for (int i = 1; i <= 5; ++i) {
      if (glonass_strings_[freq_id].find(i) == glonass_strings_[freq_id].end()) continue;
      bool sf_unknown = (glonass_superframes_[freq_id][i] == 0 || superframe == 0);
      if (!sf_unknown && glonass_superframes_[freq_id][i] != superframe) needs_clear = true;
      if (sf_unknown &&
          std::abs((glonass_times_[freq_id][i] - 2.0 * i) - (last_log_time_ - 2.0 * str_num)) > 10.0) {
        needs_clear = true;
      }
    }
    if (needs_clear) {
      glonass_strings_[freq_id].clear();
      glonass_superframes_[freq_id].clear();
      glonass_times_[freq_id].clear();
    }
    glonass_strings_[freq_id][str_num] = sdata;
    glonass_superframes_[freq_id][str_num] = superframe;
    glonass_times_[freq_id][str_num] = last_log_time_;

    if (sv_id == 255 || glonass_strings_[freq_id].size() != 5) return;

    ublox::UbloxGlonassEphemeris eph{};
    eph.sv_id = sv_id;
    eph.freq_num = static_cast<int>(freq_id) - 7;
    uint16_t tk = 0;

    // String 1
    {
      const auto& d = glonass_strings_[freq_id][1];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(5 + 2);
      eph.p1 = static_cast<int>(r.read_bits(2));
      tk = static_cast<uint16_t>(r.read_bits(12));
      eph.x_vel = static_cast<double>(r.read_sign_mag(24)) * std::pow(2.0, -20);
      eph.x_accel = static_cast<double>(r.read_sign_mag(5)) * std::pow(2.0, -30);
      eph.x = static_cast<double>(r.read_sign_mag(27)) * std::pow(2.0, -11);
    }
    // String 2
    {
      const auto& d = glonass_strings_[freq_id][2];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(5);
      const int b_n = static_cast<int>(r.read_bits(3));
      eph.sv_health = b_n >> 2;
      eph.p2 = static_cast<int>(r.read_bits(1));
      eph.tb = static_cast<int>(r.read_bits(7));
      (void)r.read_bits(5);
      eph.y_vel = static_cast<double>(r.read_sign_mag(24)) * std::pow(2.0, -20);
      eph.y_accel = static_cast<double>(r.read_sign_mag(5)) * std::pow(2.0, -30);
      eph.y = static_cast<double>(r.read_sign_mag(27)) * std::pow(2.0, -11);
    }
    // String 3
    {
      const auto& d = glonass_strings_[freq_id][3];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(5);
      eph.p3 = static_cast<int>(r.read_bits(1));
      eph.gamma_n = static_cast<double>(r.read_sign_mag(11)) * std::pow(2.0, -40);
      (void)r.read_bits(3);
      eph.sv_health |= static_cast<int>(r.read_bits(1));
      eph.z_vel = static_cast<double>(r.read_sign_mag(24)) * std::pow(2.0, -20);
      eph.z_accel = static_cast<double>(r.read_sign_mag(5)) * std::pow(2.0, -30);
      eph.z = static_cast<double>(r.read_sign_mag(27)) * std::pow(2.0, -11);
    }
    // String 4
    {
      const auto& d = glonass_strings_[freq_id][4];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(5);
      eph.tau_n = static_cast<double>(r.read_sign_mag(22)) * std::pow(2.0, -30);
      eph.delta_tau_n = static_cast<double>(r.read_sign_mag(5)) * std::pow(2.0, -30);
      eph.age = static_cast<int>(r.read_bits(5));
      (void)r.read_bits(14);
      eph.p4 = static_cast<int>(r.read_bits(1));
      const size_t ft = static_cast<size_t>(r.read_bits(4)) & 15U;
      eph.sv_ura = kGlonassUra[ft];
      (void)r.read_bits(3);
      eph.nt = static_cast<int>(r.read_bits(11));
      (void)r.read_bits(5);
      eph.sv_type = static_cast<int>(r.read_bits(2));
    }
    // String 5
    {
      const auto& d = glonass_strings_[freq_id][5];
      ublox::BitReaderBe r(d.data(), d.size());
      (void)r.read_bits(5 + 11 + 32 + 1);
      eph.n4 = static_cast<int>(r.read_bits(5));
      eph.tk_seconds = ublox::kSecsInHr * ((tk >> 7) & 0x1F) +
                       ublox::kSecsInMin * ((tk >> 1) & 0x3F) +
                       (tk & 0x1) * 30;
    }
    glonass_strings_[freq_id].clear();
    out.type = ublox::ParsedType::GlonassEphemeris;
    out.glonass_eph = eph;
  }

  float last_log_time_ = 0.0f;
  size_t bytes_in_parse_buf_ = 0;
  uint8_t msg_parse_buf_[ublox::kHeaderSize + ublox::kMaxMsgSize]{};
  std::unordered_map<int, std::unordered_map<int, std::array<uint8_t, 30>>> gps_subframes_;
  std::unordered_map<int, std::unordered_map<int, std::array<uint8_t, 16>>> glonass_strings_;
  std::unordered_map<int, std::unordered_map<int, double>> glonass_times_;
  std::unordered_map<int, std::unordered_map<int, int>> glonass_superframes_;
};

}  // namespace lp
