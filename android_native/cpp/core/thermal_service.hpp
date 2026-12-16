#pragma once

#include <dirent.h>
#include <sys/statvfs.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>

#include "service_bus.hpp"

namespace lp {

// Exact port of openpilot/common/filter_simple.py::FirstOrderFilter
class FirstOrderFilter {
 public:
  FirstOrderFilter(double x0, double rc, double dt, bool initialized = true) noexcept
      : x_(x0), dt_(dt), initialized_(initialized) {
    update_alpha(rc);
  }

  void update_alpha(double rc) noexcept {
    alpha_ = dt_ / (rc + dt_);
  }

  double update(double x) noexcept {
    if (initialized_) {
      x_ = (1.0 - alpha_) * x_ + alpha_ * x;
    } else {
      initialized_ = true;
      x_ = x;
    }
    return x_;
  }

  double value() const noexcept { return x_; }
  void set(double x) noexcept { x_ = x; initialized_ = true; }

 private:
  double x_ = 0.0;
  double dt_ = 0.5;
  double alpha_ = 1.0;
  bool initialized_ = true;
};

// Exact port of selfdrive/thermald/thermald.py (THERMAL_BANDS hysteresis + Linux/Android sysfs)
class ThermalMonitor {
 public:
  static constexpr double kDt = 0.5;          // 2 Hz (DT_TRML)
  static constexpr double kTempTau = 5.0;     // TEMP_TAU
  static constexpr double kOffroadDangerTemp = 70.0;  // OFFROAD_DANGER_TEMP (non-TICI)

  struct ThermalBand {
    bool has_min;
    double min_temp;
    bool has_max;
    double max_temp;
  };

  // Exact stock THERMAL_BANDS from selfdrive/thermald/thermald.py lines 44-49 (-ffast-math safe!)
  static constexpr ThermalBand kBands[4] = {
      {false, 0.0,  true,  80.0},   // Green
      {true,  75.0, true,  96.0},   // Yellow
      {true,  88.0, true,  107.0},  // Red
      {true,  94.0, false, 0.0},    // Danger
  };

  ThermalMonitor() : offroad_temp_filter_(0.0, kTempTau, kDt, false),
                     all_temp_filter_(0.0, kTempTau, kDt, false) {}

  // Exact stock thermal band step (bit-identical to thermald.py lines 273-295)
  ThermalStatus update_temperatures(double cpu_c, double gpu_c, double mem_c, double pmic_c,
                                    bool is_offroad_for_5_min = false) noexcept {
    const double offroad_raw = std::max({mem_c, cpu_c, gpu_c});
    const double offroad_comp = offroad_temp_filter_.update(offroad_raw);
    const double all_raw = std::max(offroad_raw, pmic_c);
    const double all_comp = all_temp_filter_.update(all_raw);
    last_max_temp_c_ = all_comp;

    if (is_offroad_for_5_min && offroad_comp > kOffroadDangerTemp) {
      status_ = ThermalStatus::Danger;
    } else {
      const int idx = static_cast<int>(status_);
      const auto& band = kBands[idx];
      if (band.has_min && all_comp < band.min_temp && idx > 0) {
        status_ = static_cast<ThermalStatus>(idx - 1);
      } else if (band.has_max && all_comp > band.max_temp && idx < 3) {
        status_ = static_cast<ThermalStatus>(idx + 1);
      }
    }
    return status_;
  }

  // Samples real Android/Linux sysfs thermals, battery, RAM & storage without root
  DeviceStateMsg sample_device_state(bool onroad_requested, const std::string& storage_path = "/data") {
    double cpu_c = 0.0, gpu_c = 0.0, bat_c = 0.0;
    read_sysfs_thermals(cpu_c, gpu_c, bat_c);
    if (cpu_c <= 0.0) cpu_c = (bat_c > 0.0) ? bat_c : 35.0;
    if (gpu_c <= 0.0) gpu_c = cpu_c;
    if (bat_c <= 0.0) bat_c = cpu_c;

    update_temperatures(cpu_c, gpu_c, bat_c, bat_c, false);

    DeviceStateMsg msg{};
    msg.cpu_temp_c = cpu_c;
    msg.gpu_temp_c = gpu_c;
    msg.battery_temp_c = bat_c;
    msg.max_temp_c = last_max_temp_c_;
    msg.thermal_status = status_;
    msg.battery_percent = read_battery_percent();
    msg.free_space_percent = read_free_space_percent(storage_path);
    msg.memory_usage_percent = read_memory_usage_percent();
    msg.usb_online = true;
    // Exact stock thermald.py line 318: go offroad if thermal_status reaches Danger
    msg.started = onroad_requested && (status_ != ThermalStatus::Danger);
    return msg;
  }

  ThermalStatus status() const noexcept { return status_; }
  double max_temp_c() const noexcept { return last_max_temp_c_; }

 private:
  static double read_sysfs_double(const std::string& path) noexcept {
    std::ifstream ifs(path);
    double v = 0.0;
    if (ifs >> v) return v;
    return -1.0;
  }

  static void read_sysfs_thermals(double& cpu_c, double& gpu_c, double& bat_c) {
    // Battery temp (tenths of deg C)
    const double bt = read_sysfs_double("/sys/class/power_supply/battery/temp");
    if (bt > 0.0 && bt < 1500.0) bat_c = bt / 10.0;

    DIR* dir = opendir("/sys/devices/virtual/thermal");
    if (!dir) return;
    while (struct dirent* ent = readdir(dir)) {
      if (std::strncmp(ent->d_name, "thermal_zone", 12) != 0) continue;
      const std::string base = std::string("/sys/devices/virtual/thermal/") + ent->d_name;
      std::ifstream tf(base + "/type");
      std::string type;
      if (!std::getline(tf, type)) continue;
      const double raw = read_sysfs_double(base + "/temp");
      if (raw <= 0.0) continue;
      const double deg_c = (raw > 1000.0) ? (raw / 1000.0) : ((raw > 200.0) ? (raw / 10.0) : raw);
      if (deg_c < 5.0 || deg_c > 140.0) continue;

      if (type.find("cpu") != std::string::npos || type.find("cpuss") != std::string::npos ||
          type.find("soc") != std::string::npos) {
        cpu_c = std::max(cpu_c, deg_c);
      } else if (type.find("gpu") != std::string::npos || type.find("gpuss") != std::string::npos) {
        gpu_c = std::max(gpu_c, deg_c);
      } else if (type.find("battery") != std::string::npos || type.find("bms") != std::string::npos) {
        if (bat_c <= 0.0) bat_c = deg_c;
      }
    }
    closedir(dir);
  }

  static int read_battery_percent() noexcept {
    const double cap = read_sysfs_double("/sys/class/power_supply/battery/capacity");
    if (cap >= 0.0 && cap <= 100.0) return static_cast<int>(std::lround(cap));
    return 100;
  }

  static double read_free_space_percent(const std::string& path) noexcept {
    struct statvfs st {};
    if (statvfs(path.c_str(), &st) != 0 || st.f_blocks == 0) return 50.0;
    return 100.0 * static_cast<double>(st.f_bavail) / static_cast<double>(st.f_blocks);
  }

  static double read_memory_usage_percent() noexcept {
    std::ifstream ifs("/proc/meminfo");
    if (!ifs.is_open()) return 30.0;
    double total = 0.0, avail = 0.0;
    std::string k;
    double val = 0.0;
    std::string unit;
    while (ifs >> k >> val >> unit) {
      if (k == "MemTotal:") total = val;
      else if (k == "MemAvailable:") avail = val;
      if (total > 0.0 && avail > 0.0) break;
    }
    if (total <= 0.0) return 30.0;
    return std::clamp(100.0 * (total - avail) / total, 0.0, 100.0);
  }

  FirstOrderFilter offroad_temp_filter_;
  FirstOrderFilter all_temp_filter_;
  ThermalStatus status_ = ThermalStatus::Green;
  double last_max_temp_c_ = 35.0;
};

}  // namespace lp
