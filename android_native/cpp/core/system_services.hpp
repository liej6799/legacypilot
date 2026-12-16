#pragma once

#include <dirent.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "service_bus.hpp"

namespace lp {

// ============================================================================
// Exact port of selfdrive/loggerd/deleter.py (storage quota cleanup)
// ============================================================================
class DeleterService {
 public:
  static constexpr uint64_t kMinBytes = 5ULL * 1024ULL * 1024ULL * 1024ULL;  // 5 GB
  static constexpr double kMinPercent = 10.0;

  static uint64_t get_available_bytes(const std::string& path,
                                      uint64_t fallback = kMinBytes + 1) noexcept {
    struct statvfs st{};
    if (statvfs(path.c_str(), &st) != 0) return fallback;
    return static_cast<uint64_t>(st.f_bavail) * static_cast<uint64_t>(st.f_frsize);
  }

  static double get_available_percent(const std::string& path,
                                      double fallback = kMinPercent + 1.0) noexcept {
    struct statvfs st{};
    if (statvfs(path.c_str(), &st) != 0 || st.f_blocks == 0) return fallback;
    return 100.0 * static_cast<double>(st.f_bavail) / static_cast<double>(st.f_blocks);
  }

  static bool is_delete_last(const std::string& name) noexcept {
    return name == "boot" || name == "crash";
  }

  static bool has_lock_file(const std::filesystem::path& dir) noexcept {
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
      const auto fname = entry.path().filename().string();
      if (fname.size() >= 5 && fname.compare(fname.size() - 5, 5, ".lock") == 0) {
        return true;
      }
    }
    return false;
  }

  static std::vector<std::string> listdir_by_creation(const std::string& root) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists(root, ec) || !fs::is_directory(root, ec)) return {};

    struct Entry {
      std::string name;
      fs::file_time_type mtime;
      bool delete_last;
    };
    std::vector<Entry> items;
    for (const auto& e : fs::directory_iterator(root, ec)) {
      if (!e.is_directory(ec)) continue;
      const auto name = e.path().filename().string();
      auto mt = e.last_write_time(ec);
      items.push_back({name, mt, is_delete_last(name)});
    }
    // Exact stock deleter.py: sorted by creation time, then stable-sorted putting DELETE_LAST last
    std::sort(items.begin(), items.end(), [](const Entry& a, const Entry& b) {
      if (a.delete_last != b.delete_last) return !a.delete_last;
      if (a.mtime != b.mtime) return a.mtime < b.mtime;
      return a.name < b.name;
    });
    std::vector<std::string> out;
    out.reserve(items.size());
    for (auto& it : items) out.push_back(std::move(it.name));
    return out;
  }

  // Executes one deleter pass. Returns deleted directory name if one was removed, else empty.
  static std::string step(const std::string& root,
                          std::optional<uint64_t> avail_bytes_override = std::nullopt,
                          std::optional<double> avail_pct_override = std::nullopt) {
    namespace fs = std::filesystem;
    if (root.empty()) return {};
    const uint64_t avail_bytes =
        avail_bytes_override.value_or(get_available_bytes(root, kMinBytes + 1));
    const double avail_pct =
        avail_pct_override.value_or(get_available_percent(root, kMinPercent + 1.0));

    if (avail_pct >= kMinPercent && avail_bytes >= kMinBytes) {
      return {};
    }

    const auto dirs = listdir_by_creation(root);
    for (const auto& name : dirs) {
      const fs::path target = fs::path(root) / name;
      if (has_lock_file(target)) continue;
      std::error_code ec;
      fs::remove_all(target, ec);
      if (!ec) return name;
    }
    return {};
  }
};

// ============================================================================
// Exact port of system/proclogd/{proclog.h, proclog.cc}
// ============================================================================
struct CpuTimeEntry {
  int id = 0;
  uint64_t utime = 0;
  uint64_t ntime = 0;
  uint64_t stime = 0;
  uint64_t itime = 0;
  uint64_t iowtime = 0;
  uint64_t irqtime = 0;
  uint64_t sirqtime = 0;
};

struct ProcStatEntry {
  std::string name;
  int pid = 0;
  char state = 0;
  int ppid = 0;
  uint64_t utime = 0;
  uint64_t stime = 0;
  int64_t cutime = 0;
  int64_t cstime = 0;
  int64_t priority = 0;
  int64_t nice = 0;
  int64_t num_threads = 0;
  uint64_t starttime = 0;
  uint64_t vms = 0;
  int64_t rss = 0;
  int processor = 0;
};

class ProcLogService {
 public:
  // Exact stock proclog.cc::Parser::cpuTimes
  static std::vector<CpuTimeEntry> parse_cpu_times(std::istream& stream) {
    std::vector<CpuTimeEntry> out;
    std::string line;
    std::getline(stream, line);  // skip total "cpu " line
    while (std::getline(stream, line)) {
      if (line.compare(0, 3, "cpu") != 0) break;
      CpuTimeEntry t{};
      std::istringstream iss(line);
      if (iss.ignore(3) >> t.id >> t.utime >> t.ntime >> t.stime >> t.itime >>
          t.iowtime >> t.irqtime >> t.sirqtime) {
        out.push_back(t);
      }
    }
    return out;
  }

  // Exact stock proclog.cc::Parser::memInfo
  static std::unordered_map<std::string, uint64_t> parse_mem_info(std::istream& stream) {
    std::unordered_map<std::string, uint64_t> info;
    std::string line, key;
    while (std::getline(stream, line)) {
      uint64_t val = 0;
      std::istringstream iss(line);
      if (iss >> key >> val) {
        info[key] = val * 1024ULL;
      }
    }
    return info;
  }

  // Exact stock proclog.cc::Parser::procStat
  static std::optional<ProcStatEntry> parse_proc_stat(std::string stat) {
    const auto open_paren = stat.find('(');
    const auto close_paren = stat.rfind(')');
    if (open_paren == std::string::npos || close_paren == std::string::npos ||
        open_paren > close_paren) {
      return std::nullopt;
    }
    std::string name = stat.substr(open_paren + 1, close_paren - open_paren - 1);
    std::replace(&stat[open_paren], &stat[close_paren], ' ', '_');
    std::istringstream iss(stat);
    std::vector<std::string> v{std::istream_iterator<std::string>(iss),
                               std::istream_iterator<std::string>()};
    if (v.size() < 40) return std::nullopt;
    try {
      ProcStatEntry p{};
      p.name = std::move(name);
      p.pid = std::stoi(v[0]);
      p.state = v[2][0];
      p.ppid = std::stoi(v[3]);
      p.utime = std::stoull(v[13]);
      p.stime = std::stoull(v[14]);
      p.cutime = std::stoll(v[15]);
      p.cstime = std::stoll(v[16]);
      p.priority = std::stoll(v[17]);
      p.nice = std::stoll(v[18]);
      p.num_threads = std::stoll(v[19]);
      p.starttime = std::stoull(v[21]);
      p.vms = std::stoull(v[22]);
      p.rss = std::stoll(v[23]);
      p.processor = std::stoi(v[38]);
      return p;
    } catch (...) {
      return std::nullopt;
    }
  }

  // Exact stock proclog.cc::Parser::cmdline
  static std::vector<std::string> parse_cmdline(std::istream& stream) {
    std::vector<std::string> ret;
    std::string item;
    while (std::getline(stream, item, '\0')) {
      if (!item.empty()) ret.push_back(std::move(item));
    }
    return ret;
  }

  // Collect live ProcLogMsg (Android SELinux-safe: gracefully handles restricted /proc)
  static ProcLogMsg sample() {
    ProcLogMsg msg{};
    const double jiffy = static_cast<double>(std::max<long>(sysconf(_SC_CLK_TCK), 1L));
    const uint64_t page_size = static_cast<uint64_t>(std::max<long>(sysconf(_SC_PAGE_SIZE), 4096L));

    // /proc/meminfo
    {
      std::ifstream f("/proc/meminfo");
      if (f.good()) {
        auto mi = parse_mem_info(f);
        msg.mem_total_bytes = mi["MemTotal:"];
        msg.mem_free_bytes = mi["MemFree:"];
        msg.mem_available_bytes = mi["MemAvailable:"];
        msg.mem_cached_bytes = mi["Cached:"];
      }
    }

    // /proc/stat (may be blocked on Android SELinux; ignored cleanly if unreadable)
    {
      std::ifstream f("/proc/stat");
      if (f.good()) {
        auto cpus = parse_cpu_times(f);
        msg.cpu_count = static_cast<uint32_t>(cpus.size());
      }
    }

    // /proc/self/stat (always readable on both Ubuntu & Android)
    {
      std::ifstream f("/proc/self/stat");
      if (f.good()) {
        std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (auto ps = parse_proc_stat(std::move(s))) {
          msg.self_pid = ps->pid;
          msg.self_num_threads = static_cast<uint32_t>(std::max<int64_t>(ps->num_threads, 0));
          msg.self_cpu_user_s = static_cast<double>(ps->utime) / jiffy;
          msg.self_cpu_system_s = static_cast<double>(ps->stime) / jiffy;
          msg.self_mem_rss_bytes = static_cast<uint64_t>(std::max<int64_t>(ps->rss, 0)) * page_size;
          msg.self_mem_vms_bytes = ps->vms;
          msg.valid = true;
        }
      }
    }
    return msg;
  }
};

}  // namespace lp
