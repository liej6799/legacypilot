#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace lp {

class StatsWindow {
 public:
  void gauge(std::string_view name, double value) {
    if (std::isfinite(value)) gauges_[std::string(name)] = value;
  }

  void sample(std::string_view name, double value) {
    if (std::isfinite(value)) samples_[std::string(name)].push_back(value);
  }

  std::string render(bool started, int64_t timestamp_ns, std::string_view dongle_id) {
    std::ostringstream result;
    result.imbue(std::locale::classic());
    result << std::setprecision(std::numeric_limits<double>::max_digits10);
    auto header = [&](std::string_view type, const std::string& name) {
      result << type << '.' << name << ",started=" << (started ? "True" : "False") << ",deviceType=android ";
    };
    auto footer = [&]() {
      result << ",dongle_id=\"";
      for (const char c : dongle_id) {
        if (c == '\r' || c == '\n') continue;
        if (c == '"' || c == '\\') result << '\\';
        result << c;
      }
      result << "\" " << timestamp_ns << '\n';
    };

    for (const auto& [name, value] : gauges_) {
      header("gauge", name);
      result << "value=" << value;
      footer();
    }
    for (auto& [name, values] : samples_) {
      std::sort(values.begin(), values.end());
      const size_t count = values.size();
      auto percentile = [&](double fraction) {
        const auto index = static_cast<size_t>(std::nearbyint(fraction * (count - 1)));
        return values[index];
      };
      header("sample", name);
      result << "count=" << count << ",min=" << values.front() << ",max=" << values.back()
             << ",mean=" << std::accumulate(values.begin(), values.end(), 0.0) / count
             << ",p5=" << percentile(.05) << ",p50=" << percentile(.50) << ",p95=" << percentile(.95);
      footer();
    }
    return result.str();
  }

 private:
  std::map<std::string, double> gauges_;
  std::map<std::string, std::vector<double>> samples_;
};

class StatsStorage {
 public:
  static constexpr size_t kFileLimit = 10'000;

  explicit StatsStorage(std::filesystem::path root) : root_(std::move(root)) {}

  bool persist(std::string_view lines, int64_t unix_time_ns) {
    if (lines.empty()) return true;
    std::filesystem::create_directories(root_);
    size_t count = 0;
    for (const auto& entry : std::filesystem::directory_iterator(root_)) {
      if (entry.is_regular_file() && entry.path().filename().string().front() != '.') ++count;
      if (count >= kFileLimit) return false;
    }

    std::filesystem::path destination;
    do {
      destination = root_ / (std::to_string(unix_time_ns / 1'000'000'000) + "_" + std::to_string(next_file_++));
    } while (std::filesystem::exists(destination));
    const auto temporary = root_ / ("." + destination.filename().string() + ".tmp");
    {
      std::ofstream output(temporary, std::ios::trunc);
      output.write(lines.data(), static_cast<std::streamsize>(lines.size()));
      output.close();
      if (!output) {
        std::filesystem::remove(temporary);
        return false;
      }
    }
    std::error_code error;
    std::filesystem::rename(temporary, destination, error);
    if (error) {
      std::filesystem::remove(temporary);
      return false;
    }
    return true;
  }

 private:
  std::filesystem::path root_;
  uint64_t next_file_ = 0;
};

}  // namespace lp
