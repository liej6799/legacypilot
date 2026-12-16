#pragma once

#include <cstdio>
#include <fstream>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace lp {

// ---------------------------------------------------------------------------
// Thread-safe persistent atomic key-value Params store (ports common/params.py)
// Uses temp-file + POSIX rename() so partial writes can never corrupt params.
// ---------------------------------------------------------------------------
class ParamsStore {
 public:
  explicit ParamsStore(std::string dir_path = "") : dir_path_(std::move(dir_path)) {}

  void set_directory(std::string dir_path) {
    std::lock_guard lk(mtx_);
    dir_path_ = std::move(dir_path);
  }

  bool put(const std::string& key, const std::string& value) {
    std::lock_guard lk(mtx_);
    cache_[key] = value;
    if (dir_path_.empty()) return true;
    const std::string tmp = dir_path_ + "/." + key + ".tmp";
    const std::string dst = dir_path_ + "/" + key;
    {
      std::ofstream ofs(tmp, std::ios::binary | std::ios::trunc);
      if (!ofs.is_open()) return false;
      ofs.write(value.data(), static_cast<std::streamsize>(value.size()));
      ofs.flush();
      if (!ofs.good()) return false;
    }
    return std::rename(tmp.c_str(), dst.c_str()) == 0;
  }

  std::optional<std::string> get(const std::string& key) const {
    std::lock_guard lk(mtx_);
    if (auto it = cache_.find(key); it != cache_.end()) {
      return it->second;
    }
    if (dir_path_.empty()) return std::nullopt;
    const std::string dst = dir_path_ + "/" + key;
    std::ifstream ifs(dst, std::ios::binary);
    if (!ifs.is_open()) return std::nullopt;
    std::string val((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return val;
  }

  bool get_bool(const std::string& key, bool default_val = false) const {
    auto v = get(key);
    if (!v.has_value()) return default_val;
    return (*v == "1" || *v == "true" || *v == "True");
  }

  bool put_bool(const std::string& key, bool value) {
    return put(key, value ? "1" : "0");
  }

  bool remove(const std::string& key) {
    std::lock_guard lk(mtx_);
    cache_.erase(key);
    if (dir_path_.empty()) return true;
    const std::string dst = dir_path_ + "/" + key;
    return std::remove(dst.c_str()) == 0;
  }

 private:
  mutable std::mutex mtx_;
  std::string dir_path_;
  std::unordered_map<std::string, std::string> cache_;
};

}  // namespace lp
