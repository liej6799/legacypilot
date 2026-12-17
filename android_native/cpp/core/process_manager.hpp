#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <future>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_set>
#include <vector>

#include "params_store.hpp"
#include "service_bus.hpp"

#ifdef __ANDROID__
#include <android/log.h>
#include <pthread.h>
#define LP_MGR_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_MGR", __VA_ARGS__)
#define LP_MGR_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_MGR", __VA_ARGS__)
#define LP_MGR_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_MGR", __VA_ARGS__)
#else
#include <cstdio>
#define LP_MGR_LOGI(...) do { std::printf("[LP_MGR] " __VA_ARGS__); std::printf("\n"); } while (0)
#define LP_MGR_LOGW(...) do { std::printf("[LP_MGR WARN] " __VA_ARGS__); std::printf("\n"); } while (0)
#define LP_MGR_LOGE(...) do { std::printf("[LP_MGR ERR] " __VA_ARGS__); std::printf("\n"); } while (0)
#endif

namespace lp {

enum class ThreadPolicy : int {
  AlwaysRun = 0,    // always_run
  OnlyOnroad = 1,   // only_onroad
  OnlyOffroad = 2,  // only_offroad
  DriverView,
  Ublox,
};

// Context passed into every managed thread entry function.
// Each thread checks `ctx.running()` in its loop and calls `ctx.heartbeat()` every iteration.
class ThreadContext {
 public:
  bool running() const noexcept { return stop_flag_->load(std::memory_order_acquire); }

  void heartbeat() noexcept {
    const int64_t now = monotonic_time_ns();
    const int64_t prev = last_hb_ns_->exchange(now, std::memory_order_relaxed);
    if (prev > 0 && now > prev) {
      const double inst_hz = 1e9 / static_cast<double>(now - prev);
      double cur = ema_hz_->load(std::memory_order_relaxed);
      double next = (cur <= 0.0) ? inst_hz : (0.85 * cur + 0.15 * inst_hz);
      ema_hz_->store(next, std::memory_order_relaxed);
    }
    hb_seen_->store(true, std::memory_order_release);
  }

  const std::atomic<bool>& stop_token() const noexcept { return *stop_flag_; }

 private:
  friend class ManagedThread;
  std::atomic<bool>* stop_flag_ = nullptr;
  std::atomic<int64_t>* last_hb_ns_ = nullptr;
  std::atomic<double>* ema_hz_ = nullptr;
  std::atomic<bool>* hb_seen_ = nullptr;
};

// Supervisor operations are serialized by ProcessManager. Workers communicate
// through their stop token, heartbeat, and a completion signaled at thread exit.
class ManagedThread {
 public:
  using EntryFn = std::function<void(ThreadContext&)>;

  ManagedThread(std::string name, ThreadPolicy policy, EntryFn entry,
                double watchdog_timeout_sec, bool enabled, double startup_timeout_sec)
      : name_(std::move(name)),
        policy_(policy),
        entry_(std::move(entry)),
        watchdog_timeout_sec_(watchdog_timeout_sec),
        startup_timeout_sec_(startup_timeout_sec > 0.0 ? startup_timeout_sec : watchdog_timeout_sec),
        enabled_(enabled) {}

  bool should_run(bool started, bool driver_view, bool ublox_available) const noexcept {
    if (!enabled_) return false;
    switch (policy_) {
      case ThreadPolicy::AlwaysRun: return true;
      case ThreadPolicy::OnlyOnroad: return started;
      case ThreadPolicy::OnlyOffroad: return !started;
      case ThreadPolicy::DriverView: return started || driver_view;
      case ThreadPolicy::Ublox: return started && ublox_available;
    }
    return false;
  }

  void start() {
    if (is_alive()) return;
    join();

    stop_flag_.store(true, std::memory_order_release);
    hb_seen_.store(false, std::memory_order_release);
    last_hb_ns_.store(monotonic_time_ns(), std::memory_order_relaxed);
    ema_hz_.store(0.0, std::memory_order_relaxed);
    stop_requested_ns_ = 0;
    timed_out_ = false;

    std::promise<void> finished;
    completion_ = finished.get_future();
    try {
      thread_ = std::thread([this, finished = std::move(finished)]() mutable {
#ifdef __ANDROID__
        std::string short_name = ("lp_" + name_).substr(0, 15);
        pthread_setname_np(pthread_self(), short_name.c_str());
#endif
        ThreadContext ctx;
        ctx.stop_flag_ = &stop_flag_;
        ctx.last_hb_ns_ = &last_hb_ns_;
        ctx.ema_hz_ = &ema_hz_;
        ctx.hb_seen_ = &hb_seen_;
        try {
          entry_(ctx);
        } catch (const std::exception& e) {
          LP_MGR_LOGE("managed thread '%s' threw exception: %s", name_.c_str(), e.what());
        } catch (...) {
          LP_MGR_LOGE("managed thread '%s' threw unknown exception", name_.c_str());
        }
        LP_MGR_LOGI("managed thread '%s' exited", name_.c_str());
        finished.set_value_at_thread_exit();
      });
      LP_MGR_LOGI("starting managed thread '%s' (starts=%u)", name_.c_str(), ++start_count_);
    } catch (const std::system_error& e) {
      stop_flag_.store(false, std::memory_order_release);
      LP_MGR_LOGE("failed to start managed thread '%s': %s", name_.c_str(), e.what());
    }
  }

  void request_stop() {
    if (stop_flag_.exchange(false, std::memory_order_acq_rel)) {
      stop_requested_ns_ = monotonic_time_ns();
    }
  }

  void join() {
    if (thread_.joinable()) thread_.join();
  }

  void check_watchdog() {
    if (!is_alive() || timed_out_) return;

    const int64_t now = monotonic_time_ns();
    if (stop_requested_ns_ != 0) {
      if (now - stop_requested_ns_ >= kStopGraceNs) {
        timed_out_ = true;
        LP_MGR_LOGE("managed thread '%s' did not stop", name_.c_str());
      }
      return;
    }
    if (watchdog_timeout_sec_ <= 0.0) return;

    const bool has_heartbeat = hb_seen_.load(std::memory_order_acquire);
    const double timeout = has_heartbeat ? watchdog_timeout_sec_ : startup_timeout_sec_;
    const double age = static_cast<double>(now - last_hb_ns_.load(std::memory_order_acquire)) / 1e9;
    if (age > timeout) {
      timed_out_ = true;
      request_stop();
      LP_MGR_LOGE("watchdog requested stop for '%s' after %.2fs without %s",
                  name_.c_str(), age, has_heartbeat ? "a heartbeat" : "startup readiness");
    }
  }

  bool is_alive() const {
    return completion_.valid() &&
           completion_.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
  }

  const std::string& name() const noexcept { return name_; }
  void set_desired(bool desired) noexcept { should_be_running_ = desired; }
  bool timed_out() const noexcept { return timed_out_; }

  ManagedProcessStatus get_state() const {
    ManagedProcessStatus state{};
    state.name = name_;
    state.running = is_alive();
    state.should_be_running = should_be_running_;
    state.starting = state.running && watchdog_timeout_sec_ > 0.0 && !timed_out_ &&
                     !hb_seen_.load(std::memory_order_acquire);
    state.watchdog_ok = !timed_out_ && !state.starting;
    state.restarts = start_count_ > 0 ? start_count_ - 1 : 0;
    const int64_t age_ns = monotonic_time_ns() - last_hb_ns_.load(std::memory_order_relaxed);
    state.last_heartbeat_age_ms = state.running ? std::max<int64_t>(0, age_ns / 1000000LL) : 0;
    state.hz = (state.running && state.last_heartbeat_age_ms < 2500) ? ema_hz_.load(std::memory_order_relaxed) : 0.0;
    return state;
  }

  static constexpr int64_t kStopGraceNs = 5'000'000'000LL;

 private:
  std::string name_;
  ThreadPolicy policy_;
  EntryFn entry_;
  double watchdog_timeout_sec_;
  double startup_timeout_sec_;
  bool enabled_;

  std::thread thread_;
  std::future<void> completion_;
  std::atomic<bool> stop_flag_{false};
  std::atomic<bool> hb_seen_{false};
  std::atomic<int64_t> last_hb_ns_{0};
  std::atomic<double> ema_hz_{0.0};
  bool should_be_running_ = false;
  bool timed_out_ = false;
  int64_t stop_requested_ns_ = 0;
  uint32_t start_count_ = 0;
};

class ProcessManager {
 public:
  explicit ProcessManager(ServiceBus& bus, int tick_ms = 500, std::string params_dir = "")
      : bus_(bus), tick_ms_(tick_ms), params_(std::move(params_dir)) {}

  ~ProcessManager() { stop_all(); }

  ProcessManager(const ProcessManager&) = delete;
  ProcessManager& operator=(const ProcessManager&) = delete;

  void register_thread(std::string name, ThreadPolicy policy, ManagedThread::EntryFn entry,
                       double watchdog_timeout_sec = 0.0, bool enabled = true,
                       double startup_timeout_sec = 0.0) {
    std::lock_guard lk(mtx_);
    procs_.push_back(std::make_unique<ManagedThread>(
        std::move(name), policy, std::move(entry), watchdog_timeout_sec, enabled, startup_timeout_sec));
  }

  void set_ignored(const std::string& name, bool ignore) {
    std::lock_guard lk(mtx_);
    if (ignore) ignored_.insert(name);
    else ignored_.erase(name);
  }

  void set_started(bool started) noexcept {
    started_.store(started, std::memory_order_release);
  }

  void set_driver_view(bool requested) noexcept {
    driver_view_requested_.store(requested, std::memory_order_release);
  }

  void start() {
    std::lock_guard lifecycle_lock(lifecycle_mtx_);
    if (running_.exchange(true, std::memory_order_acq_rel)) return;
    ensure_running_once();
    supervisor_ = std::thread([this] {
#ifdef __ANDROID__
      pthread_setname_np(pthread_self(), "lp_managerd");
#endif
      while (running_.load(std::memory_order_acquire)) {
        std::unique_lock lk(wait_mtx_);
        if (cv_.wait_for(lk, std::chrono::milliseconds(tick_ms_), [&] {
              return !running_.load(std::memory_order_acquire);
            })) break;
        lk.unlock();
        ensure_running_once();
      }
    });
  }

  void stop_all() {
    std::lock_guard lifecycle_lock(lifecycle_mtx_);
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    cv_.notify_all();
    if (supervisor_.joinable()) supervisor_.join();

    std::lock_guard lk(mtx_);
    for (auto& proc : procs_) {
      proc->set_desired(false);
      proc->request_stop();
    }
    if (was_running) publish_road_state(false);
    bus_.wake_all();

    const int64_t deadline = monotonic_time_ns() + ManagedThread::kStopGraceNs;
    for (auto& proc : procs_) {
      while (proc->is_alive() && monotonic_time_ns() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (proc->is_alive()) {
        // Releasing the pipeline with a thread still using it would leave dangling references.
        LP_MGR_LOGE("managed thread '%s' blocked pipeline shutdown", proc->name().c_str());
        std::abort();
      }
      proc->join();
    }
    if (was_running) {
      ManagerStateMsg stopped{};
      for (const auto& proc : procs_) stopped.processes.push_back(proc->get_state());
      bus_.manager_state.publish(stopped);
    }
  }

  std::vector<ManagedProcessStatus> snapshot() const {
    std::lock_guard lk(mtx_);
    std::vector<ManagedProcessStatus> state;
    state.reserve(procs_.size());
    for (const auto& proc : procs_) state.push_back(proc->get_state());
    return state;
  }

 private:
  static void add_blocked(std::unordered_set<std::string>& blocked, std::string_view names) {
    while (!names.empty()) {
      const auto comma = names.find(',');
      const auto name = names.substr(0, comma);
      if (!name.empty()) blocked.emplace(name);
      if (comma == std::string_view::npos) break;
      names.remove_prefix(comma + 1);
    }
  }

  void publish_road_state(bool started) {
    if (published_started_ == started) return;
    if (params_.put_bool("IsOnroad", started) && params_.put_bool("IsOffroad", !started)) {
      published_started_ = started;
    }
  }

  void ensure_running_once() {
    DeviceStateMsg dev{};
    if (bus_.device_state.latest(dev)) set_started(dev.started);
    const bool started = started_.load(std::memory_order_acquire);
    publish_road_state(started);

    std::unordered_set<std::string> blocked;
    if (const char* env = std::getenv("BLOCK")) add_blocked(blocked, env);
    if (const auto param = params_.get("BLOCK")) add_blocked(blocked, *param);
    if (std::getenv("NOBOARD") || params_.get_bool("NOBOARD")) blocked.insert("pandad");
    if (!params_.get_bool("dp_logging", true)) {
      blocked.insert("loggerd");
      blocked.insert("logcatd");
      blocked.insert("proclogd");
      blocked.insert("encoderd");
    }
    if (params_.get_bool("dp_no_gps_ctrl")) {
      blocked.insert("pigeond");
      blocked.insert("ubloxd");
    }
    const bool driver_view = driver_view_requested_.load(std::memory_order_acquire) ||
                             params_.get_bool("IsDriverViewEnabled");

    PandaStateMsg panda{};
    int64_t panda_time_ns = 0;
    const bool ublox_available = bus_.panda_state.latest(panda, nullptr, &panda_time_ns) &&
                                panda.valid && panda.connected && panda.has_ublox &&
                                monotonic_time_ns() - panda_time_ns < kPandaStateMaxAgeNs;

    ManagerStateMsg state{};
    {
      std::lock_guard lk(mtx_);
      const bool ublox_allowed = ublox_available && !blocked.contains("pandad") && !ignored_.contains("pandad");
      if (params_.get_bool("UbloxAvailable") != ublox_allowed) {
        params_.put_bool("UbloxAvailable", ublox_allowed);
      }
      std::vector<ManagedThread*> to_start;
      for (auto& proc : procs_) {
        const bool want = !blocked.contains(proc->name()) && !ignored_.contains(proc->name()) &&
                          proc->should_run(started, driver_view, ublox_allowed);
        proc->set_desired(want);
        if (want) {
          to_start.push_back(proc.get());
        } else {
          proc->request_stop();
        }
        proc->check_watchdog();
      }

      for (auto* proc : to_start) proc->start();
      state.processes.reserve(procs_.size());
      for (const auto& proc : procs_) {
        auto status = proc->get_state();
        const bool failed = (status.should_be_running && (!status.running || !status.watchdog_ok)) ||
                            (status.running && proc->timed_out());
        // Stock controlsd excludes the route writer and encoder from processNotRunning.
        if (failed && status.name != "loggerd" && status.name != "encoderd") {
          state.all_critical_running = false;
        }
        state.processes.push_back(std::move(status));
      }
    }
    bus_.manager_state.publish(state);
  }

  ServiceBus& bus_;
  int tick_ms_;
  ParamsStore params_;
  std::optional<bool> published_started_;
  std::mutex lifecycle_mtx_;
  mutable std::mutex mtx_;
  std::mutex wait_mtx_;
  std::condition_variable cv_;
  std::vector<std::unique_ptr<ManagedThread>> procs_;
  std::unordered_set<std::string> ignored_;
  std::atomic<bool> running_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> driver_view_requested_{false};
  std::thread supervisor_;
};

}  // namespace lp
