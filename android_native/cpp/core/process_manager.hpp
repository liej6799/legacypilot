#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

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

// Exact port of selfdrive/manager/process_config.py run policies
enum class ThreadPolicy : int {
  AlwaysRun = 0,    // always_run
  OnlyOnroad = 1,   // only_onroad
  OnlyOffroad = 2,  // only_offroad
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

// ---------------------------------------------------------------------------
// ManagedThread: C++23 port of stock selfdrive/manager/process.py::ManagerProcess
// Handles start(), stop(block), restart(), watchdog timeout detection, and crash recovery.
// ---------------------------------------------------------------------------
class ManagedThread {
 public:
  using EntryFn = std::function<void(ThreadContext&)>;

  ManagedThread(std::string name,
                ThreadPolicy policy,
                EntryFn entry,
                double watchdog_max_dt_sec = 0.0,
                bool enabled = true)
      : name_(std::move(name)),
        policy_(policy),
        entry_(std::move(entry)),
        watchdog_max_dt_sec_(watchdog_max_dt_sec),
        enabled_(enabled) {}

  ~ManagedThread() { stop(true); }

  ManagedThread(const ManagedThread&) = delete;
  ManagedThread& operator=(const ManagedThread&) = delete;

  bool should_run(bool started) const noexcept {
    if (!enabled_) return false;
    switch (policy_) {
      case ThreadPolicy::AlwaysRun: return true;
      case ThreadPolicy::OnlyOnroad: return started;
      case ThreadPolicy::OnlyOffroad: return !started;
    }
    return false;
  }

  void start() {
    std::lock_guard lk(mtx_);
    if (alive_.load(std::memory_order_acquire)) return;
    if (thread_.joinable()) {
      // Join previously exited/crashed thread before respawning
      thread_.join();
    }

    stop_flag_.store(true, std::memory_order_release);
    alive_.store(true, std::memory_order_release);
    should_be_running_.store(true, std::memory_order_release);
    hb_seen_.store(false, std::memory_order_release);
    last_hb_ns_.store(monotonic_time_ns(), std::memory_order_release);
    ema_hz_.store(0.0, std::memory_order_relaxed);
    start_count_.fetch_add(1, std::memory_order_relaxed);
    if (start_count_.load(std::memory_order_relaxed) > 1) {
      restarts_.fetch_add(1, std::memory_order_relaxed);
    }

    LP_MGR_LOGI("starting managed thread '%s' (starts=%u)", name_.c_str(), start_count_.load());

    thread_ = std::thread([this] {
#ifdef __ANDROID__
      std::string short_name = "lp_" + name_;
      if (short_name.size() > 15) short_name.resize(15);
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
      alive_.store(false, std::memory_order_release);
      LP_MGR_LOGI("managed thread '%s' exited", name_.c_str());
    });
  }

  void stop(bool block = true) {
    std::thread to_join;
    {
      std::lock_guard lk(mtx_);
      should_be_running_.store(false, std::memory_order_release);
      stop_flag_.store(false, std::memory_order_release);
      if (!block) return;
      if (thread_.joinable()) {
        to_join = std::move(thread_);
      }
    }
    if (to_join.joinable()) {
      to_join.join();
    }
    alive_.store(false, std::memory_order_release);
  }

  void restart() {
    LP_MGR_LOGW("restarting managed thread '%s'", name_.c_str());
    stop(true);
    start();
  }

  // Exact port of stock ManagerProcess::check_watchdog()
  bool check_watchdog() {
    if (watchdog_max_dt_sec_ <= 0.0 || !alive_.load(std::memory_order_acquire)) {
      return true;
    }
    const int64_t now = monotonic_time_ns();
    const double dt = static_cast<double>(now - last_hb_ns_.load(std::memory_order_acquire)) / 1e9;
    if (dt > watchdog_max_dt_sec_) {
      if (hb_seen_.load(std::memory_order_acquire)) {
        LP_MGR_LOGE("Watchdog timeout for '%s' (dt=%.2fs > %.2fs) — restarting!",
                    name_.c_str(), dt, watchdog_max_dt_sec_);
        watchdog_ok_.store(false, std::memory_order_release);
        restart();
        return false;
      }
    } else {
      watchdog_ok_.store(true, std::memory_order_release);
    }
    return true;
  }

  bool is_alive() const noexcept { return alive_.load(std::memory_order_acquire); }
  const std::string& name() const noexcept { return name_; }
  bool enabled() const noexcept { return enabled_; }
  void set_enabled(bool en) noexcept { enabled_ = en; }
  uint32_t restarts() const noexcept { return restarts_.load(std::memory_order_relaxed); }

  ManagedProcessStatus get_state() const {
    ManagedProcessStatus st{};
    st.name = name_;
    st.running = alive_.load(std::memory_order_acquire);
    st.should_be_running = should_be_running_.load(std::memory_order_acquire);
    st.watchdog_ok = watchdog_ok_.load(std::memory_order_acquire);
    st.restarts = restarts_.load(std::memory_order_relaxed);
    const int64_t age_ns = monotonic_time_ns() - last_hb_ns_.load(std::memory_order_acquire);
    st.last_heartbeat_age_ms = st.running ? std::max<int64_t>(0, age_ns / 1000000LL) : 0;
    st.hz = (st.running && st.last_heartbeat_age_ms < 2500) ? ema_hz_.load(std::memory_order_relaxed) : 0.0;
    return st;
  }

 private:
  std::string name_;
  ThreadPolicy policy_;
  EntryFn entry_;
  double watchdog_max_dt_sec_ = 0.0;
  bool enabled_ = true;

  std::mutex mtx_;
  std::thread thread_;
  std::atomic<bool> stop_flag_{false};
  std::atomic<bool> alive_{false};
  std::atomic<bool> should_be_running_{false};
  std::atomic<bool> hb_seen_{false};
  std::atomic<bool> watchdog_ok_{true};
  std::atomic<int64_t> last_hb_ns_{0};
  std::atomic<double> ema_hz_{0.0};
  std::atomic<uint32_t> start_count_{0};
  std::atomic<uint32_t> restarts_{0};
};

// ---------------------------------------------------------------------------
// ProcessManager: C++23 port of stock selfdrive/manager/manager.py
// Supervises all registered ManagedThreads on a dedicated 2 Hz supervisor thread,
// keeps required threads alive (auto-restarting crashes & watchdog stalls),
// handles onroad/offroad transitions, and publishes ManagerStateMsg to ServiceBus.
// ---------------------------------------------------------------------------
class ProcessManager {
 public:
  explicit ProcessManager(ServiceBus& bus, int tick_ms = 500)
      : bus_(bus), tick_ms_(tick_ms) {}

  ~ProcessManager() { stop_all(); }

  ProcessManager(const ProcessManager&) = delete;
  ProcessManager& operator=(const ProcessManager&) = delete;

  void register_thread(std::string name,
                       ThreadPolicy policy,
                       ManagedThread::EntryFn entry,
                       double watchdog_max_dt_sec = 0.0,
                       bool enabled = true) {
    std::lock_guard lk(mtx_);
    procs_.push_back(std::make_unique<ManagedThread>(
        std::move(name), policy, std::move(entry), watchdog_max_dt_sec, enabled));
  }

  void set_ignored(const std::string& name, bool ignore) {
    std::lock_guard lk(mtx_);
    if (ignore) ignored_.insert(name);
    else ignored_.erase(name);
  }

  void set_started(bool started) noexcept {
    started_.store(started, std::memory_order_release);
    cv_.notify_one();
  }

  // Starts the supervisor thread and immediately brings up all eligible threads
  void start() {
    if (running_.exchange(true, std::memory_order_acq_rel)) return;
    ensure_running_once();
    supervisor_ = std::thread([this] {
#ifdef __ANDROID__
      pthread_setname_np(pthread_self(), "lp_managerd");
#endif
      supervisor_loop();
    });
  }

  // Exact port of stock manager_cleanup(): non-blocking stop all, then blocking join all!
  void stop_all() {
    running_.store(false, std::memory_order_release);
    cv_.notify_all();
    bus_.wake_all();
    if (supervisor_.joinable()) {
      supervisor_.join();
    }

    std::lock_guard lk(mtx_);
    for (auto& p : procs_) p->stop(false);
    bus_.wake_all();
    for (auto& p : procs_) p->stop(true);
    LP_MGR_LOGI("ProcessManager: all managed threads stopped cleanly");
  }

  // Exact port of stock process.py::ensure_running()
  void ensure_running_once() {
    DeviceStateMsg dev{};
    if (bus_.device_state.latest(dev)) {
      started_.store(dev.started, std::memory_order_release);
    }
    const bool started = started_.load(std::memory_order_acquire);

    std::vector<ManagedThread*> to_start;
    ManagerStateMsg state_msg{};
    bool all_ok = true;

    {
      std::lock_guard lk(mtx_);
      for (auto& p : procs_) {
        const bool is_ignored = ignored_.count(p->name()) > 0;
        const bool want = p->enabled() && !is_ignored && p->should_run(started);
        if (want) {
          to_start.push_back(p.get());
        } else {
          p->stop(false);
        }
        p->check_watchdog();
      }
      for (auto* p : to_start) {
        if (!p->is_alive()) {
          p->start();
        }
      }

      state_msg.processes.reserve(procs_.size());
      for (auto& p : procs_) {
        const auto ps = p->get_state();
        if (ps.should_be_running && (!ps.running || !ps.watchdog_ok)) {
          all_ok = false;
        }
        state_msg.processes.push_back(ps);
      }
    }

    state_msg.all_critical_running = all_ok;
    bus_.manager_state.publish(state_msg);
  }

  std::vector<ManagedProcessStatus> snapshot() const {
    std::lock_guard lk(mtx_);
    std::vector<ManagedProcessStatus> out;
    out.reserve(procs_.size());
    for (const auto& p : procs_) out.push_back(p->get_state());
    return out;
  }

 private:
  void supervisor_loop() {
    while (running_.load(std::memory_order_acquire)) {
      ensure_running_once();
      std::unique_lock lk(wait_mtx_);
      cv_.wait_for(lk, std::chrono::milliseconds(tick_ms_), [&] {
        return !running_.load(std::memory_order_acquire);
      });
    }
  }

  ServiceBus& bus_;
  int tick_ms_ = 500;
  mutable std::mutex mtx_;
  std::mutex wait_mtx_;
  std::condition_variable cv_;
  std::vector<std::unique_ptr<ManagedThread>> procs_;
  std::unordered_set<std::string> ignored_;
  std::atomic<bool> running_{false};
  std::atomic<bool> started_{true};
  std::thread supervisor_;
};

}  // namespace lp
