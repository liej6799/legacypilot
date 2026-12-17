#include "logger_service.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <system_error>

#include <capnp/message.h>
#include <capnp/serialize.h>
#pragma push_macro("ANDROID")
#undef ANDROID
#include "log.capnp.h"
#pragma pop_macro("ANDROID")
#include "process_manager.hpp"

namespace lp {
namespace {

namespace fs = std::filesystem;
using SentinelType = cereal::Sentinel::SentinelType;

class RouteRootLock {
 public:
  explicit RouteRootLock(const fs::path& root) {
    fs::create_directories(root);
    fd_ = ::open((root / ".loggerd.lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "open route lock");
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      const int error = errno;
      ::close(fd_);
      throw std::system_error(error, std::generic_category(), "lock route directory");
    }
  }

  ~RouteRootLock() { ::close(fd_); }
  RouteRootLock(const RouteRootLock&) = delete;
  RouteRootLock& operator=(const RouteRootLock&) = delete;

 private:
  int fd_;
};

class RouteLog {
 public:
  explicit RouteLog(const fs::path& root) : root_(root), lock_(root) {
    // Only one writer can hold the root lease. A leftover marker belongs to
    // an interrupted Android writer, so completed routes can be reclaimed.
    for (const auto& entry : fs::directory_iterator(root_)) {
      if (!fs::is_directory(entry.symlink_status())) continue;
      std::error_code error;
      fs::remove(entry.path() / kSegmentLock, error);
    }
  }

  ~RouteLog() {
    if (rlog_.is_open()) rlog_.close();
    if (qlog_.is_open()) qlog_.close();
    if (video_.is_open()) video_.close();
    remove_lock();
  }

  void rotate() {
    if (rlog_.is_open()) close(SentinelType::END_OF_SEGMENT);

    ++segment_;
    fs::path dir;
    if (segment_ == 0) {
      time_t wall_time = std::time(nullptr);
      do {
        std::tm utc{};
        gmtime_r(&wall_time, &utc);
        char timestamp[32]{};
        std::strftime(timestamp, sizeof(timestamp), "%Y-%m-%d--%H-%M-%S", &utc);
        route_name_ = timestamp;
        dir = segment_path();
        ++wall_time;
      } while (!fs::create_directory(dir));
    } else {
      dir = segment_path();
      if (!fs::create_directory(dir)) throw std::runtime_error("route segment already exists");
    }

    segment_lock_ = dir / kSegmentLock;
    if (!std::ofstream(segment_lock_)) throw std::runtime_error("could not create route segment lock");
    rlog_.open(dir / "rlog", std::ios::binary | std::ios::out);
    qlog_.open(dir / "qlog", std::ios::binary | std::ios::out);
    if (!rlog_ || !qlog_) throw std::runtime_error("could not open route segment logs");

    capnp::MallocMessageBuilder metadata;
    auto event = metadata.initRoot<cereal::Event>();
    event.setLogMonoTime(monotonic_time_ns());
    auto init = event.initInitData();
    init.setDeviceType(cereal::InitData::DeviceType::CHFFR_ANDROID);
    init.setWallTimeNanos(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
    write(capnp::messageToFlatArray(metadata), true);
    sentinel(segment_ == 0 ? SentinelType::START_OF_ROUTE : SentinelType::START_OF_SEGMENT);
    flush();
  }

  void write(const kj::Array<capnp::word>& words, bool in_qlog) {
    const auto bytes = words.asBytes();
    rlog_.write(reinterpret_cast<const char*>(bytes.begin()), bytes.size());
    if (in_qlog) qlog_.write(reinterpret_cast<const char*>(bytes.begin()), bytes.size());
    if (!rlog_ || !qlog_) throw std::runtime_error("could not write route logs");
  }

  void flush() {
    rlog_.flush();
    qlog_.flush();
    if (!rlog_ || !qlog_) throw std::runtime_error("could not flush route logs");
    if (video_.is_open()) {
      video_.flush();
      if (!video_) throw std::runtime_error("could not flush road video");
    }
  }

  void finish() { close(SentinelType::END_OF_ROUTE); }

  bool has_video() const { return video_.is_open(); }

  bool video_discontinuous(const RoadEncodeMsg& frame) const {
    return has_video() && (frame.stream_id != video_stream_id_ || frame.packet_index != next_packet_index_);
  }

  static bool video_boundary(const RoadEncodeMsg& frame) {
    return frame.keyframe && !frame.parameter_sets.empty() && !frame.data.empty();
  }

  void write_video(const RoadEncodeMsg& frame, int64_t time_ns) {
    if (frame.data.empty() || video_discontinuous(frame)) return;
    if (!has_video()) {
      if (!video_boundary(frame)) return;
      video_.open(segment_path() / "fcamera.hevc", std::ios::binary | std::ios::out);
      if (!video_) throw std::runtime_error("could not open road video");
      video_.write(reinterpret_cast<const char*>(frame.parameter_sets.data()), frame.parameter_sets.size());
      video_stream_id_ = frame.stream_id;
      segment_frame_ = 0;
    }
    video_.write(reinterpret_cast<const char*>(frame.data.data()), frame.data.size());
    if (!video_) throw std::runtime_error("could not write road video");
    next_packet_index_ = frame.packet_index + 1;

    capnp::MallocMessageBuilder message;
    auto event = message.initRoot<cereal::Event>();
    event.setLogMonoTime(time_ns);
    auto index = event.initRoadEncodeIdx();
    index.setType(cereal::EncodeIndex::Type::FULL_H_E_V_C);
    index.setFrameId(frame.frame_id);
    index.setTimestampEof(frame.timestamp_eof_ns);
    index.setSegmentNum(segment_);
    index.setSegmentId(segment_frame_);
    index.setSegmentIdEncode(segment_frame_++);
    index.setEncodeId(route_frame_++);
    index.setLen(frame.data.size());
    index.setFlags(frame.keyframe ? 1 : 0);
    write(capnp::messageToFlatArray(message), true);
  }

 private:
  static constexpr char kSegmentLock[] = "android-rlog.lock";

  fs::path segment_path() const { return root_ / (route_name_ + "--" + std::to_string(segment_)); }

  void sentinel(SentinelType type) {
    capnp::MallocMessageBuilder message;
    auto event = message.initRoot<cereal::Event>();
    event.setLogMonoTime(monotonic_time_ns());
    event.initSentinel().setType(type);
    write(capnp::messageToFlatArray(message), true);
  }

  void remove_lock() noexcept {
    if (segment_lock_.empty()) return;
    std::error_code error;
    fs::remove(segment_lock_, error);
    segment_lock_.clear();
  }

  void close(SentinelType type) {
    if (video_.is_open()) {
      video_.close();
      if (!video_) throw std::runtime_error("could not close road video");
    }
    sentinel(type);
    rlog_.close();
    qlog_.close();
    if (!rlog_ || !qlog_) throw std::runtime_error("could not close route logs");
    remove_lock();
  }

  fs::path root_;
  RouteRootLock lock_;
  fs::path segment_lock_;
  std::string route_name_;
  int segment_ = -1;
  std::ofstream rlog_;
  std::ofstream qlog_;
  std::ofstream video_;
  uint64_t video_stream_id_ = 0;
  uint32_t next_packet_index_ = 0;
  uint32_t segment_frame_ = 0;
  uint32_t route_frame_ = 0;
};

struct PendingEvent {
  int64_t time_ns;
  bool in_qlog;
  kj::Array<capnp::word> bytes;
};

using DrainTopic = std::function<size_t(std::vector<PendingEvent>&)>;

template <typename T, typename Encode>
DrainTopic record_topic(TopicChannel<T>& topic, size_t qlog_decimation, Encode encode) {
  return [reader = topic.record(128), qlog_decimation, encode, index = size_t{0}]
         (std::vector<PendingEvent>& pending) mutable {
    auto batch = reader->drain();
    index += batch.dropped;
    for (const auto& sample : batch.samples) {
      capnp::MallocMessageBuilder message;
      auto event = message.initRoot<cereal::Event>();
      event.setLogMonoTime(sample.mono_time_ns);
      if constexpr (requires { sample.message.valid; }) event.setValid(sample.message.valid);
      encode(event, sample.message);
      const bool in_qlog = qlog_decimation != 0 && index % qlog_decimation == 0;
      ++index;
      pending.push_back({sample.mono_time_ns, in_qlog, capnp::messageToFlatArray(message)});
    }
    return batch.dropped;
  };
}

template <typename List, typename Array>
void copy_floats(List list, const Array& values) {
  for (size_t i = 0; i < list.size(); ++i) list.set(i, static_cast<float>(values[i]));
}

void encode_trajectory(cereal::XYZTData::Builder out, const ParsedLine3D& data) {
  copy_floats(out.initX(data.x.size()), data.x);
  copy_floats(out.initY(data.y.size()), data.y);
  copy_floats(out.initZ(data.z.size()), data.z);
  copy_floats(out.initT(kTIdxsFloat.size()), kTIdxsFloat);
}

void encode_can(capnp::List<cereal::CanData>::Builder out, const CanBatchMsg& batch) {
  for (size_t i = 0; i < batch.frames.size(); ++i) {
    const auto& frame = batch.frames[i];
    auto dst = out[i];
    dst.setAddress(frame.address);
    dst.setBusTime(frame.bus_time);
    dst.setSrc(frame.src);
    dst.setDat(kj::arrayPtr(frame.dat.data(), std::min<size_t>(frame.len, frame.dat.size())));
  }
}

std::vector<DrainTopic> subscribe(ServiceBus& bus) {
  // Sample each channel at the stock qlog decimation in cereal/services.py.
  return {
    record_topic(bus.device_state, 1, [](auto event, const auto& msg) {
      auto out = event.initDeviceState();
      out.setStarted(msg.started);
      out.setFreeSpacePercent(msg.free_space_percent);
      if (std::isfinite(msg.memory_usage_percent)) {
        out.setMemoryUsagePercent(std::clamp(msg.memory_usage_percent, 0.0, 100.0));
      }
      out.setMaxTempC(msg.max_temp_c);
      out.initCpuTempC(1).set(0, msg.cpu_temp_c);
      out.initGpuTempC(1).set(0, msg.gpu_temp_c);
      out.setUsbOnline(msg.usb_online);
      out.setThermalStatus(static_cast<cereal::DeviceState::ThermalStatus>(msg.thermal_status));
    }),
    record_topic(bus.manager_state, 1, [](auto event, const auto& msg) {
      auto out = event.initManagerState().initProcesses(msg.processes.size());
      for (size_t i = 0; i < msg.processes.size(); ++i) {
        const auto& process = msg.processes[i];
        out[i].setName(process.name);
        out[i].setPid(process.running ? getpid() : 0);
        out[i].setRunning(process.running);
        out[i].setShouldBeRunning(process.should_be_running);
      }
    }),
    record_topic(bus.panda_state, 1, [](auto event, const auto& msg) {
      auto states = event.initPandaStates(msg.connected ? 1 : 0);
      if (!msg.connected) return;
      auto out = states[0];
      out.setPandaType(static_cast<cereal::PandaState::PandaType>(msg.panda_type));
      out.setVoltage(msg.voltage_mv);
      out.setCurrent(msg.current_ma);
      out.setIgnitionLine(msg.ignition_line);
      out.setIgnitionCan(msg.ignition_can);
      out.setControlsAllowed(msg.controls_allowed);
      out.setSafetyModel(static_cast<cereal::CarParams::SafetyModel>(msg.safety_model));
      out.setSafetyParam(msg.safety_param);
      out.setHeartbeatLost(msg.heartbeat_lost);
      out.setUptime(msg.uptime);
    }),
    record_topic(bus.can_rx, 1223, [](auto event, const auto& msg) {
      encode_can(event.initCan(msg.frames.size()), msg);
    }),
    record_topic(bus.sendcan, 139, [](auto event, const auto& msg) {
      encode_can(event.initSendcan(msg.frames.size()), msg);
    }),
    record_topic(bus.car_state, 10, [](auto event, const auto& msg) {
      event.setValid(msg.can_valid);
      auto out = event.initCarState();
      out.setVEgo(msg.v_ego);
      out.setAEgo(msg.a_ego);
      out.setSteeringAngleDeg(msg.steering_angle_deg);
      out.setSteeringTorque(msg.steering_torque);
      out.setSteeringPressed(msg.steering_pressed);
      out.setGasPressed(msg.gas_pressed);
      out.setBrakePressed(msg.brake_pressed);
      out.setStandstill(msg.standstill);
      out.setLeftBlinker(msg.left_blinker);
      out.setRightBlinker(msg.right_blinker);
      out.setCanValid(msg.can_valid);
      out.setCanTimeout(msg.can_timeout);
      auto cruise = out.initCruiseState();
      cruise.setAvailable(msg.cruise_available);
      cruise.setEnabled(msg.cruise_enabled);
      cruise.setSpeed(msg.cruise_speed_ms);
    }),
    record_topic(bus.controls_state, 10, [](auto event, const auto& msg) {
      auto out = event.initControlsState();
      out.setState(static_cast<cereal::ControlsState::OpenpilotState>(msg.state));
      out.setEnabled(msg.enabled);
      out.setActive(msg.active);
      out.setEngageable(msg.engageable);
      out.setExperimentalMode(msg.experimental_mode);
      out.setVCruise(msg.v_cruise_kph);
      out.setCurvature(msg.curvature);
      out.setForceDecel(msg.force_decel);
      out.setAlertStatus(static_cast<cereal::ControlsState::AlertStatus>(msg.alert_status));
      out.setAlertSize(static_cast<cereal::ControlsState::AlertSize>(msg.alert_size));
      out.setAlertText1(msg.alert_text1);
      out.setAlertText2(msg.alert_text2);
      out.setCanErrorCounter(static_cast<uint32_t>(std::min<uint64_t>(msg.can_error_counter, UINT32_MAX)));
    }),
    record_topic(bus.car_control, 10, [](auto event, const auto& msg) {
      auto out = event.initCarControl();
      out.setEnabled(msg.enabled);
      out.setLatActive(msg.lat_active);
      out.setLongActive(msg.long_active);
      auto actuators = out.initActuators();
      actuators.setSteer(msg.steer);
      actuators.setSteeringAngleDeg(msg.steering_angle_deg);
      actuators.setCurvature(msg.curvature);
      actuators.setAccel(msg.accel);
    }),
    record_topic(bus.live_calibration, 4, [](auto event, const auto& msg) {
      auto out = event.initLiveCalibration();
      out.setCalStatus(static_cast<cereal::LiveCalibrationData::Status>(msg.snap.status));
      out.setCalPerc(msg.snap.cal_perc);
      out.setValidBlocks(msg.snap.valid_blocks);
      copy_floats(out.initRpyCalib(3), msg.snap.smooth_rpy);
      copy_floats(out.initRpyCalibSpread(3), msg.snap.rpy_spread);
      out.initHeight(1).set(0, msg.snap.height);
    }),
    record_topic(bus.road_camera_state, 20, [](auto event, const auto& msg) {
      auto out = event.initRoadCameraState();
      out.setFrameId(msg.frame_id);
      out.setTimestampEof(msg.timestamp_eof_ns);
    }),
    record_topic(bus.camera_odometry, 5, [](auto event, const auto& msg) {
      auto out = event.initCameraOdometry();
      out.setFrameId(msg.frame_id);
      copy_floats(out.initTrans(3), msg.trans);
      copy_floats(out.initRot(3), msg.rot);
      copy_floats(out.initTransStd(3), msg.trans_std);
      copy_floats(out.initRotStd(3), msg.rot_std);
    }),
    record_topic(bus.model_v2, 40, [](auto event, const auto& msg) {
      auto out = event.initModelV2();
      out.setFrameId(msg.frame_id);
      out.setTimestampEof(msg.timestamp_eof_ns);
      out.setModelExecutionTime(msg.inference_ms / 1000.0);
      encode_trajectory(out.initPosition(), msg.out.path);
      encode_trajectory(out.initVelocity(), msg.out.velocity);
      encode_trajectory(out.initAcceleration(), msg.out.acceleration);
      encode_trajectory(out.initOrientation(), msg.out.orientation);
      encode_trajectory(out.initOrientationRate(), msg.out.orientation_rate);
    }),
    record_topic(bus.lateral_plan, 5, [](auto event, const auto& msg) {
      auto out = event.initLateralPlan();
      out.setModelMonoTime(msg.model_mono_time_ns);
      out.setMpcSolutionValid(msg.mpc_solution_valid);
      copy_floats(out.initDPathPoints(msg.d_path_points.size()), msg.d_path_points);
      copy_floats(out.initPsis(msg.psis.size()), msg.psis);
      copy_floats(out.initCurvatures(msg.curvatures.size()), msg.curvatures);
      copy_floats(out.initCurvatureRates(msg.curvature_rates.size()), msg.curvature_rates);
    }),
    record_topic(bus.longitudinal_plan, 5, [](auto event, const auto& msg) {
      auto out = event.initLongitudinalPlan();
      out.setModelMonoTime(msg.model_mono_time_ns);
      out.setHasLead(msg.has_lead);
      out.setFcw(msg.fcw);
      out.setSolverExecutionTime(msg.solver_exec_time_s);
      copy_floats(out.initSpeeds(msg.speeds.size()), msg.speeds);
      copy_floats(out.initAccels(msg.accels.size()), msg.accels);
      copy_floats(out.initJerks(msg.jerks.size()), msg.jerks);
    }),
    record_topic(bus.clocks, 1, [](auto event, const auto& msg) {
      auto out = event.initClocks();
      out.setBootTimeNanos(msg.boot_time_nanos);
      out.setMonotonicNanos(msg.monotonic_nanos);
      out.setMonotonicRawNanos(msg.monotonic_raw_nanos);
      out.setWallTimeNanos(msg.wall_time_nanos);
      out.setModemUptimeMillis(msg.modem_uptime_millis);
    }),
    record_topic(bus.android_log, 0, [](auto event, const auto& msg) {
      auto out = event.initAndroidLog();
      out.setId(msg.id);
      out.setTs(msg.wall_time_ns);
      out.setPid(msg.pid);
      out.setTid(msg.tid);
      out.setPriority(msg.priority);
      out.setTag(msg.tag);
      out.setMessage(msg.message);
    }),
    record_topic(bus.log_message, 0, [](auto event, const auto& msg) {
      event.setLogMessage(msg);
    }),
    record_topic(bus.error_log_message, 1, [](auto event, const auto& msg) {
      event.setErrorLogMessage(msg);
    }),
  };
}

void drain_log(RouteLog& route, std::vector<DrainTopic>& topics,
               TopicChannel<RoadEncodeMsg>::Recording& video, int64_t period_ns,
               int64_t& segment_start_ns, int64_t& last_video_ns, bool rotating = true) {
  std::vector<PendingEvent> pending;
  size_t dropped = 0;
  for (auto& drain : topics) dropped += drain(pending);
  std::stable_sort(pending.begin(), pending.end(), [](const PendingEvent& a, const PendingEvent& b) {
    return a.time_ns < b.time_ns;
  });
  auto video_batch = video.drain();
  dropped += video_batch.dropped;
  auto event = pending.begin();
  for (const auto& sample : video_batch.samples) {
    const auto time = sample.mono_time_ns;
    while (event != pending.end() && event->time_ns <= time) {
      route.write(event->bytes, event->in_qlog);
      ++event;
    }
    if (rotating && RouteLog::video_boundary(sample.message) &&
        (time - segment_start_ns >= period_ns || route.video_discontinuous(sample.message))) {
      route.rotate();
      segment_start_ns = time;
    }
    route.write_video(sample.message, time);
    last_video_ns = time;
  }
  for (; event != pending.end(); ++event) route.write(event->bytes, event->in_qlog);
  if (dropped != 0) LP_MGR_LOGW("loggerd dropped %zu queued events", dropped);
}

}  // namespace

void run_route_logger(ServiceBus& bus, const fs::path& root, ThreadContext& ctx,
                      std::chrono::milliseconds segment_duration) {
  RouteLog route(root);
  auto topics = subscribe(bus);
  auto video = bus.road_encode.record(128);
  route.rotate();

  const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(segment_duration).count();
  constexpr int64_t kKeyframeWaitNs = 2'000'000'000;
  int64_t segment_start_ns = monotonic_time_ns();
  int64_t last_video_ns = 0;
  int64_t last_flush_ns = segment_start_ns;
  while (ctx.running()) {
    drain_log(route, topics, *video, period_ns, segment_start_ns, last_video_ns);
    const auto now = monotonic_time_ns();
    const int64_t elapsed = now - segment_start_ns;
    if (elapsed >= period_ns &&
        (!route.has_video() || now - last_video_ns >= kKeyframeWaitNs || elapsed >= period_ns + kKeyframeWaitNs)) {
      route.rotate();
      segment_start_ns = now;
      last_flush_ns = now;
    } else if (now - last_flush_ns >= 1'000'000'000) {
      route.flush();
      last_flush_ns = now;
    }
    ctx.heartbeat();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  // A stopped encoder can still have packets in MediaCodec. Keep the route
  // open while the worker drains, with a deadline for a stalled codec.
  const auto deadline = monotonic_time_ns() + 500'000'000;
  while (bus.road_encoder_active.load(std::memory_order_acquire) && monotonic_time_ns() < deadline) {
    drain_log(route, topics, *video, period_ns, segment_start_ns, last_video_ns, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  drain_log(route, topics, *video, period_ns, segment_start_ns, last_video_ns, false);
  route.finish();
}

}  // namespace lp
