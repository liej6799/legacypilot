#include "logcat_service.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <system_error>

#include "process_manager.hpp"

extern char** environ;

namespace lp {
namespace {

class LogcatChild {
 public:
  explicit LogcatChild(pid_t app_pid) {
    int pipe_fds[2];
    if (pipe2(pipe_fds, O_CLOEXEC) != 0) {
      throw std::system_error(errno, std::generic_category(), "create logcat pipe");
    }

    posix_spawn_file_actions_t actions;
    int error = posix_spawn_file_actions_init(&actions);
    if (error == 0) {
      error = posix_spawn_file_actions_adddup2(&actions, pipe_fds[1], STDOUT_FILENO);
      if (error == 0) {
        std::string pid_arg = "--pid=" + std::to_string(app_pid);
        const char* args[] = {"/system/bin/logcat", "-B", "-b", "main,system,crash", "-T", "1",
                              pid_arg.c_str(), nullptr};
        error = posix_spawn(&child_pid_, args[0], &actions, nullptr, const_cast<char**>(args), environ);
      }
      posix_spawn_file_actions_destroy(&actions);
    }
    close(pipe_fds[1]);
    if (error != 0) {
      close(pipe_fds[0]);
      throw std::system_error(error, std::generic_category(), "start logcat");
    }
    fd_ = pipe_fds[0];
  }

  ~LogcatChild() {
    close(fd_);
    // Reap only our own child. A stopped reader must not survive the route.
    if (wait_no_intr(WNOHANG) == 0) {
      kill(child_pid_, SIGKILL);
      wait_no_intr(0);
    }
  }

  LogcatChild(const LogcatChild&) = delete;
  LogcatChild& operator=(const LogcatChild&) = delete;

  int fd() const { return fd_; }

 private:
  pid_t wait_no_intr(int options) const {
    pid_t result;
    do {
      result = waitpid(child_pid_, nullptr, options);
    } while (result < 0 && errno == EINTR);
    return result;
  }

  int fd_ = -1;
  pid_t child_pid_ = -1;
};

}  // namespace

void run_logcat(ServiceBus& bus, ThreadContext& ctx) {
  const pid_t app_pid = getpid();
  const LogcatChild logcat(app_pid);
  LogcatDecoder decoder;
  std::array<uint8_t, 8192> data{};
  while (ctx.running()) {
    pollfd source{logcat.fd(), POLLIN, 0};
    const int ready = poll(&source, 1, 200);
    if (ready < 0 && errno != EINTR) {
      throw std::system_error(errno, std::generic_category(), "poll logcat");
    }
    if (ready > 0 && ctx.running()) {
      const ssize_t length = read(source.fd, data.data(), data.size());
      if (length < 0 && errno == EINTR) continue;
      if (length < 0) throw std::system_error(errno, std::generic_category(), "read logcat");
      if (length == 0) throw std::runtime_error("logcat exited");
      for (const auto& record : decoder.feed(std::span(data).first(length))) {
        if (record.pid == app_pid) bus.android_log.publish(record);
      }
    }
    ctx.heartbeat();
  }
}

}  // namespace lp
