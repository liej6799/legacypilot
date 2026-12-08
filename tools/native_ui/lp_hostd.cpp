/*
 * Ultra-lightweight root localhost control daemon (127.0.0.1:8766) for
 * LegacyPilot Android Spinner / Native UI Launcher.
 *
 * Sleeps in accept() at 0.0% CPU when idle; allows NativeUiLauncherActivity
 * (non-root Android app) to:
 *   - Check LXC container / bridge / native UI state (GET /status)
 *   - Start infinix-lxc-legacypilot container if stopped (POST /start_container)
 *   - Start or resume sf_presenter + real Qt5 _ui (POST /start_ui)
 *   - Show/hide SurfaceFlinger overlay on focus/notification shade (POST /show, /hide)
 *   - Cleanly stop legacypilot + LXC container on Exit UI (POST /stop_container)
 */

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <string>

static volatile sig_atomic_t g_running = 1;
static void on_sig(int) { g_running = 0; }

static const char* kDroidspacesBin = "/data/local/Droidspaces/bin/droidspaces";
static const char* kContainerName = "infinix-lxc-legacypilot";
static const char* kContainerConfig = "/data/local/Droidspaces/Containers/infinix-lxc-legacypilot/container.config";
static const char* kMonitorScript = "/data/adb/service.d/infinix-lxc-legacypilot-sshd.sh";
static const char* kStateFile = "/data/local/tmp/sf_presenter.state";
static const char* kExitReqFile = "/data/local/tmp/lp_ui_exit_req";
static const char* kBridgeIp = "172.28.230.205";
static constexpr int kBridgePort = 8765;
static constexpr int kListenPort = 8766;

static int get_container_pid() {
  int pfd[2];
  if (pipe(pfd) != 0) return 0;
  pid_t pid = fork();
  if (pid == 0) {
    close(pfd[0]);
    dup2(pfd[1], STDOUT_FILENO);
    int dn = open("/dev/null", O_WRONLY);
    if (dn >= 0) {
      dup2(dn, STDERR_FILENO);
      close(dn);
    }
    close(pfd[1]);
    execl(kDroidspacesBin, "droidspaces", "-n", kContainerName, "pid", nullptr);
    _exit(127);
  }
  close(pfd[1]);
  char buf[64] = {};
  ssize_t n = read(pfd[0], buf, sizeof(buf) - 1);
  close(pfd[0]);
  int status = 0;
  if (pid > 0) waitpid(pid, &status, 0);
  if (n <= 0) return 0;
  int cpid = atoi(buf);
  if (cpid <= 1) return 0;
  char ns_path[64];
  snprintf(ns_path, sizeof(ns_path), "/proc/%d/ns", cpid);
  struct stat st = {};
  return (stat(ns_path, &st) == 0) ? cpid : 0;
}

static bool check_tcp_open(const char* ip, int port, int timeout_ms) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) return false;
  struct sockaddr_in sa = {};
  sa.sin_family = AF_INET;
  sa.sin_port = htons((uint16_t)port);
  inet_pton(AF_INET, ip, &sa.sin_addr);
  int rc = connect(fd, (struct sockaddr*)&sa, sizeof(sa));
  bool ok = false;
  if (rc == 0) {
    ok = true;
  } else if (errno == EINPROGRESS) {
    struct pollfd p = {fd, POLLOUT, 0};
    if (poll(&p, 1, timeout_ms) > 0 && (p.revents & POLLOUT)) {
      int err = 0;
      socklen_t len = sizeof(err);
      if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0) {
        ok = true;
      }
    }
  }
  close(fd);
  return ok;
}

struct SfState {
  bool running = false;
  bool visible = false;
  bool ready = false;
  int pid = 0;
};

static SfState read_sf_state() {
  SfState st;
  FILE* f = fopen(kStateFile, "r");
  if (!f) return st;
  char line[128];
  int vis = 0, rdy = 0, pid = 0;
  while (fgets(line, sizeof(line), f)) {
    if (sscanf(line, "visible=%d", &vis) == 1) continue;
    if (sscanf(line, "ready=%d", &rdy) == 1) continue;
    if (sscanf(line, "pid=%d", &pid) == 1) continue;
  }
  fclose(f);
  if (pid > 1 && kill(pid, 0) == 0) {
    // Verify it is actually sf_presenter
    char cmd_path[64];
    snprintf(cmd_path, sizeof(cmd_path), "/proc/%d/cmdline", pid);
    FILE* cf = fopen(cmd_path, "r");
    if (cf) {
      char cmd[128] = {};
      size_t r = fread(cmd, 1, sizeof(cmd) - 1, cf);
      fclose(cf);
      if (r > 0 && strstr(cmd, "sf_presenter") != nullptr) {
        st.running = true;
        st.visible = (vis != 0);
        st.ready = (rdy != 0);
        st.pid = pid;
      }
    }
  }
  return st;
}

static bool file_exists(const char* path) {
  struct stat st = {};
  return stat(path, &st) == 0;
}

static void spawn_detached(const char* const argv[]) {
  pid_t pid = fork();
  if (pid == 0) {
    setsid();
    pid_t pid2 = fork();
    if (pid2 == 0) {
      int dn = open("/dev/null", O_RDWR);
      if (dn >= 0) {
        dup2(dn, STDIN_FILENO);
        dup2(dn, STDOUT_FILENO);
        dup2(dn, STDERR_FILENO);
        close(dn);
      }
      execv(argv[0], const_cast<char* const*>(argv));
      _exit(127);
    }
    _exit(0);
  }
  if (pid > 0) {
    int status = 0;
    waitpid(pid, &status, 0);
  }
}

static void send_json(int cfd, int code, const std::string& body) {
  char hdr[256];
  int n = snprintf(
      hdr, sizeof(hdr),
      "HTTP/1.1 %d %s\r\n"
      "Content-Type: application/json\r\n"
      "Content-Length: %zu\r\n"
      "Connection: close\r\n\r\n",
      code, (code == 200) ? "OK" : "ERR", body.size());
  (void)send(cfd, hdr, (size_t)n, MSG_NOSIGNAL);
  (void)send(cfd, body.data(), body.size(), MSG_NOSIGNAL);
}

int main() {
  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);
  signal(SIGPIPE, SIG_IGN);

  int sfd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (sfd < 0) {
    perror("socket");
    return 1;
  }
  int one = 1;
  setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  struct sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(kListenPort);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
    perror("bind");
    close(sfd);
    return 1;
  }
  if (listen(sfd, 16) != 0) {
    perror("listen");
    close(sfd);
    return 1;
  }

  printf("lp_hostd listening on 127.0.0.1:%d\n", kListenPort);
  fflush(stdout);

  time_t last_start_container_t = 0;
  time_t last_start_ui_t = 0;

  while (g_running) {
    int cfd = accept4(sfd, nullptr, nullptr, SOCK_CLOEXEC);
    if (cfd < 0) {
      if (errno == EINTR) continue;
      break;
    }

    struct timeval tv = {1, 0};
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    char req[1024] = {};
    ssize_t rn = recv(cfd, req, sizeof(req) - 1, 0);
    if (rn <= 0) {
      close(cfd);
      continue;
    }

    char method[16] = {};
    char path[128] = {};
    sscanf(req, "%15s %127s", method, path);

    if (strcmp(path, "/status") == 0) {
      int cpid = get_container_pid();
      bool bridge_ready = (cpid > 0) && check_tcp_open(kBridgeIp, kBridgePort, 150);
      SfState sf = read_sf_state();
      bool exiting = file_exists(kExitReqFile);
      char body[512];
      snprintf(
          body, sizeof(body),
          "{\"ok\":true,\"containerRunning\":%s,\"containerPid\":%d,"
          "\"bridgeReady\":%s,\"uiRunning\":%s,\"uiVisible\":%s,"
          "\"uiReady\":%s,\"exiting\":%s}",
          cpid > 0 ? "true" : "false", cpid,
          bridge_ready ? "true" : "false",
          sf.running ? "true" : "false",
          sf.visible ? "true" : "false",
          sf.ready ? "true" : "false",
          exiting ? "true" : "false");
      send_json(cfd, 200, body);
    } else if (strcmp(path, "/start_container") == 0) {
      unlink(kExitReqFile);
      int cpid = get_container_pid();
      time_t now = time(nullptr);
      if (cpid <= 0 && (now - last_start_container_t) >= 3) {
        last_start_container_t = now;
        const char* const argv[] = {kDroidspacesBin, "-C", kContainerConfig, "start", nullptr};
        spawn_detached(argv);
      }
      send_json(cfd, 200, cpid > 0 ? "{\"ok\":true,\"alreadyRunning\":true}" : "{\"ok\":true,\"starting\":true}");
    } else if (strcmp(path, "/start_ui") == 0) {
      unlink(kExitReqFile);
      SfState sf = read_sf_state();
      if (sf.running && sf.pid > 1) {
        kill(sf.pid, SIGUSR1);
        send_json(cfd, 200, "{\"ok\":true,\"resumed\":true}");
      } else {
        int cpid = get_container_pid();
        time_t now = time(nullptr);
        if (cpid > 0 && (now - last_start_ui_t) >= 2) {
          last_start_ui_t = now;
          const char* const argv[] = {"/system/bin/sh", kMonitorScript, "--start-ui", nullptr};
          spawn_detached(argv);
          send_json(cfd, 200, "{\"ok\":true,\"starting\":true}");
        } else if (cpid <= 0) {
          send_json(cfd, 503, "{\"ok\":false,\"error\":\"container not running\"}");
        } else {
          send_json(cfd, 200, "{\"ok\":true,\"starting\":true}");
        }
      }
    } else if (strcmp(path, "/show") == 0) {
      SfState sf = read_sf_state();
      if (sf.running && sf.pid > 1) {
        kill(sf.pid, SIGUSR1);
        send_json(cfd, 200, "{\"ok\":true,\"visible\":true}");
      } else {
        send_json(cfd, 200, "{\"ok\":false,\"uiRunning\":false}");
      }
    } else if (strcmp(path, "/hide") == 0) {
      SfState sf = read_sf_state();
      if (sf.running && sf.pid > 1) {
        kill(sf.pid, SIGUSR2);
        send_json(cfd, 200, "{\"ok\":true,\"visible\":false}");
      } else {
        send_json(cfd, 200, "{\"ok\":true,\"uiRunning\":false}");
      }
    } else if (strcmp(path, "/stop_container") == 0) {
      int ef = open(kExitReqFile, O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0666);
      if (ef >= 0) {
        (void)write(ef, "stop\n", 5);
        close(ef);
      }
      const char* const argv[] = {"/system/bin/sh", kMonitorScript, "--stop-all", nullptr};
      spawn_detached(argv);
      send_json(cfd, 200, "{\"ok\":true,\"stopping\":true}");
    } else {
      send_json(cfd, 404, "{\"ok\":false,\"error\":\"not found\"}");
    }

    close(cfd);
  }

  close(sfd);
  return 0;
}
