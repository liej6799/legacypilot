/*
 * Native Container UI Client for LegacyPilot (runs inside infinix-lxc-legacypilot).
 *
 * Subscribes directly to VisionIPC (VISION_STREAM_ROAD DMA-BUFs) and cereal
 * (modelV2, roadCameraState, managerState, pandaStates) in C++ and drives the
 * zero-APK native Android SurfaceFlinger + Mali-G610 presenter (sf_presenter)
 * over /run/legacypilot-ui/display.sock with zero CPU pixel copy.
 */

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <string>
#include <thread>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "cereal/visionipc/visionipc_client.h"
#include "sf_protocol.h"

static volatile sig_atomic_t g_running = 1;
static void on_sig(int) { g_running = 0; }

static double now_sec() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static inline uint32_t rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
  return (uint32_t)r | ((uint32_t)g << 8) | ((uint32_t)b << 16) | ((uint32_t)a << 24);
}

static bool send_msg(int fd, uint32_t type, const void* payload, uint32_t payload_bytes, int pass_fd = -1) {
  SfMsgHeader hdr = {SF_PROTO_MAGIC, type, payload_bytes, 0};
  struct iovec iov[2];
  iov[0] = {&hdr, sizeof(hdr)};
  iov[1] = {const_cast<void*>(payload), payload_bytes};

  uint8_t cbuf[CMSG_SPACE(sizeof(int))];
  struct msghdr msg = {};
  msg.msg_iov = iov;
  msg.msg_iovlen = (payload_bytes > 0) ? 2 : 1;
  if (pass_fd >= 0) {
    memset(cbuf, 0, sizeof(cbuf));
    msg.msg_control = cbuf;
    msg.msg_controllen = sizeof(cbuf);
    struct cmsghdr* c = CMSG_FIRSTHDR(&msg);
    c->cmsg_level = SOL_SOCKET;
    c->cmsg_type = SCM_RIGHTS;
    c->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(c), &pass_fd, sizeof(int));
  }

  // Send header + control FD first if carrying FD, then rest reliably
  if (pass_fd >= 0) {
    msg.msg_iovlen = 1;
    ssize_t n = sendmsg(fd, &msg, MSG_NOSIGNAL);
    if (n != (ssize_t)sizeof(hdr)) return false;
  } else {
    size_t sent_h = 0;
    const uint8_t* hp = (const uint8_t*)&hdr;
    while (sent_h < sizeof(hdr)) {
      ssize_t n = send(fd, hp + sent_h, sizeof(hdr) - sent_h, MSG_NOSIGNAL);
      if (n <= 0) {
        if (n < 0 && errno == EINTR) continue;
        return false;
      }
      sent_h += (size_t)n;
    }
  }

  size_t sent = 0;
  const uint8_t* pp = (const uint8_t*)payload;
  while (sent < payload_bytes) {
    ssize_t n = send(fd, pp + sent, payload_bytes - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      return false;
    }
    sent += (size_t)n;
  }
  return true;
}

static bool recv_evt(int fd, SfMsgHeader* hdr, std::vector<uint8_t>& buf) {
  ssize_t n = recv(fd, hdr, sizeof(*hdr), MSG_WAITALL);
  if (n != (ssize_t)sizeof(*hdr) || hdr->magic != SF_PROTO_MAGIC) return false;
  if (hdr->payload_bytes > 65536) return false;
  buf.resize(hdr->payload_bytes);
  size_t got = 0;
  while (got < hdr->payload_bytes) {
    ssize_t r = recv(fd, buf.data() + got, hdr->payload_bytes - got, 0);
    if (r <= 0) return false;
    got += (size_t)r;
  }
  return true;
}

struct HudBuilder {
  std::vector<SfVertex> verts;
  std::vector<SfPrim> prims;
  std::vector<SfTextCmd> texts;

  void clear() {
    verts.clear();
    prims.clear();
    texts.clear();
  }

  void add_rect(float x, float y, float w, float h, uint32_t col) {
    if (verts.size() + 6 > SF_MAX_VERTS || prims.size() + 1 > SF_MAX_PRIMS) return;
    uint32_t first = (uint32_t)verts.size();
    verts.push_back({x, y, col});
    verts.push_back({x + w, y, col});
    verts.push_back({x + w, y + h, col});
    verts.push_back({x, y, col});
    verts.push_back({x + w, y + h, col});
    verts.push_back({x, y + h, col});
    prims.push_back({SF_PRIM_TRIANGLES, first, 6, 1.0f});
  }

  void add_ribbon(const std::vector<std::pair<float, float>>& left,
                  const std::vector<std::pair<float, float>>& right,
                  uint32_t col_near, uint32_t col_far) {
    size_t n = std::min(left.size(), right.size());
    if (n < 2) return;
    if (verts.size() + (n - 1) * 6 > SF_MAX_VERTS || prims.size() + 1 > SF_MAX_PRIMS) return;
    uint32_t first = (uint32_t)verts.size();
    for (size_t i = 0; i + 1 < n; i++) {
      float t0 = (float)i / (float)(n - 1);
      float t1 = (float)(i + 1) / (float)(n - 1);
      auto lerp_col = [&](float t) -> uint32_t {
        uint8_t r0 = col_near & 0xFF, g0 = (col_near >> 8) & 0xFF, b0 = (col_near >> 16) & 0xFF, a0 = (col_near >> 24) & 0xFF;
        uint8_t r1 = col_far & 0xFF, g1 = (col_far >> 8) & 0xFF, b1 = (col_far >> 16) & 0xFF, a1 = (col_far >> 24) & 0xFF;
        return rgba((uint8_t)(r0 + (r1 - r0) * t), (uint8_t)(g0 + (g1 - g0) * t),
                    (uint8_t)(b0 + (b1 - b0) * t), (uint8_t)(a0 + (a1 - a0) * t));
      };
      uint32_t c0 = lerp_col(t0);
      uint32_t c1 = lerp_col(t1);
      verts.push_back({left[i].first, left[i].second, c0});
      verts.push_back({right[i].first, right[i].second, c0});
      verts.push_back({right[i + 1].first, right[i + 1].second, c1});
      verts.push_back({left[i].first, left[i].second, c0});
      verts.push_back({right[i + 1].first, right[i + 1].second, c1});
      verts.push_back({left[i + 1].first, left[i + 1].second, c1});
    }
    prims.push_back({SF_PRIM_TRIANGLES, first, (uint32_t)(verts.size() - first), 1.0f});
  }

  void add_text(float x, float y, float scale, uint32_t col, const char* s) {
    if (texts.size() >= SF_MAX_TEXTS) return;
    SfTextCmd tc = {};
    tc.x = x;
    tc.y = y;
    tc.scale = scale;
    tc.rgba = col;
    strncpy(tc.text, s, sizeof(tc.text) - 1);
    texts.push_back(tc);
  }
};

// Project openpilot 3D road coords (x=forward, y=right, z=down, camera height ~1.22m) to landscape screen
static bool project_3d(float x, float y, float z, float scr_w, float scr_h, float& out_x, float& out_y) {
  if (x < 1.5f) return false;
  // Standard wide-road focal length scaled to 2436x1080 landscape
  const float fx = 1480.0f;
  const float fy = 1480.0f;
  const float cx = scr_w * 0.54f;  // slightly right of center because of left sidebar
  const float cy = scr_h * 0.48f;
  out_x = cx + (y / x) * fx;
  out_y = cy + ((z + 1.22f) / x) * fy;
  return (out_x >= -400.0f && out_x <= scr_w + 400.0f && out_y >= -200.0f && out_y <= scr_h + 200.0f);
}

template <typename ListReader>
static void copy_floats(std::vector<float>& dst, const ListReader& src) {
  dst.clear();
  dst.reserve(src.size());
  for (auto v : src) dst.push_back((float)v);
}

static void fire_bridge_post(const std::string& path, const std::string& body) {
  std::thread([path, body]() {
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return;
    struct timeval tv = {5, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in sa = {};
    sa.sin_family = AF_INET;
    sa.sin_port = htons(8765);
    inet_pton(AF_INET, "127.0.0.1", &sa.sin_addr);
    if (connect(fd, (struct sockaddr*)&sa, sizeof(sa)) == 0) {
      char req[512];
      int n = snprintf(req, sizeof(req),
                       "POST %s HTTP/1.0\r\nHost: 127.0.0.1\r\n"
                       "Content-Type: application/json\r\nContent-Length: %zu\r\n\r\n%s",
                       path.c_str(), body.size(), body.c_str());
      if (n > 0) (void)send(fd, req, (size_t)n, MSG_NOSIGNAL);
      char drain[256];
      while (recv(fd, drain, sizeof(drain), 0) > 0) {}
    }
    close(fd);
  }).detach();
}

struct CachedModel {
  bool valid = false;
  float exec_ms = 0.0f;
  float drop_perc = 0.0f;
  uint32_t frame_id = 0;
  std::vector<float> px, py, pz;
  std::vector<float> lx[4], ly[4], lz[4];
  float lprob[4] = {0, 0, 0, 0};
  std::vector<float> ex[2], ey[2], ez[2];
  bool has_lead = false;
  float lead_x = 0.0f, lead_y = 0.0f, lead_prob = 0.0f;
};

int main(int argc, char** argv) {
  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);
  signal(SIGPIPE, SIG_IGN);

  const char* sock_path = (argc > 1) ? argv[1] : "/run/legacypilot-ui/display.sock";
  bool start_visible = true;
  if (argc > 2 && strcmp(argv[2], "--hidden") == 0) start_visible = false;

  int sfd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  struct sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, sock_path, sizeof(addr.sun_path) - 1);

  printf("container_ui: connecting to %s...\n", sock_path);
  fflush(stdout);
  while (g_running && connect(sfd, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
    usleep(300000);
  }
  if (!g_running) return 0;
  printf("container_ui: connected to sf_presenter!\n");
  fflush(stdout);

  float scr_w = 2436.0f, scr_h = 1080.0f;
  bool visible = start_visible;
  uint32_t vis_u32 = visible ? 1U : 0U;
  send_msg(sfd, SF_CMD_SET_VISIBLE, &vis_u32, sizeof(vis_u32));

  VisionIpcClient vipc("camerad", VISION_STREAM_ROAD, true);
  bool vipc_registered = false;

  SubMaster sm({"modelV2", "roadCameraState", "managerState", "pandaStates"});
  CachedModel model;

  double cam_fps = 0.0, mod_fps = 0.0;
  uint32_t last_cam_fid = 0, last_mod_fid = 0;
  double last_cam_t = 0.0, last_mod_t = 0.0;
  int active_svcs = 0, total_svcs = 0;
  std::vector<std::string> running_names;
  bool panda_online = false;
  float panda_volts = 0.0f;
  int last_cam_slot = -1;

  // Touch button bounds (landscape left sidebar)
  const float sb_w = 360.0f;
  const float op_btn_x = 24.0f, op_btn_y = scr_h - 216.0f, op_btn_w = sb_w - 48.0f, op_btn_h = 80.0f;
  const float exit_btn_x = 24.0f, exit_btn_y = scr_h - 116.0f, exit_btn_w = sb_w - 48.0f, exit_btn_h = 84.0f;
  double last_op_click_t = 0.0;
  double last_mgr_t = 0.0;
  double last_cam_recv_t = 0.0;
  double last_mod_recv_t = 0.0;

  HudBuilder hud;
  std::vector<uint8_t> evt_buf;
  std::vector<uint8_t> present_buf;

  while (g_running) {
    // Poll presenter socket for touch / visibility events
    struct pollfd pfd = {sfd, POLLIN, 0};
    int pr = poll(&pfd, 1, visible ? 10 : 250);
    if (pr > 0) {
      if (pfd.revents & (POLLHUP | POLLERR)) break;
      if (pfd.revents & POLLIN) {
        SfMsgHeader eh = {};
        if (!recv_evt(sfd, &eh, evt_buf)) break;
        if (eh.type == SF_EVT_SCREEN_INFO && evt_buf.size() >= sizeof(SfScreenInfo)) {
          SfScreenInfo info = {};
          memcpy(&info, evt_buf.data(), sizeof(info));
          scr_w = (float)info.width;
          scr_h = (float)info.height;
        } else if (eh.type == SF_EVT_VISIBILITY && evt_buf.size() >= sizeof(uint32_t)) {
          uint32_t v = 0;
          memcpy(&v, evt_buf.data(), sizeof(v));
          visible = (v != 0);
        } else if (eh.type == SF_EVT_TOUCH && evt_buf.size() >= sizeof(SfTouchEvent)) {
          SfTouchEvent te = {};
          memcpy(&te, evt_buf.data(), sizeof(te));
          if (te.action == SF_TOUCH_UP) {
            // 1) EXIT button -> completely close UI & sf_presenter
            if (te.x >= exit_btn_x && te.x <= exit_btn_x + exit_btn_w &&
                te.y >= exit_btn_y && te.y <= exit_btn_y + exit_btn_h) {
              printf("container_ui: EXIT button tapped -> shutting down native UI\n");
              fflush(stdout);
              send_msg(sfd, SF_CMD_EXIT, nullptr, 0);
              g_running = 0;
              break;
            }
            // 2) START / STOP openpilot button
            if (te.x >= op_btn_x && te.x <= op_btn_x + op_btn_w &&
                te.y >= op_btn_y && te.y <= op_btn_y + op_btn_h) {
              double now = now_sec();
              if (now - last_op_click_t > 2.0) {
                last_op_click_t = now;
                bool op_running = (now - last_mgr_t) < 4.0 && active_svcs > 0;
                if (op_running) {
                  printf("container_ui: STOP openpilot tapped\n");
                  fire_bridge_post("/api/stop", "{\"restoreCameraHal\":true}");
                } else {
                  printf("container_ui: START openpilot tapped\n");
                  fire_bridge_post("/api/start", "{\"benchMode\":true,\"gpuOpp\":15}");
                }
                fflush(stdout);
              }
            }
          }
        }
      }
    }

    if (!visible) continue;  // ~0% CPU while hidden!

    // Connect VisionIPC lazily if not yet connected
    if (!vipc.is_connected()) {
      if (vipc.connect(false)) {
        vipc_registered = false;
      }
    }
    if (vipc.is_connected() && !vipc_registered) {
      int nbuf = std::min(vipc.num_buffers, SF_MAX_SLOTS);
      for (int i = 0; i < nbuf; i++) {
        const VisionBuf& vb = vipc.buffers[i];
        SfRegisterDmaBuf reg = {};
        reg.slot = (uint32_t)i;
        reg.width = (uint32_t)vb.width;
        reg.height = (uint32_t)vb.height;
        reg.stride = (uint32_t)vb.stride;
        reg.y_offset = 0;
        reg.u_offset = (uint32_t)(vb.width * vb.height);
        reg.v_offset = (uint32_t)(vb.width * vb.height + (vb.width / 2) * (vb.height / 2));
        reg.total_len = (uint32_t)vb.mmap_len;
        send_msg(sfd, SF_CMD_REGISTER_DMABUF, &reg, sizeof(reg), vb.fd);
      }
      vipc_registered = true;
      printf("container_ui: registered %d VisionIPC DMA-BUF slots (%zux%zu)\n",
             nbuf, vipc.buffers[0].width, vipc.buffers[0].height);
      fflush(stdout);
    }

    // Receive latest camera frame (blocks up to 40ms -> naturally paces to 20 Hz!)
    if (vipc.is_connected()) {
      VisionIpcBufExtra extra = {};
      VisionBuf* buf = vipc.recv(&extra, 40);
      if (buf != nullptr) {
        last_cam_slot = (int)buf->idx;
        double t = now_sec();
        last_cam_recv_t = t;
        if (last_cam_t > 0.0 && extra.frame_id > last_cam_fid && (t - last_cam_t) >= 0.5) {
          cam_fps = (extra.frame_id - last_cam_fid) / (t - last_cam_t);
          last_cam_fid = extra.frame_id;
          last_cam_t = t;
        } else if (last_cam_t == 0.0 || extra.frame_id < last_cam_fid) {
          last_cam_fid = extra.frame_id;
          last_cam_t = t;
        }
      }
    } else {
      usleep(50000);
    }

    // Non-blocking drain of cereal telemetry
    sm.update(0);
    double tnow = now_sec();

    if (sm.updated("modelV2")) {
      last_mod_recv_t = tnow;
      auto m = sm["modelV2"].getModelV2();
      model.valid = true;
      model.exec_ms = m.getModelExecutionTime() * 1000.0f;
      model.drop_perc = m.getFrameDropPerc();
      uint32_t fid = m.getFrameId();
      if (last_mod_t > 0.0 && fid > last_mod_fid && (tnow - last_mod_t) >= 0.5) {
        mod_fps = (fid - last_mod_fid) / (tnow - last_mod_t);
        last_mod_fid = fid;
        last_mod_t = tnow;
      } else if (last_mod_t == 0.0 || fid < last_mod_fid) {
        last_mod_fid = fid;
        last_mod_t = tnow;
      }
      model.frame_id = fid;

      auto pos = m.getPosition();
      copy_floats(model.px, pos.getX());
      copy_floats(model.py, pos.getY());
      copy_floats(model.pz, pos.getZ());

      auto lls = m.getLaneLines();
      auto lps = m.getLaneLineProbs();
      for (int i = 0; i < 4 && i < (int)lls.size(); i++) {
        copy_floats(model.lx[i], lls[i].getX());
        copy_floats(model.ly[i], lls[i].getY());
        copy_floats(model.lz[i], lls[i].getZ());
        model.lprob[i] = (i < (int)lps.size()) ? lps[i] : 0.0f;
      }

      auto res = m.getRoadEdges();
      for (int i = 0; i < 2 && i < (int)res.size(); i++) {
        copy_floats(model.ex[i], res[i].getX());
        copy_floats(model.ey[i], res[i].getY());
        copy_floats(model.ez[i], res[i].getZ());
      }

      auto leads = m.getLeadsV3();
      if (leads.size() > 0 && leads[0].getProb() > 0.5f && leads[0].getX().size() > 0) {
        model.has_lead = true;
        model.lead_prob = leads[0].getProb();
        model.lead_x = leads[0].getX()[0];
        model.lead_y = leads[0].getY().size() > 0 ? leads[0].getY()[0] : 0.0f;
      } else {
        model.has_lead = false;
      }
    }

    if (sm.updated("managerState")) {
      last_mgr_t = tnow;
      auto procs = sm["managerState"].getManagerState().getProcesses();
      total_svcs = (int)procs.size();
      active_svcs = 0;
      running_names.clear();
      for (auto p : procs) {
        if (p.getRunning()) {
          active_svcs++;
          running_names.push_back(p.getName().cStr());
        }
      }
    }

    if (sm.updated("pandaStates")) {
      auto ps = sm["pandaStates"].getPandaStates();
      if (ps.size() > 0 && ps[0].getPandaType() != cereal::PandaState::PandaType::UNKNOWN) {
        panda_online = true;
        panda_volts = ps[0].getVoltage() / 1000.0f;
      } else {
        panda_online = false;
      }
    }

    // Build GPU HUD overlay
    hud.clear();

    // 1) Projected modelV2 driving path ribbon + lane lines + road edges
    if (model.valid && model.px.size() >= 2) {
      // Driving path ribbon (half-width 0.85m)
      std::vector<std::pair<float, float>> pl, pr;
      for (size_t i = 0; i < model.px.size(); i++) {
        float x0, y0, x1, y1;
        if (project_3d(model.px[i], model.py[i] - 0.85f, model.pz[i], scr_w, scr_h, x0, y0) &&
            project_3d(model.px[i], model.py[i] + 0.85f, model.pz[i], scr_w, scr_h, x1, y1)) {
          pl.push_back({x0, y0});
          pr.push_back({x1, y1});
        }
      }
      hud.add_ribbon(pl, pr, rgba(63, 185, 80, 145), rgba(63, 185, 80, 35));

      // Lane lines
      for (int k = 0; k < 4; k++) {
        if (model.lprob[k] < 0.15f || model.lx[k].size() < 2) continue;
        std::vector<std::pair<float, float>> ll, lr;
        float hw = 0.08f;
        uint8_t alpha = (uint8_t)std::min(220.0f, 60.0f + model.lprob[k] * 180.0f);
        for (size_t i = 0; i < model.lx[k].size(); i++) {
          float x0, y0, x1, y1;
          if (project_3d(model.lx[k][i], model.ly[k][i] - hw, model.lz[k][i], scr_w, scr_h, x0, y0) &&
              project_3d(model.lx[k][i], model.ly[k][i] + hw, model.lz[k][i], scr_w, scr_h, x1, y1)) {
            ll.push_back({x0, y0});
            lr.push_back({x1, y1});
          }
        }
        hud.add_ribbon(ll, lr, rgba(240, 246, 252, alpha), rgba(88, 166, 255, 30));
      }

      // Road edges (red)
      for (int k = 0; k < 2; k++) {
        if (model.ex[k].size() < 2) continue;
        std::vector<std::pair<float, float>> el, er;
        for (size_t i = 0; i < model.ex[k].size(); i++) {
          float x0, y0, x1, y1;
          if (project_3d(model.ex[k][i], model.ey[k][i] - 0.10f, model.ez[k][i], scr_w, scr_h, x0, y0) &&
              project_3d(model.ex[k][i], model.ey[k][i] + 0.10f, model.ez[k][i], scr_w, scr_h, x1, y1)) {
            el.push_back({x0, y0});
            er.push_back({x1, y1});
          }
        }
        hud.add_ribbon(el, er, rgba(248, 81, 73, 180), rgba(248, 81, 73, 30));
      }

      // Lead car marker
      if (model.has_lead) {
        float lx, ly;
        if (project_3d(model.lead_x, model.lead_y, 0.0f, scr_w, scr_h, lx, ly)) {
          hud.add_rect(lx - 26.0f, ly - 26.0f, 52.0f, 52.0f, rgba(210, 153, 34, 210));
        }
      }
    }

    // 2) Openpilot-style left sidebar (zero Android APK!)
    hud.add_rect(0.0f, 0.0f, sb_w, scr_h, rgba(13, 17, 23, 215));
    hud.add_rect(sb_w - 2.0f, 0.0f, 2.0f, scr_h, rgba(48, 54, 61, 255));

    hud.add_text(24.0f, 34.0f, 4.0f, rgba(240, 246, 252, 255), "LEGACYPILOT");
    hud.add_text(24.0f, 74.0f, 2.5f, rgba(88, 166, 255, 255), "NATIVE CONTAINER UI");

    char line[64];
    hud.add_rect(20.0f, 118.0f, sb_w - 40.0f, 195.0f, rgba(22, 27, 34, 235));
    snprintf(line, sizeof(line), "CAM  : %4.1f HZ", cam_fps);
    hud.add_text(34.0f, 136.0f, 3.0f, rgba(63, 185, 80, 255), line);
    snprintf(line, sizeof(line), "GPU  : %4.1f HZ", mod_fps);
    hud.add_text(34.0f, 174.0f, 3.0f, rgba(63, 185, 80, 255), line);
    snprintf(line, sizeof(line), "EXEC : %4.1f MS", model.exec_ms);
    hud.add_text(34.0f, 212.0f, 3.0f, rgba(240, 246, 252, 255), line);
    snprintf(line, sizeof(line), "DROP : %4.1f%%", model.drop_perc);
    hud.add_text(34.0f, 250.0f, 3.0f,
                 model.drop_perc < 1.0f ? rgba(63, 185, 80, 255) : rgba(210, 153, 34, 255), line);

    hud.add_rect(20.0f, 330.0f, sb_w - 40.0f, 92.0f, rgba(22, 27, 34, 235));
    if (panda_online) {
      snprintf(line, sizeof(line), "PANDA: %.1fV", panda_volts);
      hud.add_text(34.0f, 348.0f, 3.0f, rgba(63, 185, 80, 255), line);
    } else {
      hud.add_text(34.0f, 348.0f, 3.0f, rgba(139, 148, 158, 255), "PANDA: OFFLINE");
    }
    snprintf(line, sizeof(line), "SVCS : %d / %d", active_svcs, total_svcs);
    hud.add_text(34.0f, 384.0f, 3.0f, rgba(63, 185, 80, 255), line);

    // Clear stale telemetry when openpilot is stopped
    bool cam_alive = (tnow - last_cam_recv_t) < 2.5 && last_cam_recv_t > 0.0;
    bool mod_alive = (tnow - last_mod_recv_t) < 2.5 && last_mod_recv_t > 0.0;
    bool mgr_alive = (tnow - last_mgr_t) < 4.0 && last_mgr_t > 0.0;
    if (!cam_alive) { cam_fps = 0.0; last_cam_slot = -1; }
    if (!mod_alive) { mod_fps = 0.0; model.valid = false; }
    if (!mgr_alive) { active_svcs = 0; running_names.clear(); }

    // Compact live services list (fit above START/STOP + EXIT buttons)
    hud.add_text(24.0f, 444.0f, 2.5f, rgba(139, 148, 158, 255), "ACTIVE SERVICES");
    int max_show = std::min((int)running_names.size(), 11);
    for (int i = 0; i < max_show; i++) {
      hud.add_rect(24.0f, 478.0f + i * 32.0f + 5.0f, 10.0f, 10.0f, rgba(63, 185, 80, 255));
      hud.add_text(44.0f, 478.0f + i * 32.0f, 2.5f, rgba(240, 246, 252, 240), running_names[i].c_str());
    }
    if (running_names.empty()) {
      hud.add_text(24.0f, 486.0f, 2.5f, rgba(139, 148, 158, 220), "OPENPILOT STOPPED");
    }

    // START / STOP Openpilot button
    bool op_running = mgr_alive && active_svcs > 0;
    if (op_running) {
      hud.add_rect(op_btn_x, op_btn_y, op_btn_w, op_btn_h, rgba(210, 153, 34, 235));
      hud.add_text(op_btn_x + 36.0f, op_btn_y + 28.0f, 3.0f, rgba(13, 17, 23, 255), "STOP OPENPILOT");
    } else {
      hud.add_rect(op_btn_x, op_btn_y, op_btn_w, op_btn_h, rgba(35, 134, 54, 235));
      hud.add_text(op_btn_x + 28.0f, op_btn_y + 28.0f, 3.0f, rgba(255, 255, 255, 255), "START OPENPILOT");
    }

    // EXIT button (red -> completely closes native UI & sf_presenter back to Android)
    hud.add_rect(exit_btn_x, exit_btn_y, exit_btn_w, exit_btn_h, rgba(218, 54, 51, 240));
    hud.add_text(exit_btn_x + 56.0f, exit_btn_y + 20.0f, 3.5f, rgba(255, 255, 255, 255), "EXIT UI");
    hud.add_text(exit_btn_x + 38.0f, exit_btn_y + 54.0f, 2.0f, rgba(255, 225, 225, 230), "CLOSE TO ANDROID");

    // Pack and send SF_CMD_PRESENT
    SfPresentHeader ph = {};
    ph.cam_slot = last_cam_slot;
    ph.num_verts = (uint32_t)hud.verts.size();
    ph.num_prims = (uint32_t)hud.prims.size();
    ph.num_texts = (uint32_t)hud.texts.size();

    size_t v_bytes = hud.verts.size() * sizeof(SfVertex);
    size_t p_bytes = hud.prims.size() * sizeof(SfPrim);
    size_t t_bytes = hud.texts.size() * sizeof(SfTextCmd);
    present_buf.resize(sizeof(ph) + v_bytes + p_bytes + t_bytes);
    uint8_t* dst = present_buf.data();
    memcpy(dst, &ph, sizeof(ph)); dst += sizeof(ph);
    if (v_bytes) { memcpy(dst, hud.verts.data(), v_bytes); dst += v_bytes; }
    if (p_bytes) { memcpy(dst, hud.prims.data(), p_bytes); dst += p_bytes; }
    if (t_bytes) { memcpy(dst, hud.texts.data(), t_bytes); }

    if (!send_msg(sfd, SF_CMD_PRESENT, present_buf.data(), (uint32_t)present_buf.size())) {
      break;
    }
  }

  uint32_t hide = 0;
  send_msg(sfd, SF_CMD_SET_VISIBLE, &hide, sizeof(hide));
  close(sfd);
  return 0;
}
