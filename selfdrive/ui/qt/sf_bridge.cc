#include "selfdrive/ui/qt/sf_bridge.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <vector>

#include <QApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QWindow>
#include <qpa/qwindowsysteminterface.h>

#include "tools/native_ui/sf_protocol.h"

SfBridge &SfBridge::instance() {
  static SfBridge s;
  return s;
}

SfBridge::SfBridge(QObject *parent) : QObject(parent) {}

SfBridge::~SfBridge() {
  if (shm_ptr && shm_ptr != MAP_FAILED) munmap(shm_ptr, shm_len);
  if (shm_fd >= 0) close(shm_fd);
  if (sock_fd >= 0) close(sock_fd);
}

bool SfBridge::sendMsg(uint32_t type, const void *payload, uint32_t len, int pass_fd) {
  if (sock_fd < 0) return false;
  SfMsgHeader hdr = {SF_PROTO_MAGIC, type, len, 0};

  if (pass_fd >= 0) {
    struct iovec iov = {&hdr, sizeof(hdr)};
    uint8_t cbuf[CMSG_SPACE(sizeof(int))];
    memset(cbuf, 0, sizeof(cbuf));
    struct msghdr msg = {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = cbuf;
    msg.msg_controllen = sizeof(cbuf);
    struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
    c->cmsg_level = SOL_SOCKET;
    c->cmsg_type = SCM_RIGHTS;
    c->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(c), &pass_fd, sizeof(int));
    if (sendmsg(sock_fd, &msg, MSG_NOSIGNAL) != (ssize_t)sizeof(hdr)) return false;
  } else {
    size_t sent_h = 0;
    const uint8_t *hp = (const uint8_t *)&hdr;
    while (sent_h < sizeof(hdr)) {
      ssize_t n = send(sock_fd, hp + sent_h, sizeof(hdr) - sent_h, MSG_NOSIGNAL);
      if (n <= 0) {
        if (n < 0 && errno == EINTR) continue;
        return false;
      }
      sent_h += (size_t)n;
    }
  }

  size_t sent = 0;
  const uint8_t *pp = (const uint8_t *)payload;
  while (sent < len) {
    ssize_t n = send(sock_fd, pp + sent, len - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      return false;
    }
    sent += (size_t)n;
  }
  return true;
}

bool SfBridge::init(QWidget *main_window) {
  const char *sock_path = getenv("LEGACYPILOT_SF_SOCK");
  if (!sock_path || !sock_path[0]) return false;

  window = main_window;
  ovl_w = (uint32_t)std::max(1, main_window->width());
  ovl_h = (uint32_t)std::max(1, main_window->height());

  sock_fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (sock_fd < 0) return false;

  struct sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, sock_path, sizeof(addr.sun_path) - 1);

  bool connected = false;
  for (int i = 0; i < 40; i++) {
    if (::connect(sock_fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
      connected = true;
      break;
    }
    usleep(100000);
  }
  if (!connected) {
    fprintf(stderr, "SfBridge: failed to connect to %s\n", sock_path);
    close(sock_fd);
    sock_fd = -1;
    return false;
  }

  // Create POSIX SHM RGBA8888 overlay buffer for Qt5 MainWindow
  char shm_name[64];
  snprintf(shm_name, sizeof(shm_name), "/legacypilot_qt_ovl_%d", getpid());
  shm_fd = shm_open(shm_name, O_CREAT | O_RDWR, 0666);
  shm_unlink(shm_name);
  if (shm_fd < 0) {
    fprintf(stderr, "SfBridge: shm_open failed: %s\n", strerror(errno));
    close(sock_fd);
    sock_fd = -1;
    return false;
  }

  uint32_t frame_bytes = ovl_w * ovl_h * 4;
  shm_len = frame_bytes * 2;  // double-buffered ping-pong SHM (zero blinking/tearing)
  if (ftruncate(shm_fd, shm_len) != 0) {
    close(shm_fd); shm_fd = -1;
    close(sock_fd); sock_fd = -1;
    return false;
  }

  shm_ptr = (uint8_t *)mmap(nullptr, shm_len, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
  if (!shm_ptr || shm_ptr == MAP_FAILED) {
    close(shm_fd); shm_fd = -1;
    close(sock_fd); sock_fd = -1;
    return false;
  }
  memset(shm_ptr, 0, shm_len);
  // Premultiplied RGBA8888 uses Qt5's ARM64 NEON fast-path rasterizer
  overlay_imgs[0] = QImage(shm_ptr, (int)ovl_w, (int)ovl_h, (int)(ovl_w * 4), QImage::Format_RGBA8888_Premultiplied);
  overlay_imgs[1] = QImage(shm_ptr + frame_bytes, (int)ovl_w, (int)ovl_h, (int)(ovl_w * 4), QImage::Format_RGBA8888_Premultiplied);
  cur_buf = 0;

  SfRegisterOverlay ro = {ovl_w, ovl_h, ovl_w * 4, shm_len};
  sendMsg(SF_CMD_REGISTER_OVERLAY, &ro, sizeof(ro), shm_fd);

  uint32_t vis = 1;
  is_visible = true;
  sendMsg(SF_CMD_SET_VISIBLE, &vis, sizeof(vis));

  // Ensure MainWindow has a native QWindow and is active under offscreen QPA
  window->winId();
  if (QWindow *wh = window->windowHandle()) {
    QWindowSystemInterface::handleWindowActivated(wh, Qt::ActiveWindowFocusReason);
  }

  notifier = new QSocketNotifier(sock_fd, QSocketNotifier::Read, this);
  connect(notifier, &QSocketNotifier::activated, this, &SfBridge::onSocketReadable);

  present_timer = new QTimer(this);
  connect(present_timer, &QTimer::timeout, this, &SfBridge::onPresentTick);
  present_timer->start(50);  // 20 Hz locked with openpilot camera/model rate

  fprintf(stderr, "SfBridge: connected to %s (%ux%u Qt5 RGBA overlay)\n", sock_path, ovl_w, ovl_h);
  return true;
}

void SfBridge::registerVisionBuffers(VisionIpcClient *vipc_client) {
  if (!active() || !vipc_client || vipc_client->num_buffers <= 0) return;
  int nbuf = std::min(vipc_client->num_buffers, SF_MAX_SLOTS);
  for (int i = 0; i < nbuf; i++) {
    const VisionBuf &vb = vipc_client->buffers[i];
    SfRegisterDmaBuf reg = {};
    reg.slot = (uint32_t)i;
    reg.width = (uint32_t)vb.width;
    reg.height = (uint32_t)vb.height;
    reg.stride = (uint32_t)vb.stride;
    reg.y_offset = 0;
    reg.u_offset = (uint32_t)(vb.width * vb.height);
    reg.v_offset = (uint32_t)(vb.width * vb.height + (vb.width / 2) * (vb.height / 2));
    reg.total_len = (uint32_t)vb.mmap_len;
    sendMsg(SF_CMD_REGISTER_DMABUF, &reg, sizeof(reg), vb.fd);
  }
  fprintf(stderr, "SfBridge: registered %d VisionIPC DMA-BUF slots (%zux%zu)\n",
          nbuf, vipc_client->buffers[0].width, vipc_client->buffers[0].height);
}

void SfBridge::setCameraFrame(int slot_idx, const QPoint &top_left_in_window,
                              const QSize &widget_size, const mat4 &frame_mat) {
  cam_slot = slot_idx;
  cam_rect = QRect(top_left_in_window, widget_size);
  // Extract scale & translation from CameraWidget's NDC frame_mat
  cam_sx = (frame_mat.v[0] > 0.01f) ? frame_mat.v[0] : 1.0f;
  cam_sy = (frame_mat.v[5] > 0.01f) ? frame_mat.v[5] : 1.0f;
  cam_ox = -frame_mat.v[3] * 0.5f / cam_sx;
  cam_oy = frame_mat.v[7] * 0.5f / cam_sy;
}

void SfBridge::requestExit() {
  if (active()) {
    sendMsg(SF_CMD_EXIT, nullptr, 0);
  }
  QApplication::quit();
}

void SfBridge::onSocketReadable() {
  if (sock_fd < 0) return;

  bool has_pending_move = false;
  float pending_move_x = 0.0f, pending_move_y = 0.0f;

  for (int batch = 0; batch < 32; batch++) {
    int avail = 0;
    if (batch > 0 && (ioctl(sock_fd, FIONREAD, &avail) < 0 || avail < (int)sizeof(SfMsgHeader))) {
      break;
    }

    SfMsgHeader hdr = {};
    ssize_t n = recv(sock_fd, &hdr, sizeof(hdr), MSG_WAITALL);
    if (n != (ssize_t)sizeof(hdr) || hdr.magic != SF_PROTO_MAGIC) {
      notifier->setEnabled(false);
      QApplication::quit();
      return;
    }
    if (hdr.payload_bytes > 65536) return;
    std::vector<uint8_t> buf(hdr.payload_bytes);
    size_t got = 0;
    while (got < hdr.payload_bytes) {
      ssize_t r = recv(sock_fd, buf.data() + got, hdr.payload_bytes - got, 0);
      if (r <= 0) {
        notifier->setEnabled(false);
        QApplication::quit();
        return;
      }
      got += (size_t)r;
    }

    if (hdr.type == SF_EVT_SCREEN_INFO && buf.size() >= sizeof(SfScreenInfo)) {
      SfScreenInfo info = {};
      memcpy(&info, buf.data(), sizeof(info));
      if (info.width > 0 && info.height > 0) {
        scr_w = (float)info.width;
        scr_h = (float)info.height;
      }
      is_visible = (info.visible != 0);
      active_frames = 40;
    } else if (hdr.type == SF_EVT_VISIBILITY && buf.size() >= sizeof(uint32_t)) {
      uint32_t v = 0;
      memcpy(&v, buf.data(), sizeof(v));
      is_visible = (v != 0);
      if (is_visible) active_frames = 40;
    } else if (hdr.type == SF_EVT_TOUCH && buf.size() >= sizeof(SfTouchEvent)) {
      SfTouchEvent te = {};
      memcpy(&te, buf.data(), sizeof(te));
      if (te.action == SF_TOUCH_MOVE) {
        has_pending_move = true;
        pending_move_x = te.x;
        pending_move_y = te.y;
      } else {
        if (has_pending_move) {
          dispatchTouch(SF_TOUCH_MOVE, pending_move_x, pending_move_y);
          has_pending_move = false;
        }
        dispatchTouch(te.action, te.x, te.y);
      }
    }
  }

  if (has_pending_move) {
    dispatchTouch(SF_TOUCH_MOVE, pending_move_x, pending_move_y);
  }
  QWindowSystemInterface::flushWindowSystemEvents();
}

void SfBridge::dispatchTouch(uint32_t action, float land_x, float land_y) {
  if (!window || !is_visible) return;
  active_frames = 40;  // keep 20 Hz rendering for 2s for smooth scroll/flick animations

  // Map physical landscape screen [0..scr_w, 0..scr_h] -> Qt MainWindow [0..ovl_w, 0..ovl_h]
  QPointF win_pt(std::clamp(land_x * (float)ovl_w / scr_w, 0.0f, (float)ovl_w - 1.0f),
                 std::clamp(land_y * (float)ovl_h / scr_h, 0.0f, (float)ovl_h - 1.0f));

  // Route to active popup / modal dialog if one is open, otherwise MainWindow
  QWidget *top = QApplication::activePopupWidget();
  if (!top) top = QApplication::activeModalWidget();
  if (!top || !top->isVisible()) top = window;

  QWindow *wh = top->windowHandle();
  if (!wh) {
    top->winId();
    wh = top->windowHandle();
  }
  if (!wh) return;

  if (!top->isActiveWindow()) {
    QWindowSystemInterface::handleWindowActivated(wh, Qt::MouseFocusReason);
  }

  QPointF local_pt = win_pt - QPointF(top->geometry().topLeft());

  struct timespec ts_now = {};
  clock_gettime(CLOCK_MONOTONIC, &ts_now);
  ulong ts_ms = (ulong)(ts_now.tv_sec * 1000ULL + ts_now.tv_nsec / 1000000ULL);

  if (action == SF_TOUCH_DOWN) {
    QWindowSystemInterface::handleMouseEvent(
        wh, ts_ms, local_pt, win_pt, Qt::LeftButton, Qt::LeftButton,
        QEvent::MouseButtonPress, Qt::NoModifier, Qt::MouseEventNotSynthesized);
  } else if (action == SF_TOUCH_MOVE) {
    QWindowSystemInterface::handleMouseEvent(
        wh, ts_ms, local_pt, win_pt, Qt::LeftButton, Qt::NoButton,
        QEvent::MouseMove, Qt::NoModifier, Qt::MouseEventNotSynthesized);
  } else if (action == SF_TOUCH_UP) {
    QWindowSystemInterface::handleMouseEvent(
        wh, ts_ms, local_pt, win_pt, Qt::NoButton, Qt::LeftButton,
        QEvent::MouseButtonRelease, Qt::NoModifier, Qt::MouseEventNotSynthesized);
  }
}

void SfBridge::onPresentTick() {
  if (!active() || !window || !is_visible || overlay_imgs[0].isNull()) return;

  // Throttle offroad idle refreshes to 2 Hz; keep full 20 Hz when onroad or during touch/scroll
  if (!last_had_cam && active_frames <= 0) {
    idle_tick++;
    if ((idle_tick % 10) != 0) return;
  } else {
    if (active_frames > 0) active_frames--;
    idle_tick = 0;
  }

  // Render into back buffer so sf_presenter never reads a half-rendered frame
  int next_buf = 1 - cur_buf;
  QImage &dst = overlay_imgs[next_buf];

  // Reset camera slot before Qt render; CameraWidget::paintGL sets it if visible onroad
  cam_slot = -1;
  cam_rect = QRect();

  // Clear to transparent (single fast zero-fill; sf_presenter clears framebuffer to opaque black/camera)
  memset(dst.bits(), 0, (size_t)dst.sizeInBytes());
  window->render(&dst, QPoint(), QRegion(), QWidget::DrawChildren);

  // Also composite any visible modal/popup dialogs (e.g. ConfirmationDialog, InputDialog)
  for (QWidget *tlw : QApplication::topLevelWidgets()) {
    if (tlw && tlw != window && tlw->isVisible() && tlw->width() > 0 && tlw->height() > 0) {
      tlw->render(&dst, tlw->geometry().topLeft(), QRegion(),
                  QWidget::DrawWindowBackground | QWidget::DrawChildren);
    }
  }

  cur_buf = next_buf;
  last_had_cam = (cam_slot >= 0);

  SfPresentOverlay po = {};
  po.cam_slot = cam_slot;
  if (cam_slot >= 0 && cam_rect.isValid()) {
    po.cam_x = (float)cam_rect.x();
    po.cam_y = (float)cam_rect.y();
    po.cam_w = (float)cam_rect.width();
    po.cam_h = (float)cam_rect.height();
    po.uv_scale_x = cam_sx;
    po.uv_scale_y = cam_sy;
    po.uv_offset_x = cam_ox;
    po.uv_offset_y = cam_oy;
  } else {
    po.uv_scale_x = 1.0f;
    po.uv_scale_y = 1.0f;
  }
  po.overlay_dirty = (uint32_t)(cur_buf + 1);  // 1 = slot 0, 2 = slot 1

  if (!sendMsg(SF_CMD_PRESENT_OVERLAY, &po, sizeof(po))) {
    QApplication::quit();
  }
}
