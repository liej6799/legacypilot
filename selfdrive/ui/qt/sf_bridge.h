#pragma once

#include <QImage>
#include <QObject>
#include <QPoint>
#include <QRect>
#include <QSize>
#include <QSocketNotifier>
#include <QTimer>
#include <QWidget>

#include "cereal/visionipc/visionipc_client.h"
#include "common/mat.h"

class SfBridge : public QObject {
  Q_OBJECT

public:
  static SfBridge &instance();

  // Initialize bridge if LEGACYPILOT_SF_SOCK env var is set; returns true when active.
  bool init(QWidget *main_window);
  bool active() const { return sock_fd >= 0; }
  bool visible() const { return is_visible; }

  // Called by CameraWidget::vipcConnected() to pass VisionIPC DMA-BUF FDs to sf_presenter
  void registerVisionBuffers(VisionIpcClient *vipc_client);

  // Called by CameraWidget::paintGL() to tell sf_presenter which camera frame & rect to render on Mali-G610
  void setCameraFrame(int slot_idx, const QPoint &top_left_in_window, const QSize &widget_size, const mat4 &frame_mat);

  // Cleanly close native UI + sf_presenter back to Android and quit QApplication
  void requestExit();

private slots:
  void onSocketReadable();
  void onPresentTick();

private:
  explicit SfBridge(QObject *parent = nullptr);
  ~SfBridge() override;

  bool sendMsg(uint32_t type, const void *payload, uint32_t len, int pass_fd = -1);
  void dispatchTouch(uint32_t action, float land_x, float land_y);

  QWidget *window = nullptr;
  int sock_fd = -1;
  int shm_fd = -1;
  uint8_t *shm_ptr = nullptr;
  uint32_t shm_len = 0;
  uint32_t ovl_w = 2160;
  uint32_t ovl_h = 1080;
  float scr_w = 2436.0f;
  float scr_h = 1080.0f;
  bool is_visible = true;

  QImage overlay_imgs[2];
  int cur_buf = 0;
  QSocketNotifier *notifier = nullptr;
  QTimer *present_timer = nullptr;

  // Latest camera frame reported by CameraWidget during render()
  int cam_slot = -1;
  QRect cam_rect;
  float cam_sx = 1.0f;
  float cam_sy = 1.0f;
  float cam_ox = 0.0f;
  float cam_oy = 0.0f;

  // Frame pacing: full 20 Hz onroad or during touch/scroll; 2 Hz when idle offroad
  int active_frames = 40;
  int idle_tick = 0;
  bool last_had_cam = false;
};
