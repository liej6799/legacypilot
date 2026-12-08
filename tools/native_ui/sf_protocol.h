#pragma once

#include <stdint.h>

// Shared binary IPC protocol over Unix domain socket (/run/legacypilot-ui/display.sock)
// between container_ui (inside infinix-lxc-legacypilot) and sf_presenter (Android host).

static constexpr uint32_t SF_PROTO_MAGIC = 0x4C505549U;  // "LPUI"
static constexpr int SF_MAX_SLOTS = 32;
static constexpr int SF_MAX_PRIMS = 512;
static constexpr int SF_MAX_VERTS = 4096;
static constexpr int SF_MAX_TEXTS = 64;

enum SfCmdType : uint32_t {
  SF_CMD_REGISTER_DMABUF  = 1,  // carries 1 FD via SCM_RIGHTS
  SF_CMD_PRESENT          = 2,  // present camera slot + vector/text HUD
  SF_CMD_SET_VISIBLE      = 3,  // payload: uint32_t visible (0 or 1)
  SF_CMD_PING             = 4,
  SF_CMD_EXIT             = 5,  // cleanly hide, release touch, and terminate sf_presenter
  SF_CMD_REGISTER_OVERLAY = 6,  // carries 1 RGBA8888 SHM FD via SCM_RIGHTS
  SF_CMD_PRESENT_OVERLAY  = 7,  // present Mali camera slot + RGBA8888 Qt5 overlay SHM
};

enum SfEvtType : uint32_t {
  SF_EVT_TOUCH       = 101,
  SF_EVT_VISIBILITY  = 102,
  SF_EVT_SCREEN_INFO = 103,
};

enum SfTouchAction : uint32_t {
  SF_TOUCH_DOWN = 1,
  SF_TOUCH_MOVE = 2,
  SF_TOUCH_UP   = 3,
};

enum SfPrimKind : uint32_t {
  SF_PRIM_TRIANGLES = 1,  // filled triangles (rects, path ribbon, lane strips)
  SF_PRIM_LINE_STRIP = 2, // polyline
};

struct SfMsgHeader {
  uint32_t magic;
  uint32_t type;
  uint32_t payload_bytes;
  uint32_t flags;
};

struct SfRegisterDmaBuf {
  uint32_t slot;
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t y_offset;
  uint32_t u_offset;
  uint32_t v_offset;
  uint32_t total_len;
};

// Coordinates are in landscape screen space: x in [0, 2436], y in [0, 1080] (top-left origin)
struct SfVertex {
  float x;
  float y;
  uint32_t rgba;  // 0xAABBGGRR (little-endian RGBA bytes)
};

struct SfPrim {
  uint32_t kind;
  uint32_t first_vertex;
  uint32_t vertex_count;
  float line_width;
};

struct SfTextCmd {
  float x;
  float y;
  float scale;      // pixel scale (e.g., 3.0 = 24px tall)
  uint32_t rgba;    // 0xAABBGGRR
  char text[64];
};

struct SfPresentHeader {
  int32_t cam_slot;       // -1 = no camera frame (solid dark bg)
  uint32_t num_verts;
  uint32_t num_prims;
  uint32_t num_texts;
};
// Followed by:
//   SfVertex[num_verts]
//   SfPrim[num_prims]
//   SfTextCmd[num_texts]

struct SfRegisterOverlay {
  uint32_t width;
  uint32_t height;
  uint32_t stride;     // bytes per row (width * 4)
  uint32_t total_len;
};

struct SfPresentOverlay {
  int32_t cam_slot;     // -1 = no camera behind overlay (e.g. offroad / settings)
  float cam_x;          // camera widget rect in overlay coords [0..overlay_w]
  float cam_y;
  float cam_w;
  float cam_h;
  float uv_scale_x;     // optional zoom/crop in camera space (default 1.0)
  float uv_scale_y;
  float uv_offset_x;    // default 0.0
  float uv_offset_y;
  uint32_t overlay_dirty;  // 1 = re-upload RGBA SHM texture, 0 = reuse cached texture
};

struct SfTouchEvent {
  uint32_t action;
  float x;  // landscape [0, screen_w]
  float y;  // landscape [0, screen_h]
};

struct SfScreenInfo {
  uint32_t width;   // landscape width (2436)
  uint32_t height;  // landscape height (1080)
  uint32_t visible;
};
