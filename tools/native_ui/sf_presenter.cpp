/*
 * Zero-APK Native SurfaceFlinger + ARM Mali-G610 GLES 3.2 Presenter
 * for Infinix GT 20 Pro (Android 15 / MT6895) + infinix-lxc-legacypilot.
 *
 * Runs as a tiny headless Bionic binary (~40 KB, no APK / no Java / no ART),
 * keeps Android + scrcpy alive underneath, composites live zero-copy VisionIPC
 * DMA-BUF camera frames + vector/text HUD from the Linux container over a Unix
 * domain socket, and captures exclusive touchscreen input via EVIOCGRAB when
 * visible (with Volume-Down key or on-screen HIDE to return to Android).
 */

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <vector>

#include "sf_protocol.h"

#ifndef DRM_FORMAT_YUV420
#define DRM_FORMAT_YUV420 0x32315559U  // fourcc('Y','U','1','2')
#endif
#ifndef DRM_FORMAT_R8
#define DRM_FORMAT_R8 0x20203852U      // fourcc('R','8',' ',' ')
#endif
#ifndef EGL_LINUX_DMA_BUF_EXT
#define EGL_LINUX_DMA_BUF_EXT 0x3270
#define EGL_LINUX_DRM_FOURCC_EXT 0x3271
#define EGL_DMA_BUF_PLANE0_FD_EXT 0x3272
#define EGL_DMA_BUF_PLANE0_OFFSET_EXT 0x3273
#define EGL_DMA_BUF_PLANE0_PITCH_EXT 0x3274
#define EGL_DMA_BUF_PLANE1_FD_EXT 0x3275
#define EGL_DMA_BUF_PLANE1_OFFSET_EXT 0x3276
#define EGL_DMA_BUF_PLANE1_PITCH_EXT 0x3277
#define EGL_DMA_BUF_PLANE2_FD_EXT 0x3278
#define EGL_DMA_BUF_PLANE2_OFFSET_EXT 0x3279
#define EGL_DMA_BUF_PLANE2_PITCH_EXT 0x327A
#endif
#ifndef EGL_ITU_REC601_EXT
#define EGL_YUV_COLOR_SPACE_HINT_EXT 0x327B
#define EGL_SAMPLE_RANGE_HINT_EXT 0x327C
#define EGL_ITU_REC601_EXT 0x327F
#define EGL_YUV_NARROW_RANGE_EXT 0x3283
#endif

static volatile sig_atomic_t g_running = 1;
static volatile sig_atomic_t g_sig_vis = 0;  // +1 = show (SIGUSR1), -1 = hide (SIGUSR2)
static void on_sig(int) { g_running = 0; }
static void on_sig_show(int) { g_sig_vis = 1; }
static void on_sig_hide(int) { g_sig_vis = -1; }

static void write_state_file(bool visible, bool ready) {
  FILE* f = fopen("/data/local/tmp/sf_presenter.state.tmp", "w");
  if (!f) return;
  fprintf(f, "visible=%d\nready=%d\npid=%d\n", visible ? 1 : 0, ready ? 1 : 0, (int)getpid());
  fclose(f);
  rename("/data/local/tmp/sf_presenter.state.tmp", "/data/local/tmp/sf_presenter.state");
}

static void set_kernel_wakelock(bool acquire) {
  const char* path = acquire ? "/sys/power/wake_lock" : "/sys/power/wake_unlock";
  int fd = open(path, O_WRONLY | O_CLOEXEC);
  if (fd >= 0) {
    (void)write(fd, "legacypilot_ui", 14);
    close(fd);
  }
}

static void expand_android_notifications() {
  pid_t pid = fork();
  if (pid == 0) {
    execl("/system/bin/cmd", "cmd", "statusbar", "expand-notifications", nullptr);
    _exit(127);
  }
}

// Compact 5x7 ASCII bitmap font (32..126) for crisp zero-dependency GPU HUD text
static const uint8_t kFont5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x10,0x08,0x08,0x10,0x08}, // '~'
};

struct Sp {
  void* ptr = nullptr;
  Sp() = default;
  Sp(const Sp& o) : ptr(o.ptr) {}
  ~Sp() {}
};

struct RawLayerMetadata {
  uint8_t data[256];
  RawLayerMetadata() { memset(data, 0, sizeof(data)); }
  RawLayerMetadata(const RawLayerMetadata& o) { memcpy(data, o.data, sizeof(data)); }
  ~RawLayerMetadata() {}
};

struct RawString8 {
  const char* ptr = nullptr;
};

struct CamSlot {
  bool valid = false;
  int zero_copy_mode = 0;  // 0=mmap fallback, 1=YU12 OES, 2=R8 packed OES
  int fd = -1;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t y_offset = 0;
  uint32_t u_offset = 0;
  uint32_t v_offset = 0;
  uint32_t total_len = 0;
  EGLImageKHR egl_image = EGL_NO_IMAGE_KHR;
  GLuint ext_tex = 0;
  uint8_t* mapped = nullptr;
};

struct SfHandles {
  void* libutils = nullptr;
  void* libgui = nullptr;
  void* scc = nullptr;
  Sp sc;
  Sp surf;
  void (*tx_ctor)(void*) = nullptr;
  void* (*tx_set_layer)(void*, const Sp*, int32_t) = nullptr;
  void* (*tx_set_pos)(void*, const Sp*, float, float) = nullptr;
  void* (*tx_show)(void*, const Sp*) = nullptr;
  void* (*tx_hide)(void*, const Sp*) = nullptr;
  int32_t (*tx_apply)(void*, bool, bool) = nullptr;
  void (*dec_strong)(void*, const void*) = nullptr;

  bool visible = false;
  uint32_t phys_w = 1080;
  uint32_t phys_h = 2436;

  bool init(uint32_t w, uint32_t h) {
    phys_w = w;
    phys_h = h;
    libutils = dlopen("/system/lib64/libutils.so", RTLD_NOW);
    libgui = dlopen("/system/lib64/libgui.so", RTLD_NOW);
    if (!libutils || !libgui) {
      fprintf(stderr, "sf_presenter: dlopen failed: %s\n", dlerror());
      return false;
    }

    auto str8_ctor = (void (*)(RawString8*, const char*))dlsym(libutils, "_ZN7android7String8C1EPKc");
    auto str8_dtor = (void (*)(RawString8*))dlsym(libutils, "_ZN7android7String8D1Ev");
    auto inc_strong = (void (*)(void*, const void*))dlsym(libutils, "_ZNK7android7RefBase9incStrongEPKv");
    dec_strong = (void (*)(void*, const void*))dlsym(libutils, "_ZNK7android7RefBase9decStrongEPKv");
    auto scc_ctor = (void (*)(void*))dlsym(libgui, "_ZN7android21SurfaceComposerClientC1Ev");
    auto meta_ctor = (void (*)(RawLayerMetadata*))dlsym(libgui, "_ZN7android3gui13LayerMetadataC1Ev");
    using CreateSurfaceFn = Sp (*)(void*, const RawString8*, uint32_t, uint32_t, int32_t, int32_t,
                                   const Sp*, RawLayerMetadata, uint32_t*);
    auto create_surface = (CreateSurfaceFn)dlsym(
        libgui,
        "_ZN7android21SurfaceComposerClient13createSurfaceERKNS_7String8EjjiiRKNS_2spINS_7IBinderEEENS_3gui13LayerMetadataEPj");
    tx_ctor = (void (*)(void*))dlsym(libgui, "_ZN7android21SurfaceComposerClient11TransactionC1Ev");
    tx_set_layer = (void* (*)(void*, const Sp*, int32_t))dlsym(
        libgui, "_ZN7android21SurfaceComposerClient11Transaction8setLayerERKNS_2spINS_14SurfaceControlEEEi");
    tx_set_pos = (void* (*)(void*, const Sp*, float, float))dlsym(
        libgui, "_ZN7android21SurfaceComposerClient11Transaction11setPositionERKNS_2spINS_14SurfaceControlEEEff");
    tx_show = (void* (*)(void*, const Sp*))dlsym(
        libgui, "_ZN7android21SurfaceComposerClient11Transaction4showERKNS_2spINS_14SurfaceControlEEE");
    tx_hide = (void* (*)(void*, const Sp*))dlsym(
        libgui, "_ZN7android21SurfaceComposerClient11Transaction4hideERKNS_2spINS_14SurfaceControlEEE");
    tx_apply = (int32_t (*)(void*, bool, bool))dlsym(
        libgui, "_ZN7android21SurfaceComposerClient11Transaction5applyEbb");
    auto get_surface = (Sp (*)(void*))dlsym(libgui, "_ZN7android14SurfaceControl10getSurfaceEv");

    if (!str8_ctor || !scc_ctor || !meta_ctor || !create_surface || !tx_ctor ||
        !tx_set_layer || !tx_show || !tx_hide || !tx_apply || !get_surface) {
      fprintf(stderr, "sf_presenter: missing libgui symbol\n");
      return false;
    }

    scc = calloc(1, 512);
    scc_ctor(scc);
    if (inc_strong) inc_strong(scc, &scc);

    RawString8 name;
    str8_ctor(&name, "LegacyPilotNativeUI");
    RawLayerMetadata meta;
    meta_ctor(&meta);
    Sp null_parent;
    sc = create_surface(scc, &name, phys_w, phys_h, 2, 0x400, &null_parent, meta, nullptr);
    if (!sc.ptr) {
      // Fallback to RGBA_8888 if RGBX_8888/flags rejected
      sc = create_surface(scc, &name, phys_w, phys_h, 1, 0, &null_parent, meta, nullptr);
    }
    if (str8_dtor) str8_dtor(&name);
    if (!sc.ptr) {
      fprintf(stderr, "sf_presenter: createSurface returned NULL\n");
      return false;
    }

    surf = get_surface(sc.ptr);
    if (!surf.ptr) {
      fprintf(stderr, "sf_presenter: getSurface returned NULL\n");
      return false;
    }

    set_visible(false);
    return true;
  }

  EGLNativeWindowType native_window() const {
    return reinterpret_cast<EGLNativeWindowType>(reinterpret_cast<uint8_t*>(surf.ptr) + 0x10);
  }

  void set_visible(bool show) {
    uint8_t tx[2048];
    memset(tx, 0, sizeof(tx));
    tx_ctor(tx);
    tx_set_layer(tx, &sc, 0x40000000);
    if (tx_set_pos) tx_set_pos(tx, &sc, 0.0f, 0.0f);
    if (show) tx_show(tx, &sc);
    else tx_hide(tx, &sc);
    tx_apply(tx, true, false);
    visible = show;
  }

  void shutdown() {
    if (sc.ptr) set_visible(false);
    if (dec_strong && surf.ptr) dec_strong(surf.ptr, &surf);
    if (dec_strong && sc.ptr) dec_strong(sc.ptr, &sc);
    if (dec_strong && scc) dec_strong(scc, &scc);
  }
};

static GLuint compile_shader(GLenum type, const char* src) {
  GLuint s = glCreateShader(type);
  glShaderSource(s, 1, &src, nullptr);
  glCompileShader(s);
  GLint ok = 0;
  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[512];
    glGetShaderInfoLog(s, sizeof(log), nullptr, log);
    fprintf(stderr, "Shader error: %s\n", log);
  }
  return s;
}

static GLuint link_program(const char* vs_src, const char* fs_src) {
  GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src);
  GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src);
  GLuint p = glCreateProgram();
  glAttachShader(p, vs);
  glAttachShader(p, fs);
  glLinkProgram(p);
  glDeleteShader(vs);
  glDeleteShader(fs);
  return p;
}

static bool recv_msg(int fd, SfMsgHeader* hdr, std::vector<uint8_t>& payload, int* out_fd) {
  *out_fd = -1;
  uint8_t cbuf[CMSG_SPACE(sizeof(int))];
  struct iovec iov = {hdr, sizeof(*hdr)};
  struct msghdr msg = {};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = cbuf;
  msg.msg_controllen = sizeof(cbuf);

  ssize_t n = recvmsg(fd, &msg, MSG_WAITALL);
  if (n != (ssize_t)sizeof(*hdr)) return false;
  if (hdr->magic != SF_PROTO_MAGIC) return false;

  for (struct cmsghdr* c = CMSG_FIRSTHDR(&msg); c != nullptr; c = CMSG_NXTHDR(&msg, c)) {
    if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
      memcpy(out_fd, CMSG_DATA(c), sizeof(int));
      break;
    }
  }

  if (hdr->payload_bytes > 4 * 1024 * 1024) return false;
  payload.resize(hdr->payload_bytes);
  size_t got = 0;
  while (got < hdr->payload_bytes) {
    ssize_t r = recv(fd, payload.data() + got, hdr->payload_bytes - got, 0);
    if (r <= 0) {
      if (r < 0 && errno == EINTR) continue;
      return false;
    }
    got += (size_t)r;
  }
  return true;
}

static void send_evt(int fd, uint32_t type, const void* data, uint32_t len) {
  if (fd < 0) return;
  SfMsgHeader hdr = {SF_PROTO_MAGIC, type, len, 0};
  struct iovec iov[2] = {{&hdr, sizeof(hdr)}, {const_cast<void*>(data), len}};
  struct msghdr msg = {};
  msg.msg_iov = iov;
  msg.msg_iovlen = (len > 0) ? 2 : 1;
  (void)sendmsg(fd, &msg, MSG_NOSIGNAL | MSG_DONTWAIT);
}

static void append_text_quads(const SfTextCmd& tc, std::vector<SfVertex>& verts) {
  float cx = tc.x;
  float cy = tc.y;
  float s = tc.scale;
  for (int i = 0; i < 64 && tc.text[i] != '\0'; i++) {
    unsigned char ch = (unsigned char)tc.text[i];
    if (ch < 32 || ch > 126) ch = '?';
    const uint8_t* glyph = kFont5x7[ch - 32];
    for (int col = 0; col < 5; col++) {
      uint8_t bits = glyph[col];
      for (int row = 0; row < 7; row++) {
        if ((bits >> row) & 1) {
          float x0 = cx + col * s;
          float y0 = cy + row * s;
          float x1 = x0 + s;
          float y1 = y0 + s;
          verts.push_back({x0, y0, tc.rgba});
          verts.push_back({x1, y0, tc.rgba});
          verts.push_back({x1, y1, tc.rgba});
          verts.push_back({x0, y0, tc.rgba});
          verts.push_back({x1, y1, tc.rgba});
          verts.push_back({x0, y1, tc.rgba});
        }
      }
    }
    cx += 6.0f * s;
  }
}

int main(int argc, char** argv) {
  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);
  signal(SIGUSR1, on_sig_show);
  signal(SIGUSR2, on_sig_hide);
  signal(SIGPIPE, SIG_IGN);
  signal(SIGCHLD, SIG_IGN);

  const char* sock_path = (argc > 1) ? argv[1] : "/data/local/tmp/legacypilot_display.sock";
  const uint32_t phys_w = 1080;
  const uint32_t phys_h = 2436;
  const float land_w = (float)phys_h;  // 2436
  const float land_h = (float)phys_w;  // 1080

  SfHandles sf;
  if (!sf.init(phys_w, phys_h)) return 1;

  EGLDisplay dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  EGLint maj = 0, min = 0;
  if (!eglInitialize(dpy, &maj, &min)) {
    fprintf(stderr, "sf_presenter: eglInitialize failed\n");
    return 1;
  }

  const EGLint cfg_attribs[] = {
      EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
      EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
      EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
      EGL_NONE,
  };
  EGLConfig cfg = nullptr;
  EGLint ncfg = 0;
  eglChooseConfig(dpy, cfg_attribs, &cfg, 1, &ncfg);
  EGLSurface egl_surf = eglCreateWindowSurface(dpy, cfg, sf.native_window(), nullptr);
  const EGLint ctx_attribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  EGLContext ctx = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, ctx_attribs);
  if (!eglMakeCurrent(dpy, egl_surf, egl_surf, ctx)) {
    fprintf(stderr, "sf_presenter: eglMakeCurrent failed\n");
    return 1;
  }

  auto eglCreateImageKHR_fn = (PFNEGLCREATEIMAGEKHRPROC)eglGetProcAddress("eglCreateImageKHR");
  auto eglDestroyImageKHR_fn = (PFNEGLDESTROYIMAGEKHRPROC)eglGetProcAddress("eglDestroyImageKHR");
  auto glEGLImageTargetTexture2DOES_fn =
      (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)eglGetProcAddress("glEGLImageTargetTexture2DOES");

  printf("sf_presenter ready: %s | %s | sock=%s\n",
         glGetString(GL_RENDERER), glGetString(GL_VERSION), sock_path);
  fflush(stdout);

  // Camera zero-copy OES shader (maps landscape camera quad -> rotated portrait physical panel)
  const char* cam_vs =
      "#version 300 es\n"
      "layout(location=0) in vec2 aLandPos;\n"  // [0..1, 0..1] in landscape
      "layout(location=1) in vec2 aUv;\n"
      "out vec2 vUv;\n"
      "void main() {\n"
      "  vUv = aUv;\n"
      "  float ndc_x = 1.0 - 2.0 * aLandPos.y;\n"
      "  float ndc_y = 1.0 - 2.0 * aLandPos.x;\n"
      "  gl_Position = vec4(ndc_x, ndc_y, 0.0, 1.0);\n"
      "}\n";

  const char* cam_oes_fs =
      "#version 300 es\n"
      "#extension GL_OES_EGL_image_external_essl3 : require\n"
      "precision mediump float;\n"
      "in vec2 vUv;\n"
      "uniform samplerExternalOES uTex;\n"
      "out vec4 fragColor;\n"
      "void main() { fragColor = texture(uTex, vUv); }\n";

  const char* cam_r8_oes_fs =
      "#version 300 es\n"
      "#extension GL_OES_EGL_image_external_essl3 : require\n"
      "precision highp float;\n"
      "precision highp int;\n"
      "in vec2 vUv;\n"
      "uniform samplerExternalOES uTex;\n"
      "uniform vec2 uDim;\n"
      "out vec4 fragColor;\n"
      "float readByte(int offset, int width, vec2 packedSize) {\n"
      "  ivec2 px = ivec2(offset % width, offset / width);\n"
      "  return texture(uTex, (vec2(px) + 0.5) / packedSize).r * 255.0;\n"
      "}\n"
      "void main() {\n"
      "  ivec2 dim = ivec2(uDim);\n"
      "  ivec2 px = clamp(ivec2(vUv * uDim), ivec2(0), dim - 1);\n"
      "  vec2 packedSize = vec2(dim.x, dim.y + dim.y / 2);\n"
      "  int lumaSize = dim.x * dim.y;\n"
      "  int chromaIndex = (px.y / 2) * (dim.x / 2) + px.x / 2;\n"
      "  float y = (readByte(px.y * dim.x + px.x, dim.x, packedSize) - 16.0) / 219.0;\n"
      "  float u = (readByte(lumaSize + chromaIndex, dim.x, packedSize) - 128.0) / 224.0;\n"
      "  float v = (readByte(lumaSize + lumaSize / 4 + chromaIndex, dim.x, packedSize) - 128.0) / 224.0;\n"
      "  float r = y + 1.402 * v;\n"
      "  float g = y - 0.344136 * u - 0.714136 * v;\n"
      "  float b = y + 1.772 * u;\n"
      "  fragColor = vec4(clamp(vec3(r, g, b), 0.0, 1.0), 1.0);\n"
      "}\n";

  // Fallback 3-plane planar I420 shader (if DMA-BUF EGLImage not accepted)
  const char* cam_i420_fs =
      "#version 300 es\n"
      "precision mediump float;\n"
      "in vec2 vUv;\n"
      "uniform sampler2D uTexY;\n"
      "uniform sampler2D uTexU;\n"
      "uniform sampler2D uTexV;\n"
      "out vec4 fragColor;\n"
      "void main() {\n"
      "  float y = (texture(uTexY, vUv).r * 255.0 - 16.0) / 219.0;\n"
      "  float u = (texture(uTexU, vUv).r * 255.0 - 128.0) / 224.0;\n"
      "  float v = (texture(uTexV, vUv).r * 255.0 - 128.0) / 224.0;\n"
      "  float r = y + 1.402 * v;\n"
      "  float g = y - 0.344136 * u - 0.714136 * v;\n"
      "  float b = y + 1.772 * u;\n"
      "  fragColor = vec4(clamp(vec3(r, g, b), 0.0, 1.0), 1.0);\n"
      "}\n";

  // Landscape HUD vector/text shader
  const char* hud_vs =
      "#version 300 es\n"
      "layout(location=0) in vec2 aPos;\n"   // landscape pixels [0..2436, 0..1080]
      "layout(location=1) in vec4 aCol;\n"   // normalized RGBA
      "uniform vec2 uScreen;\n"
      "out vec4 vCol;\n"
      "void main() {\n"
      "  vCol = aCol;\n"
      "  float ndc_x = 1.0 - 2.0 * (aPos.y / uScreen.y);\n"
      "  float ndc_y = 1.0 - 2.0 * (aPos.x / uScreen.x);\n"
      "  gl_Position = vec4(ndc_x, ndc_y, 0.0, 1.0);\n"
      "}\n";

  const char* hud_fs =
      "#version 300 es\n"
      "precision mediump float;\n"
      "in vec4 vCol;\n"
      "out vec4 fragColor;\n"
      "void main() { fragColor = vCol; }\n";

  // Landscape RGBA Qt5 overlay shader (maps 2160x1080 RGBA SHM -> rotated portrait physical panel)
  const char* ovl_fs =
      "#version 300 es\n"
      "precision mediump float;\n"
      "in vec2 vUv;\n"
      "uniform sampler2D uTex;\n"
      "out vec4 fragColor;\n"
      "void main() { fragColor = texture(uTex, vUv); }\n";

  GLuint prog_oes = link_program(cam_vs, cam_oes_fs);
  GLuint prog_r8_oes = link_program(cam_vs, cam_r8_oes_fs);
  GLuint prog_i420 = link_program(cam_vs, cam_i420_fs);
  GLuint prog_ovl = link_program(cam_vs, ovl_fs);
  GLuint prog_hud = link_program(hud_vs, hud_fs);

  // Fullscreen landscape camera quad (aspect-fill / fit)
  const float cam_quad[] = {
      0.0f, 0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 1.0f, 0.0f,
      0.0f, 1.0f, 0.0f, 1.0f,
      1.0f, 1.0f, 1.0f, 1.0f,
  };
  GLuint cam_vbo = 0, dyn_cam_vbo = 0, hud_vbo = 0;
  glGenBuffers(1, &cam_vbo);
  glBindBuffer(GL_ARRAY_BUFFER, cam_vbo);
  glBufferData(GL_ARRAY_BUFFER, sizeof(cam_quad), cam_quad, GL_STATIC_DRAW);
  glGenBuffers(1, &dyn_cam_vbo);
  glGenBuffers(1, &hud_vbo);

  // Qt5 RGBA8888 shared-memory overlay state
  int ovl_fd = -1;
  uint8_t* ovl_mapped = nullptr;
  uint32_t ovl_w = 0, ovl_h = 0, ovl_len = 0;
  GLuint ovl_tex = 0;
  bool ovl_tex_alloc = false;
  glGenTextures(1, &ovl_tex);
  glBindTexture(GL_TEXTURE_2D, ovl_tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  auto clear_overlay = [&]() {
    if (ovl_mapped && ovl_mapped != MAP_FAILED) munmap(ovl_mapped, ovl_len);
    if (ovl_fd >= 0) close(ovl_fd);
    ovl_fd = -1; ovl_mapped = nullptr; ovl_w = 0; ovl_h = 0; ovl_len = 0;
    ovl_tex_alloc = false;
  };

  // Fallback I420 textures
  GLuint tex_y = 0, tex_u = 0, tex_v = 0;
  glGenTextures(1, &tex_y);
  glGenTextures(1, &tex_u);
  glGenTextures(1, &tex_v);
  for (GLuint t : {tex_y, tex_u, tex_v}) {
    glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  }
  uint32_t fb_w = 0, fb_h = 0;

  CamSlot slots[SF_MAX_SLOTS];

  auto clear_slot = [&](int i) {
    if (!slots[i].valid) return;
    if (slots[i].ext_tex) glDeleteTextures(1, &slots[i].ext_tex);
    if (slots[i].egl_image != EGL_NO_IMAGE_KHR && eglDestroyImageKHR_fn) {
      eglDestroyImageKHR_fn(dpy, slots[i].egl_image);
    }
    if (slots[i].mapped && slots[i].mapped != MAP_FAILED) {
      munmap(slots[i].mapped, slots[i].total_len);
    }
    if (slots[i].fd >= 0) close(slots[i].fd);
    slots[i] = CamSlot{};
  };

  // Create Unix listening socket
  set_kernel_wakelock(false);
  unlink("/data/local/tmp/sf_presenter.state");
  unlink(sock_path);
  int listen_fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  struct sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, sock_path, sizeof(addr.sun_path) - 1);
  if (bind(listen_fd, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
    fprintf(stderr, "sf_presenter: bind(%s) failed: %s\n", sock_path, strerror(errno));
    return 1;
  }
  chmod(sock_path, 0666);
  listen(listen_fd, 4);

  int touch_fd = open("/dev/input/event5", O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  int key_fd = open("/dev/input/event1", O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  bool touch_grabbed = false;

  int32_t abs_min_x = 0, abs_max_x = (int32_t)phys_w - 1;
  int32_t abs_min_y = 0, abs_max_y = (int32_t)phys_h - 1;
  if (touch_fd >= 0) {
    struct input_absinfo ai = {};
    if (ioctl(touch_fd, EVIOCGABS(ABS_MT_POSITION_X), &ai) == 0 && ai.maximum > ai.minimum) {
      abs_min_x = ai.minimum;
      abs_max_x = ai.maximum;
    }
    if (ioctl(touch_fd, EVIOCGABS(ABS_MT_POSITION_Y), &ai) == 0 && ai.maximum > ai.minimum) {
      abs_min_y = ai.minimum;
      abs_max_y = ai.maximum;
    }
    printf("sf_presenter: touch axis X=[%d..%d] Y=[%d..%d]\n", abs_min_x, abs_max_x, abs_min_y, abs_max_y);
    fflush(stdout);
  }

  auto map_touch_to_landscape = [&](int32_t raw_x, int32_t raw_y, float& lx, float& ly) {
    float px = (float)(raw_x - abs_min_x) * (float)phys_w / (float)(abs_max_x - abs_min_x + 1);
    float py = (float)(raw_y - abs_min_y) * (float)phys_h / (float)(abs_max_y - abs_min_y + 1);
    px = std::clamp(px, 0.0f, (float)phys_w - 1.0f);
    py = std::clamp(py, 0.0f, (float)phys_h - 1.0f);
    lx = py;
    ly = (float)phys_w - px;
  };

  bool first_frame_drawn = false;
  write_state_file(false, false);

  auto set_ui_visible = [&](bool vis, int client_fd) {
    if (sf.visible == vis) {
      write_state_file(sf.visible, first_frame_drawn);
      return;
    }
    sf.set_visible(vis);
    set_kernel_wakelock(vis);
    if (touch_fd >= 0) {
      if (vis && !touch_grabbed) {
        if (ioctl(touch_fd, EVIOCGRAB, 1) == 0) touch_grabbed = true;
      } else if (!vis && touch_grabbed) {
        ioctl(touch_fd, EVIOCGRAB, 0);
        touch_grabbed = false;
      }
    }
    write_state_file(sf.visible, first_frame_drawn);
    uint32_t v = vis ? 1U : 0U;
    send_evt(client_fd, SF_EVT_VISIBILITY, &v, sizeof(v));
    printf("sf_presenter: visible=%d touch_grabbed=%d\n", vis ? 1 : 0, touch_grabbed ? 1 : 0);
    fflush(stdout);
  };

  int client_fd = -1;
  std::vector<uint8_t> payload;
  std::vector<SfVertex> text_verts;
  int32_t abs_x = 0, abs_y = 0;
  int32_t cur_slot = 0;
  bool touching = false;
  bool down_pending = false;
  bool up_pending = false;
  bool touch_dirty = false;
  bool top_edge_pending = false;
  bool top_edge_consumed = false;
  float top_down_lx = 0.0f, top_down_ly = 0.0f;

  glViewport(0, 0, phys_w, phys_h);
  glEnable(GL_BLEND);
  glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);

  while (g_running) {
    if (g_sig_vis != 0) {
      int req = g_sig_vis;
      g_sig_vis = 0;
      set_ui_visible(req > 0, client_fd);
    }

    struct pollfd pfds[4];
    int nfds = 0;
    int idx_listen = nfds++; pfds[idx_listen] = {listen_fd, POLLIN, 0};
    int idx_client = -1;
    if (client_fd >= 0) {
      idx_client = nfds++; pfds[idx_client] = {client_fd, POLLIN, 0};
    }
    int idx_touch = -1;
    if (touch_fd >= 0 && sf.visible) {
      idx_touch = nfds++; pfds[idx_touch] = {touch_fd, POLLIN, 0};
    }
    int idx_key = -1;
    if (key_fd >= 0) {
      idx_key = nfds++; pfds[idx_key] = {key_fd, POLLIN, 0};
    }

    int pr = poll(pfds, nfds, 250);
    if (pr <= 0) continue;

    // Accept new container UI client (replaces previous client cleanly)
    if (pfds[idx_listen].revents & POLLIN) {
      int nfd = accept4(listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
      if (nfd >= 0) {
        if (client_fd >= 0) close(client_fd);
        for (int i = 0; i < SF_MAX_SLOTS; i++) clear_slot(i);
        clear_overlay();
        client_fd = nfd;
        SfScreenInfo info = {(uint32_t)land_w, (uint32_t)land_h, sf.visible ? 1U : 0U};
        send_evt(client_fd, SF_EVT_SCREEN_INFO, &info, sizeof(info));
        printf("sf_presenter: client connected (fd=%d)\n", client_fd);
        fflush(stdout);
      }
    }

    // Hardware Volume-Down toggle (non-grabbed) so user can always flip between Android & Openpilot UI
    if (idx_key >= 0 && (pfds[idx_key].revents & POLLIN)) {
      struct input_event ev;
      while (read(key_fd, &ev, sizeof(ev)) == sizeof(ev)) {
        if (ev.type == EV_KEY && ev.code == KEY_VOLUMEDOWN && ev.value == 1) {
          set_ui_visible(!sf.visible, client_fd);
        }
      }
    }

    // Exclusive touchscreen input while visible (Type-B multi-touch, emitted on SYN_REPORT)
    if (idx_touch >= 0 && (pfds[idx_touch].revents & POLLIN)) {
      struct input_event ev;
      while (read(touch_fd, &ev, sizeof(ev)) == sizeof(ev)) {
        if (ev.type == EV_ABS) {
          if (ev.code == ABS_MT_SLOT) {
            cur_slot = ev.value;
          } else if (cur_slot == 0) {
            if (ev.code == ABS_MT_POSITION_X || ev.code == ABS_X) {
              abs_x = ev.value;
              touch_dirty = true;
            } else if (ev.code == ABS_MT_POSITION_Y || ev.code == ABS_Y) {
              abs_y = ev.value;
              touch_dirty = true;
            } else if (ev.code == ABS_MT_TRACKING_ID) {
              if (ev.value >= 0) {
                if (!touching) down_pending = true;
                touching = true;
                touch_dirty = true;
              } else if (touching) {
                touching = false;
                up_pending = true;
              }
            }
          }
        } else if (ev.type == EV_KEY && ev.code == BTN_TOUCH) {
          if (ev.value == 1 && !touching) {
            touching = true;
            down_pending = true;
            touch_dirty = true;
          } else if (ev.value == 0) {
            cur_slot = 0;
            if (touching) {
              touching = false;
              up_pending = true;
            }
          }
        } else if (ev.type == EV_SYN && ev.code == SYN_REPORT) {
          float lx = 0.0f, ly = 0.0f;
          map_touch_to_landscape(abs_x, abs_y, lx, ly);
          if (down_pending) {
            top_edge_consumed = false;
            if (ly < 80.0f) {
              // Possible swipe-down from top edge for Android notification shade; buffer DOWN briefly
              top_edge_pending = true;
              top_down_lx = lx;
              top_down_ly = ly;
            } else {
              top_edge_pending = false;
              SfTouchEvent te = {SF_TOUCH_DOWN, lx, ly};
              send_evt(client_fd, SF_EVT_TOUCH, &te, sizeof(te));
              printf("sf_presenter: touch DOWN raw=(%d,%d) -> land=(%.0f,%.0f)\n", abs_x, abs_y, lx, ly);
              fflush(stdout);
            }
            down_pending = false;
            touch_dirty = false;
          }
          if (up_pending) {
            if (top_edge_pending) {
              // Just a tap near the top edge (e.g. Settings gear), not a swipe down -> forward normally
              SfTouchEvent te_down = {SF_TOUCH_DOWN, top_down_lx, top_down_ly};
              send_evt(client_fd, SF_EVT_TOUCH, &te_down, sizeof(te_down));
              top_edge_pending = false;
            }
            if (!top_edge_consumed) {
              SfTouchEvent te = {SF_TOUCH_UP, lx, ly};
              send_evt(client_fd, SF_EVT_TOUCH, &te, sizeof(te));
              printf("sf_presenter: touch UP raw=(%d,%d) -> land=(%.0f,%.0f)\n", abs_x, abs_y, lx, ly);
              fflush(stdout);
            }
            top_edge_consumed = false;
            up_pending = false;
            touch_dirty = false;
          } else if (touching && touch_dirty) {
            if (top_edge_pending) {
              float dx = lx - top_down_lx;
              float dy = ly - top_down_ly;
              if (dy > 42.0f && fabsf(dy) > fabsf(dx)) {
                printf("sf_presenter: top-edge swipe -> expanding Android notifications\n");
                fflush(stdout);
                top_edge_pending = false;
                top_edge_consumed = true;
                touching = false;
                set_ui_visible(false, client_fd);
                expand_android_notifications();
                touch_dirty = false;
                break;
              } else if (fabsf(dx) > 35.0f || dy < -25.0f) {
                SfTouchEvent te_down = {SF_TOUCH_DOWN, top_down_lx, top_down_ly};
                send_evt(client_fd, SF_EVT_TOUCH, &te_down, sizeof(te_down));
                top_edge_pending = false;
                SfTouchEvent te_mv = {SF_TOUCH_MOVE, lx, ly};
                send_evt(client_fd, SF_EVT_TOUCH, &te_mv, sizeof(te_mv));
              }
            } else if (!top_edge_consumed) {
              SfTouchEvent te = {SF_TOUCH_MOVE, lx, ly};
              send_evt(client_fd, SF_EVT_TOUCH, &te, sizeof(te));
            }
            touch_dirty = false;
          }
        }
      }
    }

    // Process commands from container client
    if (idx_client >= 0 && (pfds[idx_client].revents & (POLLIN | POLLHUP | POLLERR))) {
      SfMsgHeader hdr = {};
      int recvd_fd = -1;
      if (!recv_msg(client_fd, &hdr, payload, &recvd_fd)) {
        printf("sf_presenter: client disconnected -> hiding overlay\n");
        fflush(stdout);
        close(client_fd);
        client_fd = -1;
        for (int i = 0; i < SF_MAX_SLOTS; i++) clear_slot(i);
        clear_overlay();
        set_ui_visible(false, -1);
        continue;
      }

      if (hdr.type == SF_CMD_EXIT) {
        if (recvd_fd >= 0) close(recvd_fd);
        printf("sf_presenter: SF_CMD_EXIT received -> closing UI & requesting container stop\n");
        fflush(stdout);
        // Signal host daemon/monitor to cleanly stop legacypilot + infinix-lxc-legacypilot container
        int ef = open("/data/local/tmp/lp_ui_exit_req", O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0666);
        if (ef >= 0) {
          (void)write(ef, "exit\n", 5);
          close(ef);
        }
        set_ui_visible(false, -1);
        g_running = 0;
        break;
      } else if (hdr.type == SF_CMD_SET_VISIBLE && payload.size() >= sizeof(uint32_t)) {
        uint32_t vis = 0;
        memcpy(&vis, payload.data(), sizeof(vis));
        set_ui_visible(vis != 0, client_fd);
      } else if (hdr.type == SF_CMD_REGISTER_DMABUF && payload.size() >= sizeof(SfRegisterDmaBuf) && recvd_fd >= 0) {
        SfRegisterDmaBuf reg = {};
        memcpy(&reg, payload.data(), sizeof(reg));
        if (reg.slot < SF_MAX_SLOTS) {
          clear_slot((int)reg.slot);
          CamSlot& cs = slots[reg.slot];
          cs.valid = true;
          cs.fd = recvd_fd;
          cs.width = reg.width;
          cs.height = reg.height;
          cs.stride = reg.stride;
          cs.y_offset = reg.y_offset;
          cs.u_offset = reg.u_offset;
          cs.v_offset = reg.v_offset;
          cs.total_len = reg.total_len;

          // Try zero-copy EGL_LINUX_DMA_BUF_EXT (DRM_FORMAT_YUV420) import first!
          if (eglCreateImageKHR_fn && glEGLImageTargetTexture2DOES_fn) {
            const EGLint img_attribs[] = {
                EGL_WIDTH, (EGLint)cs.width,
                EGL_HEIGHT, (EGLint)cs.height,
                EGL_LINUX_DRM_FOURCC_EXT, (EGLint)DRM_FORMAT_YUV420,
                EGL_DMA_BUF_PLANE0_FD_EXT, cs.fd,
                EGL_DMA_BUF_PLANE0_OFFSET_EXT, (EGLint)cs.y_offset,
                EGL_DMA_BUF_PLANE0_PITCH_EXT, (EGLint)cs.stride,
                EGL_DMA_BUF_PLANE1_FD_EXT, cs.fd,
                EGL_DMA_BUF_PLANE1_OFFSET_EXT, (EGLint)cs.u_offset,
                EGL_DMA_BUF_PLANE1_PITCH_EXT, (EGLint)(cs.stride / 2),
                EGL_DMA_BUF_PLANE2_FD_EXT, cs.fd,
                EGL_DMA_BUF_PLANE2_OFFSET_EXT, (EGLint)cs.v_offset,
                EGL_DMA_BUF_PLANE2_PITCH_EXT, (EGLint)(cs.stride / 2),
                EGL_YUV_COLOR_SPACE_HINT_EXT, EGL_ITU_REC601_EXT,
                EGL_SAMPLE_RANGE_HINT_EXT, EGL_YUV_NARROW_RANGE_EXT,
                EGL_NONE,
            };
            cs.egl_image = eglCreateImageKHR_fn(dpy, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, img_attribs);
            if (cs.egl_image != EGL_NO_IMAGE_KHR) {
              cs.zero_copy_mode = 1;
            } else if (cs.stride == cs.width && cs.y_offset == 0 &&
                       cs.u_offset == cs.width * cs.height &&
                       cs.v_offset == cs.u_offset + cs.width * cs.height / 4) {
              // Fallback: single-plane R8 zero-copy DMA-BUF at offset 0 (width x height*1.5)
              const EGLint r8_attribs[] = {
                  EGL_WIDTH, (EGLint)cs.width,
                  EGL_HEIGHT, (EGLint)(cs.height + cs.height / 2),
                  EGL_LINUX_DRM_FOURCC_EXT, (EGLint)DRM_FORMAT_R8,
                  EGL_DMA_BUF_PLANE0_FD_EXT, cs.fd,
                  EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
                  EGL_DMA_BUF_PLANE0_PITCH_EXT, (EGLint)cs.stride,
                  EGL_NONE,
              };
              cs.egl_image = eglCreateImageKHR_fn(dpy, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, r8_attribs);
              if (cs.egl_image != EGL_NO_IMAGE_KHR) {
                cs.zero_copy_mode = 2;
              } else if (reg.slot == 0) {
                fprintf(stderr, "sf_presenter: R8 dmabuf import failed (eglErr=0x%x)\n", eglGetError());
              }
            }
            if (cs.egl_image != EGL_NO_IMAGE_KHR) {
              glGenTextures(1, &cs.ext_tex);
              glBindTexture(GL_TEXTURE_EXTERNAL_OES, cs.ext_tex);
              glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, cs.zero_copy_mode == 2 ? GL_NEAREST : GL_LINEAR);
              glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, cs.zero_copy_mode == 2 ? GL_NEAREST : GL_LINEAR);
              glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
              glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
              glEGLImageTargetTexture2DOES_fn(GL_TEXTURE_EXTERNAL_OES, cs.egl_image);
            }
          }

          if (cs.zero_copy_mode == 0) {
            cs.mapped = (uint8_t*)mmap(nullptr, cs.total_len, PROT_READ, MAP_SHARED, cs.fd, 0);
          }

          if (reg.slot == 0) {
            printf("sf_presenter: slot 0 registered %ux%u (zero_copy_mode=%d)\n",
                   cs.width, cs.height, cs.zero_copy_mode);
            fflush(stdout);
          }
        } else {
          close(recvd_fd);
        }
      } else if (hdr.type == SF_CMD_REGISTER_OVERLAY && payload.size() >= sizeof(SfRegisterOverlay) && recvd_fd >= 0) {
        SfRegisterOverlay ro = {};
        memcpy(&ro, payload.data(), sizeof(ro));
        clear_overlay();
        if (ro.width > 0 && ro.height > 0 && ro.total_len >= ro.width * ro.height * 4) {
          ovl_mapped = (uint8_t*)mmap(nullptr, ro.total_len, PROT_READ, MAP_SHARED, recvd_fd, 0);
          if (ovl_mapped && ovl_mapped != MAP_FAILED) {
            ovl_fd = recvd_fd;
            ovl_w = ro.width;
            ovl_h = ro.height;
            ovl_len = ro.total_len;
            ovl_tex_alloc = false;
            printf("sf_presenter: registered Qt RGBA overlay %ux%u (%u bytes)\n", ovl_w, ovl_h, ovl_len);
            fflush(stdout);
          } else {
            close(recvd_fd);
          }
        } else {
          close(recvd_fd);
        }
      } else if (hdr.type == SF_CMD_PRESENT_OVERLAY && payload.size() >= sizeof(SfPresentOverlay)) {
        if (recvd_fd >= 0) close(recvd_fd);
        if (!sf.visible) continue;
        SfPresentOverlay po = {};
        memcpy(&po, payload.data(), sizeof(po));

        glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        // 1) Draw live 20 Hz camera on Mali-G610 GPU inside Qt CameraWidget's exact rect
        if (po.cam_slot >= 0 && po.cam_slot < SF_MAX_SLOTS && slots[po.cam_slot].valid && ovl_w > 0 && ovl_h > 0) {
          const CamSlot& cs = slots[po.cam_slot];
          float x0 = po.cam_x / (float)ovl_w;
          float y0 = po.cam_y / (float)ovl_h;
          float x1 = (po.cam_x + po.cam_w) / (float)ovl_w;
          float y1 = (po.cam_y + po.cam_h) / (float)ovl_h;
          float sx = (po.uv_scale_x > 0.01f) ? po.uv_scale_x : 1.0f;
          float sy = (po.uv_scale_y > 0.01f) ? po.uv_scale_y : 1.0f;
          float u0 = 0.5f - 0.5f / sx + po.uv_offset_x;
          float u1 = 0.5f + 0.5f / sx + po.uv_offset_x;
          float v0 = 0.5f - 0.5f / sy + po.uv_offset_y;
          float v1 = 0.5f + 0.5f / sy + po.uv_offset_y;
          const float q[] = {
              x0, y0, u0, v0,
              x1, y0, u1, v0,
              x0, y1, u0, v1,
              x1, y1, u1, v1,
          };
          glDisable(GL_BLEND);
          glBindBuffer(GL_ARRAY_BUFFER, dyn_cam_vbo);
          glBufferData(GL_ARRAY_BUFFER, sizeof(q), q, GL_STREAM_DRAW);
          glEnableVertexAttribArray(0);
          glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
          glEnableVertexAttribArray(1);
          glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));

          if (cs.mapped && cs.mapped != MAP_FAILED) {
            glUseProgram(prog_i420);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            bool realloc = (fb_w != cs.width || fb_h != cs.height);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, tex_y);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width, cs.height, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.y_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width, cs.height, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.y_offset);

            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, tex_u);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width / 2, cs.height / 2, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.u_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width / 2, cs.height / 2, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.u_offset);

            glActiveTexture(GL_TEXTURE2);
            glBindTexture(GL_TEXTURE_2D, tex_v);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width / 2, cs.height / 2, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.v_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width / 2, cs.height / 2, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.v_offset);

            fb_w = cs.width; fb_h = cs.height;
            glUniform1i(glGetUniformLocation(prog_i420, "uTexY"), 0);
            glUniform1i(glGetUniformLocation(prog_i420, "uTexU"), 1);
            glUniform1i(glGetUniformLocation(prog_i420, "uTexV"), 2);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
          }
          glEnable(GL_BLEND);
        }

        // 2) Composite real Qt5 RGBA8888_Premultiplied MainWindow overlay on top
        if (ovl_mapped && ovl_w > 0 && ovl_h > 0) {
          glEnable(GL_BLEND);
          glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
          glUseProgram(prog_ovl);
          glActiveTexture(GL_TEXTURE0);
          glBindTexture(GL_TEXTURE_2D, ovl_tex);
          if (!ovl_tex_alloc || po.overlay_dirty) {
            uint32_t frame_bytes = ovl_w * ovl_h * 4;
            uint32_t buf_idx = (po.overlay_dirty == 2 && ovl_len >= frame_bytes * 2) ? 1U : 0U;
            const uint8_t* src_ptr = ovl_mapped + (size_t)buf_idx * frame_bytes;
            glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
            if (!ovl_tex_alloc) {
              glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, ovl_w, ovl_h, 0, GL_RGBA, GL_UNSIGNED_BYTE, src_ptr);
              ovl_tex_alloc = true;
            } else {
              glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, ovl_w, ovl_h, GL_RGBA, GL_UNSIGNED_BYTE, src_ptr);
            }
          }
          glUniform1i(glGetUniformLocation(prog_ovl, "uTex"), 0);
          glBindBuffer(GL_ARRAY_BUFFER, cam_vbo);
          glEnableVertexAttribArray(0);
          glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
          glEnableVertexAttribArray(1);
          glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
          glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
          glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        }

        eglSwapBuffers(dpy, egl_surf);
        if (!first_frame_drawn) {
          first_frame_drawn = true;
          write_state_file(sf.visible, true);
        }
      } else if (hdr.type == SF_CMD_PRESENT && payload.size() >= sizeof(SfPresentHeader)) {
        if (recvd_fd >= 0) close(recvd_fd);
        if (!sf.visible) continue;  // Zero GPU work when hidden!

        SfPresentHeader ph = {};
        memcpy(&ph, payload.data(), sizeof(ph));
        if (ph.num_verts > SF_MAX_VERTS || ph.num_prims > SF_MAX_PRIMS || ph.num_texts > SF_MAX_TEXTS) {
          continue;
        }
        size_t need = sizeof(SfPresentHeader) + ph.num_verts * sizeof(SfVertex) +
                      ph.num_prims * sizeof(SfPrim) + ph.num_texts * sizeof(SfTextCmd);
        if (payload.size() < need) continue;

        const uint8_t* ptr = payload.data() + sizeof(SfPresentHeader);
        const SfVertex* verts = (const SfVertex*)ptr;
        ptr += ph.num_verts * sizeof(SfVertex);
        const SfPrim* prims = (const SfPrim*)ptr;
        ptr += ph.num_prims * sizeof(SfPrim);
        const SfTextCmd* texts = (const SfTextCmd*)ptr;

        glClearColor(0.05f, 0.07f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        // 1) Draw live camera frame (zero-copy EGLImage or mmap I420 fallback)
        if (ph.cam_slot >= 0 && ph.cam_slot < SF_MAX_SLOTS && slots[ph.cam_slot].valid) {
          const CamSlot& cs = slots[ph.cam_slot];
          glDisable(GL_BLEND);
          glBindBuffer(GL_ARRAY_BUFFER, cam_vbo);
          glEnableVertexAttribArray(0);
          glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
          glEnableVertexAttribArray(1);
          glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));

          if (cs.zero_copy_mode == 1) {
            glUseProgram(prog_oes);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_EXTERNAL_OES, cs.ext_tex);
            glUniform1i(glGetUniformLocation(prog_oes, "uTex"), 0);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
          } else if (cs.zero_copy_mode == 2) {
            glUseProgram(prog_r8_oes);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_EXTERNAL_OES, cs.ext_tex);
            glUniform1i(glGetUniformLocation(prog_r8_oes, "uTex"), 0);
            glUniform2f(glGetUniformLocation(prog_r8_oes, "uDim"), (float)cs.width, (float)cs.height);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
          } else if (cs.mapped && cs.mapped != MAP_FAILED) {
            glUseProgram(prog_i420);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            bool realloc = (fb_w != cs.width || fb_h != cs.height);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, tex_y);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width, cs.height, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.y_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width, cs.height, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.y_offset);

            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, tex_u);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width / 2, cs.height / 2, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.u_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width / 2, cs.height / 2, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.u_offset);

            glActiveTexture(GL_TEXTURE2);
            glBindTexture(GL_TEXTURE_2D, tex_v);
            if (realloc) glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, cs.width / 2, cs.height / 2, 0, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.v_offset);
            else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, cs.width / 2, cs.height / 2, GL_RED, GL_UNSIGNED_BYTE, cs.mapped + cs.v_offset);

            fb_w = cs.width; fb_h = cs.height;
            glUniform1i(glGetUniformLocation(prog_i420, "uTexY"), 0);
            glUniform1i(glGetUniformLocation(prog_i420, "uTexU"), 1);
            glUniform1i(glGetUniformLocation(prog_i420, "uTexV"), 2);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
          }
          glEnable(GL_BLEND);
        }

        // 2) Draw vector primitives (path ribbon, lane lines, road edges, HUD cards, buttons)
        glUseProgram(prog_hud);
        glUniform2f(glGetUniformLocation(prog_hud, "uScreen"), land_w, land_h);

        if (ph.num_verts > 0 && ph.num_prims > 0) {
          glBindBuffer(GL_ARRAY_BUFFER, hud_vbo);
          glBufferData(GL_ARRAY_BUFFER, ph.num_verts * sizeof(SfVertex), verts, GL_STREAM_DRAW);
          glEnableVertexAttribArray(0);
          glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(SfVertex), (void*)0);
          glEnableVertexAttribArray(1);
          glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(SfVertex), (void*)offsetof(SfVertex, rgba));

          for (uint32_t i = 0; i < ph.num_prims; i++) {
            const SfPrim& pr = prims[i];
            if (pr.first_vertex + pr.vertex_count > ph.num_verts) continue;
            if (pr.kind == SF_PRIM_TRIANGLES) {
              glDrawArrays(GL_TRIANGLES, pr.first_vertex, pr.vertex_count);
            } else if (pr.kind == SF_PRIM_LINE_STRIP) {
              glLineWidth(std::max(1.0f, pr.line_width));
              glDrawArrays(GL_LINE_STRIP, pr.first_vertex, pr.vertex_count);
            }
          }
        }

        // 3) Draw crisp HUD text batch
        if (ph.num_texts > 0) {
          text_verts.clear();
          for (uint32_t i = 0; i < ph.num_texts; i++) {
            append_text_quads(texts[i], text_verts);
          }
          if (!text_verts.empty()) {
            glBindBuffer(GL_ARRAY_BUFFER, hud_vbo);
            glBufferData(GL_ARRAY_BUFFER, text_verts.size() * sizeof(SfVertex), text_verts.data(), GL_STREAM_DRAW);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(SfVertex), (void*)0);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(SfVertex), (void*)offsetof(SfVertex, rgba));
            glDrawArrays(GL_TRIANGLES, 0, (GLsizei)text_verts.size());
          }
        }

        eglSwapBuffers(dpy, egl_surf);
      } else if (recvd_fd >= 0) {
        close(recvd_fd);
      }
    }
  }

  for (int i = 0; i < SF_MAX_SLOTS; i++) clear_slot(i);
  clear_overlay();
  if (touch_grabbed && touch_fd >= 0) ioctl(touch_fd, EVIOCGRAB, 0);
  if (touch_fd >= 0) close(touch_fd);
  if (key_fd >= 0) close(key_fd);
  if (client_fd >= 0) close(client_fd);
  close(listen_fd);
  set_kernel_wakelock(false);
  unlink("/data/local/tmp/sf_presenter.state");
  unlink(sock_path);

  eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  eglDestroyContext(dpy, ctx);
  eglDestroySurface(dpy, egl_surf);
  eglTerminate(dpy);
  sf.shutdown();
  return 0;
}
