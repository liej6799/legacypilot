#pragma once

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl32.h>
#include <GLES2/gl2ext.h>
#include <android/hardware_buffer.h>
#include <android/native_window.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "../core/camera_math.hpp"
#include "../core/cl_loader.hpp"
#include "../core/model_output.hpp"

namespace lp {

struct HudMetrics {
  double fps = 0.0;
  double e2e_ms = 0.0;
  double preprocess_ms = 0.0;
  double inference_ms = 0.0;
  double gl_ms = 0.0;
  int cam_w = 0;
  int cam_h = 0;
  uint64_t dropped = 0;
  std::array<float, 4> lane_probs{};
  const char* zero_copy_mode = "ZERO-COPY";
};

// Pure NDK C++23 EGL + OpenGL ES 3.2 Renderer:
//  1) Zero-copy imports Camera AHardwareBuffer -> EGLImage -> GL_TEXTURE_EXTERNAL_OES.
//  2) Zero-copy GPU warp pass: samples Camera OES texture with stock openpilot warp matrix M,
//     packs BT.601 YUV into a shared 512x256 GPU AHardwareBuffer imported directly into OpenCL!
//  3) Draws fullscreen landscape camera preview + 4 openpilot lane lines + 2 road edges
//     + driving path + lightweight GPU bitmap-font telemetry HUD (ZERO Java drawing!).
class GlRenderer {
 public:
  GlRenderer() = default;
  ~GlRenderer() { destroy(); }

  GlRenderer(const GlRenderer&) = delete;
  GlRenderer& operator=(const GlRenderer&) = delete;

  bool init(ANativeWindow* window, ClDeviceContext& cl, std::string* err_out = nullptr);
  // Split init so StockUi boot spinner can render immediately while OpenCL loads supercombo.thneed
  bool init_egl(ANativeWindow* window, std::string* err_out = nullptr, bool recordable = false);
  // Offscreen 1x1 Pbuffer EGL context for dedicated modeld GPU warp thread (concurrent with UI thread!)
  bool init_offscreen_pbuffer(std::string* err_out = nullptr);
  bool attach_opencl(ClDeviceContext& cl, std::string* err_out = nullptr);
  void resize(int width, int height);
  void destroy();

  // Imports camera AHB as zero-copy GL_TEXTURE_EXTERNAL_OES for the current frame.
  bool bind_camera_ahb(AHardwareBuffer* ahb);
  void release_camera_ahb();

  // Zero-copy GPU warp from camera OES texture -> shared 512x256 GPU AHardwareBuffer (R=Y, G=U, B=V).
  // Calls glFinish() so the shared DMA-BUF is immediately coherent for OpenCL loadyuv + Thneed!
  bool render_warp_to_shared_ahb(const Mat3& warp_matrix, int cam_w, int cam_h);

  // Renders camera frame + lane lines + road edges + driving path inside viewport (vx, vy, vw, vh)
  // WITHOUT calling eglSwapBuffers, so StockUi renders the stock openpilot HUD/Sidebar cleanly on top.
  void render_camera_and_lanes(int vx, int vy, int vw, int vh,
                               const ScreenTransform& st,
                               const ParsedDrivingOutput& model_out,
                               bool experimental_mode);

  // Renders only the live camera frame inside viewport (vx, vy, vw, vh) (used by Intrinsics Calibration page)
  void render_camera_only(int vx, int vy, int vw, int vh, const ScreenTransform& st);

  // Fast GPU downsample + readback of current camera frame to grayscale (only used on Intrinsics Calibration page)
  bool read_camera_grayscale(int out_w, int out_h, std::vector<uint8_t>& gray_out);

  void clear_screen();
  void swap_buffers();
  bool swap_recording_buffer(int64_t timestamp_ns);

  // Legacy single-call render (kept for compatibility)
  void render_frame(const ScreenTransform& st,
                    const ParsedDrivingOutput& model_out,
                    const HudMetrics& hud);

  cl_mem shared_warped_clmem() const noexcept { return shared_warped_cl_; }
  int shared_warped_row_stride_bytes() const noexcept { return shared_warped_stride_bytes_; }
  bool has_shared_warped_cl() const noexcept { return shared_warped_cl_ != nullptr; }
  bool shared_warped_is_egl_image() const noexcept { return shared_warped_is_egl_img_; }
  int width() const noexcept { return fb_w_; }
  int height() const noexcept { return fb_h_; }

 private:
  struct ColoredVertex {
    float x, y;
    float r, g, b, a;
  };

  bool init_shaders(std::string* err_out);
  bool init_shared_warp_target(ClDeviceContext& cl, std::string* err_out);
  void draw_ribbon(const std::vector<Vec2>& strip, float r, float g, float b, float a_bot, float a_top);
  void draw_hud_text(float x, float y, float scale, const char* text, float r, float g, float b, float a);
  void flush_colored_tris(GLenum mode, const std::vector<ColoredVertex>& verts);

  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLContext context_ = EGL_NO_CONTEXT;
  EGLSurface surface_ = EGL_NO_SURFACE;
  EGLConfig config_ = nullptr;

  PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC eglGetNativeClientBufferANDROID_ = nullptr;
  PFNEGLCREATEIMAGEKHRPROC eglCreateImageKHR_ = nullptr;
  PFNEGLDESTROYIMAGEKHRPROC eglDestroyImageKHR_ = nullptr;
  PFNEGLPRESENTATIONTIMEANDROIDPROC eglPresentationTimeANDROID_ = nullptr;
  PFNGLEGLIMAGETARGETTEXTURE2DOESPROC glEGLImageTargetTexture2DOES_ = nullptr;

  // Shaders & VAOs
  GLuint prog_cam_ = 0;
  GLuint prog_warp_ = 0;
  GLuint prog_color_ = 0;
  GLuint vao_quad_ = 0;
  GLuint vbo_quad_ = 0;
  GLuint vao_color_ = 0;
  GLuint vbo_color_ = 0;

  // Camera OES zero-copy binding
  GLuint tex_cam_oes_ = 0;
  EGLImageKHR cam_egl_img_ = EGL_NO_IMAGE_KHR;

  // Shared 512x256 GPU AHardwareBuffer (GLES3 FBO <-> OpenCL cl_mem, ZERO CPU COPY!)
  ClDeviceContext* cl_ = nullptr;
  AHardwareBuffer* shared_warped_ahb_ = nullptr;
  EGLImageKHR shared_warped_egl_img_ = EGL_NO_IMAGE_KHR;
  GLuint tex_warped_ = 0;
  GLuint fbo_warped_ = 0;
  cl_mem shared_warped_cl_ = nullptr;
  bool shared_warped_is_egl_img_ = false;
  int shared_warped_stride_bytes_ = kModelWidth * 4;

  // Lazy-allocated FBO for checkerboard grayscale readback (only used on Intrinsics Calibration page)
  GLuint fbo_gray_ = 0;
  GLuint tex_gray_ = 0;
  int gray_fbo_w_ = 0;
  int gray_fbo_h_ = 0;
  std::vector<uint8_t> gray_rgba_scratch_;

  int fb_w_ = 0;
  int fb_h_ = 0;
  bool is_offscreen_ = false;
};

}  // namespace lp
