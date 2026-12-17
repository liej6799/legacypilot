#include "gl_renderer.hpp"

#include <android/log.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

#define LP_GL_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_GL", __VA_ARGS__)
#define LP_GL_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "LP_GL", __VA_ARGS__)
#define LP_GL_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_GL", __VA_ARGS__)

namespace lp {

namespace {

constexpr const char* kCamVs = R"GLSL(#version 300 es
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
uniform mat4 uTransform;
out vec2 vUv;
void main() {
  gl_Position = uTransform * vec4(aPos, 0.0, 1.0);
  vUv = aUv;
}
)GLSL";

constexpr const char* kCamFs = R"GLSL(#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision mediump float;
uniform samplerExternalOES uCamTex;
in vec2 vUv;
out vec4 fragColor;
void main() {
  fragColor = texture(uCamTex, vUv);
}
)GLSL";

// Exact stock openpilot warpPerspective homography + RGB->BT.601 YUV conversion in GLES3 fragment shader.
// Runs directly on camera GL_TEXTURE_EXTERNAL_OES (handles AFBC/NV12/NV21/tiled hardware buffers zero-copy!).
constexpr const char* kWarpVs = R"GLSL(#version 300 es
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
out vec2 vModelPx;
void main() {
  gl_Position = vec4(aPos, 0.0, 1.0);
  // Output FBO is 512x256 with top-left origin matching OpenCL warpPerspective (dx in [0..511], dy in [0..255])
  vModelPx = vec2(aUv.x * 512.0, (1.0 - aUv.y) * 256.0);
}
)GLSL";

constexpr const char* kWarpFs = R"GLSL(#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision highp float;
uniform samplerExternalOES uCamTex;
uniform mat3 uWarpRowMajor;  // Row-major M[0..8] packed into columns/rows carefully
uniform vec2 uInvCamSize;
in vec2 vModelPx;
out vec4 fragColor;
void main() {
  float dx = floor(vModelPx.x);
  float dy = floor(vModelPx.y);
  // uWarpRowMajor passed with transpose=GL_FALSE so column c holds row c if we index [row][col],
  // here we pass column-major standard mat3 so M * vec3(dx, dy, 1.0) computes exact M_row * [dx, dy, 1].
  vec3 p = uWarpRowMajor * vec3(dx, dy, 1.0);
  float inv_w = (p.z != 0.0) ? (1.0 / p.z) : 0.0;
  vec2 src_uv = (p.xy * inv_w + 0.5) * uInvCamSize;

  vec3 rgb = vec3(0.0);
  if (src_uv.x >= 0.0 && src_uv.x <= 1.0 && src_uv.y >= 0.0 && src_uv.y <= 1.0) {
    rgb = texture(uCamTex, src_uv).rgb;
  }
  // Full-range BT.601 RGB [0..1] -> YUV [0..1] (exact inverse of Android YUV420 full-range)
  float y = clamp(0.299 * rgb.r + 0.587 * rgb.g + 0.114 * rgb.b, 0.0, 1.0);
  float u = clamp(-0.168736 * rgb.r - 0.331264 * rgb.g + 0.500000 * rgb.b + 0.5, 0.0, 1.0);
  float v = clamp( 0.500000 * rgb.r - 0.418688 * rgb.g - 0.081312 * rgb.b + 0.5, 0.0, 1.0);
  fragColor = vec4(y, u, v, 1.0);
}
)GLSL";

constexpr const char* kColorVs = R"GLSL(#version 300 es
layout(location = 0) in vec2 aScreenPos;
layout(location = 1) in vec4 aColor;
uniform vec2 uScreenSize;
out vec4 vColor;
void main() {
  float ndc_x = (aScreenPos.x / uScreenSize.x) * 2.0 - 1.0;
  float ndc_y = 1.0 - (aScreenPos.y / uScreenSize.y) * 2.0;
  gl_Position = vec4(ndc_x, ndc_y, 0.0, 1.0);
  vColor = aColor;
}
)GLSL";

constexpr const char* kColorFs = R"GLSL(#version 300 es
precision mediump float;
in vec4 vColor;
out vec4 fragColor;
void main() {
  fragColor = vColor;
}
)GLSL";

GLuint compile_shader(GLenum type, const char* src, std::string* err_out) {
  GLuint sh = glCreateShader(type);
  glShaderSource(sh, 1, &src, nullptr);
  glCompileShader(sh);
  GLint ok = 0;
  glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[512]{};
    glGetShaderInfoLog(sh, sizeof(log), nullptr, log);
    if (err_out) *err_out = std::string("Shader compile error: ") + log;
    glDeleteShader(sh);
    return 0;
  }
  return sh;
}

GLuint link_program(const char* vs_src, const char* fs_src, std::string* err_out) {
  GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src, err_out);
  if (!vs) return 0;
  GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src, err_out);
  if (!fs) {
    glDeleteShader(vs);
    return 0;
  }
  GLuint prog = glCreateProgram();
  glAttachShader(prog, vs);
  glAttachShader(prog, fs);
  glLinkProgram(prog);
  glDeleteShader(vs);
  glDeleteShader(fs);
  GLint ok = 0;
  glGetProgramiv(prog, GL_LINK_STATUS, &ok);
  if (!ok) {
    char log[512]{};
    glGetProgramInfoLog(prog, sizeof(log), nullptr, log);
    if (err_out) *err_out = std::string("Program link error: ") + log;
    glDeleteProgram(prog);
    return 0;
  }
  return prog;
}

// Compact 5x7 bitmap font for zero-Java HUD overlay (ASCII 32..95)
struct Glyph5x7 {
  uint8_t rows[7];
};

Glyph5x7 get_glyph(char c) noexcept {
  if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
  switch (c) {
    case '0': return {{0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}};
    case '1': return {{0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}};
    case '2': return {{0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F}};
    case '3': return {{0x1F, 0x02, 0x04, 0x06, 0x01, 0x11, 0x0E}};
    case '4': return {{0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}};
    case '5': return {{0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}};
    case '6': return {{0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}};
    case '7': return {{0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}};
    case '8': return {{0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}};
    case '9': return {{0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}};
    case 'A': return {{0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}};
    case 'B': return {{0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}};
    case 'C': return {{0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}};
    case 'D': return {{0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C}};
    case 'E': return {{0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}};
    case 'F': return {{0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}};
    case 'G': return {{0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F}};
    case 'H': return {{0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}};
    case 'I': return {{0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}};
    case 'J': return {{0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C}};
    case 'K': return {{0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}};
    case 'L': return {{0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}};
    case 'M': return {{0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}};
    case 'N': return {{0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}};
    case 'O': return {{0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}};
    case 'P': return {{0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}};
    case 'Q': return {{0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}};
    case 'R': return {{0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}};
    case 'S': return {{0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E}};
    case 'T': return {{0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}};
    case 'U': return {{0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}};
    case 'V': return {{0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04}};
    case 'W': return {{0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11}};
    case 'X': return {{0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}};
    case 'Y': return {{0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}};
    case 'Z': return {{0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}};
    case '.': return {{0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}};
    case ':': return {{0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00}};
    case '-': return {{0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}};
    case '+': return {{0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00}};
    case '|': return {{0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}};
    case '/': return {{0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10}};
    case '>': return {{0x10, 0x08, 0x04, 0x02, 0x04, 0x08, 0x10}};
    default:  return {{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  }
}

}  // namespace

bool GlRenderer::init(ANativeWindow* window, ClDeviceContext& cl, std::string* err_out) {
  if (!init_egl(window, err_out)) return false;
  attach_opencl(cl, err_out);
  return true;
}

bool GlRenderer::init_offscreen_pbuffer(std::string* err_out) {
  destroy();
  is_offscreen_ = true;

  display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr)) {
    if (err_out) *err_out = "offscreen eglInitialize failed";
    return false;
  }

  const EGLint cfg_attribs[] = {
      EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
      EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
      EGL_RED_SIZE, 8,
      EGL_GREEN_SIZE, 8,
      EGL_BLUE_SIZE, 8,
      EGL_ALPHA_SIZE, 8,
      EGL_NONE,
  };
  EGLint num_cfg = 0;
  if (!eglChooseConfig(display_, cfg_attribs, &config_, 1, &num_cfg) || num_cfg < 1) {
    if (err_out) *err_out = "offscreen eglChooseConfig failed";
    destroy();
    return false;
  }

  const EGLint ctx_attribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  context_ = eglCreateContext(display_, config_, EGL_NO_CONTEXT, ctx_attribs);
  if (context_ == EGL_NO_CONTEXT) {
    if (err_out) *err_out = "offscreen eglCreateContext failed";
    destroy();
    return false;
  }

  const EGLint pb_attribs[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
  surface_ = eglCreatePbufferSurface(display_, config_, pb_attribs);
  if (surface_ == EGL_NO_SURFACE) {
    if (err_out) *err_out = "eglCreatePbufferSurface failed";
    destroy();
    return false;
  }

  if (!eglMakeCurrent(display_, surface_, surface_, context_)) {
    if (err_out) *err_out = "offscreen eglMakeCurrent failed";
    destroy();
    return false;
  }

  fb_w_ = 1;
  fb_h_ = 1;

  eglGetNativeClientBufferANDROID_ = reinterpret_cast<PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC>(
      eglGetProcAddress("eglGetNativeClientBufferANDROID"));
  eglCreateImageKHR_ = reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(
      eglGetProcAddress("eglCreateImageKHR"));
  eglDestroyImageKHR_ = reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(
      eglGetProcAddress("eglDestroyImageKHR"));
  glEGLImageTargetTexture2DOES_ = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
      eglGetProcAddress("glEGLImageTargetTexture2DOES"));

  if (!eglGetNativeClientBufferANDROID_ || !eglCreateImageKHR_ || !eglDestroyImageKHR_ || !glEGLImageTargetTexture2DOES_) {
    if (err_out) *err_out = "offscreen missing EGLImage extensions";
    destroy();
    return false;
  }

  if (!init_shaders(err_out)) {
    destroy();
    return false;
  }

  glGenTextures(1, &tex_cam_oes_);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, 0);

  LP_GL_LOGI("Offscreen Pbuffer EGL/GLES3 context ready for modeld thread");
  return true;
}

bool GlRenderer::init_egl(ANativeWindow* window, std::string* err_out, bool recordable) {
  destroy();
  is_offscreen_ = false;

  display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr)) {
    if (err_out) *err_out = "eglInitialize failed";
    return false;
  }

  std::vector<EGLint> cfg_attribs = {
      EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
      EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
      EGL_RED_SIZE, 8,
      EGL_GREEN_SIZE, 8,
      EGL_BLUE_SIZE, 8,
      EGL_ALPHA_SIZE, 8,
  };
  if (recordable) cfg_attribs.insert(cfg_attribs.end(), {EGL_RECORDABLE_ANDROID, EGL_TRUE});
  cfg_attribs.push_back(EGL_NONE);
  EGLint num_cfg = 0;
  if (!eglChooseConfig(display_, cfg_attribs.data(), &config_, 1, &num_cfg) || num_cfg < 1) {
    if (err_out) *err_out = "eglChooseConfig failed";
    destroy();
    return false;
  }

  const EGLint ctx_attribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  context_ = eglCreateContext(display_, config_, EGL_NO_CONTEXT, ctx_attribs);
  if (context_ == EGL_NO_CONTEXT) {
    if (err_out) *err_out = "eglCreateContext failed";
    destroy();
    return false;
  }

  surface_ = eglCreateWindowSurface(display_, config_, window, nullptr);
  if (surface_ == EGL_NO_SURFACE) {
    if (err_out) *err_out = "eglCreateWindowSurface failed";
    destroy();
    return false;
  }

  if (!eglMakeCurrent(display_, surface_, surface_, context_)) {
    if (err_out) *err_out = "eglMakeCurrent failed";
    destroy();
    return false;
  }

  eglSwapInterval(display_, recordable ? 0 : 1);
  if (recordable) {
    eglPresentationTimeANDROID_ = reinterpret_cast<PFNEGLPRESENTATIONTIMEANDROIDPROC>(
        eglGetProcAddress("eglPresentationTimeANDROID"));
    if (!eglPresentationTimeANDROID_) {
      if (err_out) *err_out = "Missing EGL_ANDROID_presentation_time";
      destroy();
      return false;
    }
  }
  eglQuerySurface(display_, surface_, EGL_WIDTH, &fb_w_);
  eglQuerySurface(display_, surface_, EGL_HEIGHT, &fb_h_);

  eglGetNativeClientBufferANDROID_ = reinterpret_cast<PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC>(
      eglGetProcAddress("eglGetNativeClientBufferANDROID"));
  eglCreateImageKHR_ = reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(
      eglGetProcAddress("eglCreateImageKHR"));
  eglDestroyImageKHR_ = reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(
      eglGetProcAddress("eglDestroyImageKHR"));
  glEGLImageTargetTexture2DOES_ = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
      eglGetProcAddress("glEGLImageTargetTexture2DOES"));

  if (!eglGetNativeClientBufferANDROID_ || !eglCreateImageKHR_ || !eglDestroyImageKHR_ || !glEGLImageTargetTexture2DOES_) {
    if (err_out) *err_out = "Missing EGL_ANDROID_get_native_client_buffer or GL_OES_EGL_image_external";
    destroy();
    return false;
  }

  if (!init_shaders(err_out)) {
    destroy();
    return false;
  }

  glGenTextures(1, &tex_cam_oes_);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, 0);

  LP_GL_LOGI("EGL/GLES3 ready: %dx%d renderer=%s",
             fb_w_, fb_h_, reinterpret_cast<const char*>(glGetString(GL_RENDERER)));
  return true;
}

bool GlRenderer::attach_opencl(ClDeviceContext& cl, std::string* err_out) {
  cl_ = &cl;
  if (!init_shared_warp_target(cl, err_out)) {
    LP_GL_LOGW("Shared zero-copy warp AHB unavailable (%s); will rely on direct AHB OpenCL import",
               err_out ? err_out->c_str() : "unknown");
    return false;
  }
  return true;
}

bool GlRenderer::init_shaders(std::string* err_out) {
  prog_cam_ = link_program(kCamVs, kCamFs, err_out);
  if (!prog_cam_) return false;
  prog_warp_ = link_program(kWarpVs, kWarpFs, err_out);
  if (!prog_warp_) return false;
  prog_color_ = link_program(kColorVs, kColorFs, err_out);
  if (!prog_color_) return false;

  // Fullscreen quad: [x, y, u, v] (top-left UV = (0,0), bottom-right UV = (1,1))
  static constexpr float kQuadVerts[] = {
      -1.0f, -1.0f, 0.0f, 1.0f,
      -1.0f,  1.0f, 0.0f, 0.0f,
       1.0f, -1.0f, 1.0f, 1.0f,
       1.0f,  1.0f, 1.0f, 0.0f,
  };

  glGenVertexArrays(1, &vao_quad_);
  glBindVertexArray(vao_quad_);
  glGenBuffers(1, &vbo_quad_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_quad_);
  glBufferData(GL_ARRAY_BUFFER, sizeof(kQuadVerts), kQuadVerts, GL_STATIC_DRAW);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), nullptr);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));

  glGenVertexArrays(1, &vao_color_);
  glBindVertexArray(vao_color_);
  glGenBuffers(1, &vbo_color_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_color_);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(ColoredVertex), nullptr);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(ColoredVertex), reinterpret_cast<void*>(2 * sizeof(float)));

  glBindVertexArray(0);
  return true;
}

bool GlRenderer::init_shared_warp_target(ClDeviceContext& cl, std::string* err_out) {
  const bool can_egl = cl.has_khr_egl_image && cl.api.clCreateFromEGLImageKHR != nullptr;
  const bool can_arm = cl.has_arm_import_ahb && cl.api.clImportMemoryARM != nullptr;
  if (!can_egl && !can_arm) {
    if (err_out) *err_out = "Neither cl_khr_egl_image nor cl_arm_import_memory_android_hardware_buffer supported";
    return false;
  }

  AHardwareBuffer_Desc desc{};
  desc.width = kModelWidth;
  desc.height = kModelHeight;
  desc.layers = 1;
  desc.format = AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM;
  desc.usage = AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER |
               AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE |
               (can_arm ? AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER : 0ULL) |
               AHARDWAREBUFFER_USAGE_CPU_READ_NEVER |
               AHARDWAREBUFFER_USAGE_CPU_WRITE_NEVER;

  if (AHardwareBuffer_allocate(&desc, &shared_warped_ahb_) != 0 || !shared_warped_ahb_) {
    if (err_out) *err_out = "AHardwareBuffer_allocate(512x256 RGBA) failed";
    return false;
  }

  AHardwareBuffer_Desc actual{};
  AHardwareBuffer_describe(shared_warped_ahb_, &actual);
  shared_warped_stride_bytes_ = static_cast<int>(actual.stride * 4);

  EGLClientBuffer cbuf = eglGetNativeClientBufferANDROID_(shared_warped_ahb_);
  const EGLint img_attrs[] = {EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE};
  shared_warped_egl_img_ = eglCreateImageKHR_(display_, EGL_NO_CONTEXT, EGL_NATIVE_BUFFER_ANDROID, cbuf, img_attrs);
  if (shared_warped_egl_img_ == EGL_NO_IMAGE_KHR) {
    if (err_out) *err_out = "eglCreateImageKHR(shared 512x256 AHB) failed";
    return false;
  }

  glGenTextures(1, &tex_warped_);
  glBindTexture(GL_TEXTURE_2D, tex_warped_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glEGLImageTargetTexture2DOES_(GL_TEXTURE_2D, shared_warped_egl_img_);
  glBindTexture(GL_TEXTURE_2D, 0);

  glGenFramebuffers(1, &fbo_warped_);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo_warped_);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex_warped_, 0);
  const GLenum fb_status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  if (fb_status != GL_FRAMEBUFFER_COMPLETE) {
    if (err_out) *err_out = "Shared warp FBO incomplete";
    return false;
  }

  cl_int err = CL_SUCCESS;
  // 1) Prefer cl_khr_egl_image (portable zero-copy on BOTH Qualcomm Adreno & ARM Mali!)
  if (can_egl) {
    shared_warped_cl_ = cl.api.clCreateFromEGLImageKHR(
        cl.context, display_, shared_warped_egl_img_, CL_MEM_READ_ONLY, nullptr, &err);
    if (err == CL_SUCCESS && shared_warped_cl_) {
      shared_warped_is_egl_img_ = true;
      LP_GL_LOGI("Zero-copy GLES3<->OpenCL cl_khr_egl_image 512x256 bridge active (Adreno/Mali)");
      return true;
    }
    LP_GL_LOGW("clCreateFromEGLImageKHR failed (%s), trying clImportMemoryARM", cl_error_string(err).c_str());
  }

  // 2) ARM Mali zero-copy AHardwareBuffer import
  if (can_arm) {
    const cl_import_properties_arm props[] = {
        CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM, 0,
    };
    shared_warped_cl_ = cl.api.clImportMemoryARM(
        cl.context, CL_MEM_READ_ONLY, props, shared_warped_ahb_, 0, &err);
    if (err == CL_SUCCESS && shared_warped_cl_) {
      shared_warped_is_egl_img_ = false;
      LP_GL_LOGI("Zero-copy GLES3<->OpenCL clImportMemoryARM 512x256 AHB bridge active (stride=%d px / %d bytes)",
                 actual.stride, shared_warped_stride_bytes_);
      return true;
    }
  }

  if (err_out) *err_out = "Zero-copy OpenCL import failed: " + cl_error_string(err);
  return false;
}

void GlRenderer::resize(int width, int height) {
  fb_w_ = width;
  fb_h_ = height;
}

bool GlRenderer::bind_camera_ahb(AHardwareBuffer* ahb) {
  release_camera_ahb();
  if (!ahb) return false;
  EGLClientBuffer cbuf = eglGetNativeClientBufferANDROID_(ahb);
  if (!cbuf) return false;
  const EGLint attrs[] = {EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE};
  cam_egl_img_ = eglCreateImageKHR_(display_, EGL_NO_CONTEXT, EGL_NATIVE_BUFFER_ANDROID, cbuf, attrs);
  if (cam_egl_img_ == EGL_NO_IMAGE_KHR) return false;
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glEGLImageTargetTexture2DOES_(GL_TEXTURE_EXTERNAL_OES, cam_egl_img_);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, 0);
  return true;
}

void GlRenderer::release_camera_ahb() {
  if (cam_egl_img_ != EGL_NO_IMAGE_KHR && display_ != EGL_NO_DISPLAY) {
    eglDestroyImageKHR_(display_, cam_egl_img_);
    cam_egl_img_ = EGL_NO_IMAGE_KHR;
  }
}

bool GlRenderer::render_warp_to_shared_ahb(const Mat3& warp_matrix, int cam_w, int cam_h) {
  if (!fbo_warped_ || cam_egl_img_ == EGL_NO_IMAGE_KHR) return false;

  glBindFramebuffer(GL_FRAMEBUFFER, fbo_warped_);
  glViewport(0, 0, kModelWidth, kModelHeight);
  glDisable(GL_BLEND);

  glUseProgram(prog_warp_);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glUniform1i(glGetUniformLocation(prog_warp_, "uCamTex"), 0);
  glUniform2f(glGetUniformLocation(prog_warp_, "uInvCamSize"),
              1.0f / static_cast<float>(cam_w), 1.0f / static_cast<float>(cam_h));
  // OpenGL mat3 is column-major, so transpose=GL_TRUE maps our row-major Mat3 directly!
  glUniformMatrix3fv(glGetUniformLocation(prog_warp_, "uWarpRowMajor"), 1, GL_TRUE, warp_matrix.v.data());

  glBindVertexArray(vao_quad_);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);

  // Ensure GLES3 write to shared DMA-BUF completes before OpenCL kernels read it
  glFinish();
  return true;
}

void GlRenderer::flush_colored_tris(GLenum mode, const std::vector<ColoredVertex>& verts) {
  if (verts.empty()) return;
  glUseProgram(prog_color_);
  glUniform2f(glGetUniformLocation(prog_color_, "uScreenSize"),
              static_cast<float>(fb_w_), static_cast<float>(fb_h_));
  glBindVertexArray(vao_color_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_color_);
  glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(ColoredVertex)),
               verts.data(), GL_STREAM_DRAW);
  glDrawArrays(mode, 0, static_cast<GLsizei>(verts.size()));
  glBindVertexArray(0);
}

void GlRenderer::draw_ribbon(const std::vector<Vec2>& strip,
                             float r, float g, float b,
                             float a_bot, float a_top) {
  if (strip.size() < 4) return;
  std::vector<ColoredVertex> verts;
  verts.reserve(strip.size());
  const float inv_n = 1.0f / static_cast<float>((strip.size() / 2) - 1);
  for (size_t i = 0; i < strip.size(); ++i) {
    const float t = static_cast<float>(i / 2) * inv_n;
    const float a = a_bot + (a_top - a_bot) * t;
    verts.push_back({strip[i].x, strip[i].y, r, g, b, a});
  }
  flush_colored_tris(GL_TRIANGLE_STRIP, verts);
}

void GlRenderer::draw_hud_text(float x, float y, float scale, const char* text,
                               float r, float g, float b, float a) {
  std::vector<ColoredVertex> tris;
  tris.reserve(std::strlen(text) * 20 * 6);
  float cx = x;
  for (const char* p = text; *p; ++p) {
    const Glyph5x7 gl = get_glyph(*p);
    for (int row = 0; row < 7; ++row) {
      const uint8_t bits = gl.rows[row];
      for (int col = 0; col < 5; ++col) {
        if ((bits & (1u << (4 - col))) == 0) continue;
        const float px0 = cx + col * scale;
        const float py0 = y + row * scale;
        const float px1 = px0 + scale;
        const float py1 = py0 + scale;
        tris.push_back({px0, py0, r, g, b, a});
        tris.push_back({px0, py1, r, g, b, a});
        tris.push_back({px1, py0, r, g, b, a});
        tris.push_back({px1, py0, r, g, b, a});
        tris.push_back({px0, py1, r, g, b, a});
        tris.push_back({px1, py1, r, g, b, a});
      }
    }
    cx += 6.0f * scale;
  }
  flush_colored_tris(GL_TRIANGLES, tris);
}

void GlRenderer::clear_screen() {
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDisable(GL_SCISSOR_TEST);
  glViewport(0, 0, fb_w_, fb_h_);
  glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT);
}

void GlRenderer::swap_buffers() {
  eglSwapBuffers(display_, surface_);
}

bool GlRenderer::swap_recording_buffer(int64_t timestamp_ns) {
  if (!eglPresentationTimeANDROID_ || !eglPresentationTimeANDROID_(display_, surface_, timestamp_ns)) return false;
  // Complete the texture read before returning the camera buffer to ImageReader.
  glFinish();
  return eglSwapBuffers(display_, surface_) == EGL_TRUE;
}

void GlRenderer::render_camera_and_lanes(int vx, int vy, int vw, int vh,
                                         const ScreenTransform& st,
                                         const ParsedDrivingOutput& model_out,
                                         bool experimental_mode) {
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glEnable(GL_SCISSOR_TEST);
  // OpenGL viewport & scissor use bottom-left origin; (vx, vy) is top-left origin
  const int gl_y = std::max(0, fb_h_ - (vy + vh));
  glViewport(vx, gl_y, vw, vh);
  glScissor(vx, gl_y, vw, vh);

  // 1) Draw zero-copy camera frame inside the active onroad viewport
  if (cam_egl_img_ != EGL_NO_IMAGE_KHR) {
    glDisable(GL_BLEND);
    glUseProgram(prog_cam_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
    glUniform1i(glGetUniformLocation(prog_cam_, "uCamTex"), 0);
    glUniformMatrix4fv(glGetUniformLocation(prog_cam_, "uTransform"), 1, GL_TRUE, st.gl_frame_mat.v.data());
    glBindVertexArray(vao_quad_);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);
  }

  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Temporarily set fb_w_/fb_h_ to viewport dimensions for flush_colored_tris NDC mapping
  const int saved_w = fb_w_;
  const int saved_h = fb_h_;
  fb_w_ = vw;
  fb_h_ = vh;

  // 2) Stock openpilot driving path (green chill or amber/orange experimental gradient)
  const int path_max_idx = get_path_length_idx(model_out.path, model_out.max_draw_distance);
  const auto path_geom = build_line_ribbon(
      st, model_out.path.x, model_out.path.y, model_out.path.z,
      0.9f, 1.22f, path_max_idx, false);
  if (experimental_mode) {
    draw_ribbon(path_geom.triangle_strip, 1.0f, 0.58f, 0.20f, 0.46f, 0.02f);
  } else {
    draw_ribbon(path_geom.triangle_strip, 0.15f, 0.90f, 0.40f, 0.42f, 0.02f);
  }

  // 3) Stock openpilot 4 lane lines (white, alpha = clamp(prob, 0, 0.7))
  const int lane_max_idx = get_path_length_idx(model_out.lane_lines[0], model_out.max_draw_distance);
  for (int i = 0; i < 4; ++i) {
    const float prob = model_out.lane_line_probs[i];
    const float alpha = std::clamp(prob, 0.0f, 0.7f);
    if (alpha < 0.02f) continue;
    const float half_w = std::max(0.025f * prob, 0.015f);
    const auto geom = build_line_ribbon(
        st, model_out.lane_lines[i].x, model_out.lane_lines[i].y, model_out.lane_lines[i].z,
        half_w, 0.0f, lane_max_idx, true);
    draw_ribbon(geom.triangle_strip, 1.0f, 1.0f, 1.0f, alpha, alpha * 0.7f);
  }

  // 4) Stock openpilot 2 road edges (red, alpha = clamp(1 - std, 0, 1))
  for (int i = 0; i < 2; ++i) {
    const float alpha = std::clamp(1.0f - model_out.road_edge_stds[i], 0.0f, 1.0f);
    if (alpha < 0.02f) continue;
    const auto geom = build_line_ribbon(
        st, model_out.road_edges[i].x, model_out.road_edges[i].y, model_out.road_edges[i].z,
        0.025f, 0.0f, lane_max_idx, true);
    draw_ribbon(geom.triangle_strip, 1.0f, 0.08f, 0.08f, alpha, alpha * 0.7f);
  }

  fb_w_ = saved_w;
  fb_h_ = saved_h;
  glDisable(GL_SCISSOR_TEST);
  glViewport(0, 0, fb_w_, fb_h_);
}

void GlRenderer::render_frame(const ScreenTransform& st,
                              const ParsedDrivingOutput& model_out,
                              const HudMetrics& hud) {
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glViewport(0, 0, fb_w_, fb_h_);
  glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT);

  // 1) Draw zero-copy camera frame
  if (cam_egl_img_ != EGL_NO_IMAGE_KHR) {
    glDisable(GL_BLEND);
    glUseProgram(prog_cam_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
    glUniform1i(glGetUniformLocation(prog_cam_, "uCamTex"), 0);
    glUniformMatrix4fv(glGetUniformLocation(prog_cam_, "uTransform"), 1, GL_TRUE, st.gl_frame_mat.v.data());
    glBindVertexArray(vao_quad_);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);
  }

  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // 2) Stock openpilot driving path (green translucent gradient)
  const int path_max_idx = get_path_length_idx(model_out.path, model_out.max_draw_distance);
  const auto path_geom = build_line_ribbon(
      st, model_out.path.x, model_out.path.y, model_out.path.z,
      0.9f, 1.22f, path_max_idx, false);
  draw_ribbon(path_geom.triangle_strip, 0.15f, 0.90f, 0.40f, 0.42f, 0.02f);

  // 3) Stock openpilot 4 lane lines (white, alpha = clamp(prob, 0, 0.7), width = 0.025 * prob)
  const int lane_max_idx = get_path_length_idx(model_out.lane_lines[0], model_out.max_draw_distance);
  for (int i = 0; i < 4; ++i) {
    const float prob = model_out.lane_line_probs[i];
    const float alpha = std::clamp(prob, 0.0f, 0.7f);
    if (alpha < 0.02f) continue;
    const float half_w = std::max(0.025f * prob, 0.015f);
    const auto geom = build_line_ribbon(
        st, model_out.lane_lines[i].x, model_out.lane_lines[i].y, model_out.lane_lines[i].z,
        half_w, 0.0f, lane_max_idx, true);
    draw_ribbon(geom.triangle_strip, 1.0f, 1.0f, 1.0f, alpha, alpha * 0.7f);
  }

  // 4) Stock openpilot 2 road edges (red, alpha = clamp(1.0 - std, 0, 1))
  for (int i = 0; i < 2; ++i) {
    const float alpha = std::clamp(1.0f - model_out.road_edge_stds[i], 0.0f, 1.0f);
    if (alpha < 0.02f) continue;
    const auto geom = build_line_ribbon(
        st, model_out.road_edges[i].x, model_out.road_edges[i].y, model_out.road_edges[i].z,
        0.025f, 0.0f, lane_max_idx, true);
    draw_ribbon(geom.triangle_strip, 1.0f, 0.08f, 0.08f, alpha, alpha * 0.7f);
  }

  // 5) Lightweight GPU HUD pill (zero Java Views!)
  const float pad = 20.0f;
  const float pill_w = std::min(static_cast<float>(fb_w_) - 2.0f * pad, 1540.0f);
  const float pill_h = 96.0f;
  const std::vector<ColoredVertex> bg_rect = {
      {pad, pad, 0.05f, 0.07f, 0.10f, 0.68f},
      {pad, pad + pill_h, 0.05f, 0.07f, 0.10f, 0.68f},
      {pad + pill_w, pad, 0.05f, 0.07f, 0.10f, 0.68f},
      {pad + pill_w, pad, 0.05f, 0.07f, 0.10f, 0.68f},
      {pad, pad + pill_h, 0.05f, 0.07f, 0.10f, 0.68f},
      {pad + pill_w, pad + pill_h, 0.05f, 0.07f, 0.10f, 0.68f},
  };
  flush_colored_tris(GL_TRIANGLES, bg_rect);

  char line1[160];
  std::snprintf(line1, sizeof(line1),
                "NATIVE C++23 | %.1f FPS | E2E %.1fMS | INF %.1fMS | PRE %.1fMS | GL %.1fMS",
                hud.fps, hud.e2e_ms, hud.inference_ms, hud.preprocess_ms, hud.gl_ms);
  char line2[160];
  std::snprintf(line2, sizeof(line2),
                "CAM %dX%d -> 512X256 | %s | LANES L:%.2f R:%.2f | DROP:%llu",
                hud.cam_w, hud.cam_h, hud.zero_copy_mode,
                hud.lane_probs[1], hud.lane_probs[2],
                static_cast<unsigned long long>(hud.dropped));

  draw_hud_text(pad + 18.0f, pad + 14.0f, 3.2f, line1, 0.35f, 1.0f, 0.55f, 0.96f);
  draw_hud_text(pad + 18.0f, pad + 52.0f, 2.8f, line2, 0.90f, 0.94f, 1.0f, 0.90f);

  eglSwapBuffers(display_, surface_);
}

void GlRenderer::render_camera_only(int vx, int vy, int vw, int vh, const ScreenTransform& st) {
  if (display_ == EGL_NO_DISPLAY || vw <= 0 || vh <= 0) return;
  const int gl_y = std::max(0, fb_h_ - (vy + vh));
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glViewport(vx, gl_y, vw, vh);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_BLEND);

  glUseProgram(prog_cam_);
  glUniformMatrix4fv(glGetUniformLocation(prog_cam_, "uTransform"), 1, GL_TRUE, st.gl_frame_mat.v.data());
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glUniform1i(glGetUniformLocation(prog_cam_, "uCamTex"), 0);
  glBindVertexArray(vao_quad_);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);
  glViewport(0, 0, fb_w_, fb_h_);
}

bool GlRenderer::read_camera_grayscale(int out_w, int out_h, std::vector<uint8_t>& gray_out) {
  if (display_ == EGL_NO_DISPLAY || out_w <= 0 || out_h <= 0) return false;
  if (fbo_gray_ == 0 || gray_fbo_w_ != out_w || gray_fbo_h_ != out_h) {
    if (fbo_gray_) { glDeleteFramebuffers(1, &fbo_gray_); fbo_gray_ = 0; }
    if (tex_gray_) { glDeleteTextures(1, &tex_gray_); tex_gray_ = 0; }
    glGenTextures(1, &tex_gray_);
    glBindTexture(GL_TEXTURE_2D, tex_gray_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, out_w, out_h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glGenFramebuffers(1, &fbo_gray_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_gray_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex_gray_, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
      glBindFramebuffer(GL_FRAMEBUFFER, 0);
      return false;
    }
    gray_fbo_w_ = out_w;
    gray_fbo_h_ = out_h;
  }

  glBindFramebuffer(GL_FRAMEBUFFER, fbo_gray_);
  glViewport(0, 0, out_w, out_h);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_BLEND);

  // Flip Y when rendering into FBO so glReadPixels row 0 corresponds to top of image (y=0)
  static constexpr float kFlipY[16] = {
      1.0f,  0.0f, 0.0f, 0.0f,
      0.0f, -1.0f, 0.0f, 0.0f,
      0.0f,  0.0f, 1.0f, 0.0f,
      0.0f,  0.0f, 0.0f, 1.0f,
  };
  glUseProgram(prog_cam_);
  glUniformMatrix4fv(glGetUniformLocation(prog_cam_, "uTransform"), 1, GL_TRUE, kFlipY);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex_cam_oes_);
  glUniform1i(glGetUniformLocation(prog_cam_, "uCamTex"), 0);
  glBindVertexArray(vao_quad_);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);

  gray_rgba_scratch_.resize(static_cast<size_t>(out_w * out_h * 4));
  glPixelStorei(GL_PACK_ALIGNMENT, 4);
  glReadPixels(0, 0, out_w, out_h, GL_RGBA, GL_UNSIGNED_BYTE, gray_rgba_scratch_.data());
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glViewport(0, 0, fb_w_, fb_h_);

  gray_out.resize(static_cast<size_t>(out_w * out_h));
  const uint8_t* src = gray_rgba_scratch_.data();
  for (int i = 0; i < out_w * out_h; ++i) {
    // Fast BT.601 integer luma: (77*R + 150*G + 29*B) >> 8
    gray_out[i] = static_cast<uint8_t>((77u * src[4 * i] + 150u * src[4 * i + 1] + 29u * src[4 * i + 2]) >> 8);
  }
  return true;
}

void GlRenderer::destroy() {
  release_camera_ahb();

  if (shared_warped_cl_ && cl_ && cl_->api.clReleaseMemObject) {
    cl_->api.clReleaseMemObject(shared_warped_cl_);
    shared_warped_cl_ = nullptr;
  }
  if (display_ != EGL_NO_DISPLAY && context_ != EGL_NO_CONTEXT) {
    eglMakeCurrent(display_, surface_, surface_, context_);
    if (fbo_gray_) { glDeleteFramebuffers(1, &fbo_gray_); fbo_gray_ = 0; }
    if (tex_gray_) { glDeleteTextures(1, &tex_gray_); tex_gray_ = 0; }
    if (fbo_warped_) { glDeleteFramebuffers(1, &fbo_warped_); fbo_warped_ = 0; }
    if (tex_warped_) { glDeleteTextures(1, &tex_warped_); tex_warped_ = 0; }
    if (tex_cam_oes_) { glDeleteTextures(1, &tex_cam_oes_); tex_cam_oes_ = 0; }
    if (vbo_quad_) { glDeleteBuffers(1, &vbo_quad_); vbo_quad_ = 0; }
    if (vao_quad_) { glDeleteVertexArrays(1, &vao_quad_); vao_quad_ = 0; }
    if (vbo_color_) { glDeleteBuffers(1, &vbo_color_); vbo_color_ = 0; }
    if (vao_color_) { glDeleteVertexArrays(1, &vao_color_); vao_color_ = 0; }
    if (prog_cam_) { glDeleteProgram(prog_cam_); prog_cam_ = 0; }
    if (prog_warp_) { glDeleteProgram(prog_warp_); prog_warp_ = 0; }
    if (prog_color_) { glDeleteProgram(prog_color_); prog_color_ = 0; }
    if (shared_warped_egl_img_ != EGL_NO_IMAGE_KHR && eglDestroyImageKHR_) {
      eglDestroyImageKHR_(display_, shared_warped_egl_img_);
      shared_warped_egl_img_ = EGL_NO_IMAGE_KHR;
    }
    eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  }
  if (shared_warped_ahb_) {
    AHardwareBuffer_release(shared_warped_ahb_);
    shared_warped_ahb_ = nullptr;
  }
  if (surface_ != EGL_NO_SURFACE && display_ != EGL_NO_DISPLAY) {
    eglDestroySurface(display_, surface_);
    surface_ = EGL_NO_SURFACE;
  }
  if (context_ != EGL_NO_CONTEXT && display_ != EGL_NO_DISPLAY) {
    eglDestroyContext(display_, context_);
    context_ = EGL_NO_CONTEXT;
  }
  if (display_ != EGL_NO_DISPLAY) {
    // Only release thread-local EGL state; never call eglTerminate() on process-shared EGL_DEFAULT_DISPLAY
    // while sibling threads (ui / modeld) may still be active!
    eglReleaseThread();
    display_ = EGL_NO_DISPLAY;
  }
  is_offscreen_ = false;
  eglPresentationTimeANDROID_ = nullptr;
  cl_ = nullptr;
}

}  // namespace lp
