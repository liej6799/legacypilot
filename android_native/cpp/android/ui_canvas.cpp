#include "ui_canvas.hpp"

#include <android/imagedecoder.h>
#include <android/log.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#define LP_UI_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "LP_UI", __VA_ARGS__)
#define LP_UI_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "LP_UI", __VA_ARGS__)

namespace lp {

namespace {

// Analytical anti-aliased SDF rounded rectangle + gradient + border shader
constexpr const char* kSdfVs = R"GLSL(#version 300 es
layout(location = 0) in vec2 aUnitPos; // [0..1, 0..1]
uniform vec2 uScreen;
uniform vec4 uRect; // x, y, w, h
out vec2 vLocalPx;
out vec2 vUv;
void main() {
  vUv = aUnitPos;
  vLocalPx = aUnitPos * uRect.zw;
  vec2 px = uRect.xy + vLocalPx;
  vec2 ndc = vec2((px.x / uScreen.x) * 2.0 - 1.0, 1.0 - (px.y / uScreen.y) * 2.0);
  gl_Position = vec4(ndc, 0.0, 1.0);
}
)GLSL";

constexpr const char* kSdfFs = R"GLSL(#version 300 es
precision highp float;
in vec2 vLocalPx;
in vec2 vUv;
uniform vec2 uSize;
uniform float uRadius;
uniform float uBorderW;
uniform vec4 uColorA;
uniform vec4 uColorB;
uniform vec4 uBorderColor;
uniform int uHorizontal;
out vec4 fragColor;

float sdRoundBox(vec2 p, vec2 b, float r) {
  vec2 q = abs(p) - b + vec2(r);
  return min(max(q.x, q.y), 0.0) + length(max(q, 0.0)) - r;
}

void main() {
  vec2 halfSize = uSize * 0.5;
  float r = min(uRadius, min(halfSize.x, halfSize.y));
  float d = sdRoundBox(vLocalPx - halfSize, halfSize, r);
  float aa = max(fwidth(d), 0.75);
  float outerAlpha = 1.0 - smoothstep(-aa * 0.5, aa * 0.5, d);
  if (outerAlpha <= 0.001) discard;

  float t = (uHorizontal != 0) ? vUv.x : vUv.y;
  vec4 fillCol = mix(uColorA, uColorB, t);

  if (uBorderW > 0.01 && uBorderColor.a > 0.001) {
    float innerMask = 1.0 - smoothstep(-uBorderW - aa * 0.5, -uBorderW + aa * 0.5, d);
    vec4 col = mix(uBorderColor, fillCol, innerMask);
    fragColor = vec4(col.rgb, col.a * outerAlpha);
  } else {
    fragColor = vec4(fillCol.rgb, fillCol.a * outerAlpha);
  }
}
)GLSL";

// Textured quad shader for PNG icons and baked Inter font glyphs
constexpr const char* kTexVs = R"GLSL(#version 300 es
layout(location = 0) in vec2 aScreenPos;
layout(location = 1) in vec2 aUv;
uniform vec2 uScreen;
out vec2 vUv;
void main() {
  vec2 ndc = vec2((aScreenPos.x / uScreen.x) * 2.0 - 1.0, 1.0 - (aScreenPos.y / uScreen.y) * 2.0);
  gl_Position = vec4(ndc, 0.0, 1.0);
  vUv = aUv;
}
)GLSL";

constexpr const char* kTexFs = R"GLSL(#version 300 es
precision mediump float;
uniform sampler2D uTex;
uniform vec4 uTint;
in vec2 vUv;
out vec4 fragColor;
void main() {
  vec4 s = texture(uTex, vUv);
  fragColor = s * uTint;
}
)GLSL";

GLuint compile_sh(GLenum type, const char* src, std::string* err_out) {
  GLuint sh = glCreateShader(type);
  glShaderSource(sh, 1, &src, nullptr);
  glCompileShader(sh);
  GLint ok = 0;
  glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[512]{};
    glGetShaderInfoLog(sh, sizeof(log), nullptr, log);
    if (err_out) *err_out = std::string("UiCanvas shader compile error: ") + log;
    glDeleteShader(sh);
    return 0;
  }
  return sh;
}

GLuint link_prog(const char* vs_src, const char* fs_src, std::string* err_out) {
  GLuint vs = compile_sh(GL_VERTEX_SHADER, vs_src, err_out);
  if (!vs) return 0;
  GLuint fs = compile_sh(GL_FRAGMENT_SHADER, fs_src, err_out);
  if (!fs) {
    glDeleteShader(vs);
    return 0;
  }
  GLuint p = glCreateProgram();
  glAttachShader(p, vs);
  glAttachShader(p, fs);
  glLinkProgram(p);
  glDeleteShader(vs);
  glDeleteShader(fs);
  GLint ok = 0;
  glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (!ok) {
    char log[512]{};
    glGetProgramInfoLog(p, sizeof(log), nullptr, log);
    if (err_out) *err_out = std::string("UiCanvas link error: ") + log;
    glDeleteProgram(p);
    return 0;
  }
  return p;
}

struct TexVert {
  float x, y, u, v;
};

}  // namespace

bool UiCanvas::init(AAssetManager* mgr, std::string* err_out) {
  destroy();

  prog_sdf_ = link_prog(kSdfVs, kSdfFs, err_out);
  if (!prog_sdf_) return false;
  prog_tex_ = link_prog(kTexVs, kTexFs, err_out);
  if (!prog_tex_) return false;

  static constexpr float kUnitQuad[] = {
      0.0f, 0.0f,
      0.0f, 1.0f,
      1.0f, 0.0f,
      1.0f, 1.0f,
  };
  glGenVertexArrays(1, &vao_quad_);
  glBindVertexArray(vao_quad_);
  glGenBuffers(1, &vbo_quad_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_quad_);
  glBufferData(GL_ARRAY_BUFFER, sizeof(kUnitQuad), kUnitQuad, GL_STATIC_DRAW);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

  glGenVertexArrays(1, &vao_text_);
  glBindVertexArray(vao_text_);
  glGenBuffers(1, &vbo_text_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_text_);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(TexVert), nullptr);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(TexVert), reinterpret_cast<void*>(2 * sizeof(float)));
  glBindVertexArray(0);

  // 1x1 opaque white texture for arbitrary-angle anti-aliased lines
  {
    const uint32_t white_px = 0xFFFFFFFFu;
    GLuint wt = 0;
    glGenTextures(1, &wt);
    glBindTexture(GL_TEXTURE_2D, wt);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, &white_px);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    owned_textures_.push_back(wt);
    tex_white_ = {wt, 1, 1};
  }

  if (mgr) {
    load_font(mgr, "ui/font_inter_bold", font_bold_);
    load_font(mgr, "ui/font_inter_semibold", font_semibold_);
    load_font(mgr, "ui/font_inter_medium", font_medium_);
    load_font(mgr, "ui/font_inter_regular", font_regular_);
    load_font(mgr, "ui/font_inter_light", font_light_);
    load_font(mgr, "ui/font_mono", font_mono_);
  }

  LP_UI_LOGI("UiCanvas initialized (Bold=%d Semi=%d Med=%d Reg=%d Light=%d Mono=%d)",
             font_bold_.valid, font_semibold_.valid, font_medium_.valid,
             font_regular_.valid, font_light_.valid, font_mono_.valid);
  return true;
}

void UiCanvas::destroy() {
  for (GLuint t : owned_textures_) {
    if (t) glDeleteTextures(1, &t);
  }
  owned_textures_.clear();
  if (vbo_quad_) { glDeleteBuffers(1, &vbo_quad_); vbo_quad_ = 0; }
  if (vao_quad_) { glDeleteVertexArrays(1, &vao_quad_); vao_quad_ = 0; }
  if (vbo_text_) { glDeleteBuffers(1, &vbo_text_); vbo_text_ = 0; }
  if (vao_text_) { glDeleteVertexArrays(1, &vao_text_); vao_text_ = 0; }
  if (prog_sdf_) { glDeleteProgram(prog_sdf_); prog_sdf_ = 0; }
  if (prog_tex_) { glDeleteProgram(prog_tex_); prog_tex_ = 0; }
  font_bold_ = {};
  font_semibold_ = {};
  font_medium_ = {};
  font_regular_ = {};
  font_light_ = {};
  font_mono_ = {};
}

UiTexture UiCanvas::load_png_asset(AAssetManager* mgr, const char* asset_path) {
  UiTexture out{};
  if (!mgr || !asset_path) return out;

  AAsset* asset = AAssetManager_open(mgr, asset_path, AASSET_MODE_BUFFER);
  if (!asset) {
    LP_UI_LOGE("Missing UI asset: %s", asset_path);
    return out;
  }

  AImageDecoder* decoder = nullptr;
  const int res = AImageDecoder_createFromAAsset(asset, &decoder);
  if (res != ANDROID_IMAGE_DECODER_SUCCESS || !decoder) {
    LP_UI_LOGE("AImageDecoder failed for %s: %d", asset_path, res);
    AAsset_close(asset);
    return out;
  }

  AImageDecoder_setAndroidBitmapFormat(decoder, ANDROID_BITMAP_FORMAT_RGBA_8888);
  AImageDecoder_setUnpremultipliedRequired(decoder, true);
  const AImageDecoderHeaderInfo* info = AImageDecoder_getHeaderInfo(decoder);
  const int32_t w = AImageDecoderHeaderInfo_getWidth(info);
  const int32_t h = AImageDecoderHeaderInfo_getHeight(info);
  const size_t stride = AImageDecoder_getMinimumStride(decoder);
  std::vector<uint8_t> pixels(stride * static_cast<size_t>(h));
  const int dec_res = AImageDecoder_decodeImage(decoder, pixels.data(), stride, pixels.size());
  AImageDecoder_delete(decoder);
  AAsset_close(asset);

  if (dec_res != ANDROID_IMAGE_DECODER_SUCCESS) {
    LP_UI_LOGE("AImageDecoder_decodeImage failed for %s: %d", asset_path, dec_res);
    return out;
  }

  GLuint tex = 0;
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, static_cast<GLint>(stride / 4));
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  glGenerateMipmap(GL_TEXTURE_2D);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glBindTexture(GL_TEXTURE_2D, 0);

  owned_textures_.push_back(tex);
  out = {tex, w, h};
  return out;
}

bool UiCanvas::load_font(AAssetManager* mgr, const char* base_path, FontAtlas& out) {
  const std::string fnt_path = std::string(base_path) + ".fnt";
  const std::string png_path = std::string(base_path) + ".png";

  AAsset* asset = AAssetManager_open(mgr, fnt_path.c_str(), AASSET_MODE_BUFFER);
  if (!asset) {
    LP_UI_LOGE("Missing font metrics: %s", fnt_path.c_str());
    return false;
  }
  const auto sz = static_cast<size_t>(AAsset_getLength64(asset));
  std::vector<uint8_t> buf(sz);
  AAsset_read(asset, buf.data(), sz);
  AAsset_close(asset);

  const bool is_v2 = (sz >= 28 && std::memcmp(buf.data(), "LPF2", 4) == 0);
  const bool is_v1 = (sz >= 28 && std::memcmp(buf.data(), "LPFN", 4) == 0);
  if (!is_v1 && !is_v2) return false;

  uint32_t atlas_w = 0, atlas_h = 0, count = 0;
  std::memcpy(&atlas_w, buf.data() + 4, 4);
  std::memcpy(&atlas_h, buf.data() + 8, 4);
  std::memcpy(&out.px_size, buf.data() + 12, 4);
  std::memcpy(&out.ascent, buf.data() + 16, 4);
  std::memcpy(&out.line_h, buf.data() + 20, 4);
  std::memcpy(&count, buf.data() + 24, 4);
  const size_t n = std::min<size_t>(count, out.glyphs.size());
  const size_t glyph_end = 28 + n * sizeof(FontGlyph);
  if (glyph_end > sz) return false;
  out.glyph_count = n;
  std::memcpy(out.glyphs.data(), buf.data() + 28, n * sizeof(FontGlyph));

  out.kerning.clear();
  if (is_v2) {
    const size_t k_count = n * n;
    if (glyph_end + k_count * sizeof(float) <= sz) {
      out.kerning.resize(k_count);
      std::memcpy(out.kerning.data(), buf.data() + glyph_end, k_count * sizeof(float));
    }
  }

  out.tex = load_png_asset(mgr, png_path.c_str());
  out.valid = (out.tex.id != 0);
  return out.valid;
}

const FontAtlas& UiCanvas::get_font(FontStyle style) const noexcept {
  switch (style) {
    case FontStyle::InterBold: return font_bold_;
    case FontStyle::InterSemiBold: return font_semibold_;
    case FontStyle::InterMedium: return font_medium_;
    case FontStyle::InterRegular: return font_regular_;
    case FontStyle::InterLight: return font_light_;
    case FontStyle::Mono: return font_mono_;
  }
  return font_regular_;
}

int UiCanvas::glyph_index_for(uint32_t cp) noexcept {
  if (cp >= 32 && cp <= 126) return static_cast<int>(cp - 32);
  if (cp == 0x2013 || cp == 0x2014) return 95;  // en-dash / em-dash
  if (cp == 0x00D7) return 96;                  // multiplication sign '×'
  return 0;  // space
}

void UiCanvas::begin(int screen_w, int screen_h) {
  screen_w_ = std::max(1, screen_w);
  screen_h_ = std::max(1, screen_h);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glDisable(GL_SCISSOR_TEST);
}

void UiCanvas::end() {
  glDisable(GL_SCISSOR_TEST);
}

void UiCanvas::push_clip(const UiRect& r) {
  glEnable(GL_SCISSOR_TEST);
  const GLint sx = static_cast<GLint>(std::floor(r.x));
  const GLint sy = static_cast<GLint>(std::floor(static_cast<float>(screen_h_) - (r.y + r.h)));
  const GLsizei sw = static_cast<GLsizei>(std::ceil(r.w));
  const GLsizei sh = static_cast<GLsizei>(std::ceil(r.h));
  glScissor(std::max(0, sx), std::max(0, sy), std::max(0, sw), std::max(0, sh));
}

void UiCanvas::pop_clip() {
  glDisable(GL_SCISSOR_TEST);
}

void UiCanvas::fill_rect(const UiRect& r, UiColor col) {
  fill_rounded_rect(r, 0.0f, col);
}

void UiCanvas::fill_rounded_rect(const UiRect& r, float radius, UiColor col,
                                 float border_w, UiColor border_col) {
  fill_gradient_rounded_rect(r, radius, col, col, false, border_w, border_col);
}

void UiCanvas::fill_gradient_rounded_rect(const UiRect& r, float radius,
                                          UiColor col_a, UiColor col_b, bool horizontal,
                                          float border_w, UiColor border_col) {
  if (r.w <= 0.0f || r.h <= 0.0f) return;
  glUseProgram(prog_sdf_);
  glUniform2f(glGetUniformLocation(prog_sdf_, "uScreen"), static_cast<float>(screen_w_), static_cast<float>(screen_h_));
  glUniform4f(glGetUniformLocation(prog_sdf_, "uRect"), r.x, r.y, r.w, r.h);
  glUniform2f(glGetUniformLocation(prog_sdf_, "uSize"), r.w, r.h);
  glUniform1f(glGetUniformLocation(prog_sdf_, "uRadius"), radius);
  glUniform1f(glGetUniformLocation(prog_sdf_, "uBorderW"), border_w);
  glUniform4f(glGetUniformLocation(prog_sdf_, "uColorA"), col_a.r, col_a.g, col_a.b, col_a.a);
  glUniform4f(glGetUniformLocation(prog_sdf_, "uColorB"), col_b.r, col_b.g, col_b.b, col_b.a);
  glUniform4f(glGetUniformLocation(prog_sdf_, "uBorderColor"), border_col.r, border_col.g, border_col.b, border_col.a);
  glUniform1i(glGetUniformLocation(prog_sdf_, "uHorizontal"), horizontal ? 1 : 0);

  glBindVertexArray(vao_quad_);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);
}

void UiCanvas::fill_circle(float cx, float cy, float radius, UiColor col,
                           float border_w, UiColor border_col) {
  fill_rounded_rect({cx - radius, cy - radius, radius * 2.0f, radius * 2.0f},
                    radius, col, border_w, border_col);
}

void UiCanvas::draw_line(float x0, float y0, float x1, float y1, float thickness, UiColor col) {
  if (!tex_white_.id || thickness <= 0.0f) return;
  const float dx = x1 - x0;
  const float dy = y1 - y0;
  const float len = std::hypot(dx, dy);
  if (len < 0.5f) return;
  const float nx = (-dy / len) * (thickness * 0.5f);
  const float ny = (dx / len) * (thickness * 0.5f);

  const TexVert verts[4] = {
      {x0 - nx, y0 - ny, 0.5f, 0.5f},
      {x0 + nx, y0 + ny, 0.5f, 0.5f},
      {x1 - nx, y1 - ny, 0.5f, 0.5f},
      {x1 + nx, y1 + ny, 0.5f, 0.5f},
  };

  glUseProgram(prog_tex_);
  glUniform2f(glGetUniformLocation(prog_tex_, "uScreen"), static_cast<float>(screen_w_), static_cast<float>(screen_h_));
  glUniform4f(glGetUniformLocation(prog_tex_, "uTint"), col.r, col.g, col.b, col.a);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, tex_white_.id);
  glUniform1i(glGetUniformLocation(prog_tex_, "uTex"), 0);

  glBindVertexArray(vao_text_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_text_);
  glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_STREAM_DRAW);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);
}

void UiCanvas::draw_texture(const UiTexture& tex, const UiRect& dst, UiColor tint, float rot_rad) {
  if (!tex.id || dst.w <= 0.0f || dst.h <= 0.0f) return;

  const float cx = dst.cx();
  const float cy = dst.cy();
  const float hw = dst.w * 0.5f;
  const float hh = dst.h * 0.5f;
  const float c = std::cos(rot_rad);
  const float s = std::sin(rot_rad);

  auto rot_pt = [&](float lx, float ly) -> std::pair<float, float> {
    return {cx + lx * c - ly * s, cy + lx * s + ly * c};
  };

  auto [x0, y0] = rot_pt(-hw, -hh);
  auto [x1, y1] = rot_pt(-hw,  hh);
  auto [x2, y2] = rot_pt( hw, -hh);
  auto [x3, y3] = rot_pt( hw,  hh);

  const TexVert verts[4] = {
      {x0, y0, 0.0f, 0.0f},
      {x1, y1, 0.0f, 1.0f},
      {x2, y2, 1.0f, 0.0f},
      {x3, y3, 1.0f, 1.0f},
  };

  glUseProgram(prog_tex_);
  glUniform2f(glGetUniformLocation(prog_tex_, "uScreen"), static_cast<float>(screen_w_), static_cast<float>(screen_h_));
  glUniform4f(glGetUniformLocation(prog_tex_, "uTint"), tint.r, tint.g, tint.b, tint.a);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, tex.id);
  glUniform1i(glGetUniformLocation(prog_tex_, "uTex"), 0);

  glBindVertexArray(vao_text_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_text_);
  glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_STREAM_DRAW);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  glBindVertexArray(0);
}

namespace {
// Decode next UTF-8 codepoint (handles ASCII + en-dash U+2013 cleanly)
uint32_t next_utf8(std::string_view sv, size_t& i) noexcept {
  const uint8_t b0 = static_cast<uint8_t>(sv[i++]);
  if (b0 < 0x80) return b0;
  if ((b0 & 0xE0) == 0xC0 && i < sv.size()) {
    const uint8_t b1 = static_cast<uint8_t>(sv[i++]);
    return ((b0 & 0x1Fu) << 6) | (b1 & 0x3Fu);
  }
  if ((b0 & 0xF0) == 0xE0 && i + 1 < sv.size()) {
    const uint8_t b1 = static_cast<uint8_t>(sv[i++]);
    const uint8_t b2 = static_cast<uint8_t>(sv[i++]);
    return ((b0 & 0x0Fu) << 12) | ((b1 & 0x3Fu) << 6) | (b2 & 0x3Fu);
  }
  return ' ';
}
}  // namespace

float UiCanvas::measure_text(FontStyle style, float px_size, std::string_view text) const noexcept {
  const FontAtlas& f = get_font(style);
  if (!f.valid || f.glyph_count == 0) return 0.0f;
  const float scale = px_size / f.px_size;
  const size_t gc = f.glyph_count;
  const bool has_kern = (f.kerning.size() == gc * gc);
  float w = 0.0f;
  int prev_idx = -1;
  size_t i = 0;
  while (i < text.size()) {
    const uint32_t cp = next_utf8(text, i);
    if (cp == '\n') break;
    int idx = glyph_index_for(cp);
    if (static_cast<size_t>(idx) >= gc) idx = 0;
    if (has_kern && prev_idx >= 0) {
      w += f.kerning[static_cast<size_t>(prev_idx) * gc + static_cast<size_t>(idx)] * scale;
    }
    w += f.glyphs[idx].advance * scale;
    prev_idx = idx;
  }
  return w;
}

void UiCanvas::draw_text(FontStyle style, float px_size, float x, float y, std::string_view text,
                         UiColor col, TextAlign align, bool vcenter) {
  const FontAtlas& f = get_font(style);
  if (!f.valid || f.glyph_count == 0 || text.empty()) return;

  const float scale = px_size / f.px_size;
  const size_t gc = f.glyph_count;
  const bool has_kern = (f.kerning.size() == gc * gc);
  const float line_w = measure_text(style, px_size, text);
  float pen_x = x;
  if (align == TextAlign::Center) pen_x -= line_w * 0.5f;
  else if (align == TextAlign::Right) pen_x -= line_w;

  // Top-left Y of glyph box (adjusted if vcenter requested)
  const float pen_y = vcenter ? (y - (f.line_h * scale) * 0.5f) : y;

  std::vector<TexVert> verts;
  verts.reserve(text.size() * 6);

  int prev_idx = -1;
  size_t i = 0;
  while (i < text.size()) {
    const uint32_t cp = next_utf8(text, i);
    if (cp == '\n') break;
    int idx = glyph_index_for(cp);
    if (static_cast<size_t>(idx) >= gc) idx = 0;
    if (has_kern && prev_idx >= 0) {
      pen_x += f.kerning[static_cast<size_t>(prev_idx) * gc + static_cast<size_t>(idx)] * scale;
    }
    const FontGlyph& g = f.glyphs[idx];
    if (g.w > 0.0f && g.h > 0.0f) {
      const float x0 = pen_x + g.xoff * scale;
      const float y0 = pen_y + g.yoff * scale;
      const float x1 = x0 + g.w * scale;
      const float y1 = y0 + g.h * scale;
      verts.push_back({x0, y0, g.u0, g.v0});
      verts.push_back({x0, y1, g.u0, g.v1});
      verts.push_back({x1, y0, g.u1, g.v0});
      verts.push_back({x1, y0, g.u1, g.v0});
      verts.push_back({x0, y1, g.u0, g.v1});
      verts.push_back({x1, y1, g.u1, g.v1});
    }
    pen_x += g.advance * scale;
    prev_idx = idx;
  }

  if (verts.empty()) return;
  glUseProgram(prog_tex_);
  glUniform2f(glGetUniformLocation(prog_tex_, "uScreen"), static_cast<float>(screen_w_), static_cast<float>(screen_h_));
  glUniform4f(glGetUniformLocation(prog_tex_, "uTint"), col.r, col.g, col.b, col.a);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, f.tex.id);
  glUniform1i(glGetUniformLocation(prog_tex_, "uTex"), 0);

  glBindVertexArray(vao_text_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_text_);
  glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(TexVert)), verts.data(), GL_STREAM_DRAW);
  glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(verts.size()));
  glBindVertexArray(0);
}

void UiCanvas::draw_text_in_rect(FontStyle style, float px_size, const UiRect& r, std::string_view text,
                                 UiColor col, TextAlign align) {
  // Split lines on '\n'
  std::vector<std::string_view> lines;
  size_t start = 0;
  while (start <= text.size()) {
    const size_t nl = text.find('\n', start);
    if (nl == std::string_view::npos) {
      lines.push_back(text.substr(start));
      break;
    }
    lines.push_back(text.substr(start, nl - start));
    start = nl + 1;
  }

  const FontAtlas& f = get_font(style);
  const float line_step = (f.valid ? (f.line_h * (px_size / f.px_size)) : px_size) * 1.05f;
  const float total_h = line_step * static_cast<float>(lines.size());
  float cur_y = r.cy() - total_h * 0.5f + line_step * 0.5f;

  float tx = r.cx();
  if (align == TextAlign::Left) tx = r.x;
  else if (align == TextAlign::Right) tx = r.right();

  for (auto ln : lines) {
    draw_text(style, px_size, tx, cur_y, ln, col, align, true);
    cur_y += line_step;
  }
}

}  // namespace lp
