#pragma once

#include <GLES3/gl32.h>
#include <android/asset_manager.h>

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace lp {

struct UiColor {
  float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;

  static constexpr UiColor rgba8(uint8_t r8, uint8_t g8, uint8_t b8, uint8_t a8 = 255) noexcept {
    return {r8 / 255.0f, g8 / 255.0f, b8 / 255.0f, a8 / 255.0f};
  }
  static constexpr UiColor hex(uint32_t rgb, float alpha = 1.0f) noexcept {
    return {((rgb >> 16) & 0xFF) / 255.0f, ((rgb >> 8) & 0xFF) / 255.0f, (rgb & 0xFF) / 255.0f, alpha};
  }
  constexpr UiColor with_alpha(float na) const noexcept { return {r, g, b, na}; }
};

struct UiRect {
  float x = 0.0f, y = 0.0f, w = 0.0f, h = 0.0f;
  constexpr bool contains(float px, float py) const noexcept {
    return px >= x && px <= (x + w) && py >= y && py <= (y + h);
  }
  constexpr float cx() const noexcept { return x + w * 0.5f; }
  constexpr float cy() const noexcept { return y + h * 0.5f; }
  constexpr float right() const noexcept { return x + w; }
  constexpr float bottom() const noexcept { return y + h; }
};

struct UiTexture {
  GLuint id = 0;
  int w = 0;
  int h = 0;
};

struct FontGlyph {
  float u0, v0, u1, v1;
  float xoff, yoff, w, h, advance;
};

struct FontAtlas {
  UiTexture tex{};
  float px_size = 64.0f;
  float ascent = 60.0f;
  float line_h = 72.0f;
  size_t glyph_count = 0;
  std::array<FontGlyph, 97> glyphs{};
  std::vector<float> kerning;  // glyph_count x glyph_count OpenType GPOS kerning in bake pixels
  bool valid = false;
};

enum class TextAlign { Left, Center, Right };

enum class FontStyle { InterBold, InterSemiBold, InterMedium, InterRegular, InterLight, Mono };

// Pure NDK C++23 OpenGL ES 3.2 2D UI Canvas (ZERO Java Canvas / Paint / Views!).
// Renders analytical SDF anti-aliased rounded rects, gradients, borders, circles,
// rotated PNG icons (decoded via NDK AImageDecoder), and baked Inter / JetBrainsMono fonts.
class UiCanvas {
 public:
  UiCanvas() = default;
  ~UiCanvas() { destroy(); }

  UiCanvas(const UiCanvas&) = delete;
  UiCanvas& operator=(const UiCanvas&) = delete;

  bool init(AAssetManager* mgr, std::string* err_out = nullptr);
  void destroy();

  void begin(int screen_w, int screen_h);
  void end();

  // Clipping in screen pixel coordinates (top-left origin)
  void push_clip(const UiRect& r);
  void pop_clip();

  // Primitives (screen pixels, top-left origin)
  void fill_rect(const UiRect& r, UiColor col);
  void fill_rounded_rect(const UiRect& r, float radius, UiColor col,
                         float border_w = 0.0f, UiColor border_col = {0, 0, 0, 0});
  void fill_gradient_rounded_rect(const UiRect& r, float radius,
                                  UiColor col_a, UiColor col_b, bool horizontal = false,
                                  float border_w = 0.0f, UiColor border_col = {0, 0, 0, 0});
  void fill_circle(float cx, float cy, float radius, UiColor col,
                   float border_w = 0.0f, UiColor border_col = {0, 0, 0, 0});
  void draw_line(float x0, float y0, float x1, float y1, float thickness, UiColor col);

  // Textures / Icons
  UiTexture load_png_asset(AAssetManager* mgr, const char* asset_path);
  void draw_texture(const UiTexture& tex, const UiRect& dst,
                    UiColor tint = {1, 1, 1, 1}, float rot_rad = 0.0f);

  // Real Inter / JetBrainsMono text rendering
  float measure_text(FontStyle style, float px_size, std::string_view text) const noexcept;
  void draw_text(FontStyle style, float px_size, float x, float y, std::string_view text,
                 UiColor col, TextAlign align = TextAlign::Left, bool vcenter = false);
  void draw_text_in_rect(FontStyle style, float px_size, const UiRect& r, std::string_view text,
                         UiColor col, TextAlign align = TextAlign::Center);

 private:
  bool load_font(AAssetManager* mgr, const char* base_path, FontAtlas& out);
  const FontAtlas& get_font(FontStyle style) const noexcept;
  static int glyph_index_for(uint32_t codepoint) noexcept;

  GLuint prog_sdf_ = 0;
  GLuint prog_tex_ = 0;
  GLuint vao_quad_ = 0;
  GLuint vbo_quad_ = 0;
  GLuint vao_text_ = 0;
  GLuint vbo_text_ = 0;

  int screen_w_ = 1;
  int screen_h_ = 1;

  FontAtlas font_bold_{};
  FontAtlas font_semibold_{};
  FontAtlas font_medium_{};
  FontAtlas font_regular_{};
  FontAtlas font_light_{};
  FontAtlas font_mono_{};

  UiTexture tex_white_{};
  std::vector<GLuint> owned_textures_;
};

}  // namespace lp
