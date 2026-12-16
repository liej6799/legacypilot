#!/usr/bin/env python3
"""
Prepares stock openpilot UI assets for the native Android NDK GLES 3.2 UI:
  1. Copies real stock PNG icons from selfdrive/assets/ into app/src/main/assets/ui/
  2. Bakes crisp anti-aliased RGBA font atlas PNGs + binary metric + 96x96 FreeType kerning
     tables directly from ALL stock Inter weights (Bold, SemiBold, Medium, Regular, Light)
     and JetBrainsMono-Medium TTFs so Android NDK renders pixel-faithful Inter typography
     via OpenGL ES 3.2 trilinear mipmaps with ZERO Java/FreeType runtime deps!
"""

import pathlib
import shutil
import struct
import uharfbuzz as hb
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SRC_ASSETS = REPO_ROOT / "selfdrive/assets"
OUT_UI = REPO_ROOT / "android_native/app/app/src/main/assets/ui"

STOCK_ICONS = [
    ("img_spinner_comma.png", "img_spinner_comma.png"),
    ("img_spinner_track.png", "img_spinner_track.png"),
    ("images/button_settings.png", "button_settings.png"),
    ("images/button_home.png", "button_home.png"),
    ("images/button_flag.png", "button_flag.png"),
    ("img_chffr_wheel.png", "img_chffr_wheel.png"),
    ("img_driver_face.png", "img_driver_face.png"),
    ("offroad/icon_openpilot.png", "icon_openpilot.png"),
    ("offroad/icon_openpilot_mirrored.png", "icon_openpilot_mirrored.png"),
    ("offroad/icon_metric.png", "icon_metric.png"),
    ("offroad/icon_road.png", "icon_road.png"),
    ("offroad/icon_settings.png", "icon_settings.png"),
    ("offroad/icon_ai.png", "icon_ai.png"),
    ("offroad/icon_warning.png", "icon_warning.png"),
]

# Native bake sizes chosen so large 176px*1.13=199px speed digits need ZERO upscaling
# and trilinear mipmaps keep all smaller text silky-smooth and full-weight.
STOCK_FONTS = [
    ("fonts/Inter-Bold.ttf", "font_inter_bold", 200, 2048),
    ("fonts/Inter-SemiBold.ttf", "font_inter_semibold", 88, 1024),
    ("fonts/Inter-Medium.ttf", "font_inter_medium", 84, 1024),
    ("fonts/Inter-Regular.ttf", "font_inter_regular", 76, 1024),
    ("fonts/Inter-Light.ttf", "font_inter_light", 64, 1024),
    ("fonts/JetBrainsMono-Medium.ttf", "font_mono", 64, 1024),
]


def bake_font(ttf_path: pathlib.Path, out_base: pathlib.Path, px_size: int, atlas_w: int) -> None:
  font = ImageFont.truetype(str(ttf_path), px_size)
  ascent, descent = font.getmetrics()
  line_h = ascent + descent

  # ASCII 32..126 + en-dash (U+2013) at 95 + multiplication sign '×' (U+00D7) at 96
  chars = [chr(c) for c in range(32, 127)] + ["\u2013", "\u00d7"]
  pad = 12  # generous padding prevents mipmap bleeding between neighbor glyphs

  glyphs = []
  advances = []
  x, y, row_h = pad, pad, 0
  for idx, ch in enumerate(chars):
    code = 32 + idx
    bbox = font.getbbox(ch)
    adv = float(font.getlength(ch))
    advances.append(adv)
    if bbox is None:
      gw, gh, bx0, by0 = 0, 0, 0, 0
    else:
      bx0, by0, bx1, by1 = bbox
      gw, gh = max(0, bx1 - bx0), max(0, by1 - by0)

    if x + gw + pad > atlas_w:
      x = pad
      y += row_h + pad
      row_h = 0

    glyphs.append((code, ch, x, y, gw, gh, bx0, by0, adv))
    x += gw + pad
    row_h = max(row_h, gh)

  atlas_h = 1
  while atlas_h < y + row_h + pad:
    atlas_h *= 2

  alpha_img = Image.new("L", (atlas_w, atlas_h), 0)
  draw = ImageDraw.Draw(alpha_img)
  for code, ch, gx, gy, gw, gh, bx0, by0, adv in glyphs:
    if gw > 0 and gh > 0:
      draw.text((gx - bx0, gy - by0), ch, fill=255, font=font)

  rgba_img = Image.new("RGBA", (atlas_w, atlas_h), (255, 255, 255, 0))
  rgba_img.putalpha(alpha_img)
  png_path = out_base.with_suffix(".png")
  rgba_img.save(png_path, optimize=True)

  # Extract exact OpenType GPOS kerning matrix via HarfBuzz (same text shaper as Qt!)
  blob = hb.Blob.from_file_path(str(ttf_path))
  face = hb.Face(blob)
  hb_font = hb.Font(face)
  upem = face.upem
  px_per_unit = float(px_size) / float(upem)

  def hb_pair_kern_px(c1: str, c2: str) -> float:
    buf = hb.Buffer()
    buf.add_str(c1 + c2)
    buf.guess_segment_properties()
    hb.shape(hb_font, buf, {"kern": True, "liga": False, "clig": False})
    pos = buf.glyph_positions
    if len(pos) != 2:
      return 0.0
    # Compare shaped advance of glyph 0 vs unkerned single-glyph advance
    buf1 = hb.Buffer()
    buf1.add_str(c1)
    buf1.guess_segment_properties()
    hb.shape(hb_font, buf1, {"kern": False, "liga": False, "clig": False})
    base_adv = buf1.glyph_positions[0].x_advance
    return (pos[0].x_advance - base_adv) * px_per_unit

  # Cache unkerned single-glyph advances once for speed
  single_adv = []
  for ch in chars:
    b1 = hb.Buffer()
    b1.add_str(ch)
    b1.guess_segment_properties()
    hb.shape(hb_font, b1, {"kern": False, "liga": False, "clig": False})
    single_adv.append(b1.glyph_positions[0].x_advance if b1.glyph_positions else 0)

  n = len(chars)
  kern = []
  for i in range(n):
    c1 = chars[i]
    base_a1 = single_adv[i]
    for j in range(n):
      c2 = chars[j]
      buf = hb.Buffer()
      buf.add_str(c1 + c2)
      buf.guess_segment_properties()
      hb.shape(hb_font, buf, {"kern": True, "liga": False, "clig": False})
      pos = buf.glyph_positions
      k = 0.0
      if len(pos) == 2:
        k = (pos[0].x_advance - base_a1) * px_per_unit
        if abs(k) < 0.05:
          k = 0.0
      kern.append(k)

  # Binary format v2 ("LPF2"):
  #   Header: <4sIIfffI (magic="LPF2", atlas_w, atlas_h, px_size, ascent, line_h, count)
  #   Glyphs: count * <9f (u0, v0, u1, v1, xoff, yoff, w, h, advance)
  #   Kerning: (count * count) * <f
  fnt_path = out_base.with_suffix(".fnt")
  with open(fnt_path, "wb") as f:
    f.write(struct.pack("<4sIIfffI", b"LPF2", atlas_w, atlas_h, float(px_size), float(ascent), float(line_h), n))
    for code, ch, gx, gy, gw, gh, bx0, by0, adv in glyphs:
      u0 = gx / atlas_w
      v0 = gy / atlas_h
      u1 = (gx + gw) / atlas_w
      v1 = (gy + gh) / atlas_h
      f.write(struct.pack("<fffffffff", u0, v0, u1, v1, float(bx0), float(by0), float(gw), float(gh), float(adv)))
    f.write(struct.pack(f"<{len(kern)}f", *kern))

  nz_kern = sum(1 for v in kern if v != 0.0)
  print(f"  Baked {out_base.name}: {atlas_w}x{atlas_h} ({png_path.stat().st_size // 1024} KB), px={px_size}, kern_pairs={nz_kern}")


def main() -> None:
  OUT_UI.mkdir(parents=True, exist_ok=True)
  print("Copying stock openpilot PNG icons...")
  for rel_src, dst_name in STOCK_ICONS:
    shutil.copy2(SRC_ASSETS / rel_src, OUT_UI / dst_name)

  print("Baking ALL stock Inter weights + JetBrainsMono with FreeType kerning...")
  for rel_ttf, out_name, px, aw in STOCK_FONTS:
    bake_font(SRC_ASSETS / rel_ttf, OUT_UI / out_name, px, aw)

  print("Done baking stock UI assets.")


if __name__ == "__main__":
  main()
