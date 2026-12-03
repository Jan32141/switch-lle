#!/usr/bin/env python3
"""Rasterize a monospace TrueType font into lleix's console font
(kernel/font.h): 12x24 cells, 8-bit coverage, ASCII 32..126.

usage: mkfont.py <font.ttf> > kernel/font.h   (needs Pillow)
The checked-in font.h comes from DejaVu Sans Mono (see its license note).
"""
import sys
from PIL import Image, ImageDraw, ImageFont

W, H = 12, 24
font = ImageFont.truetype(sys.argv[1], 20)
asc, desc = font.getmetrics()
top = (H - (asc + desc)) // 2
out = []
for c in range(32, 127):
    img = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(img)
    l, t, r, b = d.textbbox((0, 0), chr(c), font=font)
    d.text(((W - (r - l)) // 2 - l, top), chr(c), fill=255, font=font)
    out.append(bytes(img.getdata()))
print("/* lleix console font: 12x24 cells, 8-bit coverage, ASCII 32..126.")
print(" * Rasterized by tools/mkfont.py from DejaVu Sans Mono. DejaVu fonts are")
print(" * based on Bitstream Vera: free to use, change and redistribute (see")
print(" * https://dejavu-fonts.github.io/License.html). */")
print("#pragma once")
print("#define FONT_W %d" % W)
print("#define FONT_H %d" % H)
print("static const unsigned char font_glyphs[95][%d] = {" % (W * H))
for g in out:
    print("    {" + ",".join(str(b) for b in g) + "},")
print("};")
