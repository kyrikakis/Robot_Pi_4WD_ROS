"""Draw Rainbow's web icon (src/rainbow_web/static/icon.svg: four arcs on #111) as PNGs.

Usage: uv run --with pillow python scripts/make_web_icons.py src/rainbow_web/static
"""
import sys
from PIL import Image, ImageDraw
OUT = sys.argv[1]
# (radius, colour) in icon.svg's 64-unit box
ARCS = [(24, '#ff5252'), (18, '#f5b942'), (12, '#3ddc84'), (6, '#4aa3ff')]


def icon(size, scale=1.0, ss=8):
    n = size * ss
    img = Image.new('RGB', (n, n), '#111111')
    d = ImageDraw.Draw(img)
    u = n / 64.0
    cx, cy, w = 32.0, 44.0, 5.0

    # scale about the icon's centre (maskable: keep the arcs in the safe zone)
    def tr(x, y):
        return (32 + (x - 32) * scale) * u, (32 + (y - 32) * scale) * u
    for r, colour in ARCS:
        R = (r + w / 2) * scale
        x0, y0 = tr(cx, cy)
        box = [x0 - R * u, y0 - R * u, x0 + R * u, y0 + R * u]
        d.arc(box, 180, 360, fill=colour, width=max(1, round(w * scale * u)))
    return img.resize((size, size), Image.LANCZOS)


icon(180).save(f'{OUT}/icon-180.png', optimize=True)
icon(192).save(f'{OUT}/icon-192.png', optimize=True)
icon(512).save(f'{OUT}/icon-512.png', optimize=True)
icon(512, scale=0.78).save(f'{OUT}/icon-maskable-512.png', optimize=True)
print('ok')
