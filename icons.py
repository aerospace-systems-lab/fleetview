# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
FleetView's map icons. Each vehicle's numbered pin and heading arrow, in its colour, are drawn when first asked
for (/icon/...). The goto pins, the cross and the browser tab icon are drawn into assets/ the first time
FleetView runs, so no image files need to live in the repo. Run it directly to redraw those: python icons.py
"""
import functools
import io
import os
import re

from flask import Response
from PIL import Image, ImageDraw, ImageFont

MAX_SYSID = 255
PINS = {'redNumberMarkers': (230, 60, 60)}      # goto targets; each vehicle's own pin is drawn in its colour
TAB_ICON = (103, 152, 233)                      # the browser tab's arrow
SCALE = 4                               # draw big, shrink, for smooth edges


def _font(size):
    for name in ('arialbd.ttf', 'DejaVuSans-Bold.ttf', 'Arial Bold.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def pin(number, colour, w=32, h=37):
    """A rounded square with a point at the bottom, the number in white"""
    s = SCALE
    im = Image.new('RGBA', (w * s, h * s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    body = 31 * s
    d.rounded_rectangle([s, s, (w - 1) * s, body], radius=4 * s, fill=colour, outline=(255, 255, 255), width=s)
    d.polygon([((w / 2 - 6) * s, body - s), ((w / 2 + 6) * s, body - s), (w / 2 * s, (h - 1) * s)], fill=colour)
    text = str(number)
    f = _font({1: 18, 2: 16, 3: 12}[len(text)] * s)
    d.text((w / 2 * s, (body + s) / 2), text, font=f, fill='white', anchor='mm')
    return im.resize((w, h), Image.LANCZOS)


def target(number, colour, size=30):
    """A target for a vehicle (add-ons): a white disc ringed in its colour, the number in its colour. Its
    centre is the spot."""
    s = SCALE
    im = Image.new('RGBA', (size * s, size * s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    ring = 4 * s
    d.ellipse([s, s, (size - 1) * s, (size - 1) * s], fill=(255, 255, 255, 235), outline=colour, width=ring)
    text = str(number)
    f = _font({1: 15, 2: 13, 3: 10}[len(text)] * s)
    d.text((size / 2 * s, size / 2 * s), text, font=f, fill=colour, anchor='mm')
    return im.resize((size, size), Image.LANCZOS)


def arrow(colour, size=200):
    """Pointing up (north), with a round-ended shaft and an open head"""
    s = SCALE
    im = Image.new('RGBA', (size * s, size * s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    width, mid = 16 * s, size / 2 * s
    top, bottom, head = 8 * s, (size - 8) * s, 44 * s
    d.line([(mid, top), (mid, bottom)], fill=colour, width=width)
    d.line([(mid - head, top + head), (mid, top), (mid + head, top + head)], fill=colour, width=width, joint='curve')
    for x, y in ((mid, top), (mid, bottom), (mid - head, top + head), (mid + head, top + head)):
        d.ellipse([x - width / 2, y - width / 2, x + width / 2, y + width / 2], fill=colour)
    return im.resize((size, size), Image.LANCZOS)


def cross(size=256, colour=(240, 0, 0)):
    s = SCALE
    im = Image.new('RGBA', (size * s, size * s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    ring, n = 12 * s, size * s
    d.ellipse([ring / 2, ring / 2, n - ring / 2, n - ring / 2], outline=colour, width=ring)
    a, b, width = 0.27 * n, 0.73 * n, 34 * s
    d.line([(a, a), (b, b)], fill=colour, width=width)
    d.line([(a, b), (b, a)], fill=colour, width=width)
    return im.resize((size, size), Image.LANCZOS)


def ensure(folder='assets', force=False):
    """Draw any icons that are missing. Quick when they're all there already."""
    jobs = []
    for name, colour in PINS.items():
        for n in range(MAX_SYSID + 1):
            jobs.append((os.path.join(folder, name, f'number_{n}.png'), lambda n=n, c=colour: pin(n, c)))
    jobs.append((os.path.join(folder, 'cross.png'), cross))
    missing = [(p, make) for p, make in jobs if force or not os.path.exists(p)]
    if not missing:
        return 0
    print(f'Drawing {len(missing)} map icons (first run only)...', flush=True)
    for path, make in missing:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        make().save(path)
    icon = os.path.join(folder, 'favicon.ico')
    if force or not os.path.exists(icon):
        arrow(TAB_ICON, 128).save(icon, sizes=[(16, 16), (32, 32), (64, 64), (128, 128)])
    return len(missing)


if __name__ == '__main__':
    ensure(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assets'), force=True)


# --- in each vehicle's colour, drawn when first asked for -------------------------------------------------
@functools.lru_cache(maxsize=4096)
def _png(kind, colour, n):
    rgb = tuple(int(colour[i:i + 2], 16) for i in (0, 2, 4))
    if kind == 'pin':
        im = pin(n, rgb)
    elif kind == 'target':
        im = target(n, rgb)
    else:   # the arrow a little lighter than the pin, pointing north (n is 0): the browser turns it
        im = _arrow(tuple(round(c + (255 - c) * 0.35) for c in rgb))
    out = io.BytesIO()
    im.save(out, 'PNG')
    return out.getvalue()


@functools.lru_cache(maxsize=64)
def _arrow(rgb):
    """Pointing north from the middle of the image: its base is the image centre, the point that sits on the
    vehicle and that the browser turns it about"""
    a = arrow(rgb)                              # the arrow, the whole height of its square
    im = Image.new('RGBA', (2 * a.width, 2 * a.height), (0, 0, 0, 0))
    im.paste(a, (a.width // 2, 0))              # its base at the centre
    return im


def serve_icon(kind, colour, n):
    if kind not in ('pin', 'target', 'arrow') or not re.fullmatch(r'[0-9a-f]{6}', colour) or not (n == 0 if kind == 'arrow' else 0 <= n <= 255):
        return 'No such icon', 404
    return Response(_png(kind, colour, n), mimetype='image/png', headers={'Cache-Control': 'max-age=86400'})


def add_routes(server):
    """/icon/pin/<rrggbb>/<sysid>.png, /icon/target/<rrggbb>/<sysid>.png and /icon/arrow/<rrggbb>/0.png on the
    page's web server"""
    server.add_url_rule('/icon/<kind>/<colour>/<int:n>.png', 'serve_icon', serve_icon)


def pin_url(colour, sysid):
    return f"/icon/pin/{colour.lstrip('#')}/{sysid}.png"


def target_url(colour, sysid):
    return f"/icon/target/{colour.lstrip('#')}/{sysid}.png"


ARROW_SIZE = 240     # pixels on the map, the arrow's base at the centre


def arrow_url(colour):
    """One arrow per colour, pointing north: the browser turns it to the heading (assets/map.js), so turning
    needs no new picture. ?v=3: browsers may hold older arrows under the plain address."""
    return f"/icon/arrow/{colour.lstrip('#')}/0.png?v=3"
