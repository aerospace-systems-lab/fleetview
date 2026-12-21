# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Draws FleetView's map icons the first time it runs, so no image files need to live in the repo:
numbered pins for each vehicle (blue, green, red), heading arrows at every whole degree, a cross
and the browser tab icon. Run it directly to redraw them all: python markers.py
"""
import os

from PIL import Image, ImageDraw, ImageFont

MAX_SYSID = 255
PINS = {'blueNumberMarkers': (9, 0, 255), 'greenNumberMarkers': (0, 205, 21), 'redNumberMarkers': (230, 60, 60)}
ARROWS = {'bluearrow': (103, 152, 233), 'redarrow': (255, 0, 0)}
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
    for name, colour in ARROWS.items():
        jobs.append((os.path.join(folder, f'{name}.png'), lambda c=colour: arrow(c)))
        for deg in range(360):
            # Turned clockwise, like a compass heading
            jobs.append((os.path.join(folder, f'{name}_rotated', f'{name}_{deg:03d}.png'),
                         lambda c=colour, deg=deg: arrow(c).rotate(-deg, resample=Image.BICUBIC)))
    jobs.append((os.path.join(folder, 'cross.png'), cross))
    missing = [(p, make) for p, make in jobs if force or not os.path.exists(p)]
    if not missing:
        return 0
    print(f'Drawing {len(missing)} map icons (first run only)...', flush=True)
    arrows = {}
    for path, make in missing:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        key = os.path.basename(os.path.dirname(path))
        if key.endswith('_rotated'):            # draw each arrow once, then turn it
            base = arrows.setdefault(key, arrow(ARROWS[key[:-len('_rotated')]]))
            deg = int(os.path.basename(path)[-7:-4])
            base.rotate(-deg, resample=Image.BICUBIC).save(path)
        else:
            make().save(path)
    icon = os.path.join(folder, 'favicon.ico')
    if force or not os.path.exists(icon):
        arrow(ARROWS['bluearrow'], 128).save(icon, sizes=[(16, 16), (32, 32), (64, 64), (128, 128)])
    return len(missing)


if __name__ == '__main__':
    ensure(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assets'), force=True)
