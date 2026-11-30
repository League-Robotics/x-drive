#!/usr/bin/env python3
"""Turn map_grab.py's JSON into a ROS map (name.pgm + name.yaml, the format
nav2's map_server loads) and a PNG to look at.
  uv run --with numpy --with pillow pis/tools/map_save.py map.json pis/slam/maps/NAME
"""
import json
import sys

import numpy as np
from PIL import Image, ImageDraw

m = json.load(open(sys.argv[1]))
name = sys.argv[2]
a = np.array(m['data'], dtype=np.int16).reshape(m['h'], m['w'])[::-1]      # image rows: top first
pgm = np.full(a.shape, 205, np.uint8)
pgm[a == 0] = 254
pgm[a > 50] = 0
Image.fromarray(pgm).save(name + '.pgm')
with open(name + '.yaml', 'w') as f:
    f.write(f"image: {name.split('/')[-1]}.pgm\nmode: trinary\nresolution: {m['res']:.4f}\n"
            f"origin: [{m['origin'][0]:.4f}, {m['origin'][1]:.4f}, 0]\nnegate: 0\n"
            f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")
s = max(1, int(900 / max(a.shape)))
im = Image.fromarray(pgm).convert('RGB').resize((a.shape[1] * s, a.shape[0] * s), Image.NEAREST)
d = ImageDraw.Draw(im)


def px(x, y):
    return (x - m['origin'][0]) / m['res'] * s, (m['h'] - (y - m['origin'][1]) / m['res']) * s


ox, oy = px(0, 0)
d.line([ox - 8, oy, ox + 8, oy], fill=(0, 0, 255))
d.line([ox, oy - 8, ox, oy + 8], fill=(0, 0, 255))
if m.get('pose'):
    x, y, th = m['pose']
    cx, cy = px(x, y)
    r = 0.25 / m['res'] * s
    d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=(255, 0, 0), width=2)
    ex, ey = px(x + 0.4 * np.cos(th), y + 0.4 * np.sin(th))
    d.line([cx, cy, ex, ey], fill=(255, 0, 0), width=3)
im.save(name + '.png')
print(f"{name}: {m['w']} x {m['h']} cells at {m['res']:.3f} m = {m['w'] * m['res']:.1f} x {m['h'] * m['res']:.1f} m, "
      f"free {(a == 0).sum() * m['res'] ** 2:.1f} m2, robot at {m.get('pose') and [round(v, 2) for v in m['pose']]}")
