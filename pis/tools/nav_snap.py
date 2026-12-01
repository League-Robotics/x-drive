#!/usr/bin/env python3
"""Picture of what the navigator sees right now -> pis/scratch/nav_snap_NAME.png
    uv run --with matplotlib pis/tools/nav_snap.py NAME [--base URL]"""
import io, json, sys, urllib.request
from pathlib import Path
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.image as mpimg
base = 'http://192.168.4.100'
get = lambda u: urllib.request.urlopen(base + u, timeout=5).read()
n = json.loads(get('/api/nav')); x0, x1, y0, y1 = n['extent']
fig, ax = plt.subplots(figsize=(11, 9.5))
ax.imshow(mpimg.imread(io.BytesIO(get('/api/nav/base.png')), format='png'), extent=[x0, x1, y0, y1])
for key, col in (('lidar', '#12a36d'), ('depth', '#a04be0')):
    if n[key]: ax.plot([p[0] for p in n[key]], [p[1] for p in n[key]], 's', ms=3.2, color=col, label=key + ' now')
if n['path']: ax.plot([p[0] for p in n['path']], [p[1] for p in n['path']], color='#0b6', lw=2, label='path')
if n['pose']:
    import math
    x, y, th = n['pose']; ax.add_patch(plt.Circle((x, y), 0.24, fill=False, color='#e0592a', lw=2))
    ax.plot([x, x + 0.35 * math.cos(th)], [y, y + 0.35 * math.sin(th)], color='#e0592a', lw=2)
if n['goal']: ax.plot(*n['goal'], 'o', mfc='none', color='#0b6', ms=12)
if n['block']: ax.plot(n['block'][0], n['block'][1], 'x', color='red', ms=12, mew=3)
ax.set_xlim(-3.4, 2.9); ax.set_ylim(-2.8, 2.6); ax.legend(loc='lower left'); ax.grid(alpha=0.2)
ax.set_title(f"{n['state']} {n['note']}  pose {n['pose']}  room {n['clearance']}")
out = Path(__file__).resolve().parent.parent / 'scratch' / f'nav_snap_{sys.argv[1]}.png'
fig.tight_layout(); fig.savefig(out, dpi=100); print(out)
