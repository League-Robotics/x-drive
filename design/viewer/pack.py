"""Pack the viewer STLs into the HTML template (from the garage 3D Viewer Reference).

Usage: python pack.py <stl dir> <template.html> <out.html> [page.json]

page.json (optional) sets this page's title, sub, variant, groups (the parts panel),
axes and status (HTML); without it the page is the frame mock-up.

Each STL is deduplicated, quantized to a Q mm grid, and embedded as base64 so the
page is a single self-contained file. Each sub-assembly is modelled in its own
piece is exported in place, in robot coordinates, by assembly/frame.scad.
"""
import base64, json, os, struct, sys
import numpy as np

stl_dir, template, out_html = sys.argv[1:4]
Q = 0.02                       # mm per step; int16 then reaches +-655 mm
page = json.load(open(sys.argv[4])) if len(sys.argv) > 4 else {}
Q = page.get('mesh_q', Q)       # a page can set a coarser step (the shop: 0.5 mm, +-16 m)
meshes, lo, hi = {}, [], []
for f in sorted(os.listdir(stl_dir)):
    if not f.endswith('.stl'):
        continue
    b = open(os.path.join(stl_dir, f), 'rb').read()
    n = struct.unpack('<I', b[80:84])[0]
    rec = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    v = np.frombuffer(b[84:84 + n * 50], dtype=rec)['v'].reshape(-1, 3).astype(np.float64)
    q = np.round(v / Q).astype(np.int32)
    if np.abs(q).max() >= 32767:
        sys.exit(f'{f}: coordinates too large for int16 at {Q} mm')
    uniq, inv = np.unique(q, axis=0, return_inverse=True)
    idx = inv.reshape(-1).astype(np.uint16 if len(uniq) < 65536 else np.uint32)
    meshes[f[:-4]] = {'p': base64.b64encode(uniq.astype('<i2').tobytes()).decode(),
                      'i': base64.b64encode(idx.tobytes()).decode(),
                      'w': 2 if idx.dtype == np.uint16 else 4}
    lo.append(v.min(0)); hi.append(v.max(0))
lo, hi = np.min(lo, 0), np.max(hi, 0)
mid = (lo + hi) / 2
title = 'X-Drive frame mock-up'
title = page.get('title', title)
view = {'variant': 'frame', 'title': title,
        'sub': 'goBILDA chassis with its eight bent plates, four TETRIX verticals in beam sockets on the top bent plates, top brackets under the aluminium top plate with its five LEGO plates, shelf brackets carrying a shelf, and the hub, converter, battery holder and power switch.',
        'dims': ' × '.join(f'{d:.0f}' for d in hi - lo) + ' mm overall (W × L × H)',
        'target': [float(mid[0]), float(mid[1]), float(mid[2])],
        'span': float(max(hi - lo)), 'floor': float(lo[2]),
        'cut': {'x': [float(lo[0]), float(hi[0])], 'y': [float(lo[1]), float(hi[1])], 'z': [float(lo[2]), float(hi[2])]}}
view.update(page)
data = 'const MESH_Q=%g;const VIEW=%s;const MESHES=%s;' % (
    Q, json.dumps(view, ensure_ascii=False), json.dumps(meshes, separators=(',', ':')))
html = open(template).read().replace('/*TITLE*/', title).replace('/*DATA*/', data)
open(out_html, 'w').write(html)
print(f'{out_html}: {len(meshes)} pieces, {os.path.getsize(out_html) // 1024} KB')
