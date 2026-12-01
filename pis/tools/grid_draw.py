#!/usr/bin/env python3
"""Hand-drawn boundaries for the shop map.

  export   pis/slam/gridmap/draw_on_me.png : the lidar count grid as a picture to draw on, with
           four coloured registration squares in the margin at known shop positions.
  import   IMAGE : read a drawn-on copy back. The squares give pixel -> shop coordinates (so the
           picture may have been resized, cropped to keep the squares, or re-saved), and whatever
           was drawn in a colour that is not in the export becomes a mask on the 1 cm shop grid.

    uv run --with numpy --with scipy --with pillow --with zarr pis/tools/grid_draw.py export
    uv run --with numpy --with scipy --with pillow --with zarr pis/tools/grid_draw.py import drawn.png

How to draw: any strongly coloured paint (red, green, orange...), NOT magenta, cyan, yellow or pure
blue (those are the registration squares). Either fill the area the robot may drive in, or draw a
closed outline round it: an outline is filled in on import. Several colours are kept apart, one
mask per colour. Leave the four squares visible.

Shop frame: origin under the floor camera, x east, y north, metres. North is up in the picture.
"""
import argparse
import colorsys
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

ROOT = Path(__file__).resolve().parent.parent
STORE = ROOT / 'slam' / 'gridmap'
PX_PER_M = 200                      # 0.5 cm a pixel
MARGIN = 70
MARKS = {'magenta': (255, 0, 255), 'cyan': (0, 255, 255), 'yellow': (255, 255, 0), 'blue': (0, 0, 255)}


def export():
    import zarr
    root = zarr.open_group(str(STORE / 'shop.zarr'), mode='r')
    hit, passed = root['lidar_hit'][...], root['lidar_pass'][...]
    ext = dict(root.attrs)['extent']
    (x0, x1), (y0, y1) = ext['x'], ext['y']
    img = np.full(hit.shape + (3,), 150, np.uint8)
    img[passed > 0] = 255
    h = np.clip(np.log1p(hit.astype(np.float32)) / np.log(60.0), 0, 1)
    solid = hit > 0
    img[solid] = np.stack([(1 - h[solid]) * 150, (1 - h[solid]) * 150, (1 - h[solid]) * 150], -1)      # greys only: no colour
    W, H = int(round((x1 - x0) * PX_PER_M)), int(round((y1 - y0) * PX_PER_M))
    body = Image.fromarray(img[::-1]).resize((W, H), Image.NEAREST)
    im = Image.new('RGB', (W + 2 * MARGIN, H + 2 * MARGIN), (255, 255, 255))
    im.paste(body, (MARGIN, MARGIN))
    d = ImageDraw.Draw(im)
    px = lambda x, y: (MARGIN + (x - x0) * PX_PER_M, MARGIN + (y1 - y) * PX_PER_M)
    for xm in range(int(np.ceil(x0)), int(np.floor(x1)) + 1):                 # a tick and a number every metre, in the margin
        u, _ = px(xm, 0)
        d.line([(u, MARGIN - 8), (u, MARGIN)], fill=(90, 90, 90)); d.line([(u, MARGIN + H), (u, MARGIN + H + 8)], fill=(90, 90, 90))
        d.text((u - 6, MARGIN + H + 12), f'{xm:+d}', fill=(60, 60, 60))
    for ym in range(int(np.ceil(y0)), int(np.floor(y1)) + 1):
        _, v = px(0, ym)
        d.line([(MARGIN - 8, v), (MARGIN, v)], fill=(90, 90, 90)); d.line([(MARGIN + W, v), (MARGIN + W + 8, v)], fill=(90, 90, 90))
        d.text((MARGIN - 34, v - 5), f'{ym:+d}', fill=(60, 60, 60))
    d.text((MARGIN + W / 2 - 40, 8), 'NORTH  (metres, origin under the floor camera)', fill=(40, 40, 40))
    d.text((MARGIN + W / 2 - 16, MARGIN + H + 34), 'SOUTH', fill=(40, 40, 40))
    d.text((6, MARGIN + H / 2), 'WEST', fill=(40, 40, 40)); d.text((MARGIN + W + 30, MARGIN + H / 2), 'EAST', fill=(40, 40, 40))
    u, v = px(0, 0)
    d.line([(u - 9, v), (u + 9, v)], fill=(120, 120, 120)); d.line([(u, v - 9), (u, v + 9)], fill=(120, 120, 120))   # the origin, a small grey cross
    half = 14
    marks = {}
    for name, (cx, cy) in {'magenta': (MARGIN / 2, MARGIN / 2), 'cyan': (MARGIN + W + MARGIN / 2, MARGIN / 2),
                           'yellow': (MARGIN / 2, MARGIN + H + MARGIN / 2), 'blue': (MARGIN + W + MARGIN / 2, MARGIN + H + MARGIN / 2)}.items():
        d.rectangle([cx - half, cy - half, cx + half, cy + half], fill=MARKS[name])
        marks[name] = {'pixel': [cx, cy], 'shop': [x0 + (cx - MARGIN) / PX_PER_M, y1 - (cy - MARGIN) / PX_PER_M]}
    out = STORE / 'draw_on_me.png'
    im.save(out)
    (STORE / 'draw_on_me.json').write_text(json.dumps({'marks': marks, 'px_per_m': PX_PER_M, 'extent': ext,
                                                       'grid_shape_yx': list(hit.shape), 'grid_res_m': dict(root.attrs)['lidar_res_m']}, indent=1))
    print(f'wrote {out} ({im.size[0]} x {im.size[1]} px, {100 / PX_PER_M:.1f} cm a pixel) and draw_on_me.json')


def find_marks(a):
    """Centre of each registration square, by colour."""
    r, g, b = a[..., 0].astype(int), a[..., 1].astype(int), a[..., 2].astype(int)
    hi, lo = 170, 95
    masks = {'magenta': (r > hi) & (b > hi) & (g < lo), 'cyan': (g > hi) & (b > hi) & (r < lo),
             'yellow': (r > hi) & (g > hi) & (b < lo), 'blue': (b > hi) & (r < lo) & (g < lo)}
    out = {}
    for name, m in masks.items():
        lab, n = ndimage.label(m)
        if not n:
            continue
        k = int(np.argmax(np.bincount(lab.ravel())[1:])) + 1
        if (lab == k).sum() < 30:
            continue
        cy, cx = ndimage.center_of_mass(lab == k)
        out[name] = (cx, cy)
    return out, np.any(list(masks.values()), axis=0)


def imp(path, name):
    meta = json.loads((STORE / 'draw_on_me.json').read_text())
    a = np.asarray(Image.open(path).convert('RGB'))
    found, mark_px = find_marks(a)
    if len(found) < 3:
        sys.exit(f'only found {len(found)} of the 4 registration squares ({", ".join(found)}): keep them in the picture')
    src = np.array([found[k] for k in found])
    dst = np.array([meta['marks'][k]['shop'] for k in found])
    A = np.c_[src, np.ones(len(src))]
    M, *_ = np.linalg.lstsq(A, dst, rcond=None)                               # pixel (x, y, 1) -> shop (x, y)
    err = np.abs(A @ M - dst).max()
    scale = np.hypot(*M[0])
    print(f'{len(found)} registration squares found; {scale * 100:.2f} cm a pixel; worst mismatch {err * 100:.1f} cm')
    # What was drawn: strongly coloured pixels that are not the squares.
    mx, mn = a.max(-1).astype(int), a.min(-1).astype(int)
    drawn = (mx - mn > 90) & (mx > 110) & ~ndimage.binary_dilation(mark_px, iterations=3)
    if drawn.sum() < 50:
        sys.exit('nothing drawn found (looked for strongly coloured paint)')
    hue = np.array([colorsys.rgb_to_hsv(*(p / 255.0))[0] for p in a[drawn][::max(1, drawn.sum() // 20000)]])
    hist = np.bincount((hue * 12).astype(int) % 12, minlength=12)
    names = ['red', 'orange', 'yellow', 'yellow-green', 'green', 'spring green', 'cyan', 'azure', 'blue', 'violet', 'magenta', 'rose']
    yy, xx = np.nonzero(drawn)
    hue_all = np.zeros(len(yy), int)
    px = a[yy, xx].astype(float) / 255.0
    mxv, mnv = px.max(1), px.min(1)
    rng = np.maximum(mxv - mnv, 1e-6)
    hh = np.where(mxv == px[:, 0], ((px[:, 1] - px[:, 2]) / rng) % 6, np.where(mxv == px[:, 1], (px[:, 2] - px[:, 0]) / rng + 2, (px[:, 0] - px[:, 1]) / rng + 4)) / 6.0
    hue_all = (np.round(hh * 12).astype(int)) % 12
    gshape = tuple(meta['grid_shape_yx']); res = meta['grid_res_m']
    (x0, x1), (y0, y1) = meta['extent']['x'], meta['extent']['y']
    Minv, *_ = np.linalg.lstsq(np.c_[dst, np.ones(len(dst))], src, rcond=None)   # shop (x, y, 1) -> pixel
    gy, gx = np.mgrid[0:gshape[0], 0:gshape[1]]
    sx, sy = x0 + (gx + 0.5) * res, y0 + (gy + 0.5) * res
    pu = (np.c_[sx.ravel(), sy.ravel(), np.ones(sx.size)] @ Minv)
    ui, vi = np.round(pu[:, 0]).astype(int), np.round(pu[:, 1]).astype(int)
    inside = (ui >= 0) & (ui < a.shape[1]) & (vi >= 0) & (vi < a.shape[0])
    result = {}
    for k in np.argsort(-np.bincount(hue_all, minlength=12)):
        n = int((hue_all == k).sum())
        if n < max(50, 0.02 * len(hue_all)):
            continue
        m = np.zeros(a.shape[:2], bool)
        m[yy[hue_all == k], xx[hue_all == k]] = True
        m = ndimage.binary_closing(m, iterations=2)
        filled = ndimage.binary_fill_holes(m)
        kind = 'outline, filled in' if filled.sum() > 1.5 * m.sum() else 'filled area'
        g = np.zeros(gshape, bool)
        g.ravel()[inside] = filled[vi[inside], ui[inside]]
        result[names[k]] = g
        print(f'  {names[k]}: {kind}, {g.sum() * res * res:.1f} m2 on the grid')
    out = STORE / 'drawn'
    out.mkdir(exist_ok=True)
    np.savez_compressed(out / f'{name}.npz', **{k.replace(' ', '_').replace('-', '_'): v for k, v in result.items()},
                        extent=np.array([x0, x1, y0, y1]), res=res)
    # Check picture: the grid with each mask tinted.
    import zarr
    root = zarr.open_group(str(STORE / 'shop.zarr'), mode='r')
    hit, passed = root['lidar_hit'][...], root['lidar_pass'][...]
    vis = np.full(gshape + (3,), 150, np.float32); vis[passed > 0] = 255; vis[hit > 0] = 30
    tints = [(60, 200, 90), (235, 104, 52), (42, 120, 214), (237, 161, 0)]
    for (cname, g), t in zip(result.items(), tints):
        vis[g] = vis[g] * 0.55 + np.array(t) * 0.45
    Image.fromarray(vis[::-1].astype(np.uint8)).save(ROOT / 'scratch' / f'drawn_{name}.png')
    print(f'wrote {out / (name + ".npz")} (one mask per colour, on the 1 cm shop grid) and pis/scratch/drawn_{name}.png to check')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=('export', 'import'))
    ap.add_argument('image', nargs='?')
    ap.add_argument('--name', default='allowed')
    a = ap.parse_args()
    export() if a.what == 'export' else imp(a.image, a.name)
