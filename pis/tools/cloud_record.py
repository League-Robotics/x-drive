#!/usr/bin/env python3
"""Build one 3D point model of the room from the robot's depth camera while it
drives. Runs on the Mac: asks Golem for point clouds already placed in the
map frame (SLAM's pose at that moment), keeps one averaged point per voxel,
and rewrites the model file every few seconds so the viewer can follow.

    uv run --with numpy pis/tools/cloud_record.py            # until Ctrl-C
    python3 -m http.server 8774 --directory pis/slam/model   # then http://127.0.0.1:8774/

Writes pis/slam/model/data/shop.bin (float32 x,y,z,r,g,b per point) and, at
the end, shop.ply. Things that moved (a person walking by) are removed: a cell
that later frames see straight through is dropped. A frame is skipped while the robot is turning (the pose
and the picture are a little apart in time, which smears a turning view).
Limits: SLAM's pose is 2D, the camera's tilt is an estimate, and depth beyond
--max metres is left out because its error grows with distance.
"""
import argparse
import json
import os
import time
import urllib.request
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent.parent / 'slam' / 'model' / 'data'


def get(url, timeout=5):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read()


def get_cloud(url, timeout=10):
    """(points Nx6 as float64: x, y, z, r, g, b; camera position or None)."""
    with urllib.request.urlopen(url, timeout=timeout) as r:
        raw, cam = r.read(), r.headers.get('X-Camera')
    rec = np.frombuffer(raw, dtype=[('p', '<i2', 3), ('c', 'u1', 3)])
    origin = np.array([float(v) for v in cam.split(',')]) if cam else None
    return np.hstack([rec['p'] / 1000.0, rec['c'] / 255.0]), origin


def drive_in_hand(base):
    try:
        return bool((json.loads(get(base + '/drive/status.json')).get('lift') or {}).get('in_hand'))
    except (OSError, ValueError):
        return False


def vox(xyz, size):
    v = np.floor(xyz / size).astype(np.int64) + 2 ** 15
    return (v[:, 0] << 34) | (v[:, 1] << 17) | v[:, 2]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--voxel', type=float, default=0.025, help='m')
    ap.add_argument('--max', type=float, default=3.0, help='use depth out to this far, m')
    ap.add_argument('--step', type=int, default=2, help='every Nth depth pixel')
    ap.add_argument('--period', type=float, default=0.7, help='s between frames')
    ap.add_argument('--min-seen', type=int, default=2, help='a voxel needs this many hits to be kept in the output')
    ap.add_argument('--keep-transients', action='store_true', help='do not carve free space (keeps people walking by)')
    ap.add_argument('--ray-step', type=int, default=3, help='carve along every Nth point of a frame')
    ap.add_argument('--ray-samples', type=int, default=110, help='samples along each sight line')
    ap.add_argument('--through-ratio', type=float, default=0.5,
                    help='drop a cell seen through more than this many times per time it was seen')
    ap.add_argument('--min-span', type=float, default=6.0, help='a cell must be seen over at least this many seconds')
    ap.add_argument('--fresh', action='store_true', help='start a new model instead of adding to the saved one')
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    state = OUT / 'shop_state.npz'
    keys = np.zeros(0, np.int64); acc = np.zeros((0, 8), np.float64)      # sum xyz, sum rgb, hits, seen-through
    tfirst = np.zeros(0); tlast = np.zeros(0)                             # first and last time each cell was seen
    if state.exists() and not a.fresh:
        z = np.load(state); keys, acc = z['keys'], z['acc']
        if acc.shape[1] == 7:
            acc = np.c_[acc, np.zeros(len(acc))]
        tfirst = z['tfirst'] if 'tfirst' in z else np.zeros(len(keys))
        tlast = z['tlast'] if 'tlast' in z else np.full(len(keys), 1e9)
        print(f'continuing: {len(keys)} voxels')

    def save(final=False):
        # Kept: seen often enough, and not seen through more than a fraction of that.
        # ...and seen over a span of time: what the camera cannot see behind (nothing in range
        # beyond it) cannot be carved, but someone walking past is in any one cell only briefly.
        keep = ((acc[:, 6] >= a.min_seen) & (acc[:, 7] <= a.through_ratio * acc[:, 6])
                & ((tlast - tfirst >= a.min_span) | a.keep_transients))
        pts = (acc[keep, :6] / acc[keep, 6:7]).astype(np.float32)
        tmp = OUT / 'shop.bin.tmp'
        pts.tofile(tmp); os.replace(tmp, OUT / 'shop.bin')
        (OUT / 'shop.json').write_text(json.dumps({'points': int(len(pts)), 'voxel': a.voxel, 'frames': frames, 't': time.time()}))
        if final:
            np.savez(state, keys=keys, acc=acc, tfirst=tfirst, tlast=tlast)
            rgb = (pts[:, 3:] * 255).clip(0, 255).astype(np.uint8)
            rec = np.empty(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
            rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
            rec['r'], rec['g'], rec['b'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
            with open(OUT / 'shop.ply', 'wb') as f:
                f.write((f'ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\nproperty float x\nproperty float y\n'
                         'property float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode())
                rec.tofile(f)
        return len(pts)

    frames, skipped, last_save, epoch = 0, 0, time.time(), None
    try:
        while True:
            t0 = time.time()
            try:
                # The robot was lifted (bench <-> floor) and the map thrown away: the model so far
                # is of another place. Put it aside and start a new one.
                e = json.loads(get(a.base + '/api/state')).get('map_epoch')
                if epoch is not None and e != epoch and len(keys):
                    save(final=True)
                    stamp = time.strftime('%Y%m%d_%H%M%S')
                    for f in ('shop.ply', 'shop_state.npz'):
                        if (OUT / f).exists():
                            os.replace(OUT / f, OUT / f.replace('shop', f'shop_{stamp}_map{epoch}'))
                    print(f'map reset ({epoch} -> {e}): model so far saved as shop_{stamp}_map{epoch}.ply; starting a new one', flush=True)
                    keys = np.zeros(0, np.int64); acc = np.zeros((0, 8), np.float64); frames = 0
                    tfirst = np.zeros(0); tlast = np.zeros(0)
                    save()
                epoch = e
                if drive_in_hand(a.base):
                    time.sleep(a.period); continue
                drive = json.loads(get(a.base + '/drive/status.json'))
                if abs(drive['vel'][2]) > 0.15:
                    skipped += 1
                else:
                    p, origin = get_cloud(f'{a.base}/api/cloud.bin?frame=map&fmt=packed&step={a.step}&max={a.max * 1000:.0f}')
                    if len(p):
                        k = vox(p[:, :3], a.voxel)
                        # Transients (someone walking through): if this frame sees THROUGH a cell that
                        # holds points from before, whatever was there has gone. Walk along a sample of
                        # this frame's sight lines, stopping short of each point, and count a miss
                        # against every recorded cell passed through (but not cells hit this frame).
                        if origin is not None and len(keys) and not a.keep_transients:
                            rays = p[::a.ray_step, :3]
                            seen_through = []
                            for f in np.linspace(0.12, 0.90, a.ray_samples):
                                seen_through.append(vox(origin + f * (rays - origin), a.voxel))
                            st = np.setdiff1d(np.unique(np.concatenate(seen_through)), k, assume_unique=False)
                            i = np.searchsorted(keys, st)
                            ok = (i < len(keys))
                            i = i[ok][keys[i[ok]] == st[ok]]
                            acc[i, 7] += 1
                        now = time.time()
                        allk = np.concatenate([keys, k])
                        alla = np.vstack([acc, np.c_[p, np.ones(len(p)), np.zeros(len(p))]])
                        allf = np.concatenate([tfirst, np.full(len(p), now)])
                        alll = np.concatenate([tlast, np.full(len(p), now)])
                        keys, inv = np.unique(allk, return_inverse=True)
                        acc = np.zeros((len(keys), 8)); np.add.at(acc, inv, alla)
                        tfirst = np.full(len(keys), np.inf); np.minimum.at(tfirst, inv, allf)
                        tlast = np.zeros(len(keys)); np.maximum.at(tlast, inv, alll)
                        frames += 1
            except (OSError, ValueError) as exc:
                print('  (no data:', exc, ')')
            if time.time() - last_save > 8:
                n = save(); last_save = time.time()
                print(f'{frames} frames ({skipped} skipped while turning), {n} points', flush=True)
            time.sleep(max(0.0, a.period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        print('saved', save(final=True), 'points to', OUT / 'shop.ply')


if __name__ == '__main__':
    main()
