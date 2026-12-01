#!/usr/bin/env python3
"""Copy the robot's count grids off the robot into a Zarr store on this
machine, and draw quick-look pictures of them.

    uv run --with numpy --with zarr --with pillow pis/tools/grid_sync.py

Store: pis/slam/gridmap/shop.zarr
  lidar_hit   uint32 [y, x]     1 cm cells: lidar returns counted in each cell
  lidar_pass  uint32 [y, x]     lidar beams that passed through each cell
  depth_hit   uint16 [z, y, x]  2 cm voxels: depth-camera points counted in each
with the frame, extent and resolutions as attributes (shop frame: origin
under the floor camera, x east, y north, z up). The robot holds running
totals, so each sync replaces the arrays. A dated copy of what was fetched is
also kept in pis/slam/gridmap/snapshots/ (compressed, a few MB each).
Pictures: pis/scratch/grid_lidar.png, grid_depth_top.png, grid_depth_side.png.
"""
import argparse
import io
import json
import time
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
STORE = ROOT / 'slam' / 'gridmap'


def get(url, timeout=30):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read()


def sync(base='http://192.168.4.100', pictures=True, quiet=False):
    import zarr
    info = json.loads(get(base + '/api/grid/info'))
    raw_l, raw_d = get(base + '/api/grid/lidar.npz'), get(base + '/api/grid/depth.npz', timeout=90)
    zl, zd = np.load(io.BytesIO(raw_l)), np.load(io.BytesIO(raw_d))
    shape3 = tuple(int(v) for v in zd['shape'])
    depth = np.zeros(shape3, np.uint16)
    depth.ravel()[zd['index']] = zd['count']
    STORE.mkdir(parents=True, exist_ok=True)
    snap = STORE / 'snapshots'
    snap.mkdir(exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    (snap / f'{stamp}_lidar.npz').write_bytes(raw_l)
    (snap / f'{stamp}_depth.npz').write_bytes(raw_d)
    (snap / f'{stamp}_info.json').write_text(json.dumps(info))
    root = zarr.open_group(str(STORE / 'shop.zarr'), mode='a')
    for name, arr, chunks in (('lidar_hit', zl['hit'], (190, 200)), ('lidar_pass', zl['passed'], (190, 200)), ('depth_hit', depth, (26, 76, 80))):
        try:
            z = root.create_array(name=name, shape=arr.shape, dtype=arr.dtype, chunks=chunks, overwrite=True)       # zarr 3
        except AttributeError:
            z = root.create_dataset(name, shape=arr.shape, dtype=arr.dtype, chunks=chunks, overwrite=True)        # zarr 2
        z[...] = arr
    root.attrs.update({'frame': info['frame'], 'extent': info['extent'], 'lidar_res_m': info['lidar']['res'],
                       'depth_res_m': info['depth']['res'], 'axes': {'lidar': ['y', 'x'], 'depth': ['z', 'y', 'x']},
                       'anchor': info['anchor'], 'stats': info['stats'], 'synced': stamp})
    if not quiet:
        print(f'synced {stamp}: lidar {info["lidar"]["cells_hit"]:,} cells hit ({info["stats"]["scans"]:,} sweeps), '
              f'depth {info["depth"]["voxels_hit"]:,} voxels ({info["stats"]["depth_frames"]:,} frames); '
              f'{(len(raw_l) + len(raw_d)) / 1e6:.1f} MB fetched', flush=True)
    if pictures:
        draw(zl['hit'], zl['passed'], depth, info)
    return info


def draw(hit, passed, depth, info):
    """North up, east right (the frame's own orientation)."""
    from PIL import Image
    out = ROOT / 'scratch'
    out.mkdir(exist_ok=True)
    img = np.full(hit.shape + (3,), 150, np.uint8)                   # never seen: grey
    img[passed > 0] = 255                                             # a beam went through: open
    h = np.clip(np.log1p(hit.astype(np.float32)) / np.log(60.0), 0, 1)
    solid = hit > 0
    img[solid] = np.stack([(1 - h[solid]) * 200, (1 - h[solid]) * 170, (1 - h[solid]) * 120], -1)   # more returns = darker
    Image.fromarray(img[::-1]).save(out / 'grid_lidar.png')
    occ = depth > 1
    zs = np.arange(depth.shape[0])[:, None, None]
    top = np.where(occ, zs, -1).max(0)                                # highest filled voxel in each column
    res, z0 = info['depth']['res'], info['extent']['z'][0]
    hgt = np.clip((top * res + z0) / 2.0, 0, 1)
    rgb = np.full(top.shape + (3,), 245, np.uint8)
    m = top >= 0
    rgb[m] = np.stack([60 + 195 * hgt[m], 90 + 60 * (1 - np.abs(hgt[m] - 0.5) * 2), 255 - 195 * hgt[m]], -1)      # blue low -> red high
    Image.fromarray(rgb[::-1]).resize((top.shape[1] * 2, top.shape[0] * 2), Image.NEAREST).save(out / 'grid_depth_top.png')
    side = np.log1p(depth.astype(np.float32).sum(1))                  # looking north: x across, z up
    side = (255 - np.clip(side / max(side.max(), 1e-6), 0, 1) * 255).astype(np.uint8)
    Image.fromarray(side[::-1]).resize((side.shape[1] * 2, side.shape[0] * 2), Image.NEAREST).save(out / 'grid_depth_side.png')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    a = ap.parse_args()
    sync(a.base)
