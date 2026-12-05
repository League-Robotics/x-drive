"""Count grids of the shop, kept on the robot and built up over time.

Two grids in one fixed SHOP FRAME (not SLAM's map frame, which starts afresh
with every map):

  lidar_hit   2D, 1 cm cells: how many lidar returns landed in each cell
  lidar_pass  2D, same cells: how many lidar beams passed through on their way
  depth_hit   3D, 2 cm voxels: how many depth-camera points landed in each

The shop frame is the floor playfield camera's (AprilCam on buzzkill, camera
7): origin under the camera, x east, y north, z up. Its axes are square to
the room's walls (1.3 degrees, measured 2026-11-30). The grid's extent is
the room (Eric, 2026-11-30: 21 ft north to south, the camera 8.5 ft from the
north wall, about the middle east to west) plus a margin, so what the lidar
sees out through a doorway falls outside and is not counted.

SLAM gives the robot's pose in its own map; an ANCHOR (x, y, rotation) turns
map coordinates into shop coordinates. It is found by driving under the
floor camera (pis/tools/grid_anchor.py) and is only valid for one SLAM map:
a map reset clears it and counting stops until it is set again.

Counting happens only while the robot stands still: a lidar sweep and a
depth frame taken while turning are smeared, and the pose and the data are
not from the same instant.

No ROS in this file: the caller hands in points and poses.
"""
import io
import json
import math
import os
import threading
import time

import numpy as np

# Shop frame extent, m. North wall at y = +2.59, south wall at y = -3.81 (6.40 m apart).
X0, X1 = -4.0, 8.0
Y0, Y1 = -4.4, 12.8
SHOP_X1 = 4.0         # likewise the shop's old edge to the north; X1 was 4.0 until the yard was mapped
SHOP_Y1 = 3.2         # the shop itself ends here. Beyond it (to Y1) is the strip outside the yard door,
                      # which runs on along the shop's outer wall: added 2026-12-02 so the robot can be
                      # sent out there. Nothing has been counted out there; the grids are just bigger.
                      # Shop +x is true north (the yard door's side), +y true west (Eric, 2026-12-02):
                      # the 'x east, y north' above is the floor camera's naming, not the compass.
Z0, Z1 = -0.10, 2.50
RES2, RES3 = 0.01, 0.02


class GridMap:
    def __init__(self, state_dir):
        self.dir = state_dir
        self.lock = threading.Lock()
        self.n2 = (int(round((Y1 - Y0) / RES2)), int(round((X1 - X0) / RES2)))                 # rows = y, cols = x
        self.n3 = (int(round((Z1 - Z0) / RES3)), int(round((Y1 - Y0) / RES3)), int(round((X1 - X0) / RES3)))
        self.lidar_hit = np.zeros(self.n2, np.uint32)
        self.lidar_pass = np.zeros(self.n2, np.uint32)
        self.depth_hit = np.zeros(self.n3, np.uint16)
        self.anchor = None            # {'x', 'y', 'rot', 'epoch', 'rms', 'n', 't'}
        self.count_from_x = None      # count only at shop x >= this (mapping outside, leaving the shop's counts alone)
        self.stats = {'scans': 0, 'depth_frames': 0, 'lidar_points': 0, 'depth_points': 0, 'saved': 0.0, 'changed': 0.0}
        self.load()

    # ── frame ───────────────────────────────────────────────
    def set_anchor(self, a):
        with self.lock:
            self.anchor = dict(a, t=time.time())
        self._save_meta()

    def clear_anchor(self):
        with self.lock:
            self.anchor = None
        self._save_meta()

    def T(self):
        """4x4 map -> shop, or None."""
        a = self.anchor
        if a is None:
            return None
        c, s = math.cos(a['rot']), math.sin(a['rot'])
        return np.array([[c, -s, 0, a['x']], [s, c, 0, a['y']], [0, 0, 1, 0], [0, 0, 0, 1]], float)

    # ── counting ────────────────────────────────────────────
    def add_scan(self, pts_map, origin_map, passes=True):
        """pts_map: Nx2 lidar hits in SLAM's map frame; origin_map: the lidar's x, y there."""
        T = self.T()
        if T is None or len(pts_map) == 0:
            return 0
        p = pts_map @ T[:2, :2].T + T[:2, 3]
        o = T[:2, :2] @ np.asarray(origin_map) + T[:2, 3]
        ix = np.floor((p[:, 0] - X0) / RES2).astype(np.int64)
        iy = np.floor((p[:, 1] - Y0) / RES2).astype(np.int64)
        ok = (ix >= 0) & (ix < self.n2[1]) & (iy >= 0) & (iy < self.n2[0])
        if self.count_from_x is not None:
            ok &= p[:, 0] >= self.count_from_x
        with self.lock:
            np.add.at(self.lidar_hit, (iy[ok], ix[ok]), 1)
            if passes:
                # Cells each beam crossed before its return, sampled every 2 cm, stopping 5 cm short.
                d = p - o
                rng = np.linalg.norm(d, axis=1)
                n = int(min(rng.max(), 9.0) / 0.02)
                if n > 1:
                    f = (np.arange(1, n) * 0.02)[None, :]                                # distance along the beam
                    use = f < (rng[:, None] - 0.05)
                    q = o + (d / np.maximum(rng, 1e-6)[:, None])[:, None, :] * f[..., None]
                    jx = np.floor((q[..., 0] - X0) / RES2).astype(np.int64)
                    jy = np.floor((q[..., 1] - Y0) / RES2).astype(np.int64)
                    use &= (jx >= 0) & (jx < self.n2[1]) & (jy >= 0) & (jy < self.n2[0])
                    if self.count_from_x is not None:
                        use &= q[..., 0] >= self.count_from_x
                    flat = np.unique(jy[use] * self.n2[1] + jx[use])                     # a cell once per scan
                    self.lidar_pass.ravel()[flat] += 1
            self.stats['scans'] += 1
            self.stats['lidar_points'] += int(ok.sum())
            self.stats['changed'] = time.time()
        return int(ok.sum())

    def add_depth(self, pts_map):
        """pts_map: Nx3 depth-camera points in SLAM's map frame (z up from the floor)."""
        T = self.T()
        if T is None or len(pts_map) == 0:
            return 0
        p = pts_map @ T[:3, :3].T + T[:3, 3]
        ix = np.floor((p[:, 0] - X0) / RES3).astype(np.int64)
        iy = np.floor((p[:, 1] - Y0) / RES3).astype(np.int64)
        iz = np.floor((p[:, 2] - Z0) / RES3).astype(np.int64)
        ok = (ix >= 0) & (ix < self.n3[2]) & (iy >= 0) & (iy < self.n3[1]) & (iz >= 0) & (iz < self.n3[0])
        if self.count_from_x is not None:
            ok &= p[:, 0] >= self.count_from_x
        flat, cnt = np.unique((iz[ok] * self.n3[1] + iy[ok]) * self.n3[2] + ix[ok], return_counts=True)
        with self.lock:
            g = self.depth_hit.ravel()
            g[flat] = np.minimum(g[flat].astype(np.uint32) + cnt, 65535).astype(np.uint16)
            self.stats['depth_frames'] += 1
            self.stats['depth_points'] += int(ok.sum())
            self.stats['changed'] = time.time()
        return int(ok.sum())

    # ── out ─────────────────────────────────────────────────
    def info(self):
        with self.lock:
            return {'frame': 'shop: origin under the floor camera (AprilCam camera 7), x east, y north, z up, metres',
                    'extent': {'x': [X0, X1], 'y': [Y0, Y1], 'z': [Z0, Z1]},
                    'lidar': {'res': RES2, 'shape_yx': list(self.n2), 'cells_hit': int((self.lidar_hit > 0).sum()),
                              'cells_passed': int((self.lidar_pass > 0).sum()), 'max': int(self.lidar_hit.max())},
                    'depth': {'res': RES3, 'shape_zyx': list(self.n3), 'voxels_hit': int((self.depth_hit > 0).sum()),
                              'max': int(self.depth_hit.max())},
                    'anchor': self.anchor, 'stats': dict(self.stats)}

    def lidar_npz(self):
        buf = io.BytesIO()
        with self.lock:
            np.savez_compressed(buf, hit=self.lidar_hit, passed=self.lidar_pass)
        return buf.getvalue()

    def depth_npz(self):
        """Only the voxels that hold anything: flat index (z, y, x order) and count."""
        buf = io.BytesIO()
        with self.lock:
            idx = np.flatnonzero(self.depth_hit)
            np.savez_compressed(buf, index=idx.astype(np.uint32), count=self.depth_hit.ravel()[idx], shape=np.array(self.n3))
        return buf.getvalue()

    def clear(self, what='all'):
        if what.startswith('outside'):
            # lidar counts north of the shop's north wall only (what=outside or outside:X for x >= X).
            # Counting outside while the pose drifted painted walls across the patio and the navigator
            # could not plan there (2026-12-04). The saved grid is copied first, to put back by hand.
            x = float(what.partition(':')[2] or 2.70)
            src = os.path.join(self.dir, 'grid.npz')
            if os.path.exists(src):
                import shutil
                shutil.copy(src, os.path.join(self.dir, 'grid_before_clear_%d.npz' % int(time.time())))
            ix = max(0, int(np.floor((x - X0) / RES2)))
            with self.lock:
                self.lidar_hit[:, ix:] = 0; self.lidar_pass[:, ix:] = 0
                self.stats['changed'] = time.time()
            self.save()
            return
        with self.lock:
            if what in ('all', 'lidar'):
                self.lidar_hit[:] = 0; self.lidar_pass[:] = 0
            if what in ('all', 'depth'):
                self.depth_hit[:] = 0
            self.stats['changed'] = time.time()

    # ── disk (on the robot) ─────────────────────────────────
    def _save_meta(self):
        try:
            os.makedirs(self.dir, exist_ok=True)
            with open(os.path.join(self.dir, 'meta.json.tmp'), 'w') as f:
                json.dump({'anchor': self.anchor, 'stats': self.stats}, f)
            os.replace(os.path.join(self.dir, 'meta.json.tmp'), os.path.join(self.dir, 'meta.json'))
        except OSError:
            pass

    def save(self):
        os.makedirs(self.dir, exist_ok=True)
        tmp = os.path.join(self.dir, 'grid.tmp.npz')
        with self.lock:
            idx = np.flatnonzero(self.depth_hit)
            np.savez_compressed(tmp, lidar_hit=self.lidar_hit, lidar_pass=self.lidar_pass,
                                depth_index=idx.astype(np.uint32), depth_count=self.depth_hit.ravel()[idx])
            self.stats['saved'] = time.time()
        os.replace(tmp, os.path.join(self.dir, 'grid.npz'))
        self._save_meta()

    def load(self):
        try:
            z = np.load(os.path.join(self.dir, 'grid.npz'))
            if z['lidar_hit'].shape == self.n2:
                self.lidar_hit[:] = z['lidar_hit']; self.lidar_pass[:] = z['lidar_pass']
                self.depth_hit.ravel()[z['depth_index']] = z['depth_count']
            m = json.load(open(os.path.join(self.dir, 'meta.json')))
            self.stats.update(m.get('stats') or {})
            # The anchor belongs to a SLAM map that a restart may have replaced: the caller decides.
            self.saved_anchor = m.get('anchor')
        except (OSError, ValueError, KeyError):
            self.saved_anchor = None
