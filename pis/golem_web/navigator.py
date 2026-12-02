"""Navigation in the shop frame: plan a smooth path, follow it, keep checking
it against what the lidar and the depth camera see right now.

Runs inside the sensor API on vidar (it already has the scan, the depth
image and SLAM's pose), about 10 times a second. No ROS in this file: the
caller hands in the pose and the points and gets back a body velocity.

The map it plans on, 5 cm cells in the shop frame (see gridmap.py):

  static   outside the area Eric drew as allowed (allowed.npz), and cells the
           lidar count grid is sure are solid
  live     what the lidar has seen: kept until a later beam passes through
           the cell (or LIDAR_KEEP s), so a thing that blocked the way is not
           forgotten the moment the robot turns away from it;
           and what the depth camera has seen standing on the floor: kept
           until the camera looks at the place again and finds it empty (or
           DEPTH_KEEP s)

  floor    not an obstacle: how the robot should be turned at each place so
           that all four wheels bear (floor.npz, from pis/tools/floor_map.py).
           The floor is uneven; the frame is rigid; where the floor is warped
           under the four wheels the robot rocks on one diagonal pair and the
           other pair slips. How warped it is depends on the heading: none
           when the wheels' square is lined up with the fold in the floor
           (both front wheels cross the ridge together), most at 45 degrees
           to it. So each cell has a heading (good at that angle and every
           quarter turn from it) and the warp in mm at the worst heading.

Every tick the path ahead is checked against that map. Something in the way:
plan again round it; no way round: stop and keep trying.

Paths: A* on the grid, pulled straight where there is room, corners rounded
(Chaikin corner cutting, which tends to a quadratic B-spline). Following:
pure pursuit of a point a little ahead on the path; the robot is holonomic,
so it drives straight at that point while turning to face along the path,
which keeps the depth camera looking where it is going.

match_anchor() finds the SLAM map -> shop transform by fitting SLAM's walls
to the lidar count grid, so the robot knows where it is in the shop after a
restart without a visit to the floor camera.
"""
import heapq
import math
import os
import threading
import time

import cv2
import numpy as np

from gridmap import RES2, X0, X1, Y0, Y1

RES = 0.05
F = int(round(RES / RES2))            # 1 cm cells per planning cell
NY, NX = int(round((Y1 - Y0) / RES)), int(round((X1 - X0) / RES))

ROBOT_R = 0.24        # half the robot's width over the wheels, m
R_PLAN = 0.27         # plan no nearer than this to anything
R_CHECK = 0.245       # the path ahead is blocked when something comes nearer than this to it
V_MAX = 0.35          # m/s
V_ONE_SENSOR = 0.15   # with only the lidar or only the depth camera alive
A_MAX = 0.5           # m/s^2, speeding up and planned slowing down
W_MAX = 1.2           # rad/s
LIDAR_KEEP = 25.0     # s
DEPTH_KEEP = 25.0     # s
CAM_HALF_FOV = math.radians(24)     # the depth camera's view, kept a little narrower than it is
CAM_NEAR, CAM_FAR = 0.45, 1.6
LOOK_AHEAD = 2.0      # m of path checked every tick
ARRIVE = 0.06         # m
SPIN_W = 0.5          # rad/s, the full turn at each stop of a floor survey
WHEEL_HALF = 0.18     # m: the wheels touch the floor at (+-0.18, +-0.18) in base_link (0.254 m from the
                      # centre, from the measured counts per rad/s against counts per m/s)
V_ROUGH = 0.18        # m/s over floor where the four wheels cannot all bear


def to_cell(x, y):
    return int(math.floor((y - Y0) / RES)), int(math.floor((x - X0) / RES))


def to_xy(r, c):
    return X0 + (c + 0.5) * RES, Y0 + (r + 0.5) * RES


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── where am I in the shop: fit SLAM's map to the count grid ─────────────────
def _template(grid, f):
    """The count grid's solid cells (+1, blurred a little) and surely-free cells (-0.4), f cm cells."""
    hit, pas = grid.lidar_hit, grid.lidar_pass
    solid = (hit >= 6) & (hit > pas)
    free = (pas >= 6) & (hit == 0)
    h, w = solid.shape[0] // f, solid.shape[1] // f
    s = solid[:h * f, :w * f].reshape(h, f, w, f).any(axis=(1, 3)).astype(np.float32)
    fr = free[:h * f, :w * f].reshape(h, f, w, f).all(axis=(1, 3)).astype(np.float32)
    return cv2.GaussianBlur(s, (0, 0), 1.0) * 2.0 - 0.4 * fr * (s == 0), int(s.sum())


def _search(pts, tmpl, res, n, thetas):
    """Best (score, theta, tx, ty) over rotations, all shifts at once by FFT. Score: the average
    template value under SLAM's wall cells (1 would be every wall cell on a solid grid cell)."""
    pad = np.zeros((n, n), np.float32)
    pad[:tmpl.shape[0], :tmpl.shape[1]] = tmpl
    ft = np.fft.rfft2(pad)
    best = []
    for th in thetas:
        c, s = math.cos(th), math.sin(th)
        q = pts @ np.array([[c, s], [-s, c]])                       # rows: R(th) p
        q0 = np.median(q, axis=0) - n * res / 2
        ij = np.floor((q - q0) / res).astype(int) % n
        img = np.zeros((n, n), np.float32)
        img[ij[:, 1], ij[:, 0]] = 1.0
        corr = np.fft.irfft2(ft * np.conj(np.fft.rfft2(img)), s=(n, n))
        k = int(np.argmax(corr))
        dy, dx = divmod(k, n)
        tx, ty = -q0[0] + X0 + dx * res, -q0[1] + Y0 + dy * res
        mx, my = n * res / 2 + X0 + dx * res, n * res / 2 + Y0 + dy * res      # where the middle of SLAM's walls lands
        if mx > X1 + 1.0:
            tx -= n * res
        if my > Y1 + 1.0:
            ty -= n * res
        best.append((float(corr.flat[k]) / max(1.0, img.sum()), th, tx, ty))
    return best


def match_anchor(grid, wall_pts):
    """wall_pts: Nx2 occupied cells of SLAM's map, in its frame. Returns {'x','y','rot','score',
    'runner_up'} or None. A score near 2 is a perfect fit (the template's solid cells are worth 2
    at their middle); the runner-up is the best fit at a clearly different rotation."""
    if len(wall_pts) < 150:
        return None
    t5, solid = _template(grid, 5)
    if solid < 300:
        return None
    coarse = _search(wall_pts, t5, 0.05, 256, np.radians(np.arange(0.0, 360.0, 1.0)))
    top = max(coarse)
    others = [b[0] for b in coarse if abs(wrap(b[1] - top[1])) > math.radians(15)]
    t2, _ = _template(grid, 2)
    fine = max(_search(wall_pts, t2, 0.02, 512, top[1] + np.radians(np.arange(-1.0, 1.01, 0.2))))
    return {'x': round(float(fine[2]), 4), 'y': round(float(fine[3]), 4), 'rot': round(float(wrap(fine[1])), 5),
            'score': round(float(top[0]), 3), 'runner_up': round(float(max(others)) if others else 0.0, 3)}


class Localizer:
    """Where the robot is in the shop, from the lidar and the saved count grid, without SLAM.
    Keeps the transform odometry -> shop (x, y, rot). Odometry carries the pose between scans;
    a few times a second the newest scan is slid and turned a little about the predicted pose to
    where it lies best on the grid's solid cells, and the transform is nudged that way. With no
    transform yet (or after losing it) one scan is fitted to the whole grid (match_anchor)."""
    SHIFT = np.arange(-6, 7)                       # 2 cm cells: +-12 cm
    TURN = np.radians(np.arange(-3.0, 3.01, 0.5))

    def __init__(self, grid):
        self.grid = grid
        t, _ = _template(grid, 2)
        self.field = cv2.GaussianBlur(np.maximum(t, 0), (0, 0), 2.0) * 2.0 + np.minimum(t, 0)
        self.O = None                              # (x, y, rot): shop = R(rot) odom + (x, y)
        self.score = 0.0
        self.low_since = None
        self.info = {}

    def shop(self, odom):
        """(x, y, yaw) in the shop for an odometry pose, or None."""
        if self.O is None or odom is None:
            return None
        c, s = math.cos(self.O[2]), math.sin(self.O[2])
        return (c * odom[0] - s * odom[1] + self.O[0], s * odom[0] + c * odom[1] + self.O[1], wrap(odom[2] + self.O[2]))

    def _set_from(self, shop_pose, odom):
        rot = wrap(shop_pose[2] - odom[2])
        c, s = math.cos(rot), math.sin(rot)
        self.O = (shop_pose[0] - (c * odom[0] - s * odom[1]), shop_pose[1] - (s * odom[0] + c * odom[1]), rot)

    def find(self, pts_base, odom):
        """Fit one scan (Nx2, base_link) to the whole grid. True if it found a clear best place."""
        fit = match_anchor(self.grid, pts_base[np.hypot(pts_base[:, 0], pts_base[:, 1]) < 7.0])
        self.info = dict(fit or {}, how='whole grid')
        if not fit or fit['score'] < 0.9 or fit['runner_up'] > 0.88 * fit['score']:
            return False
        self._set_from((fit['x'], fit['y'], fit['rot']), odom)        # base_link's origin and heading in the shop
        self.low_since = None
        self.update(pts_base, odom, gain=1.0)
        return True

    def update(self, pts_base, odom, now=None, gain=0.5):
        """Nudge the transform so this scan (taken at odometry pose `odom`) lies on the grid."""
        pred = self.shop(odom)
        if pred is None or len(pts_base) < 60:
            return
        pts = pts_base[np.hypot(pts_base[:, 0], pts_base[:, 1]) < 6.0]
        pts = pts[::max(1, len(pts) // 400)]
        f, (h, w) = self.field, self.field.shape
        best = (-1.0, 0.0, 0, 0)
        for dth in self.TURN:
            c, s = math.cos(pred[2] + dth), math.sin(pred[2] + dth)
            ix = np.floor((c * pts[:, 0] - s * pts[:, 1] + pred[0] - X0) / 0.02).astype(int)
            iy = np.floor((s * pts[:, 0] + c * pts[:, 1] + pred[1] - Y0) / 0.02).astype(int)
            ok = (ix >= 6) & (ix < w - 6) & (iy >= 6) & (iy < h - 6)
            if ok.sum() < 60:
                continue
            sc = f[iy[ok][:, None, None] + self.SHIFT[None, :, None], ix[ok][:, None, None] + self.SHIFT[None, None, :]].mean(axis=0)
            sc = sc - 0.004 * (np.abs(self.SHIFT)[:, None] + np.abs(self.SHIFT)[None, :]) - 0.01 * abs(dth) / self.TURN[-1]
            k = int(np.argmax(sc))
            if sc.flat[k] > best[0]:
                best = (float(sc.flat[k]), dth, self.SHIFT[k % len(self.SHIFT)], self.SHIFT[k // len(self.SHIFT)])
        self.score = round(best[0], 3)
        if now is not None:
            self.low_since = None if best[0] >= 0.45 else (self.low_since or now)
        if best[0] >= 0.45:
            self._set_from((pred[0] + gain * best[2] * 0.02, pred[1] + gain * best[3] * 0.02, pred[2] + gain * best[1]), odom)
        self.info = {'how': 'scan to grid', 'score': self.score, 'nudge_cm_deg': [round(best[2] * 2.0, 1), round(best[3] * 2.0, 1), round(math.degrees(best[1]), 1)]}

    def lost(self, now):
        return self.O is None or (self.low_since is not None and now - self.low_since > 3.0)


# ── the navigator ────────────────────────────────────────────────────────────
class Navigator:
    def __init__(self, grid, allowed_file):
        self.grid = grid
        self.allowed_file = allowed_file
        self.lock = threading.Lock()
        self.static = np.zeros((NY, NX), bool)
        self.allowed = np.ones((NY, NX), bool)
        self.static_key = None
        self.lidar_until = np.zeros((NY, NX), np.float64)
        self.depth_until = np.zeros((NY, NX), np.float64)
        self.dist = np.full((NY, NX), 9.0, np.float32)
        self.state, self.note = 'idle', ''
        self.goal = None              # (x, y)
        self.queue = []               # goals after this one
        self.loop = False
        self.path = None              # Nx2, shop frame
        self.seg = None               # distance along the path at each point
        self.at = 0                   # index of the path point nearest the robot
        self.v = 0.0                  # speed being asked for
        self.cmd = (0.0, 0.0, 0.0)
        self.pose = None
        self.replan_t = 0.0
        self.blocked_since = None
        self.progress = None          # (time, x, y) for the no-progress check
        self.tries = 0
        self.hand_since = None
        self.bias, self.bias_until, self.stuck_at, self.unstuck = 0.0, 0.0, None, 0
        self.sensors = {'lidar': False, 'depth': False}
        self.block_at = None
        self.plan_ms = 0.0
        self.base_png = (None, b'')
        self.spin, self.spin_left, self.spin_at, self.spin_th = False, 0.0, None, 0.0
        self.floor_file = os.path.join(os.path.dirname(allowed_file), 'floor.npz')
        self.floor_key, self.floor_head, self.floor_warp, self.floor_align = None, None, None, 9e9
        self.use_floor = True
        self.end_th = None
        self.aligned = None           # (heading asked for because of the floor, warp there in mm) or None
        self.refresh_static()

    # ── map ─────────────────────────────────────────────────
    def refresh_static(self, force=False):
        key = (self.grid.stats.get('saved'), self._allowed_mtime())
        if key == self.static_key and not force:
            return
        self.static_key = key
        hit, pas = self.grid.lidar_hit, self.grid.lidar_pass
        solid = (hit >= 8) & (hit > pas)
        self.static = solid.reshape(NY, F, NX, F).sum(axis=(1, 3)) >= 3
        try:
            a = np.load(self.allowed_file)['allowed'].astype(bool)
            self.allowed = a.reshape(NY, F, NX, F).mean(axis=(1, 3)) >= 0.5
        except (OSError, KeyError, ValueError):
            self.allowed = np.ones((NY, NX), bool)
        self.base_png = (None, b'')

    def refresh_floor(self):
        """Load floor.npz when it changes: 'head' (rad, the heading that puts all four wheels down,
        good every quarter turn; NaN where the floor is not surveyed), 'warp' (mm, how far one wheel
        is off the floor at the worst heading), 'align_mm' (turn to 'head' where warp is over this)."""
        try:
            key = os.path.getmtime(self.floor_file)
        except OSError:
            key = None
        if key == self.floor_key:
            return
        self.floor_key = key
        self.floor_head = self.floor_warp = None
        if key is None:
            return
        try:
            z = np.load(self.floor_file)
            if z['head'].shape == (NY, NX):
                self.floor_head, self.floor_warp = z['head'].astype(np.float32), z['warp'].astype(np.float32)
                self.floor_align = float(z['align_mm'])
        except (OSError, KeyError, ValueError):
            pass

    def floor_at(self, x, y):
        """(heading, warp mm) of the surveyed floor at a place, or None."""
        if self.floor_head is None:
            return None
        r, c = to_cell(x, y)
        if not (0 <= r < NY and 0 <= c < NX) or not np.isfinite(self.floor_head[r, c]):
            return None
        return float(self.floor_head[r, c]), float(self.floor_warp[r, c])

    def _allowed_mtime(self):
        try:
            return os.path.getmtime(self.allowed_file)
        except OSError:
            return None

    def base_image(self):
        """PNG of what does not change: the lidar count grid (white seen-through, black solid, grey
        never seen) at 2 cm, tinted red where the robot may not be. Row 0 is north."""
        if self.base_png[0] != self.static_key:
            hit, pas = self.grid.lidar_hit, self.grid.lidar_pass
            h, w = hit.shape[0] // 2, hit.shape[1] // 2
            hh = hit.reshape(h, 2, w, 2).sum(axis=(1, 3)).astype(np.float32)
            pp = pas.reshape(h, 2, w, 2).sum(axis=(1, 3)).astype(np.float32)
            g = np.full((h, w), 110, np.float32)
            g[pp > 0] = 235
            dark = np.clip(hh / 12.0, 0, 1) * (hh > pp * 0.3)
            g = g * (1 - dark) + 15 * dark
            img = np.repeat(g[:, :, None], 3, axis=2)
            try:
                a = np.load(self.allowed_file)['allowed'].astype(bool).reshape(h, 2, w, 2).mean(axis=(1, 3)) >= 0.5
                img[~a] = img[~a] * 0.55 + np.array([40, 40, 150], np.float32) * 0.45      # BGR: red tint
            except (OSError, KeyError, ValueError):
                pass
            ok, png = cv2.imencode('.png', img[::-1].astype(np.uint8))
            self.base_png = (self.static_key, png.tobytes() if ok else b'')
        return self.base_png[1]

    def see(self, now, lidar_xy, depth_xy, lidar_origin=None, cam=None):
        """Mark what the sensors see now (Nx2 shop-frame points, or None when a sensor is dead).
        lidar_origin: the lidar's x, y; cam: the depth camera's (x, y, heading). With those, what
        was seen before and is no longer there is cleared."""
        def cells(pts):
            c = np.floor((pts[:, 0] - X0) / RES).astype(int)
            r = np.floor((pts[:, 1] - Y0) / RES).astype(int)
            ok = (c >= 0) & (c < NX) & (r >= 0) & (r < NY)
            return r[ok] * NX + c[ok]
        if lidar_xy is not None and len(lidar_xy):
            if lidar_origin is not None:
                o = np.asarray(lidar_origin, float)
                d = lidar_xy - o
                rng = np.linalg.norm(d, axis=1)
                f = np.arange(0.10, min(float(rng.max()), 9.0), 0.04)[None, :]
                q = o + (d / np.maximum(rng, 1e-6)[:, None])[:, None, :] * f[..., None]
                use = f < (rng[:, None] - 0.12)
                self.lidar_until.ravel()[np.unique(cells(q[use]))] = 0.0
            self.lidar_until.ravel()[cells(lidar_xy)] = now + LIDAR_KEEP
        if depth_xy is not None:
            if cam is not None:
                yy, xx = np.mgrid[0:NY, 0:NX]
                dx, dy = X0 + (xx + 0.5) * RES - cam[0], Y0 + (yy + 0.5) * RES - cam[1]
                rng = np.hypot(dx, dy)
                inview = (rng > CAM_NEAR) & (rng < CAM_FAR) & (np.abs((np.arctan2(dy, dx) - cam[2] + np.pi) % (2 * np.pi) - np.pi) < CAM_HALF_FOV)
                self.depth_until[inview & (self.depth_until < now + DEPTH_KEEP - 0.7)] = 0.0     # looked, not there for 0.7 s
            if len(depth_xy):
                flat, n = np.unique(cells(depth_xy), return_counts=True)
                self.depth_until.ravel()[flat[n >= 3]] = now + DEPTH_KEEP
        self.sensors = {'lidar': lidar_xy is not None, 'depth': depth_xy is not None}
        obst = self.static | ~self.allowed | (self.lidar_until > now) | (self.depth_until > now)
        if self.pose is not None:                       # never the robot itself
            r, c = to_cell(self.pose[0], self.pose[1])
            obst[max(0, r - 3):r + 4, max(0, c - 3):c + 4] &= ~self._disc(r, c, 0.20)[max(0, r - 3):r + 4, max(0, c - 3):c + 4]
        self.dist = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * RES

    @staticmethod
    def _disc(r, c, rad):
        yy, xx = np.ogrid[0:NY, 0:NX]
        return (yy - r) ** 2 + (xx - c) ** 2 <= (rad / RES) ** 2

    def clear_at(self, x, y):
        r, c = to_cell(x, y)
        return float(self.dist[r, c]) if 0 <= r < NY and 0 <= c < NX else 0.0

    def line_clear(self, a, b, need):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.025))
        return all(self.clear_at(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) >= need for k in range(n + 1))

    # ── planning ────────────────────────────────────────────
    def plan(self, start, goal):
        """Nx2 smooth path in the shop frame from start to goal, or None."""
        t0 = time.time()
        d = self.dist
        s, g = to_cell(*start), to_cell(*goal)
        if not (0 <= g[0] < NY and 0 <= g[1] < NX and 0 <= s[0] < NY and 0 <= s[1] < NX):
            return None
        if d[g] < R_PLAN:                               # the goal is too near something: the nearest place that is not
            rr, cc = np.nonzero((d >= R_PLAN) & self._disc(g[0], g[1], 0.45))
            if not len(rr):
                return None
            k = int(np.argmin((rr - g[0]) ** 2 + (cc - g[1]) ** 2))
            g = (int(rr[k]), int(cc[k]))
        cost = 1.0 + 3.0 * np.clip((0.55 - d) / 0.28, 0.0, 1.0)
        best = {s: 0.0}
        came = {}
        heap = [(0.0, s)]
        moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        found = False
        while heap:
            f, cur = heapq.heappop(heap)
            if cur == g:
                found = True
                break
            gc = best[cur]
            if f - math.hypot(cur[0] - g[0], cur[1] - g[1]) > gc + 1e-6:
                continue
            for dr, dc, w in moves:
                n = (cur[0] + dr, cur[1] + dc)
                if not (0 <= n[0] < NY and 0 <= n[1] < NX):
                    continue
                if d[n] < R_PLAN:
                    # Too near something. Allowed only to get away from where the robot already is.
                    if not (d[n] >= 0.10 and d[n] >= d[cur] and math.hypot(n[0] - s[0], n[1] - s[1]) * RES < 0.6):
                        continue
                ng = gc + w * cost[n]
                if ng < best.get(n, 1e18):
                    best[n] = ng
                    came[n] = cur
                    heapq.heappush(heap, (ng + math.hypot(n[0] - g[0], n[1] - g[1]), n))
        if not found:
            self.plan_ms = (time.time() - t0) * 1000
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        pts = [tuple(start)] + [to_xy(r, c) for r, c in reversed(cells)][1:]
        if cells[0] == to_cell(*goal):
            pts[-1] = tuple(goal)
        # Pull straight wherever there is comfortable room, keeping the grid path's points elsewhere.
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.line_clear(pts[i], pts[j], R_PLAN + 0.08):
                j -= 1
            out.append(pts[j])
            i = j
        # A point every 0.3 m or so on the straights, then round the corners.
        dense = [out[0]]
        for a, b in zip(out, out[1:]):
            n = max(1, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.3)))
            dense += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
        p = np.array(dense, float)
        smooth = p
        for _ in range(3):
            if len(smooth) < 3:
                break
            q = np.empty((2 * len(smooth), 2))
            q[0], q[-1] = smooth[0], smooth[-1]
            q[1:-1:2] = 0.75 * smooth[:-1] + 0.25 * smooth[1:]
            q[2::2] = 0.25 * smooth[:-1] + 0.75 * smooth[1:]
            smooth = q[np.r_[True, np.linalg.norm(np.diff(q, axis=0), axis=1) > 1e-4]]
        if all(self.clear_at(x, y) >= min(R_PLAN - 0.01, max(0.10, self.clear_at(*start))) for x, y in smooth[::2]):
            p = smooth
        self.plan_ms = (time.time() - t0) * 1000
        return p

    def set_path(self, p):
        self.end_th = None
        self.path = p
        self.seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        self.at = 0

    def tour_points(self, spacing=0.9):
        """Places spread along the middle of every aisle of the static map, in visiting order."""
        obst = self.static | ~self.allowed
        d = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * RES
        ridge = (d >= R_PLAN + 0.03) & (d >= cv2.dilate(d, np.ones((5, 5), np.uint8)) - 1e-6)
        rr, cc = np.nonzero(ridge)
        pts = []
        for k in np.argsort(-d[rr, cc]):
            x, y = to_xy(rr[k], cc[k])
            if all(math.hypot(x - q[0], y - q[1]) >= spacing for q in pts):
                pts.append((round(x, 2), round(y, 2)))
        order, cur = [], (self.pose[0], self.pose[1]) if self.pose else (0.0, 0.0)
        while pts:
            nxt = min(pts, key=lambda q: math.hypot(q[0] - cur[0], q[1] - cur[1]))
            pts.remove(nxt); order.append(nxt); cur = nxt
        return order

    # ── commands (from HTTP threads) ────────────────────────
    def goto(self, points, loop=False, spin=False):
        """spin: turn a full circle at every stop (a floor survey: the tilt at every heading)."""
        with self.lock:
            pts = [(float(x), float(y)) for x, y in points]
            self.goal, self.queue, self.loop = pts[0], pts[1:], loop
            self.spin, self.spin_at = bool(spin), None
            self.all_goals = list(pts)
            self.path, self.state, self.note = None, 'planning', ''
            self.blocked_since, self.progress, self.tries = None, None, 0

    def stop(self, why='stopped'):
        with self.lock:
            self.goal, self.queue, self.path, self.loop = None, [], None, False
            self.state, self.note, self.v = 'idle', why, 0.0
            self.spin, self.spin_at = False, None

    def _next_goal(self, how):
        """This goal is finished (reached or given up on): on to the next, if there is one."""
        done = self.goal
        if self.loop and done is not None:
            self.queue.append(done)
        if self.queue:
            self.goal = self.queue.pop(0)
            self.path, self.state = None, 'planning'
            self.note = how
            self.blocked_since, self.progress, self.tries = None, None, 0
        else:
            self.goal, self.path, self.state, self.note = None, None, 'arrived' if how == 'reached' else 'failed', how

    # ── one tick ────────────────────────────────────────────
    def tick(self, now, pose, lidar_xy, depth_xy, drive, dt, lidar_origin=None, cam=None):
        """pose: (x, y, yaw) in the shop frame or None. Returns the body velocity to send
        (vx forward, vy left, wz), or None when there is nothing to send."""
        with self.lock:
            self.pose = pose
            self.see(now, lidar_xy, depth_xy, lidar_origin, cam)
            if self.goal is None:
                self.v = 0.0
                return None
            halt = None
            if pose is None:
                halt = 'no pose in the shop frame'
            elif lidar_xy is None and depth_xy is None:
                halt = 'no lidar and no depth camera'
            elif drive is None:
                halt = 'drive node not reporting'
            elif (drive.get('lift') or {}).get('in_hand') or drive.get('note') in ('in hand', 'tilted', 'battery low'):
                # The drive node has cut the wheels. A bump can look like a lift for a second or
                # two, so wait; drop the goal only if it lasts (really picked up, or the battery).
                self.hand_since = self.hand_since or now
                if now - self.hand_since > 8.0:
                    self.goal, self.queue, self.path, self.loop = None, [], None, False
                    self.state, self.note, self.v = 'idle', 'dropped the goal: ' + (drive.get('note') or 'in hand'), 0.0
                    return (0.0, 0.0, 0.0)
                halt = (drive.get('note') or 'in hand') + ': wheels off, waiting'
            else:
                self.hand_since = None
            if halt:
                self.state, self.note, self.v = 'waiting', halt, 0.0
                return (0.0, 0.0, 0.0)
            x, y, th = pose
            gx, gy = self.goal
            if self.spin_at is not None:
                # A floor survey's full turn at a stop, held on the spot.
                self.spin_left -= abs(wrap(th - self.spin_th))
                self.spin_th = th
                if self.spin_left <= 0.0:
                    self.spin_at = None
                    self._next_goal('reached')
                    return (0.0, 0.0, 0.0)
                ex, ey = self.spin_at[0] - x, self.spin_at[1] - y
                n = math.hypot(ex, ey)
                k = min(1.0, 0.08 / max(n, 1e-6))
                c, s = math.cos(th), math.sin(th)
                self.state, self.note = 'turning', 'floor survey: a full turn here, %.0f degrees to go' % math.degrees(self.spin_left)
                self.cmd = (k * (c * ex + s * ey), k * (-s * ex + c * ey), SPIN_W)
                return self.cmd
            if math.hypot(gx - x, gy - y) < ARRIVE:
                self.v = 0.0
                if self.spin:
                    self.spin_at, self.spin_left, self.spin_th = (x, y), 2 * math.pi + 0.15, th
                    return (0.0, 0.0, 0.0)
                self._next_goal('reached')
                return (0.0, 0.0, 0.0)

            # Is the path we have still clear? Look LOOK_AHEAD along it.
            need_plan = self.path is None
            self.block_at = None
            if self.path is not None:
                dd = np.hypot(self.path[self.at:self.at + 40, 0] - x, self.path[self.at:self.at + 40, 1] - y)
                self.at += int(np.argmin(dd))
                off = float(dd.min())
                here = self.clear_at(x, y)
                k = self.at
                while k < len(self.path) and self.seg[k] - self.seg[self.at] < LOOK_AHEAD:
                    px, py = self.path[k]
                    # Near the robot the path may be as tight as the robot already is (leaving a tight spot).
                    need = R_CHECK if self.seg[k] - self.seg[self.at] > 0.3 else min(R_CHECK, here - 0.01)
                    if self.clear_at(px, py) < need:
                        self.block_at = (float(px), float(py), float(self.seg[k] - self.seg[self.at]))
                        break
                    k += 1
                if self.block_at or off > 0.30:
                    need_plan = True
            if need_plan and now - self.replan_t > 0.3:
                self.replan_t = now
                p = self.plan((x, y), self.goal)
                if p is not None and len(p) >= 2:
                    self.set_path(p)
                    self.block_at = None
                    self.blocked_since = None
                    self.state, self.note = 'driving', ''
                else:
                    self.path = None
            if self.path is None or self.block_at:
                # Nothing clear to follow: stand still, keep looking. Give up on this goal after a while.
                self.v = 0.0
                self.blocked_since = self.blocked_since or now
                self.state = 'blocked'
                self.note = 'no clear way to (%.2f, %.2f); waiting %.0f s' % (gx, gy, now - self.blocked_since)
                if now - self.blocked_since > 25.0:
                    self._next_goal('could not get to (%.2f, %.2f)' % (gx, gy))
                return (0.0, 0.0, 0.0)

            # Speed: slower in tight places, into bends, and coming up to the end.
            left = float(self.seg[-1] - self.seg[self.at])
            look = min(0.5, max(0.22, 0.22 + 0.7 * self.v))
            k = int(np.searchsorted(self.seg, self.seg[self.at] + look))
            k = min(k, len(self.path) - 1)
            tx, ty = self.path[k]
            k2 = min(len(self.path) - 1, int(np.searchsorted(self.seg, self.seg[self.at] + 0.6)))
            bend = 0.0
            if k2 > self.at + 1:
                h0 = math.atan2(*(self.path[self.at + 1] - self.path[self.at])[::-1])
                h1 = math.atan2(*(self.path[k2] - self.path[k2 - 1])[::-1])
                bend = abs(wrap(h1 - h0))
            both = self.sensors['lidar'] and self.sensors['depth']
            v_want = min(V_MAX if both else V_ONE_SENSOR,
                         0.10 + 1.6 * max(0.0, self.clear_at(x, y) - ROBOT_R),
                         V_MAX * max(0.35, 1.0 - bend / 1.6),
                         math.sqrt(2 * 0.35 * max(0.0, left)) + 0.04)
            # Face along the path; while badly off, turn before moving (the camera must see the way).
            if left > 0.25:
                kh = min(len(self.path) - 1, k + 1)
                want_th = math.atan2(self.path[kh][1] - self.path[max(0, kh - 3)][1], self.path[kh][0] - self.path[max(0, kh - 3)][0])
                self.end_th = want_th
            else:
                # The last quarter metre: keep the heading it came in on. (Not 'whatever it is now':
                # with a no-grip turn added to that the robot span on the spot for good, 2026-12-02.)
                want_th = self.end_th if self.end_th is not None else th
            # The floor: where it is warped under the wheels, turn to the heading that puts all
            # four down (the nearest of its four quarter turns to the way we are going), and go
            # gently. Looks at where the robot is and a wheelbase ahead, and takes the worse.
            self.aligned = None
            if self.use_floor and left > 0.25:
                k3 = min(len(self.path) - 1, int(np.searchsorted(self.seg, self.seg[self.at] + 2 * WHEEL_HALF)))
                fl = [f for f in (self.floor_at(x, y), self.floor_at(*self.path[k3])) if f and f[1] >= self.floor_align]
                if fl:
                    head, warp = max(fl, key=lambda f: f[1])
                    want_th = want_th + wrap(4.0 * (head - want_th)) / 4.0
                    self.aligned = (want_th, warp)
                    v_want = min(v_want, V_ROUGH)
            if now < self.bias_until:
                want_th += self.bias              # getting off a patch with no grip: travel turned to one side
            eth = wrap(want_th - th)
            if abs(eth) > math.radians(50):
                v_want = min(v_want, 0.04)
            elif abs(eth) > math.radians(20):
                v_want = min(v_want, 0.15)
            self.v = min(v_want, self.v + A_MAX * dt)
            dx, dy = tx - x, ty - y
            n = math.hypot(dx, dy) or 1.0
            vx, vy = self.v * dx / n, self.v * dy / n
            c, s = math.cos(th), math.sin(th)
            wz = max(-W_MAX, min(W_MAX, 2.0 * eth))
            self.state, self.note = 'driving', '' if both else 'one sensor only: ' + ('lidar' if self.sensors['lidar'] else 'depth camera')
            # Not getting anywhere: the wheels have no grip here (the floor is uneven: often only two
            # wheels bear). Turn to one side, which puts the weight on other wheels, and carry on
            # along the path turned like that for a while. More each time, to either side; then give up.
            if self.stuck_at and math.hypot(x - self.stuck_at[0], y - self.stuck_at[1]) > 0.6:
                self.tries, self.stuck_at = 0, None
            if self.progress is None or math.hypot(x - self.progress[1], y - self.progress[2]) > 0.05 or abs(eth) > math.radians(15):
                self.progress = (now, x, y)
            elif now - self.progress[0] > 2.5:
                self.tries += 1
                self.unstuck += 1
                self.progress, self.stuck_at = None, (x, y)
                if self.tries > 6:
                    self._next_goal('no grip: gave up on (%.2f, %.2f)' % (gx, gy))
                    return (0.0, 0.0, 0.0)
                self.bias = math.radians(35) * ((self.tries + 1) // 2) * (1 if self.tries % 2 else -1)
                self.bias_until = now + 8.0
            if self.aligned:
                self.note = 'uneven floor (%.1f mm under the wheels): squared up to it at %+.0f degrees' % (self.aligned[1], math.degrees(wrap(self.aligned[0])))
            if now < self.bias_until:
                self.note = 'no grip here: travelling turned %+.0f degrees (try %d)' % (math.degrees(self.bias), self.tries)
            self.cmd = (c * vx + s * vy, -s * vx + c * vy, wz)
            return self.cmd

    # ── for the page ────────────────────────────────────────
    def snapshot(self, now):
        with self.lock:
            def cells(until):
                rr, cc = np.nonzero(until > now)
                return [[round(X0 + (c + 0.5) * RES, 3), round(Y0 + (r + 0.5) * RES, 3)] for r, c in zip(rr.tolist(), cc.tolist())]
            return {'t': round(now, 2), 'state': self.state, 'note': self.note,
                    'pose': None if self.pose is None else [round(float(v), 3) for v in self.pose],
                    'goal': self.goal, 'queue': self.queue, 'loop': self.loop,
                    'path': None if self.path is None else np.round(self.path[::2], 3).tolist() + [np.round(self.path[-1], 3).tolist()],
                    'at': self.at // 2, 'v': round(self.v, 3), 'block': self.block_at,
                    'lidar': cells(self.lidar_until), 'depth': cells(self.depth_until),
                    'sensors': self.sensors, 'unstuck': self.unstuck, 'plan_ms': round(self.plan_ms, 1),
                    'clearance': None if self.pose is None else round(self.clear_at(self.pose[0], self.pose[1]), 2),
                    'floor': {'have': self.floor_head is not None, 'use': self.use_floor,
                              'align_mm': None if self.floor_head is None else self.floor_align,
                              'here': None if self.pose is None else self.floor_at(self.pose[0], self.pose[1]),
                              'aligned': self.aligned},
                    'extent': [X0, X1, Y0, Y1], 'robot_r': ROBOT_R}
