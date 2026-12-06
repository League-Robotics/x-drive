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
           quarter turn from it) and how bad the worst heading is there: by
           how many counts/s the light pair of wheels ran ahead when the
           robot turned on the spot in the survey (about 150 is a wheel in
           the air).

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

from gridmap import RES2, SHOP_X1, SHOP_Y1, X0, X1, Y0, Y1

RES = 0.05
F = int(round(RES / RES2))            # 1 cm cells per planning cell
NY, NX = int(round((Y1 - Y0) / RES)), int(round((X1 - X0) / RES))

ROBOT_R = 0.24        # half the robot's width over the wheels, m
R_PLAN = 0.27         # plan no nearer than this to anything (the least: tight aisles, the yard door)
R_WIDE = 0.34         # ...but first try this far: the chassis is a 0.48 m square, its corners reach 0.34 m
                      # from the centre, and a path planned at 0.27 caught a corner on things it passed at an
                      # angle (Eric, 2026-12-05: stuck on the welder cart's base, which the lidar looks over)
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
LAG = 0.25            # s from a command to the robot moving that way (navigator tick, drive node's reference delay, wheels)
K_CROSS, PULL_MAX = 2.0, 0.15     # pull back onto the path: m/s per m off it, and the most
FLYBY = 0.25          # m: a stop that is not the last counts as visited this near, without stopping ('flyby')
SPIN_W = 0.5          # rad/s, the full turn at each stop of a floor survey
WHEEL_HALF = 0.18     # m: the wheels touch the floor at (+-0.18, +-0.18) in base_link (0.254 m from the
                      # centre, from the measured counts per rad/s against counts per m/s)
V_ROUGH = 0.18        # m/s over floor where the four wheels cannot all bear
FLOOR_SNAP = math.radians(20)   # how far from the way it is going the robot turns to suit the floor
DIAG_FULL, DIAG_STOP = math.radians(15), math.radians(35)   # full speed with the move this near a body axis; creep beyond
RECOVER = (20, -20, 90, -90)    # no grip: travel turned this much, in turn. A quarter turn is all four wheels again, sideways
RECOVER_FF = (20, -20, 35, -35)  # ...driving like a car (face_forward): turn the body this much on the spot, then drive on
                                 # (Eric, 2026-12-05: "when it can't translate, rotate"; on a floor warp turned to the
                                 # survey's good heading first). Before, face_forward never turned: it counted and gave up.
DEPTH_BLIND = 0.60    # m: depth marks this near the robot and out of the camera's view cannot be looked at again...
DEPTH_BLIND_KEEP = 5.0    # ...so they are dropped after this long, not DEPTH_KEEP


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
    tmpl = tmpl[:n, :n]                    # the shop is the low rows; the strip outside is not fitted to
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
        if mx > SHOP_X1 + 1.0:            # the shop's own edge: the frame was widened past it (2026-12-02)
            tx -= n * res
        if my > SHOP_Y1 + 1.0:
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


# ── outside: fit to the drawn yard model, not to lidar counts ─────────────────
# The count grid has nothing past the north wall: counting there with a drifting pose painted walls
# across the patio and the counts were cleared (2026-12-04). So out there the scan is fitted to the
# outlines of Eric's boxes (shop_model.json) and the north wall's outer face, drawn into the field
# the Localizer slides scans over. Only for finding the pose: the planner's map is unchanged.
# The patio is a long strip: these outlines pin x and heading well (4 cm) but hardly y, along it
# (2026-12-05: ICP started 0.5 and 1 m off along the patio fitted as well). y comes from the wall
# tags (sensor_api.py, tag_fix()).
NORTH_FACE_X = 2.667               # the north wall's outer face (tags 2 and 3 are taped on it)
NORTH_FACE_Y = ((-3.34, -0.62), (0.38, 2.99))    # less the yard door's gap (jambs ~0.5 m either side of y -0.12)
GARAGE_IN = (-4.06, 2.63, -3.32, 2.96)           # x0, x1, y0, y1 a little inside the garage's outer walls


def outside_field(field):
    """Overwrite `field` (2 cm cells) outside the garage with the model's outlines. Returns the
    number of model segments drawn (0: no model)."""
    fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'shop_model.json')
    try:
        m = __import__('json').load(open(fn))
    except (OSError, ValueError):
        return 0
    segs = [((NORTH_FACE_X, a), (NORTH_FACE_X, b)) for a, b in NORTH_FACE_Y]
    gx0, gx1, gy0, gy1 = GARAGE_IN
    for b in m['boxes']:
        c = b['corners']
        for k in range(len(c)):
            a_, b_ = c[k], c[(k + 1) % len(c)]
            mid = ((a_[0] + b_[0]) / 2, (a_[1] + b_[1]) / 2)
            if gx0 < mid[0] < gx1 and gy0 < mid[1] < gy1:
                continue                    # inside the garage (and the walls' inner faces): the counts do that
            segs.append((tuple(a_), tuple(b_)))
    h, w = field.shape
    img = np.zeros((h, w), np.float32)
    px = lambda p: (int(round((p[0] - X0) / 0.02)), int(round((p[1] - Y0) / 0.02)))
    for a_, b_ in segs:
        cv2.line(img, px(a_), px(b_), 1.0, 1)
    # 3x the count grid's weight: thin drawn lines and unmodelled clutter (a trash can, a tarp) fit a
    # scan at about a third of what the shop's counted walls do (2026-12-05: 0.36 at the tag-fixed pose)
    model = cv2.GaussianBlur(cv2.GaussianBlur(img, (0, 0), 1.0) * 2.0, (0, 0), 2.0) * 6.0
    out = np.ones((h, w), bool)
    # (clamped at 0: the garage's south wall is past the grid's edge, and a negative start made the slice
    # empty, so the model replaced the field inside too and the robot was lost indoors, 2026-12-05)
    r0, r1 = max(0, int((gy0 - Y0) / 0.02)), max(0, int((gy1 - Y0) / 0.02))
    c0, c1 = max(0, int((gx0 - X0) / 0.02)), max(0, int((gx1 - X0) / 0.02))
    out[r0:r1, c0:c1] = False
    field[out] = model[out] - 0.1 * (model[out] < 0.05)       # a little below zero where no outline is
    return len(segs)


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
        self.outside_model = outside_field(self.field)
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

    # ── finding itself with no help (Eric, 2026-12-03: no reasoning by hand) ──
    # While lost, every scan goes into a local map kept by odometry (remember()), so the fit to
    # the whole grid is of everything seen lately, not one scan; and each ceiling tag the up
    # camera sees puts the robot on a known circle round the tag's place, one point of it per
    # heading, of which the lidar picks the heading that fits (ceiling_fix()).
    def remember(self, pts_base, odom):
        # Only the last KEEP_M m of travel: odometry bends a longer walk (2026-12-03: a 3 m walk's
        # map fitted 0.4 m and 3 degrees off, where one scan at the end fitted right).
        KEEP_M = 1.5
        sub = getattr(self, 'sub', None)
        if sub is None:
            sub = self.sub = {'scans': [], 'at': None, 'gone': 0.0, 'pts': np.zeros((0, 2), np.float32)}
        if sub['at'] is not None:                        # a new scan only after moving or turning a little
            ax, ay, ath = sub['at']
            step = math.hypot(odom[0] - ax, odom[1] - ay)
            if step < 0.10 and abs(wrap(odom[2] - ath)) < math.radians(8):
                return
            sub['gone'] += step
        sub['at'] = odom
        p = pts_base[np.hypot(pts_base[:, 0], pts_base[:, 1]) < 6.0]
        c, s = math.cos(odom[2]), math.sin(odom[2])
        q = np.c_[c * p[:, 0] - s * p[:, 1] + odom[0], s * p[:, 0] + c * p[:, 1] + odom[1]].astype(np.float32)
        sub['scans'] = [(g, a) for g, a in sub['scans'] if sub['gone'] - g <= KEEP_M] + [(sub['gone'], q)]
        allp = np.concatenate([a for _, a in sub['scans']])
        _, keep = np.unique(np.floor(allp / 0.03).astype(np.int32), axis=0, return_index=True)   # one point per 3 cm cell
        sub['pts'] = allp[np.sort(keep)]

    def forget(self):
        self.sub = None

    def local_map(self, odom):
        """The remembered points in base_link at odometry pose odom (Nx2), or None."""
        sub = getattr(self, 'sub', None)
        if sub is None or not len(sub['pts']):
            return None
        d = sub['pts'] - np.array(odom[:2], np.float32)
        c, s = math.cos(odom[2]), math.sin(odom[2])
        return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]

    def fit_at(self, pts, pose):
        """How well points (base_link) lie on the grid with the robot at pose: the mean of the field."""
        f, (h, w) = self.field, self.field.shape
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ix = np.floor((c * pts[:, 0] - s * pts[:, 1] + pose[0] - X0) / 0.02).astype(int)
        iy = np.floor((s * pts[:, 0] + c * pts[:, 1] + pose[1] - Y0) / 0.02).astype(int)
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        return float(np.where(ok, f[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)], -0.5).mean()) if len(pts) else -1.0

    def best_near(self, pts, pose, shift=0.12, turn=3.0):
        """The best pose within shift m and turn degrees of pose, and its fit."""
        best = (self.fit_at(pts, pose), pose)
        for dth in np.radians(np.arange(-turn, turn + 0.01, 1.0)):
            for dx in np.arange(-shift, shift + 0.001, 0.04):
                for dy in np.arange(-shift, shift + 0.001, 0.04):
                    q = (pose[0] + dx, pose[1] + dy, pose[2] + dth)
                    sc = self.fit_at(pts, q)
                    if sc > best[0]:
                        best = (sc, q)
        return best

    def ceiling_fix(self, sightings, pts):
        """sightings: [(tag x, tag y, (u, v) in the robot frame: the tag's offset from base_link
        on the ceiling)]. Every heading puts the robot at one place; the lidar points (base_link)
        pick the heading. Returns (score, pose, runner_up) or None."""
        if not sightings or pts is None or len(pts) < 60:
            return None
        pts = pts[::max(1, len(pts) // 600)]
        res = []
        for thd in range(0, 360, 2):
            th = math.radians(thd)
            c, s = math.cos(th), math.sin(th)
            xs = [(tx - (c * u - s * v), ty - (s * u + c * v)) for tx, ty, (u, v) in sightings]
            x, y = np.mean(xs, axis=0)
            spread = max(math.hypot(a - x, b - y) for a, b in xs)
            if spread > 0.35:                         # two tags that disagree at this heading
                continue
            res.append((self.fit_at(pts, (x, y, th)), (float(x), float(y), th)))
        if not res:
            return None
        res.sort(key=lambda r: -r[0])
        sc, pose = res[0]
        other = max((r[0] for r in res if abs(wrap(r[1][2] - pose[2])) > math.radians(20)), default=-1.0)
        sc, pose = self.best_near(pts, pose, 0.20, 4.0)
        return sc, pose, other

    def try_ceiling(self, sightings, pts, odom):
        r = self.ceiling_fix(sightings, pts)
        if r is None:
            return False
        sc, pose, other = r
        self.info = {'how': 'ceiling tag + lidar', 'score': round(sc, 3), 'runner_up': round(other, 3), 'tags': len(sightings)}
        if sc < 0.5 or sc - other < 0.12:
            return False
        self._set_from(pose, odom)
        self.low_since, self.hint = None, None
        self.forget()
        return True

    def find(self, pts_base, odom, near=None):
        """Fit the scan, with everything seen lately (local_map), to the whole grid. True if it
        found a clear best place. near: the shop pose odometry gives now (going by odometry):
        a fit far from it is taken only with no close rival at all (2026-12-03 a single-scan
        fit of 2.2 put the robot 4.7 m from where it was)."""
        near_pose = near
        tries = [('one scan', pts_base[np.hypot(pts_base[:, 0], pts_base[:, 1]) < 7.0])]
        sub = self.local_map(odom)
        if sub is not None and len(sub) > 1.5 * len(pts_base):
            sub = sub[np.hypot(sub[:, 0], sub[:, 1]) < 7.0]
            tries.insert(0, ('local map, %d points' % len(sub), sub[::max(1, len(sub) // 3000)]))
        hint = getattr(self, 'hint', None)
        for what, pts in tries:
            fit = match_anchor(self.grid, pts)
            near = bool(fit and hint and math.hypot(fit['x'] - hint[0], fit['y'] - hint[1]) < 0.6)
            ok = fit and fit['score'] >= (0.6 if near else 0.9) and (near or fit['runner_up'] <= 0.88 * fit['score'])
            if ok or what == tries[-1][0]:
                pts_base = pts
                break
        self.info = dict(fit or {}, how='whole grid (%s)' % what, fit_score=(fit or {}).get('score'))
        # Told roughly where it is (POST /api/nav/fit {x, y}): a fit that lands there is taken on
        # less evidence than one that has to stand on its own.
        hint = getattr(self, 'hint', None)
        near = bool(fit and hint and math.hypot(fit['x'] - hint[0], fit['y'] - hint[1]) < 0.6)
        if not fit or fit['score'] < (0.6 if near else 0.9) or (not near and fit['runner_up'] > 0.88 * fit['score']):
            return False
        if near_pose is not None:
            far = math.hypot(fit['x'] - near_pose[0], fit['y'] - near_pose[1]) > 1.5 or abs(wrap(fit['rot'] - near_pose[2])) > math.radians(30)
            if far and fit['runner_up'] > 0.6 * fit['score']:
                return False
        self.hint = None
        self._set_from((fit['x'], fit['y'], fit['rot']), odom)        # base_link's origin and heading in the shop
        self.low_since = None
        self.forget()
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
            # On the patio (north of the north wall) the scan barely pins y, along it: the nudges slid y
            # 12 cm a step against the tags (2026-12-05). y there comes from the wall tags (sensor_api).
            gy = gain * (0.2 if pred[0] > NORTH_FACE_X + 0.05 else 1.0)
            self._set_from((pred[0] + gain * best[2] * 0.02, pred[1] + gy * best[3] * 0.02, pred[2] + gain * best[1]), odom)
        self.info = {'how': 'scan to grid', 'score': self.score, 'nudge_cm_deg': [round(best[2] * 2.0, 1), round(best[3] * 2.0, 1), round(math.degrees(best[1]), 1)]}

    def lost(self, now):
        """No place in the shop at all. A poor fit does not make it lost: it drives on by
        odometry from the last good fit (unsure()) and keeps trying to fit again (Eric,
        2026-12-03: "you can totally drive blind"; it used to drop the pose after 3 s of poor
        fit, and then refused to drive or turn, outside and wherever the grid was thin)."""
        return self.O is None

    def unsure(self, now):
        """Going by odometry: the scans have not fitted the grid for 3 s."""
        return self.O is not None and self.low_since is not None and now - self.low_since > 3.0


# ── walking the aisles with no map, to find itself ─────────────────────────────
class AisleWalker:
    """Drive down the middle of whatever aisle the robot is in, by the live lidar alone (no map,
    no pose in the shop), while the Localizer gathers what it sees and keeps trying to fit it.
    Holds a way to go in the odometry frame, keeps it while there is room ahead, centres itself
    between what is on either side, and at the end of an aisle takes the clearest way that is not
    back. Stops every STOP_EVERY m for a moment (a still robot for the ceiling camera and the
    whole-grid fit), and gives up after MAX_M m or MAX_S s."""
    V, HALF, AHEAD_MIN = 0.15, 0.30, 0.70        # m/s; half the width kept clear; room wanted ahead
    STOP_EVERY, PAUSE, MAX_M, MAX_S = 0.8, 2.0, 10.0, 150.0

    def __init__(self):
        self.on = False
        self.note = ''

    def start(self, now):
        self.on, self.t0, self.dir, self.last, self.gone, self.leg, self.pause_until = True, now, None, None, 0.0, 0.0, now + 1.5
        self.note = 'looking round before moving'

    def stop(self, why):
        self.on, self.note = False, why

    def clear_run(self, pts, ang):
        """How far the robot can go along base-frame direction ang before something within HALF of its line."""
        c, s = math.cos(ang), math.sin(ang)
        along, side = c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]
        hit = (along > 0.05) & (np.abs(side) < self.HALF)
        return float(along[hit].min()) if hit.any() else 6.0

    def cmd(self, now, pts, odom):
        """pts: lidar points in base_link (Nx2); odom: (x, y, yaw). The body velocity, or None when done."""
        if not self.on:
            return None
        if self.last is not None:
            step = math.hypot(odom[0] - self.last[0], odom[1] - self.last[1])
            self.gone += step; self.leg += step
        self.last = odom
        if self.gone > self.MAX_M or now - self.t0 > self.MAX_S:
            self.stop('walked %.1f m without finding myself: gave up' % self.gone)
            return (0.0, 0.0, 0.0)
        if now < self.pause_until:
            return (0.0, 0.0, 0.0)
        if self.leg > self.STOP_EVERY:
            self.leg, self.pause_until = 0.0, now + self.PAUSE
            self.note = 'stopped a moment to look (%.1f m walked)' % self.gone
            return (0.0, 0.0, 0.0)
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < 5.0]
        if len(pts) < 30:
            return (0.0, 0.0, 0.0)
        cands = np.radians(np.arange(-180, 180, 10))
        runs = np.array([self.clear_run(pts, a) for a in cands])
        if self.dir is None:                          # the start: the longest clear way
            k = int(np.argmax(runs))
            self.dir = wrap(odom[2] + cands[k])
        rel = wrap(self.dir - odom[2])
        if self.clear_run(pts, rel) < self.AHEAD_MIN:
            # End of the aisle: the clearest way that is not back where it came from.
            back = np.abs(np.vectorize(wrap)(cands - wrap(rel + math.pi))) < math.radians(60)
            score = np.where(back, runs * 0.3, runs)
            k = int(np.argmax(score))
            if runs[k] < self.AHEAD_MIN:
                self.note = 'boxed in: turning to look'
                return (0.0, 0.0, 0.5)
            self.dir = wrap(odom[2] + cands[k]); rel = cands[k]
        # Line up with the aisle: the way with the most room within 30 degrees of the way held.
        near = np.abs(np.vectorize(wrap)(cands - rel)) <= math.radians(30)
        k = int(np.argmax(np.where(near, runs, -1)))
        if runs[k] > self.clear_run(pts, rel) + 0.5:
            self.dir = wrap(odom[2] + cands[k]); rel = cands[k]
        # Centre between the two sides, measured across the way held, a little ahead and behind.
        c, s = math.cos(rel), math.sin(rel)
        along, side = c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]
        band = (along > -0.3) & (along < 0.8)
        left = side[band & (side > 0)].min() if (band & (side > 0)).any() else 1.5
        right = -side[band & (side < 0)].max() if (band & (side < 0)).any() else 1.5
        lat = float(np.clip(0.8 * (min(left, 1.5) - min(right, 1.5)) / 2, -0.08, 0.08))
        run = self.clear_run(pts, rel)
        v = self.V * min(1.0, max(0.4, (run - 0.4) / 0.8))
        wz = float(np.clip(1.5 * rel, -0.6, 0.6))            # face the way it goes: the depth camera looks ahead
        vx, vy = v * c - lat * s, v * s + lat * c
        if abs(rel) > math.radians(35):                       # turn to it first
            vx, vy = 0.0, 0.0
        self.note = 'walking the aisle: %.1f m walked, %.1f m clear ahead' % (self.gone, run)
        return (float(vx), float(vy), wz)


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
        self.rot = None               # (heading, until): turning on the spot to get grip back (face_forward)
        self.sensors = {'lidar': False, 'depth': False}
        self.block_at = None
        self.plan_ms = 0.0
        self.base_png = (None, b'')
        self.spin, self.spin_left, self.spin_at, self.spin_th = False, 0.0, None, 0.0
        self.spin_dir, self.spin_why = 1.0, ''     # +1 left (anticlockwise); what the turn is for
        self.floor_file = os.path.join(os.path.dirname(allowed_file), 'floor.npz')
        self.floor_key, self.floor_head, self.floor_warp, self.floor_align = None, None, None, 9e9
        self.use_floor = False        # the floor survey (topography) is not used: drive straight instead (Eric, 2026-12-03)
        self.end_th = None
        self.flyby = False
        self.trac = None              # (x, y, heading) where the drive node last turned for grip
        self.track = True             # follow the line with cross-track feedback (False: aim at a point ahead)
        self.off = 0.0                # m off the path
        self.off_now = 0.0            # the same, measured the same way whichever follower is on
        # Slowing for tight places and for bends. Were 1.6, 0.35 and 1.6 until 2026-12-02, when they
        # held the speed down for 34 s and 40 s of a 107 s lap.
        self.k_room, self.bend_min, self.bend_span = 2.5, 0.5, 2.5
        self.limit = ''
        self.drive4 = True            # face the way it moves, so all four wheels drive
        # Face forward: the front (the 3D camera) along the way it travels, always, unless told to
        # strafe. No turning to suit the floor survey, no slip bias, no keeping a grip turn of the
        # drive node's (Eric, 2026-12-03: "you go just any old which way"; driving along its own x
        # axis all four wheels push). The floor still slows it on rough patches.
        self.face_forward = True
        self.depth_last = np.zeros((NY, NX), np.float64)       # when each cell last had depth points
        self.block_log = os.path.join(os.path.dirname(allowed_file), 'blocked.jsonl')
        self.block_logged = 0.0
        self.v_rough = V_ROUGH
        self.v_max = V_MAX            # this run's top speed (POST /api/nav/goto or tour, 'vmax')
        self.aligned = None           # (heading asked for because of the floor, how rough there) or None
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
        # Eric's boxes (shop_model.json) are solid all over: the lidar, 0.31 m up, sees a bench's or a
        # cabinet's legs and plans under its top (2026-12-05: caught the wooden workbench's corner at
        # (-1.19, 1.28) on the way from tag 7 to tag 5).
        area = self.shop_area()
        if area is not None:
            self.static |= ~area
        try:
            a = np.load(self.allowed_file)['allowed'].astype(bool)
            self.allowed = a.reshape(NY, F, NX, F).mean(axis=(1, 3)) >= 0.5
        except (OSError, KeyError, ValueError):
            self.allowed = np.ones((NY, NX), bool)
        self.base_png = (None, b'')

    def refresh_floor(self):
        """Load floor.npz when it changes: 'head' (rad, the heading that puts all four wheels down,
        good every quarter turn; NaN where the floor is not surveyed), 'rough' (counts/s the light
        wheels run ahead at the worst heading), 'align_at' (turn to 'head' where rough is over this)."""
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
                self.floor_head, self.floor_warp = z['head'].astype(np.float32), z['rough'].astype(np.float32)
                self.floor_align = float(z['align_at'])
        except (OSError, KeyError, ValueError):
            pass

    def floor_at(self, x, y):
        """(heading, how rough) of the surveyed floor at a place, or None."""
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
                flat = flat[n >= 3]
                # Seen in two frames, 0.05 to 1 s apart, before it counts: one frame's speckle, or the
                # floor taken for a thing while the robot rocks, does not.
                age = now - self.depth_last.ravel()[flat]
                self.depth_until.ravel()[flat[(age > 0.05) & (age < 1.0)]] = now + DEPTH_KEEP
                self.depth_last.ravel()[flat] = now
            if self.pose is not None:
                # Marks beside or behind the robot and nearer than the camera can focus are never
                # looked at again, so 'looked, not there' cannot clear them. In the west aisle they
                # left no path for the full DEPTH_KEEP, three times a lap (2026-12-02).
                yy, xx = np.mgrid[0:NY, 0:NX]
                ex, ey = X0 + (xx + 0.5) * RES - self.pose[0], Y0 + (yy + 0.5) * RES - self.pose[1]
                near = np.hypot(ex, ey) < DEPTH_BLIND
                if cam is not None:
                    near &= ~inview
                self.depth_until[near] = np.minimum(self.depth_until[near], now + DEPTH_BLIND_KEEP)
        self.sensors = {'lidar': lidar_xy is not None, 'depth': depth_xy is not None}
        obst = self.static | ~self.allowed | (self.lidar_until > now) | (self.depth_until > now)
        if self.pose is not None:                       # never the robot itself
            r, c = to_cell(self.pose[0], self.pose[1])
            obst[max(0, r - 3):r + 4, max(0, c - 3):c + 4] &= ~self._disc(r, c, 0.20)[max(0, r - 3):r + 4, max(0, c - 3):c + 4]
        self.dist = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * RES

    def _log_block(self, now, x, y, th):
        """What stands within a metre when no way can be found, for looking at afterwards."""
        try:
            import json
            def near(until):
                rr, cc = np.nonzero(until > now)
                px, py = X0 + (cc + 0.5) * RES - x, Y0 + (rr + 0.5) * RES - y
                k = np.hypot(px, py) < 1.0
                return [[round(float(a), 2), round(float(b), 2), round(float(u - now), 1)] for a, b, u in zip(px[k], py[k], until[rr[k], cc[k]])]
            with open(self.block_log, 'a') as f:
                f.write(json.dumps({'t': round(now, 1), 'pose': [round(x, 3), round(y, 3), round(th, 3)], 'goal': self.goal,
                                    'block': self.block_at, 'room': round(self.clear_at(x, y), 2),
                                    'depth': near(self.depth_until), 'lidar': near(self.lidar_until)}) + '\n')
        except OSError:
            pass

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
        """Nx2 smooth path in the shop frame from start to goal, or None. Wide (R_WIDE) if there is
        such a way, else as tight as R_PLAN allows."""
        for r in (R_WIDE, R_PLAN):
            p = self._plan(start, goal, r)
            if p is not None:
                self.plan_r = r
                return p
        return None

    def _plan(self, start, goal, R_PLAN):
        t0 = time.time()
        d = self.dist
        s, g = to_cell(*start), to_cell(*goal)
        if not (0 <= g[0] < NY and 0 <= g[1] < NX and 0 <= s[0] < NY and 0 <= s[1] < NX):
            return None
        r_end = min(R_PLAN, 0.27)                        # the goal's own surroundings: never moved for the wide pass
        if d[g] < r_end:                                # the goal is too near something: the nearest place that is not
            rr, cc = np.nonzero((d >= r_end) & self._disc(g[0], g[1], 0.45))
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
                    # Too near something. Allowed only to get away from where the robot already is,
                    # or (wide pass) in the last 0.6 m to a goal that is itself in a tight spot.
                    if not (d[n] >= 0.10 and d[n] >= d[cur] and math.hypot(n[0] - s[0], n[1] - s[1]) * RES < 0.6) and \
                            not (d[n] >= r_end and math.hypot(n[0] - g[0], n[1] - g[1]) * RES < 0.6):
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

    def shop_area(self):
        """Cells not in one of Eric's boxes or the garage's walls (shop_model.json, beside this file:
        pis/slam/shop_model/model.json), or None when there is no such file. Outside the garage
        (the work patio) counts: the tour goes there too, round the walls (Eric, 2026-12-03)."""
        fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'shop_model.json')
        try:
            m = __import__('json').load(open(fn))
        except (OSError, ValueError):
            return None
        cell = lambda pts: np.array([[(x - X0) / RES, (y - Y0) / RES] for x, y in pts]).round().astype(np.int32)
        area = np.ones((NY, NX), np.uint8)
        for b in m['boxes']:
            cv2.fillPoly(area, [cell(b['corners'])], 0)
        return area.astype(bool)

    def tour(self, spacing=0.9):
        """The tour, kept until the map changes: {'stops': [(x, y)...], 'legs': [[(x, y)...]...]}.
        Stops spread along the middle of every aisle (garage and work patio: outside Eric's boxes and
        the walls, on floor the lidar has seen through and inside the allowed area). They are visited in
        the order of a walk down the aisles: the shortest tree joining them by driving distance,
        walked depth first, so each stop is a short drive from the one before. Leg k is the drive
        from stop k to stop k+1 (the last one back to the first), going round what is in the way."""
        key = (self.static_key, spacing)
        if getattr(self, '_tour', (None,))[0] == key:
            return self._tour[1]
        seen = self.grid.lidar_pass.reshape(NY, F, NX, F).sum(axis=(1, 3)) > 0
        obst = self.static | ~self.allowed | ~seen
        area = self.shop_area()
        if area is not None:
            obst |= ~area
        d = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * RES
        room = d >= R_PLAN
        n, lab = cv2.connectedComponents(room.astype(np.uint8), connectivity=8)
        if n < 2:
            return {'stops': [], 'legs': []}
        reach = lab == 1 + int(np.argmax(np.bincount(lab[room])[1:]))          # the biggest connected floor
        ridge = reach & (d >= R_PLAN + 0.03) & (d >= cv2.dilate(d, np.ones((5, 5), np.uint8)) - 1e-6)
        rr, cc = np.nonzero(ridge)
        pts = []
        for k in np.argsort(-d[rr, cc]):
            x, y = to_xy(rr[k], cc[k])
            if all(math.hypot(x - q[0], y - q[1]) >= spacing for q in pts):
                pts.append((round(x, 2), round(y, 2)))
        if not pts:
            return {'stops': [], 'legs': []}
        fields = [self._drive_dist(reach, p) for p in pts]
        D = np.array([[f[to_cell(*q)] for q in pts] for f in fields])
        D = np.minimum(D, D.T)
        # Prim's tree from the stop nearest the garage's middle... any start does: it is a loop.
        nn = len(pts)
        start = int(np.argmin([math.hypot(x + 0.7, y + 0.2) for x, y in pts]))
        inn, par, best = {start}, {}, D[start].copy()
        frm = np.full(nn, start)
        kids = {i: [] for i in range(nn)}
        while len(inn) < nn:
            cand = [i for i in range(nn) if i not in inn and np.isfinite(best[i])]
            if not cand:
                break
            j = min(cand, key=lambda i: best[i])
            inn.add(j); kids[int(frm[j])].append(j)
            for i in range(nn):
                if i not in inn and D[j, i] < best[i]:
                    best[i], frm[i] = D[j, i], j
        depth = {}
        def deep(i):
            depth[i] = 1 + max((deep(k) for k in kids[i]), default=0)
            return depth[i]
        deep(start)
        order, stack = [], [start]
        while stack:                     # depth first; the deepest branch last, so the walk ends far out
            i = stack.pop(); order.append(i)
            stack.extend(sorted(kids[i], key=lambda k: -depth[k]))
        stops = [pts[i] for i in order]
        legs = []
        for a_, b_ in zip(order, order[1:] + order[:1]):
            legs.append(self._walk_back(fields[a_], pts[b_]))
        out = {'stops': stops, 'legs': legs}
        self._tour = (key, out)
        return out

    def tour_points(self, spacing=0.9):
        return self.tour(spacing)['stops']

    @staticmethod
    def _walk_back(dist, end):
        """The shortest drive to end, down the distance field from its start, as a few points."""
        r, c = to_cell(*end)
        if not np.isfinite(dist[r, c]):
            return []
        cells, h, w = [(r, c)], dist.shape[0], dist.shape[1]
        while dist[r, c] > 0:
            nb = [(dist[r + dr, c + dc], r + dr, c + dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1)
                  if (dr or dc) and 0 <= r + dr < h and 0 <= c + dc < w]
            v, r2, c2 = min(nb)
            if v >= dist[r, c]:
                break
            r, c = r2, c2; cells.append((r, c))
        xy = np.array([to_xy(r, c) for r, c in cells[::-1]], np.float32)
        if len(xy) > 2:
            xy = cv2.approxPolyDP(xy.reshape(-1, 1, 2), 0.04, False).reshape(-1, 2)
        return [[round(float(x), 2), round(float(y), 2)] for x, y in xy]

    @staticmethod
    def _drive_dist(free, start):
        """Distance in metres from start to every cell of free, going round what is not free (inf beyond)."""
        r0, c0 = to_cell(*start)
        if not free[r0, c0]:
            rr, cc = np.nonzero(free)
            k = np.argmin((rr - r0) ** 2 + (cc - c0) ** 2)
            r0, c0 = rr[k], cc[k]
        dist = np.full(free.shape, np.inf)
        dist[r0, c0] = 0.0
        heap = [(0.0, r0, c0)]
        steps = [(dr, dc, math.hypot(dr, dc) * RES) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        h, w = free.shape
        while heap:
            g, r, c = heapq.heappop(heap)
            if g > dist[r, c]:
                continue
            for dr, dc, s in steps:
                n, m = r + dr, c + dc
                if 0 <= n < h and 0 <= m < w and free[n, m] and g + s < dist[n, m]:
                    dist[n, m] = g + s
                    heapq.heappush(heap, (g + s, n, m))
        return dist

    # ── commands (from HTTP threads) ────────────────────────
    def goto(self, points, loop=False, spin=False, vmax=None, flyby=False):
        """spin: turn a full circle at every stop (a floor survey: the tilt at every heading)."""
        with self.lock:
            pts = [(float(x), float(y)) for x, y in points]
            self.goal, self.queue, self.loop = pts[0], pts[1:], loop
            self.spin, self.spin_at, self.flyby = bool(spin), None, bool(flyby)
            self.spin_dir, self.spin_why = 1.0, 'floor survey: a full turn here'
            self.v_max = min(0.6, max(0.05, float(vmax))) if vmax else V_MAX
            self.all_goals = list(pts)
            self.path, self.state, self.note = None, 'planning', ''
            self.blocked_since, self.progress, self.tries = None, None, 0

    def turn(self, deg):
        """Turn on the spot by deg (positive: left, anticlockwise), then stop. The page's turn buttons."""
        with self.lock:
            if self.pose is None:
                return False
            x, y, th = self.pose
            self.goal, self.queue, self.loop, self.path = (x, y), [], False, None
            self.spin, self.flyby, self.all_goals = False, False, [(x, y)]
            self.spin_at, self.spin_left, self.spin_th = (x, y), math.radians(abs(deg)), th
            self.spin_dir = 1.0 if deg >= 0 else -1.0
            self.spin_why = 'turning %s %.0f degrees' % ('left' if deg >= 0 else 'right', abs(deg))
            self.state, self.note = 'turning', self.spin_why
            self.blocked_since, self.progress, self.tries = None, None, 0
            return True

    def stop(self, why='stopped'):
        with self.lock:
            self.goal, self.queue, self.path, self.loop = None, [], None, False
            self.state, self.note, self.v = 'idle', why, 0.0
            self.spin, self.spin_at = False, None

    def _next_goal(self, how):
        """This goal is finished (reached or given up on): on to the next, if there is one."""
        self.rot = None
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
    # The slowest commands that still turn the wheels. Below these the robot does not move, the
    # drive node calls it stuck and stops for 2 s, and driving 'just does not work' (Eric,
    # 2026-12-03; the slow crawl at the end of a goto or turn, worst on the patio concrete).
    V_FLOOR, W_FLOOR = 0.10, 0.40

    def tick(self, now, pose, lidar_xy, depth_xy, drive, dt, lidar_origin=None, cam=None):
        """pose: (x, y, yaw) in the shop frame or None. Returns the body velocity to send
        (vx forward, vy left, wz), or None when there is nothing to send. Never slower than
        the floor that turns the wheels, unless stopping."""
        cmd = self._tick(now, pose, lidar_xy, depth_xy, drive, dt, lidar_origin, cam)
        if cmd is None:
            return None
        vx, vy, wz = cmd
        v = math.hypot(vx, vy)
        if v < 0.05:                                          # turning on the spot (a small hold-in-place is kept)
            if 1e-3 < abs(wz) < self.W_FLOOR:
                wz = math.copysign(self.W_FLOOR, wz)
        elif v < self.V_FLOOR:
            vx, vy = vx * self.V_FLOOR / v, vy * self.V_FLOOR / v
        return (vx, vy, wz)

    def _tick(self, now, pose, lidar_xy, depth_xy, drive, dt, lidar_origin=None, cam=None):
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
                if self.spin_left <= math.radians(4.0):           # near enough: no creeping onto it
                    self.spin_at = None
                    self._next_goal('reached')
                    return (0.0, 0.0, 0.0)
                ex, ey = self.spin_at[0] - x, self.spin_at[1] - y
                n = math.hypot(ex, ey)
                k = min(1.0, 0.08 / max(n, 1e-6))
                c, s = math.cos(th), math.sin(th)
                self.state, self.note = 'turning', '%s, %.0f degrees to go' % (self.spin_why, math.degrees(self.spin_left))
                w = SPIN_W * min(1.0, max(0.35, self.spin_left / 0.4))     # ease off over the last 23 degrees
                self.cmd = (k * (c * ex + s * ey), k * (-s * ex + c * ey), self.spin_dir * w)
                return self.cmd
            passing = self.flyby and bool(self.queue) and not self.spin
            if passing and math.hypot(gx - x, gy - y) < FLYBY:
                self._next_goal('reached')            # a stop on the way: through it without stopping
                gx, gy = self.goal
            elif math.hypot(gx - x, gy - y) < ARRIVE:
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
                self.off_now = off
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
                if now - self.block_logged > 5.0:
                    self.block_logged = now
                    self._log_block(now, x, y, th)
                # Look round while waiting: the camera sweeps what it marked earlier (and clears what
                # is no longer there) instead of the marks timing out. First toward the goal.
                if now - self.blocked_since > 1.5:
                    e = wrap(math.atan2(gy - y, gx - x) - th)
                    first = now - self.blocked_since < 5.0 and abs(e) > math.radians(10)
                    return (0.0, 0.0, 0.5 * (1 if e > 0 else -1) if first else 0.5)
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
            lim = {'top': self.v_max if both else min(self.v_max, V_ONE_SENSOR),
                   'room': 0.12 + self.k_room * max(0.0, self.clear_at(x, y) - ROBOT_R),
                   'bend': self.v_max * max(self.bend_min, 1.0 - bend / self.bend_span),
                   'end': 9.9 if passing else math.sqrt(2 * 0.35 * max(0.0, left)) + 0.04}
            v_want = min(lim.values())
            # Face along the path; while badly off, turn before moving (the camera must see the way).
            dx, dy = tx - x, ty - y
            beta = math.atan2(dy, dx)                 # the way it is about to move
            vel = None
            if self.track:
                # Follow the line itself: along the path's direction a little ahead, plus a pull
                # straight back onto the path in proportion to how far off it is. (Aiming at a point
                # ahead, as before, pulls back only weakly: the track wove 10 to 20 cm either side
                # and ran wide at every corner, 2026-12-02.) Where the robot will be when the
                # command takes effect is used, not where it is now.
                c0, s0 = math.cos(th), math.sin(th)
                px = x + (c0 * self.cmd[0] - s0 * self.cmd[1]) * LAG
                py = y + (s0 * self.cmd[0] + c0 * self.cmd[1]) * LAG
                dd = np.hypot(self.path[self.at:self.at + 40, 0] - px, self.path[self.at:self.at + 40, 1] - py)
                i = self.at + int(np.argmin(dd))
                ia = min(len(self.path) - 1, int(np.searchsorted(self.seg, self.seg[i] + 0.10)))
                ib = min(len(self.path) - 1, int(np.searchsorted(self.seg, self.seg[i] + 0.30)))
                tv = self.path[ia] - self.path[max(0, i - 1)]
                tn = float(np.hypot(*tv))
                if tn > 1e-6 and left > 0.15:
                    tv = tv / tn
                    ex, ey = self.path[i][0] - px, self.path[i][1] - py
                    along = ex * tv[0] + ey * tv[1]
                    cx_, cy_ = ex - along * tv[0], ey - along * tv[1]          # straight back to the line
                    self.off = math.hypot(cx_, cy_)
                    pull = min(K_CROSS * self.off, PULL_MAX) / max(self.off, 1e-6)
                    vel = (tv[0], tv[1], pull * cx_, pull * cy_)
                    hv = self.path[ib] - self.path[i]
                    if float(np.hypot(*hv)) > 0.05:
                        want_th = self.end_th = math.atan2(hv[1], hv[0])
                    else:
                        want_th = self.end_th if self.end_th is not None else th
                    beta = math.atan2(tv[1], tv[0])
                else:
                    want_th = self.end_th if self.end_th is not None else th
            elif self.drive4:
                # Face the point being driven at, not the path's direction: an X-drive moving along
                # its own x or y axis drives with all four wheels, but moving diagonally only two
                # push (the other two just roll on their rollers), and on uneven floor one of those
                # two is often the wheel in the air. Every loss of grip in the laps of 2026-12-02
                # but the creeping ones was a diagonal move (wheels asked: 512, 27, 11, 530).
                if math.hypot(dx, dy) > 0.12:
                    want_th = self.end_th = beta
                else:
                    want_th = self.end_th if self.end_th is not None else th
            elif left > 0.25:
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
                    snap = wrap(4.0 * (head - want_th)) / 4.0       # to the nearest quarter turn of the good heading
                    if self.drive4:
                        snap = max(-FLOOR_SNAP, min(FLOOR_SNAP, snap))   # but never far from the way it is going
                    if self.face_forward:
                        snap = 0.0
                    want_th = want_th + snap
                    self.aligned = (want_th, warp)
                    lim['rough'] = self.v_rough
            if now < self.bias_until and not self.face_forward:
                want_th += self.bias              # getting off a patch with no grip: travel turned to one side
            # The drive node has turned the robot to where its wheels grip (control.TractionSeeker):
            # keep that heading for the next 40 cm instead of turning straight back.
            tr = drive.get('traction') or {}
            if tr.get('active') or tr.get('holding'):
                self.trac = (x, y, th)
            if self.trac and math.hypot(x - self.trac[0], y - self.trac[1]) < 0.4 and not self.face_forward:
                want_th = self.trac[2]
            else:
                self.trac = None
            eth = wrap(want_th - th)
            if abs(eth) > math.radians(50):
                lim['facing'] = 0.04
            elif abs(eth) > math.radians(20):
                lim['facing'] = 0.15
            if self.drive4 and not self.track and math.hypot(dx, dy) > 0.12:
                # How far the move is from the nearest body axis (0 = all four wheels, 45 = two).
                diag = abs(wrap(4.0 * (beta - th))) / 4.0
                if diag > DIAG_FULL:
                    lim['diagonal'] = max(0.03, self.v_max * (DIAG_STOP - diag) / (DIAG_STOP - DIAG_FULL))
            self.limit = min(lim, key=lim.get)        # which of them is holding the speed down now
            v_want = lim[self.limit]
            if self.v + A_MAX * dt < v_want:
                self.limit = 'speeding up'
            self.v = min(v_want, self.v + A_MAX * dt)
            n = math.hypot(dx, dy) or 1.0
            vx, vy = self.v * dx / n, self.v * dy / n
            wz = max(-W_MAX, min(W_MAX, 2.0 * eth))
            if vel is not None:
                vx, vy = self.v * vel[0] + vel[2], self.v * vel[1] + vel[3]
            elif self.track:
                vx, vy = min(self.v, 2.0 * n) * dx / n, min(self.v, 2.0 * n) * dy / n     # the last few cm: straight at the end
            # The robot will have turned by the time the wheels act on this: aim for where it will be facing.
            c, s = math.cos(th + (wz * LAG if self.track else 0.0)), math.sin(th + (wz * LAG if self.track else 0.0))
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
                if self.tries > (len(RECOVER) if self.drive4 else 6):
                    self._next_goal('no grip: gave up on (%.2f, %.2f)' % (gx, gy))
                    return (0.0, 0.0, 0.0)
                if self.drive4:
                    self.bias = math.radians(RECOVER[self.tries - 1])
                else:
                    self.bias = math.radians(35) * ((self.tries + 1) // 2) * (1 if self.tries % 2 else -1)
                self.bias_until = now + 8.0
                if self.face_forward:
                    turn = math.radians(RECOVER_FF[(self.tries - 1) % len(RECOVER_FF)])
                    f = self.floor_at(x, y)
                    if f is not None and f[1] > 50 and self.tries == 1:     # a surveyed warp: square up to it
                        good = min((wrap(f[0] + k * math.pi / 2 - th) for k in range(4)), key=abs)
                        if abs(good) > math.radians(5):
                            turn = good
                    self.rot = (wrap(th + turn), now + 4.0)
            if self.rot is not None:
                err = wrap(self.rot[0] - th)
                if abs(err) > math.radians(4) and now < self.rot[1]:
                    self.note = 'no grip here: turning %+.0f degrees on the spot (try %d)' % (math.degrees(err), self.tries)
                    self.progress = (now, x, y)
                    self.cmd = (0.0, 0.0, max(-0.8, min(0.8, 1.5 * err + (0.25 if err > 0 else -0.25))))
                    return self.cmd
                self.rot = None
            if self.trac:
                self.note = 'drive node turned for grip: holding %+.0f degrees' % math.degrees(self.trac[2])
            if self.aligned:
                self.note = 'uneven floor (wheels ran %.0f counts/s light here): squared up to it at %+.0f degrees' % (self.aligned[1], math.degrees(wrap(self.aligned[0])))
            if now < self.bias_until:
                self.note = ('no grip here (try %d)' % self.tries) if self.face_forward else \
                    'no grip here: travelling turned %+.0f degrees (try %d)' % (math.degrees(self.bias), self.tries)
            self.cmd = (c * vx + s * vy, -s * vx + c * vy, wz)
            if self.face_forward and self.path is not None and math.hypot(gx - x, gy - y) > 0.35 and self.v > 0.0:
                # Drive like a car: front aimed at a point 0.6 m on along the path, forward only, steer
                # by turning (Eric, 2026-12-03). The cross-track pull above strafed it back to the line,
                # so it travelled at up to 45 degrees to its front on two wheels ([20, -744, 759, -4]).
                # (Look-ahead 0.6 m and gain 1.2: 0.4 m and 2.0 weaved +-25 degrees on the warped west
                # aisle. The last 35 cm keep the heading and slide onto the stop: aiming at a point
                # that close spun it round the stop, 2026-12-03.)
                ka = min(len(self.path) - 1, int(np.searchsorted(self.seg, self.seg[self.at] + 0.60)))
                lx, ly = self.path[ka]
                ang = wrap(math.atan2(ly - y, lx - x) - th)
                wz = max(-W_MAX, min(W_MAX, 1.2 * ang))
                fwd = self.v * max(0.0, math.cos(ang)) if abs(ang) < math.radians(50) else 0.0   # turn first
                self.cmd = (fwd, 0.0, wz)
            elif self.face_forward and self.v > 0.0:
                # The last 35 cm: on forward (steering gently, never turning on the spot) while the stop
                # is within 60 degrees of ahead; slide onto it only when it is off to the side (sliding
                # all the way stalled on two wheels, 2026-12-03).
                ang = wrap(math.atan2(gy - y, gx - x) - th)
                if abs(ang) < math.radians(60):
                    d = math.hypot(gx - x, gy - y)
                    self.cmd = (min(self.v, 1.5 * d) * math.cos(ang), 0.0, max(-0.5, min(0.5, 1.0 * ang)))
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
                              'align_at': None if self.floor_head is None else self.floor_align,
                              'here': None if self.pose is None else self.floor_at(self.pose[0], self.pose[1]),
                              'aligned': self.aligned, 'v_rough': self.v_rough, 'drive4': self.drive4,
                              'face_forward': self.face_forward}, 'v_max': self.v_max,
                    'extent': [X0, X1, Y0, Y1], 'robot_r': ROBOT_R}
