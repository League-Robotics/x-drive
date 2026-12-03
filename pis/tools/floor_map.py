#!/usr/bin/env python3
"""Map the shop floor's shape from the robot's tilt, find where the wheels slip, and work out
how the robot should be turned at each place so that all four wheels bear.

    T="uv run --with numpy --with scipy --with matplotlib pis/tools/floor_map.py"
    $T fetch NAME                 # the two logs of the run just driven -> pis/scratch/data/floor_NAME_*.csv
    $T build NAME [NAME ...]      # fit; writes pis/slam/floor/floor.npz, floor.png, pis/scratch/floor_map.png
    $T push                       # floor.npz and floor.png to the robot (vidar); the navigator loads them

Drive the survey first: `pis/tools/nav_run.py NAME --tour --spin --spacing 0.6` (a full turn at
every stop, so the floor's slope is seen at every heading and separates from how the IMU is mounted).

What goes in
  drive log (thor, /var/tmp/xdrive_base.csv, 25 Hz): odometry pose, body velocity from the OTOS,
      wheel speeds asked for and measured, and which way is up by the hub's IMU (upx, upy).
  nav log (vidar, /var/lib/golem_grid/floor_log.csv, 10 Hz): the odometry -> shop transform the
      lidar localizer holds, and which way is up by the 3D camera's accelerometer.

What comes out
  height   h(x, y) on a 10 cm grid, to a constant. The robot's tilt is the slope of the plane its
           wheels stand on: front wheels minus rear, left minus right, 36 cm apart. Every sample
           is two such equations in the heights under the wheels (plus the IMU's fixed mounting
           tilt); least squares with a bending penalty gives the smoothest floor that fits.
  warp     at each place, how far the four wheel contacts are from lying in one plane, in mm:
           w(heading) = h(front left) + h(rear right) - h(front right) - h(rear left).
           It goes as sin(2 (heading - head)): zero at `head` and every quarter turn from it
           (the wheels' square lined up with the fold in the floor), most at 45 degrees to that.
  slip     where wheels turned faster than the robot moved (encoders against the OTOS).
"""
import argparse
import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / 'scratch' / 'data'
OUT = HERE.parent / 'slam' / 'floor'
THOR, VIDAR = '192.168.4.156', '192.168.4.144'

# Shop frame and the navigator's 5 cm grid (pis/golem_web/gridmap.py, navigator.py).
X0, X1, Y0, Y1 = -4.0, 8.0, -4.4, 12.8
RES = 0.05
NY, NX = int(round((Y1 - Y0) / RES)), int(round((X1 - X0) / RES))
A = 0.18                    # the wheels touch the floor at (+-A, +-A) in base_link
NODE = 0.10                 # m between height nodes
# Wheel speed per body velocity (pis/xdrive_base/control.py Config).
K_FWD, K_STRAFE, K_ROT, SIGNS = 1315.0, 1385.0, 473.0, (1, -1, 1, -1)


def wheels(vx, vy, wz):
    f, s, r = K_FWD * vx, -K_STRAFE * vy, -K_ROT * wz
    t = [f + s, f - s, f - s, f + s]
    return np.stack([r + SIGNS[i] * t[i] for i in range(4)], axis=-1)


def ssh(host, cmd):
    key = HERE.parent.parent.parent.parent / 'home-projects/busboom-home-network/config/files/ansible'
    return subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '-o', 'StrictHostKeyChecking=no',
                           '-i', str(key), f'ansible@{host}', cmd], capture_output=True, check=True).stdout


def fetch(name):
    DATA.mkdir(parents=True, exist_ok=True)
    # The log before the drive node's last restart too (its header line dropped), oldest first.
    d = ssh(THOR, 'cat /var/tmp/xdrive_base.csv.prev 2>/dev/null | grep -v "^wall" > /tmp/xd_prev.csv; '
                  'head -1 /var/tmp/xdrive_base.csv; cat /tmp/xd_prev.csv; tail -n +2 /var/tmp/xdrive_base.csv')
    (DATA / f'floor_{name}_drive.csv').write_bytes(d)
    t0 = float(d.split(b'\n', 2)[1].split(b',')[0])
    n = ssh(VIDAR, "awk -F, 'NR==1 || $1 >= %.0f' /var/lib/golem_grid/floor_log.csv" % (t0 - 5))
    (DATA / f'floor_{name}_nav.csv').write_bytes(n)
    print(f'{name}: drive log {len(d) / 1e6:.1f} MB, nav log {len(n) / 1e6:.2f} MB')


def read(path):
    """A CSV as {column: array}; text columns stay lists."""
    with open(path) as f:
        rows = [r for r in csv.reader(f)]
    head, rows = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    out = {}
    for k, name in enumerate(head):
        col = [r[k] for r in rows]
        try:
            out[name] = np.array(col, float)
        except ValueError:
            out[name] = np.array(col)
    return out


def load(name):
    """Samples of one run in the shop frame."""
    d, n = read(DATA / f'floor_{name}_drive.csv'), read(DATA / f'floor_{name}_nav.csv')
    t = d['wall']
    k = np.clip(np.searchsorted(n['wall'], t), 1, len(n['wall']) - 1)
    k = np.where(np.abs(n['wall'][k - 1] - t) < np.abs(n['wall'][k] - t), k - 1, k)
    ok = (np.abs(n['wall'][k] - t) < 0.3) & (n['score'][k] >= 0.45)
    # Are the two Pis' clocks together? The same odometry heading should be in both logs at the same time.
    turning = ok & (np.abs(d['wz']) > 0.3)
    if turning.sum() > 50:
        lag = np.median(np.angle(np.exp(1j * (n['oth'][k][turning] - d['th'][turning]))) / d['wz'][turning])
        print(f'{name}: nav log is {lag * 1000:+.0f} ms behind the drive log (median over {turning.sum()} turning samples)')
    Ox, Oy, Or = n['Ox'][k], n['Oy'][k], n['Orot'][k]
    c, s = np.cos(Or), np.sin(Or)
    s_ = dict(t=t, x=c * d['x'] - s * d['y'] + Ox, y=s * d['x'] + c * d['y'] + Oy, th=d['th'] + Or, ok=ok,
              vx=d['vx'], vy=d['vy'], wz=d['wz'], spx=d['spx'], spy=d['spy'], spw=d['spw'],
              cmd=np.stack([d[f'w{i}'] for i in range(4)], 1), meas=np.stack([d[f'm{i}'] for i in range(4)], 1),
              up=np.stack([d['upx'], d['upy']], 1), gy=np.hypot(d['gyx'], d['gyy']), la=np.stack([d['lax'], d['lay']], 1),
              new=d['imu_new'] > 0, cam=np.stack([n['upx'][k], n['upy'][k]], 1) / np.maximum(n['upz'][k], 1.0)[:, None],
              nav=n['state'][k], limit=n['limit'][k] if 'limit' in n else np.full(len(t), ''),
              off=n['off'][k] if 'off' in n else np.full(len(t), np.nan), bias=n['bias'][k], aligned=n['aligned'][k], run=np.full(len(t), name))
    return s_


def chip_yaw(S):
    """The angle of the hub IMU's x axis in base_link, two ways: from the acceleration it feels when
    the robot speeds up along its own axes, and from the 3D camera's accelerometer (whose frame is
    known from its mount) seeing the same tilts."""
    dt = np.gradient(S['t'])
    ax, ay = np.gradient(S['vx']) / dt, np.gradient(S['vy']) / dt
    k = np.ones(9) / 9
    body = np.stack([np.convolve(ax, k, 'same'), np.convolve(ay, k, 'same')], 1)
    chip = np.stack([np.convolve(S['la'][:, 0], k, 'same'), np.convolve(S['la'][:, 1], k, 'same')], 1)
    use = S['ok'] & (np.hypot(*body.T) > 0.15) & (np.abs(S['wz']) < 0.3) & (dt < 0.2)
    out = []
    for what, a, b in (('acceleration', chip[use], body[use]),):
        z = (b[:, 0] + 1j * b[:, 1]) * np.conj(a[:, 0] + 1j * a[:, 1])
        out.append((what, float(np.angle(z.sum())), float(abs(z.sum()) / (np.abs(z).sum() + 1e-9)), int(use.sum())))
    use = S['ok'] & S['new'] & (S['gy'] < 3.0) & (np.hypot(*S['cam'].T) > 0)
    a, b = S['up'][use] - S['up'][use].mean(0), S['cam'][use] - S['cam'][use].mean(0)
    z = (b[:, 0] + 1j * b[:, 1]) * np.conj(a[:, 0] + 1j * a[:, 1])
    out.append(('camera accelerometer', float(np.angle(z.sum())), float(abs(z.sum()) / (np.abs(z).sum() + 1e-9)), int(use.sum())))
    return out


class Floor:
    """Height nodes NODE apart over the part of the shop the robot has stood on."""

    def __init__(self, x, y):
        self.nx, self.ny = int(round((X1 - X0) / NODE)) + 1, int(round((Y1 - Y0) / NODE)) + 1
        near = np.zeros((self.ny, self.nx), bool)
        ix, iy = np.round((x - X0) / NODE).astype(int), np.round((y - Y0) / NODE).astype(int)
        r = int(math.ceil((A * 1.5 + NODE) / NODE)) + 1
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if math.hypot(dx, dy) <= r:
                    near[np.clip(iy + dy, 0, self.ny - 1), np.clip(ix + dx, 0, self.nx - 1)] = True
        self.mask = near
        self.index = np.full(near.shape, -1)
        self.index[near] = np.arange(near.sum())
        self.n = int(near.sum())
        self.h = np.zeros(self.n)

    def weights(self, x, y):
        """Bilinear: (node indices Nx4, weights Nx4) for points x, y."""
        fx, fy = (x - X0) / NODE, (y - Y0) / NODE
        ix, iy = np.clip(np.floor(fx).astype(int), 0, self.nx - 2), np.clip(np.floor(fy).astype(int), 0, self.ny - 2)
        u, v = fx - ix, fy - iy
        idx = np.stack([self.index[iy, ix], self.index[iy, ix + 1], self.index[iy + 1, ix], self.index[iy + 1, ix + 1]], 1)
        w = np.stack([(1 - u) * (1 - v), u * (1 - v), (1 - u) * v, u * v], 1)
        return idx, w

    def at(self, x, y):
        idx, w = self.weights(np.atleast_1d(x), np.atleast_1d(y))
        h = np.where(idx >= 0, self.h[np.maximum(idx, 0)], np.nan)
        return (h * w).sum(1)

    def grid(self):
        g = np.full(self.mask.shape, np.nan)
        g[self.mask] = self.h
        return g


def corners(x, y, th):
    """The four wheel contacts: front left, front right, rear left, rear right."""
    c, s = np.cos(th), np.sin(th)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((A, A), (A, -A), (-A, A), (-A, -A))]


def fit(S, alpha, smooth=0.3, rock=4):
    """Heights and the IMU's mounting tilt from the tilt samples. Returns (Floor, b, residual rms in mrad, use).

    The frame is rigid, so on warped floor it stands on three wheels, not four: the two on the high
    diagonal and one of the other two. Its tilt is then not the mean slope under the four wheels
    but that plus |w| / 4A toward the wheel in the air (w: the warp). `rock` rounds of: fit, work
    out w for every sample from the heights so far, take off the rocking term for whichever of the
    two low wheels explains the sample better, fit again."""
    from scipy.sparse import coo_matrix, vstack
    from scipy.sparse.linalg import lsqr
    use = S['ok'] & S['new'] & (S['gy'] < 4.0) & (np.hypot(*S['la'].T) < 0.6) & (np.abs(S['wz']) < 0.8)
    x, y, th = S['x'][use], S['y'][use], S['th'][use]
    ca, sa = math.cos(alpha), math.sin(alpha)
    up = S['up'][use] @ np.array([[ca, sa], [-sa, ca]])             # chip -> base_link
    fl = Floor(x, y)
    n = len(x)
    W = [fl.weights(*p) for p in corners(x, y, th)]
    rows, cols, vals = [], [], []
    # slope along the robot's x: (front - rear) / 2A, each the mean of two wheels; along y: (left - right) / 2A
    for eq, sign in ((0, (1, 1, -1, -1)), (1, (1, -1, 1, -1))):
        for (idx, w), sg in zip(W, sign):
            rows.append(np.repeat(np.arange(n) * 2 + eq, 4)); cols.append(idx.ravel()); vals.append(sg * w.ravel() / (4 * A))
        rows.append(np.arange(n) * 2 + eq); cols.append(np.full(n, fl.n + eq)); vals.append(np.ones(n))
        # Turning, the IMU (off the centre of rotation) feels a pull outward that its fusion takes
        # for tilt: a fixed direction in the chip, growing as the square of the turn rate.
        rows.append(np.arange(n) * 2 + eq); cols.append(np.full(n, fl.n + 2 + eq)); vals.append(S['wz'][use] ** 2)
    rows, cols, vals = np.concatenate(rows), np.concatenate(cols), np.concatenate(vals)
    assert (cols >= 0).all()
    Am = coo_matrix((vals, (rows, cols)), shape=(2 * n, fl.n + 4)).tocsr()
    b = up.ravel()
    # Bending penalty: second differences along x, along y and across, where all nodes exist.
    I = fl.index
    reg = []
    for a_, b_, c_ in ((I[:, :-2], I[:, 1:-1], I[:, 2:]), (I[:-2, :], I[1:-1, :], I[2:, :])):
        k = (a_ >= 0) & (b_ >= 0) & (c_ >= 0)
        m = k.sum()
        reg.append(coo_matrix((np.r_[np.ones(m), -2 * np.ones(m), np.ones(m)], (np.r_[np.arange(m), np.arange(m), np.arange(m)], np.r_[a_[k], b_[k], c_[k]])), shape=(m, fl.n + 4)))
    k = (I[:-1, :-1] >= 0) & (I[:-1, 1:] >= 0) & (I[1:, :-1] >= 0) & (I[1:, 1:] >= 0)
    m = k.sum()
    reg.append(coo_matrix((np.r_[np.ones(m), -np.ones(m), -np.ones(m), np.ones(m)] * math.sqrt(2), (np.tile(np.arange(m), 4), np.r_[I[:-1, :-1][k], I[:-1, 1:][k], I[1:, :-1][k], I[1:, 1:][k]])), shape=(m, fl.n + 4)))
    R = vstack(reg).tocsr() * (smooth * math.sqrt(2 * n / fl.n) / NODE ** 2 * NODE)       # per-node weight of the data, then bending
    M = vstack([Am, R]).tocsr()
    # The warp of each sample is linear in the heights too: fl + rr - fr - rl.
    Wm = sum(coo_matrix((sg * w.ravel(), (np.repeat(np.arange(n), 4), idx.ravel())), shape=(n, fl.n + 4))
             for (idx, w), sg in zip(W, (1, -1, -1, 1))).tocsr()
    rockterm = np.zeros(2 * n)
    hist = []
    for it in range(rock + 1):
        sol = lsqr(M, np.r_[b - rockterm, np.zeros(R.shape[0])], atol=1e-10, btol=1e-10, iter_lim=20000)[0]
        res = (Am @ sol - (b - rockterm)).reshape(n, 2)
        hist.append(float(np.sqrt(np.mean(res ** 2)) * 1000))
        if it == rock:
            break
        w = Wm @ sol
        # w > 0: fl and rr are the high pair, so fr (+1, -1) or rl (-1, +1) is in the air; w < 0: fl (+1, +1) or rr (-1, -1).
        d = np.where((w > 0)[:, None], np.array([1.0, -1.0]), np.array([1.0, 1.0])) * (np.abs(w) / (4 * A))[:, None]
        plain = (b - Am @ sol).reshape(n, 2)                      # what the rocking term has to explain
        sgn = np.where(((plain - d) ** 2).sum(1) <= ((plain + d) ** 2).sum(1), 1.0, -1.0)
        rockterm = (d * sgn[:, None]).ravel()
    fl.h = sol[:fl.n] - sol[:fl.n].mean()
    fl.rock_hist = hist
    fl.centripetal = sol[fl.n + 2:]
    return fl, sol[fl.n:fl.n + 2], hist[-1], use


def warp_field(fl):
    """On the navigator's grid: head (rad, 0..pi/2) and warp (mm) at the worst heading; NaN off the survey."""
    yy, xx = np.mgrid[0:NY, 0:NX]
    x, y = (X0 + (xx + 0.5) * RES).ravel(), (Y0 + (yy + 0.5) * RES).ravel()
    S_ = np.zeros(len(x)); C_ = np.zeros(len(x))
    ths = np.radians(np.arange(0, 180, 15))
    for th in ths:
        p = corners(x, y, th)
        w = fl.at(*p[0]) + fl.at(*p[3]) - fl.at(*p[1]) - fl.at(*p[2])
        S_ += w * math.sin(2 * th) * 2 / len(ths); C_ += w * math.cos(2 * th) * 2 / len(ths)
    amp = np.hypot(S_, C_) * 1000
    head = (np.arctan2(-C_, S_) / 2) % (math.pi / 2)
    head[~np.isfinite(amp)] = np.nan
    return head.reshape(NY, NX).astype(np.float32), amp.reshape(NY, NX).astype(np.float32)


def warp_at(fl, x, y, th):
    """Signed warp in mm for poses: positive = front left and rear right are the high pair."""
    p = corners(x, y, th)
    return (fl.at(*p[0]) + fl.at(*p[3]) - fl.at(*p[1]) - fl.at(*p[2])) * 1000


def slip(S):
    """Per sample: how much faster than the robot's motion calls for the wheels turn (counts/s, the
    mean of the two worst wheels), and the same split by diagonal (fl+rr minus fr+rl)."""
    exp = wheels(S['vx'], S['vy'], S['wz'])
    ex = np.abs(S['meas']) - np.abs(exp)
    worst2 = np.sort(ex, axis=1)[:, 2:].mean(1)
    diag = (ex[:, 0] + ex[:, 3]) - (ex[:, 1] + ex[:, 2])
    driven = np.abs(S['cmd']).max(1) > 60
    return worst2, diag, driven


def spin_check(S, fl):
    """The survey's full turns, a check that does not use the IMU: turning on the spot all four
    wheels are asked for the same speed, and a wheel that carries no weight runs ahead. So
    (fl + rr) - (fr + rl) of the wheels' speeds, against heading, shows which diagonal is light:
    it should go as -warp(heading) from the height map. Prints both for every stop."""
    turn = (S['nav'] == 'turning') & S['ok']
    idx = np.flatnonzero(turn)
    if not len(idx):
        return []
    dev = np.abs(S['meas']) - np.median(np.abs(S['meas']), axis=1, keepdims=True)
    out = []
    print('  stop at          height map: warp mm, good heading | wheels: light-diagonal swing counts/s, good heading, fit | agreement (r)')
    for sg in np.split(idx, np.flatnonzero(np.diff(idx) > 25) + 1):
        sg = sg[15:]
        if len(sg) < 100:
            continue
        th = S['th'][sg]
        d = np.convolve((dev[sg][:, 0] + dev[sg][:, 3]) - (dev[sg][:, 1] + dev[sg][:, 2]), np.ones(7) / 7, 'same')
        M = np.stack([np.ones_like(th), np.sin(2 * th), np.cos(2 * th)], 1)
        c = np.linalg.lstsq(M, -d, rcond=None)[0]
        r2 = 1 - ((-d - M @ c) ** 2).sum() / max(1e-9, ((d - d.mean()) ** 2).sum())
        w = warp_at(fl, S['x'][sg], S['y'][sg], th)
        cw = np.linalg.lstsq(M, w, rcond=None)[0]
        r = float(np.corrcoef(w, -d)[0, 1]) if np.isfinite(w).all() else float('nan')
        row = dict(x=float(S['x'][sg].mean()), y=float(S['y'][sg].mean()), map_mm=float(np.hypot(cw[1], cw[2])),
                   map_head=math.degrees(math.atan2(-cw[2], cw[1]) / 2) % 90, wheel_amp=float(np.hypot(c[1], c[2])),
                   wheel_head=math.degrees(math.atan2(-c[2], c[1]) / 2) % 90, wheel_r2=float(r2), r=r,
                   over=float((np.sort(dev[sg], 1)[:, 3] > 150).mean()))
        out.append(row)
        print(f'  ({row["x"]:+.2f}, {row["y"]:+.2f})   {row["map_mm"]:5.1f}  {row["map_head"]:3.0f}                 | {row["wheel_amp"]:5.0f}  {row["wheel_head"]:3.0f}  R2 {row["wheel_r2"]:.2f} | {r:+.2f}')
    return out


def wheel_field(stops, reach=0.45, sigma=0.22):
    """On the navigator's grid, from the survey's stops: head (rad, 0..pi/2: the heading at which
    neither diagonal ran light, good every quarter turn) and rough (counts/s the light pair ran
    ahead at the worst heading). Each cell takes the stops within `reach`, nearer ones counting
    more; headings are averaged as directions that repeat every quarter turn. NaN beyond reach."""
    yy, xx = np.mgrid[0:NY, 0:NX]
    x, y = X0 + (xx + 0.5) * RES, Y0 + (yy + 0.5) * RES
    z, wsum = np.zeros((NY, NX), complex), np.zeros((NY, NX))
    for s_ in stops:
        d2 = (x - s_['x']) ** 2 + (y - s_['y']) ** 2
        w = np.exp(-d2 / (2 * sigma ** 2)) * (d2 < reach ** 2)
        z += w * s_['wheel_amp'] * np.exp(4j * math.radians(s_['wheel_head'])); wsum += w
    ok = wsum > 1e-6
    head = np.where(ok, (np.angle(z) / 4) % (math.pi / 2), np.nan)
    rough = np.where(ok, np.abs(z) / np.maximum(wsum, 1e-9), np.nan)          # stops that disagree on the heading cancel
    return head.astype(np.float32), rough.astype(np.float32)


def build(names, align_mm, smooth):
    global S_last
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    runs = [load(n) for n in names]
    S = {k: np.concatenate([r[k] for r in runs]) for k in runs[0]}
    _, first = np.unique(S['t'], return_index=True)             # two fetches can hold the same ticks
    S = {k: v[np.sort(first)] for k, v in S.items()}
    print(f'{len(S["t"])} samples, {S["ok"].sum()} with a place in the shop, {(S["ok"] & S["new"]).sum()} with a fresh IMU reading')
    ways = chip_yaw(S)
    for what, ang, coh, n in ways:
        print(f'  hub IMU x axis in base_link by {what}: {math.degrees(ang):+.1f} degrees (agreement {coh:.2f}, {n} samples)')
    alpha = max(ways, key=lambda w: w[2])[1]
    fl, b, rms, use = fit(S, alpha, smooth)
    print(f'  outward pull while turning, as tilt: {(fl.centripetal * 1000).round(1)} mrad per (rad/s)^2 (the IMU is about {np.hypot(*fl.centripetal) * 9.81 * 100:.0f} cm from the centre of rotation)')
    print('  tilt residual by round of the three-wheel model, mrad:', [round(v, 2) for v in fl.rock_hist])
    flat_rms = float(np.sqrt(np.mean((S['up'][use] - S['up'][use].mean(0)) ** 2)) * 1000)
    print(f'  using {math.degrees(alpha):+.1f}; mounting tilt {np.degrees(b).round(2)} degrees; {use.sum()} tilt samples on {fl.n} nodes')
    print(f'  tilt left unexplained: {rms:.2f} mrad rms (a dead flat floor would leave {flat_rms:.2f})')
    hg = fl.grid() * 1000
    print(f'  height over the surveyed floor: {np.nanmin(hg):+.1f} to {np.nanmax(hg):+.1f} mm')
    head, warp = warp_field(fl)
    known = np.isfinite(warp)
    print(f'  warp under the wheels at the worst heading: median {np.nanmedian(warp):.1f} mm, 90% under {np.nanpercentile(warp, 90):.1f}, max {np.nanmax(warp):.1f}')
    # Slip, and does the warp at the heading actually driven predict it?
    sl, diag, driven = slip(S)
    w_act = warp_at(fl, S['x'], S['y'], S['th'])
    moving = S['ok'] & driven & np.isfinite(w_act)
    slipping = moving & (sl > 150)
    print(f'  wheels slipping (two wheels over 150 counts/s faster than the motion): {slipping.sum()} of {moving.sum()} driven samples ({100 * slipping.sum() / max(1, moving.sum()):.1f} %)')
    if moving.sum() > 100:
        lo, hi = np.abs(w_act[moving]) < np.median(np.abs(w_act[moving])), np.abs(w_act[moving]) >= np.percentile(np.abs(w_act[moving]), 90)
        print(f'    slipping on the flatter half: {100 * (sl[moving][lo] > 150).mean():.1f} %; on the most warped tenth: {100 * (sl[moving][hi] > 150).mean():.1f} %')
        r = np.corrcoef(np.abs(w_act[moving]), sl[moving])[0, 1]
        r2 = np.corrcoef(w_act[moving], diag[moving])[0, 1]
        print(f'    correlation of |warp at the heading driven| with slip: {r:+.2f}; of signed warp with which diagonal slips: {r2:+.2f}')
    stops = spin_check(S, fl)
    tilt_head, tilt_warp = head, warp
    head, warp = wheel_field(stops)             # from here on 'warp' is the wheels' measure, counts/s
    known = np.isfinite(warp)
    rough_stops = [s_ for s_ in stops if s_['wheel_amp'] >= align_mm]
    print(f'  {len(stops)} stops; at {len(rough_stops)} the light pair ran {align_mm:g} counts/s or more ahead at the worst heading; '
          f'{100 * (warp[known] >= align_mm).mean():.0f} % of the surveyed floor is over that')
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(OUT / 'floor.npz', head=head, rough=warp, align_at=align_mm, height_mm=hg.astype(np.float32),
                        tilt_head=tilt_head, tilt_warp_mm=tilt_warp, stops=np.array([[s_[k] for k in ('x', 'y', 'wheel_amp', 'wheel_head', 'wheel_r2', 'map_mm', 'map_head', 'r')] for s_ in stops]),
                        node=NODE, extent=np.array([X0, X1, Y0, Y1]), mount_tilt=b, chip_yaw=alpha, runs=np.array(names))
    # Slip on the 5 cm grid (blurred a little), for the pictures.
    def grid2(mask):
        g = np.zeros((NY, NX))
        np.add.at(g, (np.clip(((S['y'][mask] - Y0) / RES).astype(int), 0, NY - 1), np.clip(((S['x'][mask] - X0) / RES).astype(int), 0, NX - 1)), 1)
        return g
    from scipy.ndimage import gaussian_filter
    n_all, n_slip = gaussian_filter(grid2(moving), 1.5), gaussian_filter(grid2(slipping), 1.5)
    frac = np.where(n_all > 0.3, n_slip / np.maximum(n_all, 1e-6), np.nan)

    # ── the overlay for the page: 2 cm pixels like /api/nav/base.png, north up, transparent ──
    xs, ys = X0 + np.arange(fl.nx) * NODE, Y0 + np.arange(fl.ny) * NODE
    step = 1.0 if np.nanmax(hg) - np.nanmin(hg) < 25 else 2.0
    levels = np.arange(math.floor(np.nanmin(hg) / step) * step, np.nanmax(hg) + step, step)
    cx, cy = X0 + (np.arange(NX) + 0.5) * RES, Y0 + (np.arange(NY) + 0.5) * RES
    def draw(ax, lw=1.0, ticks=True, labels=False):
        ax.contourf(cx, cy, np.where(known, warp, np.nan), levels=[align_mm, 1.5 * align_mm, 2.5 * align_mm, 1e3],
                    colors=['#f2c94c', '#f2994a', '#eb5757'], alpha=0.45)
        cs = ax.contour(xs, ys, hg, levels=levels, colors='#5a5f66', linewidths=lw * 0.8)
        ax.contour(xs, ys, hg, levels=levels[np.isclose(levels % (5 * step), 0)], colors='#3a3e44', linewidths=lw * 1.6)
        if labels:
            ax.clabel(cs, levels[::2], fmt='%g', fontsize=6)
        if ticks:                          # where it matters: a small square showing how to stand
            for r in range(1, NY, 4):
                for c in range(1, NX, 4):
                    if known[r, c] and warp[r, c] >= align_mm:
                        t = head[r, c] + math.pi / 4 + np.arange(5) * math.pi / 2
                        ax.plot(cx[c] + 0.075 * np.cos(t), cy[r] + 0.075 * np.sin(t), color='#1d1f23', lw=lw * 0.9)
        ax.plot([s_['x'] for s_ in stops], [s_['y'] for s_ in stops], '.', color='#5a5f66', ms=2.5 * lw)
    fig = plt.figure(figsize=((X1 - X0) / 0.02 / 100, (Y1 - Y0) / 0.02 / 100), dpi=200)
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(X0, X1); ax.set_ylim(Y0, Y1); ax.axis('off')
    draw(ax, lw=0.6)
    fig.savefig(OUT / 'floor.png', transparent=True, dpi=200); plt.close(fig)

    # ── the chart ──
    base = None
    try:
        import io, urllib.request
        base = plt.imread(io.BytesIO(urllib.request.urlopen('http://192.168.4.100/api/nav/base.png', timeout=5).read()), format='png')
    except Exception as exc:
        print('  (no base map from the robot: %s)' % exc)
    fig, axs = plt.subplots(1, 3, figsize=(24, 8.6))
    v = np.isfinite(hg)
    lim = (xs[v.any(0)].min() - 0.3, xs[v.any(0)].max() + 0.3, ys[v.any(1)].min() - 0.3, ys[v.any(1)].max() + 0.3)
    for ax in axs:
        if base is not None:
            ax.imshow(base, extent=[X0, X1, Y0, Y1], alpha=0.55)
        ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3]); ax.set_aspect('equal'); ax.set_xlabel('shop x, m (east)')
    axs[0].set_ylabel('shop y, m (north)')
    im = axs[0].pcolormesh(xs, ys, hg, cmap='terrain', shading='nearest', alpha=0.8)
    cs = axs[0].contour(xs, ys, hg, levels=levels, colors='#33373d', linewidths=0.7); axs[0].clabel(cs, levels[::2], fmt='%g', fontsize=7)
    fig.colorbar(im, ax=axs[0], shrink=0.7, label='floor height, mm (zero = mean)')
    axs[0].set_title(f'Floor height from the robot\'s tilt, contours every {step:g} mm')
    draw(axs[1], lw=1.0)
    axs[1].set_title(f'Height contours (grey); where a wheel goes light at the wrong heading (yellow {align_mm:g}, orange {1.5 * align_mm:g},\nred {2.5 * align_mm:g}+ counts/s ahead); how to stand there (small squares = the wheels\' square); dots = survey stops')
    im = axs[2].pcolormesh(cx, cy, 100 * frac, cmap='magma_r', vmin=0, vmax=60, shading='nearest', alpha=0.85)
    fig.colorbar(im, ax=axs[2], shrink=0.7, label='% of driven time with two wheels slipping')
    axs[2].plot(S['x'][S['ok']], S['y'][S['ok']], color='#1b6fd0', lw=0.4, alpha=0.6)
    axs[2].contour(cx, cy, np.where(known, warp, 0), levels=[align_mm], colors='#eb5757', linewidths=1.0)
    axs[2].set_title('Wheel slip while driving (encoders against the OTOS), the track (blue),\nand the edge of the uneven floor from the turns on the spot (red line)')
    fig.suptitle('Shop floor survey: ' + ', '.join(names), fontsize=13)
    fig.tight_layout(); fig.savefig(HERE.parent / 'scratch' / 'floor_map.png', dpi=100); plt.close(fig)
    print(f'wrote {OUT / "floor.npz"}, {OUT / "floor.png"}, pis/scratch/floor_map.png')
    return S, fl


def stats(name, since=None):
    """One driven run in numbers: time and distance under way, speed, and how much of it two wheels slipped."""
    S = load(name)
    if since:
        k = S['t'] >= since
        S = {a: v[k] for a, v in S.items()}
    sl, _, driven = slip(S)
    mv = S['ok'] & driven
    dist = float(np.hypot(np.diff(S['x'][S['ok']]), np.diff(S['y'][S['ok']])).sum())
    secs = float(mv.sum() / 25.0)
    try:
        z = np.load(OUT / 'floor.npz')
        r = np.clip(((S['y'] - Y0) / RES).astype(int), 0, NY - 1), np.clip(((S['x'] - X0) / RES).astype(int), 0, NX - 1)
        rough = np.nan_to_num(z['rough'][r]) >= float(z['align_at'])
    except OSError:
        rough = np.zeros(len(sl), bool)
    sp = np.hypot(S['vx'], S['vy'])
    pct = lambda m: round(100 * float((sl[m] > 150).mean()), 1) if m.any() else None
    out = dict(name=name, secs=round(secs, 1), m=round(dist, 2), mean_v=round(dist / max(secs, 1e-6), 3),
               top_v=round(float(np.percentile(sp[mv], 98)), 2) if mv.any() else 0,
               slip_pct=pct(mv), slip_rough_pct=pct(mv & rough), slip_even_pct=pct(mv & ~rough),
               no_grip_turns=int((np.diff((S['bias'] != 0).astype(int)) > 0).sum()),
               squared_up_pct=round(100 * float(S['aligned'][mv].mean()), 1) if mv.any() else 0)
    drv = S['ok'] & (S['nav'] == 'driving') & np.isfinite(S['off'])
    if drv.any():
        out['off_path_cm'] = {'rms': round(100 * float(np.sqrt(np.mean(S['off'][drv] ** 2))), 1), 'p95': round(100 * float(np.percentile(S['off'][drv], 95)), 1),
                              'max': round(100 * float(S['off'][drv].max()), 1)}
    if mv.any():
        names, counts = np.unique(S['limit'][S['ok'] & (S['nav'] != 'idle')], return_counts=True)
        out['held_by_s'] = {str(a): round(float(c) / 25, 1) for a, c in sorted(zip(names, counts), key=lambda q: -q[1]) if a}
    print(out)
    return out


def push():
    for f in ('floor.npz', 'floor.png'):
        subprocess.run(f'cat {OUT / f} | ssh -o BatchMode=yes -o StrictHostKeyChecking=no -i {HERE.parent.parent.parent.parent}/home-projects/busboom-home-network/config/files/ansible '
                       f'ansible@{VIDAR} "cat > /var/lib/golem_grid/{f}.tmp && mv /var/lib/golem_grid/{f}.tmp /var/lib/golem_grid/{f}"', shell=True, check=True)
    print('pushed floor.npz and floor.png to vidar:/var/lib/golem_grid/')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=['fetch', 'build', 'push', 'stats'])
    ap.add_argument('names', nargs='*')
    ap.add_argument('--align-at', dest='align_mm', type=float, default=45.0,
                    help='the navigator squares up to the floor where the light wheels ran this many counts/s ahead in the survey')
    ap.add_argument('--smooth', type=float, default=0.3, help='bending penalty of the height fit')
    ap.add_argument('--since', type=float, help='stats: only ticks from this unix time on')
    a = ap.parse_args()
    if a.what == 'fetch':
        fetch(a.names[0])
    elif a.what == 'stats':
        for n_ in a.names:
            stats(n_, a.since)
    elif a.what == 'build':
        build(a.names, a.align_mm, a.smooth)
    else:
        push()


if __name__ == '__main__':
    main()
