#!/usr/bin/env python3
"""Where is the OTOS relative to the robot's AprilTag, and what is its scale?

Inputs: a spin_test.py log (OTOS pose, wall-clock column) and a tag_record.py
log (AprilCam world position and yaw of the tag) of the same run, which must
hold both rotation and straight moves. Model, in metres:

    A + s Rot(alpha) p_otos(t)  =  P_tag(t) + Rot(yaw_tag(t)) d

d is the OTOS position in the TAG's axes, s the OTOS distance scale, alpha
the turn between the OTOS's own frame and AprilCam's world. Linear least
squares in A, s cos(alpha), s sin(alpha), d; the clock offset between the two
logs is searched. The tag is above the floor, so AprilCam's floor-plane
position is stretched about the camera nadir by H / (H - tag height):
--tag-height, --cam-height (metres) and --nadir (cm, world) undo that.

  uv run --with numpy pis/tools/otos_cam_fit.py spin.csv tag.csv --tag-height 0.38
"""
import argparse
import csv

import numpy as np

p = argparse.ArgumentParser()
p.add_argument('spin'); p.add_argument('tag')
p.add_argument('--tag-height', type=float, default=0.0)
p.add_argument('--cam-height', type=float, default=2.2966)
p.add_argument('--nadir', default='-5.98,11.73')
a = p.parse_args()


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


o, c = load(a.spin), load(a.tag)
oh = np.unwrap(np.radians(o['oh']))
k = a.cam_height / (a.cam_height - a.tag_height)
nad = np.array([float(x) for x in a.nadir.split(',')]) / 100
P = nad + (np.stack([c['wx'], c['wy']], axis=1) / 100 - nad) / k
psi = np.unwrap(c['yaw'])
keep = (c['t'] > o['wall'][0] + 1) & (c['t'] < o['wall'][-1] - 1)
P, psi, tc = P[keep], psi[keep], c['t'][keep]


def solve(delta):
    t = tc + delta
    x, y, h = (np.interp(t, o['wall'], v) for v in (o['ox'], o['oy'], oh))
    n = len(t); cs, sn = np.cos(psi), np.sin(psi)
    M = np.zeros((2 * n, 6))
    M[:n, 0] = 1; M[:n, 2] = x; M[:n, 3] = -y; M[:n, 4] = -cs; M[:n, 5] = sn
    M[n:, 1] = 1; M[n:, 2] = y; M[n:, 3] = x; M[n:, 4] = -sn; M[n:, 5] = -cs
    rhs = np.concatenate([P[:, 0], P[:, 1]])
    sol, *_ = np.linalg.lstsq(M, rhs, rcond=None)
    res = (M @ sol - rhs).reshape(2, n)
    return sol, np.hypot(*res), h


deltas = np.arange(-0.6, 0.6001, 0.01)
rms = [np.sqrt((solve(d)[1] ** 2).mean()) for d in deltas]
delta = deltas[int(np.argmin(rms))]
sol, res, h = solve(delta)
s, alpha, d = np.hypot(sol[2], sol[3]), np.arctan2(sol[3], sol[2]), sol[4:6]
beta = np.angle(np.exp(1j * (alpha + h - psi)))          # OTOS x axis, in the tag's axes
g = np.polyfit(h, psi, 1)[0]
print(f'{len(tc)} camera fixes over {tc[-1] - tc[0]:.0f} s; tag turned {np.degrees(psi.max() - psi.min()):.0f} deg, '
      f'moved over {np.ptp(P[:, 0]) * 100:.0f} x {np.ptp(P[:, 1]) * 100:.0f} cm')
print(f'tag height {a.tag_height * 100:.1f} cm -> camera positions divided by {k:.4f}')
print(f'clock offset (thor - camera stamp) {delta * 1000:+.0f} ms; fit residual rms {np.sqrt((res ** 2).mean()) * 1000:.1f} mm, max {res.max() * 1000:.1f} mm')
print(f'OTOS distance scale: true = {s:.4f} x OTOS   (linear scalar {round((s - 1) * 1000):+d})')
print(f'OTOS angle: camera yaw = {g:.4f} x OTOS heading over the run')
print(f'OTOS position in the tag\'s axes: x {d[0] * 1000:+.1f} mm, y {d[1] * 1000:+.1f} mm  ({np.hypot(*d) * 1000:.1f} mm from the tag centre)')
print(f'OTOS x axis points {np.degrees(np.angle(np.exp(1j * beta).mean())):+.2f} deg from the tag\'s x axis (spread {np.degrees(beta.std()):.2f} deg)')
