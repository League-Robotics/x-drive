#!/usr/bin/env python3
"""Read a spin_test.py CSV and say how clean the rotation was.

The OTOS track is  p(t) = c(t) + R(h(t)) r :  c is the centre of rotation, r
the vector from that centre to the sensor in the sensor's own axes. r and a
straight-line drift of c are fitted by least squares; what is left of c(t)
after taking the circle away is how far the robot wandered while turning.

  uv run --with numpy pis/tools/spin_fit.py spin.csv [more.csv ...]
"""
import csv
import sys

import numpy as np


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def fit(t, x, y, h):
    """Least squares for c0, drift velocity v, r. h in radians (unwrapped)."""
    c, s = np.cos(h), np.sin(h)
    n = len(t)
    A = np.zeros((2 * n, 6))
    A[:n, 0] = 1; A[:n, 2] = t; A[:n, 4] = c; A[:n, 5] = -s
    A[n:, 1] = 1; A[n:, 3] = t; A[n:, 4] = s; A[n:, 5] = c
    sol, *_ = np.linalg.lstsq(A, np.concatenate([x, y]), rcond=None)
    r = sol[4:6]
    cx = x - (c * r[0] - s * r[1])
    cy = y - (s * r[0] + c * r[1])
    return sol[2:4], r, cx, cy


for path in sys.argv[1:]:
    d = load(path)
    t = d['t']
    h = np.unwrap(np.radians(d['oh']))
    bno = np.unwrap(np.radians(d['bno']))
    enc = np.stack([d[f'e{i}'] for i in range(4)], axis=1)
    print(f'== {path}: {len(t)} rows, {t[-1]:.1f} s, {len(t) / t[-1]:.0f} Hz, OTOS status bits seen: {sorted(set(d["status"].astype(int)))}')
    # Segments of constant command sign.
    sign = np.sign(d['cmd'])
    edges = [0] + [i for i in range(1, len(t)) if sign[i] != sign[i - 1]] + [len(t)]
    segs = [(a, b) for a, b in zip(edges, edges[1:]) if sign[a] != 0 and b - a > 20]
    for a, b in segs + ([(segs[0][0], segs[-1][1])] if len(segs) > 1 else []):
        tt = t[a:b] - t[a]
        dh = h[b - 1] - h[a]
        turns = dh / (2 * np.pi)
        v, r, cx, cy = fit(tt, d['ox'][a:b], d['oy'][a:b], h[a:b])
        lin = np.stack([cx - v[0] * tt, cy - v[1] * tt], axis=1)
        wander = np.hypot(*(lin - lin.mean(axis=0)).T)
        net = np.hypot(cx[-1] - cx[0], cy[-1] - cy[0])
        de = enc[b - 1] - enc[a]
        dbno = bno[b - 1] - bno[a]
        label = 'all' if (a, b) not in segs else ('ccw' if dh > 0 else 'cw ')
        print(f' {label} {abs(turns):5.2f} turns at {abs(np.degrees(dh)) / tt[-1]:5.1f} deg/s | '
              f'sensor at r = ({r[0] * 1000:+7.1f}, {r[1] * 1000:+7.1f}) mm, |r| {np.hypot(*r) * 1000:6.1f} mm | '
              f'centre moved {net * 1000:6.1f} mm net ({net * 1000 / max(abs(turns), 1e-6):5.1f} mm/turn), '
              f'wobble rms {np.sqrt((wander ** 2).mean()) * 1000:5.1f} max {wander.max() * 1000:5.1f} mm')
        print(f'      heading: OTOS {np.degrees(dh):+9.2f}  hub IMU {np.degrees(dbno):+9.2f} deg (ratio {abs(dbno / dh):.4f}) | '
              f'encoder counts {de.astype(int).tolist()}, per deg {np.abs(de).mean() / abs(np.degrees(dh)):.3f}, '
              f'wheel/mean {np.round(np.abs(de) / np.abs(de).mean(), 3).tolist()}')
