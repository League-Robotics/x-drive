#!/usr/bin/env python3
"""Fit a motor model to wheel_sysid.py's CSV, per wheel:

    volts = kS * sign(speed) + kV * speed + kA * acceleration

(WPILib's SimpleMotorFeedforward; volts = power * battery). Speed is taken
from the encoder position, not the hub's 50 ms velocity field. Prints the
fit, the breakaway power, the response time constant kA / kV, and the hub
PIDF values REV's recipe gives.

    uv run --with numpy pis/tools/wheel_sysid_fit.py sysid.csv
"""
import sys

import numpy as np

rows = [r for r in (l.strip().split(',') for l in open(sys.argv[1]) if l[:1].isdigit()) if len(r) == 12]
t = np.array([float(r[0]) for r in rows]); phase = np.array([r[1] for r in rows])
power = np.array([float(r[2]) for r in rows]); batt = np.array([float(r[3]) for r in rows]) / 1000.0
enc = np.array([[float(x) for x in r[4:8]] for r in rows]); velf = np.array([[float(x) for x in r[8:12]] for r in rows])
print(f'{len(t)} samples, {1 / np.diff(t).mean():.0f} per second; battery {batt.max():.2f} V at rest, lowest {batt.min():.2f} V')

W = 0.04                                  # s: speed = slope of position over this window


def slope(x, y, w):
    out = np.zeros(len(x))
    j0 = j1 = 0
    for i in range(len(x)):
        while x[i] - x[j0] > w / 2: j0 += 1
        while j1 < len(x) - 1 and x[j1] - x[i] < w / 2: j1 += 1
        out[i] = (y[j1] - y[j0]) / (x[j1] - x[j0]) if j1 > j0 else 0.0
    return out


volts = power * batt
res = []
for c in range(4):
    v = slope(t, enc[:, c], W)
    acc = slope(t, v, 2 * W)
    sgn = np.sign(v)
    m = (np.abs(v) > 40) & (np.char.startswith(phase, 'ramp') | np.char.startswith(phase, 'step'))
    A = np.c_[sgn[m], v[m], acc[m]]
    # the wheel may turn opposite to the power's sign (port polarity): fit against |volts| with sign(v)
    y = np.abs(volts[m]) * sgn[m]
    k, *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = np.std(A @ k - y)
    polarity = int(np.sign(np.sum(power[m] * v[m])))
    # breakaway: power when the wheel first passes 30 counts/s in each ramp
    brk = []
    for name in ('ramp_cw', 'ramp_ccw'):
        i = np.where((phase == name) & (np.abs(v) > 30))[0]
        brk.append(abs(power[i[0]]) if len(i) else float('nan'))
    # steady speed in the steps
    st = [np.abs(v[(phase == n)][-60:]).mean() for n in ('step_cw', 'step_ccw')]
    sp = np.abs(power[phase == 'step_cw']).max()
    res.append((k, resid, brk, st, polarity))
    print(f'wheel {c}: kS {k[0]:.2f} V  kV {k[1] * 1000:.2f} mV per count/s  kA {k[2] * 1000:.3f} mV per count/s^2  '
          f'(fit error {resid:.2f} V); time constant {k[2] / k[1] * 1000:.0f} ms; breakaway power {brk[0]:.2f} / {brk[1]:.2f}; '
          f'speed at {sp:.2f} power {st[0]:.0f} / {st[1]:.0f}; polarity {polarity:+d}')
K = np.mean([r[0] for r in res], 0)
vb = batt.max()
top = (vb - K[0]) / K[1]
print(f'\nmean: kS {K[0]:.2f} V ({K[0] / vb:.3f} of full power), kV {K[1] * 1000:.2f} mV per count/s, kA {K[2] * 1000:.3f}, '
      f'time constant {K[2] / K[1] * 1000:.0f} ms')
print(f'loaded top speed at {vb:.1f} V: about {top:.0f} counts/s (unloaded figure for this motor: 2796)')
F = 32767.0 / top
print(f"REV's recipe from that: F = {F:.2f}, P = {0.1 * F:.2f}, I = {0.01 * F:.3f}, D = 0")
print(f'pure speed-per-volt F (no friction folded in): 32767 * kV / {vb:.1f} V = {32767 * K[1] / vb:.2f}; '
      f'friction is {K[0] / vb * 32767:.0f} of 32767 output units')
