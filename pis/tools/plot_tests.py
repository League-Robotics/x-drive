#!/usr/bin/env python3
"""Charts of the wheel-loop tests: commanded against measured speed over time.
Reads pis/scratch/data, writes PNGs to pis/scratch.

    uv run --with numpy --with matplotlib pis/tools/plot_tests.py
"""
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent.parent / 'scratch'
DATA = HERE / 'data'
BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'          # commanded, measured, a third series
INK, MUTED, GRID, SURFACE = '#0b0b0b', '#52514e', '#e4e3df', '#fcfcfb'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': GRID, 'axes.labelcolor': MUTED, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'axes.grid': True,
                     'grid.color': GRID, 'grid.linewidth': 0.8, 'legend.frameon': False})


def finish(fig, name, title, sub):
    fig.suptitle(title, x=0.01, ha='left', fontsize=13, color=INK, fontweight='bold')
    fig.text(0.01, 0.945, textwrap.fill(sub, 150), ha='left', va='top', fontsize=9.5, color=MUTED, linespacing=1.35)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(HERE / name, dpi=130)
    plt.close(fig)
    print('wrote', HERE / name)


def node_log(path):
    rows = [r for r in (l.strip().split(',') for l in open(path) if l[:1].isdigit()) if len(r) >= 29]
    st = np.array([r[1] for r in rows]); t = np.array([float(r[0]) for r in rows])
    d = np.array([[float(x) for x in r[2:29]] for r in rows])
    return t, st, d


def tracking(csv, name, label, last_goals=8):
    """One tracking run: front-left wheel, and the robot's distance from where it was told to be."""
    t, st, d = node_log(DATA / csv)
    g = np.where(st == 'goal')[0]
    starts = g[np.r_[True, np.diff(g) > 1]]
    i0 = max(0, starts[-last_goals] - 12) if len(starts) >= last_goals else 0
    t, st, d = t[i0:] - t[i0], st[i0:], d[i0:]
    cmd, meas = d[:, 15], d[:, 19]
    err = np.hypot(d[:, 6] - d[:, 0], d[:, 7] - d[:, 1]) * 1000
    moving = st == 'goal'
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True, height_ratios=[2.2, 1])
    ax[0].plot(t, cmd, color=BLUE, lw=2, label='commanded')
    ax[0].plot(t, meas, color=ORANGE, lw=1.6, label='measured')
    ax[0].set_ylabel('front-left wheel, counts/s'); ax[0].legend(loc='upper right', ncols=2)
    ax[1].plot(t, err, color=AQUA, lw=1.6)
    ax[1].set_ylabel('off its reference, mm'); ax[1].set_xlabel('seconds'); ax[1].set_ylim(0, None)
    e = (meas - cmd)[moving]
    finish(fig, name, f'Tracking moves, wheel loop {label}',
           f'30 cm forward and back twice, 15 cm left and right, 90 degrees each way.  While moving: wheel speed error '
           f'scatter {e.std():.0f} counts/s, worst {np.abs(e).max():.0f};  position error mean {err[moving].mean():.0f} mm, '
           f'worst {err[moving].max():.0f} mm.')


def tracking_zoom(csv, name, label, secs=7.0):
    """The first forward move of a tracking run, all four wheels."""
    t, st, d = node_log(DATA / csv)
    g = np.where(st == 'goal')[0]
    starts = g[np.r_[True, np.diff(g) > 1]]
    i0 = max(0, starts[-8] - 8) if len(starts) >= 8 else max(0, starts[0] - 8)
    m = (t >= t[i0]) & (t <= t[i0] + secs)
    t = t[m] - t[i0]; d = d[m]
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.2), sharex=True, sharey=True)
    for c, a in enumerate(ax.flat):
        sign = 1 if d[:, 15 + c].sum() >= 0 else -1
        a.plot(t, sign * d[:, 15 + c], color=BLUE, lw=2, label='commanded')
        a.plot(t, sign * d[:, 19 + c], color=ORANGE, lw=1.6, label='measured')
        a.set_title(('front-left', 'front-right', 'rear-left', 'rear-right')[c], loc='left', fontsize=10.5, color=INK)
    ax[0, 1].legend(loc='upper right'); ax[1, 0].set_xlabel('seconds'); ax[1, 1].set_xlabel('seconds')
    ax[0, 0].set_ylabel('counts/s, forward positive'); ax[1, 0].set_ylabel('counts/s, forward positive')
    finish(fig, name, f'First move in detail (30 cm forward), wheel loop {label}',
           'Every sample of the node log (25 a second). The hub reports speed in steps of 20 counts/s.')


def sysid():
    rows = [r for r in (l.strip().split(',') for l in open(DATA / 'sysid_floor_20261130.csv') if l[:1].isdigit()) if len(r) == 12]
    t = np.array([float(r[0]) for r in rows]); power = np.array([float(r[2]) for r in rows])
    batt = np.array([float(r[3]) for r in rows]) / 1000; enc = np.array([float(r[4]) for r in rows])
    n = 12
    v = np.r_[np.zeros(n), (enc[2 * n:] - enc[:-2 * n]) / (t[2 * n:] - t[:-2 * n]), np.zeros(n)]
    kS, kV = 0.87, 3.97e-3                                   # the fit (wheel_sysid_fit.py)
    volts = power * batt
    model = np.where(np.abs(volts) > kS, (np.abs(volts) - kS) / kV * np.sign(volts), 0.0)
    fig, ax = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True, height_ratios=[2.2, 1])
    ax[0].plot(t, model, color=BLUE, lw=2, label='model: (volts - 0.87) / 3.97 mV, steady state')
    ax[0].plot(t, v, color=ORANGE, lw=1.4, label='measured (encoder)')
    ax[0].set_ylabel('front-left wheel, counts/s'); ax[0].legend(loc='upper left')
    ax[1].plot(t, power * 100, color=AQUA, lw=1.6)
    ax[1].set_ylabel('power applied, %'); ax[1].set_xlabel('seconds')
    finish(fig, 'sysid_floor.png', 'Motor characterisation on the floor (no controller): power in, speed out',
           'Robot turning in place. Slow ramp to 40 % each way, then four steps at 30 %. '
           'Fit, all four wheels alike: friction 0.87 V, 252 counts/s per volt, 40 ms time constant.')


def hold_release():
    runs = []
    for line in open(DATA / 'hold_release_20261130.txt'):
        if line.startswith('PIDF'):
            label, vals = line.split(':')
            sp, amps = zip(*[(float(a), float(b)) for a, b in (p.split('/') for p in vals.split())])
            runs.append((label.strip(), np.array(sp), np.array(amps)))
    fig, ax = plt.subplots(2, len(runs), figsize=(12, 6.2), sharex='col', sharey='row', height_ratios=[2.2, 1])
    for k, (label, sp, amps) in enumerate(runs):
        t = np.arange(len(sp)) * 0.5
        ax[0, k].axhline(200, color=BLUE, lw=2, label='commanded (200)')
        ax[0, k].plot(t, sp, color=ORANGE, lw=1.6, marker='o', ms=3.5, label='measured, 0.5 s averages')
        ax[0, k].set_title(label + f'   peak after release {sp.max():.0f} ({sp.max() / 200:.1f}x)', loc='left', fontsize=10.5, color=INK)
        ax[1, k].plot(t, amps, color=AQUA, lw=1.6); ax[1, k].set_xlabel('seconds')
    ax[0, 0].set_ylabel('front-left wheel, counts/s'); ax[1, 0].set_ylabel('motor current, A')
    ax[0, 1].legend(loc='upper left')
    finish(fig, 'hold_release.png', 'Wheel held by hand and released (wind-up test)',
           'Speed falls to zero while gripped (current rises), then overshoots on release. The old loop (P 20, I 6, no '
           'feed-forward) came back at 1000 to 1100, 5x. Half-second averages: raw samples were not saved for this run.')


if __name__ == '__main__' and len(sys.argv) > 1:
    # plot_tests.py NAME "label"  ->  track_NAME.png and move_NAME.png from data/track_NAME.csv
    name, label = sys.argv[1], sys.argv[2]
    tracking(f'track_{name}.csv', f'track_{name}.png', label, last_goals=int(sys.argv[3]) if len(sys.argv) > 3 else 8)
    tracking_zoom(f'track_{name}.csv', f'move_{name}.png', label)
    sys.exit()

if __name__ == '__main__':
    sysid()
    tracking('track_legacy_20_6.csv', 'track_legacy_20_6.png', 'P 20, I 6, no feed-forward (the old loop), firmware 1.8.2')
    tracking('track_pidf_1.22_1.5.csv', 'track_pidf_1.22_1.5.png', "P 1.22, I 1.5, F 12.18 (near REV's recipe)")
    tracking('track_pidf_20_2.csv', 'track_pidf_20_2.png', 'P 20, I 2, F 12.18')
    tracking_zoom('track_legacy_20_6.csv', 'move_legacy_20_6.png', 'P 20, I 6, no feed-forward (the old loop)')
    tracking_zoom('track_pidf_1.22_1.5.csv', 'move_pidf_1.22_1.5.png', "P 1.22, I 1.5, F 12.18 (near REV's recipe)")
    tracking_zoom('track_pidf_20_2.csv', 'move_pidf_20_2.png', 'P 20, I 2, F 12.18')
    hold_release()
