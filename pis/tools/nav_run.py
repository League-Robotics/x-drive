#!/usr/bin/env python3
"""Send the navigator (pis/golem_web/navigator.py) somewhere and log the run.

    uv run --with matplotlib pis/tools/nav_run.py NAME X Y [X Y ...] [--tour] [--secs 120]

Shop-frame metres. Writes pis/scratch/nav_NAME.csv and pis/scratch/nav_NAME.png: the speed asked
for against the speed measured, over time, and the track against the planned paths on the map.
"""
import argparse, csv, io, json, math, time, urllib.request
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / 'scratch'


def call(url, body=None, raw=False):
    req = urllib.request.Request(url, data=None if body is None else json.dumps(body).encode())
    with urllib.request.urlopen(req, timeout=5) as r:
        return r.read() if raw else json.loads(r.read())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('name'); ap.add_argument('xy', nargs='*', type=float)
    ap.add_argument('--base', default='http://192.168.4.100'); ap.add_argument('--tour', action='store_true')
    ap.add_argument('--secs', type=float, default=120.0)
    ap.add_argument('--spin', action='store_true', help='a full turn at every stop (floor survey)')
    ap.add_argument('--spacing', type=float, default=0.9, help='m between the stops of the tour')
    a = ap.parse_args()
    if a.tour:
        call(a.base + '/api/nav/tour', {'loop': False, 'spin': a.spin, 'spacing': a.spacing})
    else:
        call(a.base + '/api/nav/goto', {'points': list(zip(a.xy[::2], a.xy[1::2])), 'spin': a.spin})
    rows, paths, t0, last = [], [], time.time(), None
    try:
        while time.time() - t0 < a.secs:
            try:
                n, d = call(a.base + '/api/nav'), call(a.base + '/drive/status.json')
            except Exception as exc:
                print('  (no answer: %s)' % exc); time.sleep(0.5); continue
            t = time.time() - t0
            if n['pose']:
                rows.append([round(t, 2), n['state'], n['v'], round(math.hypot(d['vel'][0], d['vel'][1]), 3), *n['pose'],
                             n['clearance'], d['guard'], d['battery_mv'], int(n['sensors']['lidar']), int(n['sensors']['depth']), n['note']])
            if n['path'] and (not paths or n['path'][-1] != paths[-1][-1] or len(n['path']) != len(paths[-1])):
                paths.append(n['path'])
            key = (n['state'], '' if n['state'] == 'turning' else n['note'], tuple(n['goal'] or ()))
            if key != last:
                last = key; print(f'{t:6.1f}s {n["state"]:9s} goal {n["goal"]} {n["note"]}', flush=True)
            if n['goal'] is None and t > 1.0:
                break
            time.sleep(0.15)
    finally:
        if call(a.base + '/api/nav')['goal'] is not None:
            call(a.base + '/api/nav/stop', {}); print('stopped (time up or interrupted)')
    with open(OUT / f'nav_{a.name}.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow('t state v_cmd v_meas x y yaw clearance guard battery_mv lidar depth note'.split()); w.writerows(rows)
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt, matplotlib.image as mpimg
    n = call(a.base + '/api/nav'); x0, x1, y0, y1 = n['extent']
    fig, (p1, p2) = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1.25, 1]})
    T = [r[0] for r in rows]
    p1.plot(T, [r[2] for r in rows], label='speed asked for (navigator)', color='#1b6fd0')
    p1.plot(T, [r[3] for r in rows], label='speed measured (drive node)', color='#e0592a')
    p1.plot(T, [r[7] for r in rows], label='room round the robot, m', color='#7a7a7a', lw=0.8)
    for r in rows:
        if r[1] in ('blocked', 'waiting'): p1.axvspan(r[0], r[0] + 0.2, color='#f2c94c', alpha=0.3, lw=0)
    p1.set_xlabel('s'); p1.set_ylabel('m/s (and m)'); p1.set_title(f'nav run "{a.name}": asked against measured (yellow: blocked)'); p1.legend(); p1.grid(alpha=0.3)
    p2.imshow(mpimg.imread(io.BytesIO(call(a.base + '/api/nav/base.png', raw=True)), format='png'), extent=[x0, x1, y0, y1])
    for k, p in enumerate(paths): p2.plot([q[0] for q in p], [q[1] for q in p], color='#12a36d', lw=1.5, label='planned paths' if k == 0 else None)
    p2.plot([r[4] for r in rows], [r[5] for r in rows], color='#e0592a', lw=1.2, label='track (pose from lidar on the grid)')
    p2.set_xlim(-3.4, 2.9); p2.set_ylim(-2.8, 2.6); p2.legend(loc='lower left'); p2.set_title('shop frame, north up, m')
    fig.tight_layout(); fig.savefig(OUT / f'nav_{a.name}.png', dpi=110)
    dist = sum(math.hypot(b[4] - c[4], b[5] - c[5]) for b, c in zip(rows, rows[1:]))
    print(f'{rows[-1][0]:.1f} s, {dist:.2f} m, mean {dist / max(rows[-1][0], 1e-6):.2f} m/s, end state {n["state"]} {n["note"]}, '
          f'min room {min(r[7] for r in rows):.2f} m, battery {rows[-1][9]} mV -> pis/scratch/nav_{a.name}.png')


if __name__ == '__main__':
    main()
