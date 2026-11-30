#!/usr/bin/env python3
"""Drive Golem around in short, forward-only steps so SLAM can map the room.
Runs on the Mac: reads the robot's web API, commands the drive node with
`xd goto` over ssh.

    uv run --with numpy pis/tools/explore.py --steps 12

Each step: pick the heading with the most room that leads away from where
the robot has been; turn to it; look again (lidar corridor, and the depth
camera for things below the lidar's plane); drive forward at most --step
metres. Stops on anything unexpected: a move that does not finish, the drive
node reporting stuck, sensors going quiet.

The drive node's own lidar guard and stuck detector stay on; a gamepad stick
cancels the current move.
"""
import argparse
import json
import math
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HALF_WIDTH = 0.33        # robot half width plus margin, m
FRONT = 0.25             # robot centre to its front, m
KEEP = 0.45              # stay this far (from the centre) off what the lidar sees


def get(url, binary=False, timeout=4):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return data if binary else json.loads(data)


def xd(args, timeout=90):
    out = subprocess.run([str(HERE.parent / 'thor.sh'), '/opt/xdrive_base/xd ' + args],
                         capture_output=True, text=True, timeout=timeout).stdout
    for line in reversed(out.strip().splitlines()):
        if line.startswith('{'):
            return json.loads(line)
    return {'result': 'no answer', 'raw': out[-300:]}


def corridor(pts, heading):
    """Free distance from the robot's centre along `heading` (base frame, rad)
    inside a corridor as wide as the robot. pts: Nx2 base-frame hits."""
    c, s = math.cos(heading), math.sin(heading)
    f = pts[:, 0] * c + pts[:, 1] * s
    lat = -pts[:, 0] * s + pts[:, 1] * c
    hit = f[(np.abs(lat) < HALF_WIDTH) & (f > 0.05)]
    return float(hit.min()) if len(hit) else 6.0


def low_obstacle(base, reach):
    """Nearest thing the depth camera sees in the path ahead, above the floor
    and no taller than the robot; None if clear. base-frame x of it."""
    pts = np.frombuffer(get(base + '/api/cloud.bin', binary=True), np.float32).reshape(-1, 6)[:, :3]
    if len(pts) < 500:
        return 0.0                                    # no depth data: treat as blocked
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    # The floor estimate is good to a few cm near the robot, worse further out.
    m = (np.abs(y) < HALF_WIDTH) & (x > FRONT) & (x < reach) & (z > 0.07 + 0.03 * x) & (z < 0.50)
    if m.sum() < 12:
        return None
    return float(np.percentile(x[m], 5))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--steps', type=int, default=12)
    ap.add_argument('--step', type=float, default=0.6, help='longest forward move, m')
    ap.add_argument('--v', type=float, default=0.2)
    ap.add_argument('--w', type=float, default=0.7)
    ap.add_argument('--max-stuck', type=int, default=8, help='give up after this many stuck stops')
    ap.add_argument('--pause', type=float, default=1.0, help='stand still this long after each move (for the model)')
    ap.add_argument('--radius', type=float, default=5.0, help='do not go further than this from the start, m')
    a = ap.parse_args()

    visited, start, stucks = [], None, 0
    for n in range(a.steps):
        st = get(a.base + '/api/state')
        drive = get(a.base + '/drive/status.json')
        if st['scan'] is None or st['age']['scan'] is None or st['age']['scan'] > 1.0:
            sys.exit('stop: no fresh lidar scan')
        if drive['battery_mv'] < 10800:       # ('stuck' is only the last move's result: not checked here)
            sys.exit(f"stop: battery {drive['battery_mv']} mV")
        pose = st['pose_map'] or st['pose_odom']
        if start is None:
            start = pose[:2]
        visited.append(pose[:2])
        pts = np.asarray(st['scan'], float)

        # Score every 15 degrees.
        best = None
        for deg in range(-180, 180, 15):
            h = math.radians(deg)
            free = corridor(pts, h)
            step = min(a.step, free - KEEP - 0.10)
            if step < 0.20:
                continue
            gx = pose[0] + step * math.cos(pose[2] + h)
            gy = pose[1] + step * math.sin(pose[2] + h)
            if math.hypot(gx - start[0], gy - start[1]) > a.radius:
                continue
            seen = sum(1 for v in visited if math.hypot(v[0] - gx, v[1] - gy) < 0.7)
            score = min(free, 3.0) - 0.8 * seen - 0.25 * abs(h)
            if best is None or score > best[0]:
                best = (score, deg, step, free)
        if best is None:
            print(f'step {n}: nowhere to go from here; stopping')
            break
        _, deg, step, free = best
        print(f'step {n}: at ({pose[0]:+.2f}, {pose[1]:+.2f}) {math.degrees(pose[2]):+.0f} deg; '
              f'turn {deg:+d}, {free:.2f} m free', flush=True)
        if deg:
            r = xd(f'goto 0 0 {deg} --base --w {a.w} --timeout 25')
            if r.get('result') != 'reached':
                xd('cmd stop')
                sys.exit(f'stop: turn did not finish: {r}')
        time.sleep(0.6)

        # Look again, now facing the way we will go.
        st = get(a.base + '/api/state')
        pts = np.asarray(st['scan'], float)
        free = corridor(pts, 0.0)
        step = min(step, free - KEEP - 0.10)
        low = low_obstacle(a.base, FRONT + step + 0.35)
        if low is not None:
            step = min(step, low - FRONT - 0.30)
            print(f'         depth camera: something low {low:.2f} m ahead', flush=True)
        if step < 0.12:
            print('         too close to move that way; choosing again', flush=True)
            # Remember the blocked spot so the next choice goes elsewhere.
            pose = st['pose_map'] or st['pose_odom']
            for k in range(3):
                visited.append([pose[0] + 0.5 * math.cos(pose[2]), pose[1] + 0.5 * math.sin(pose[2])])
            continue
        r = xd(f'goto {step:.2f} 0 0 --base --v {a.v} --timeout 20')
        print(f'         forward {step:.2f} m: {r.get("result")} in {r.get("secs", "?")} s '
              f'{r.get("note", "")}', flush=True)
        if r.get('result') == 'stuck' and stucks < a.max_stuck:
            # Wheels turning, robot not moving (seen on this floor with one diagonal pair of
            # wheels spinning). Back straight out, which uses all four wheels, and go elsewhere.
            stucks += 1
            time.sleep(3.0)
            pose = (get(a.base + '/api/state')['pose_map'] or pose)
            for k in range(4):
                visited.append([pose[0] + 0.4 * math.cos(pose[2]), pose[1] + 0.4 * math.sin(pose[2])])
            # On this floor the rigid frame can end up resting on one diagonal pair of wheels while
            # the other pair spins. Backing out uses all four; if that sticks too, a small turn
            # shifts which wheels carry the weight.
            for what, cmd in (('backing out 0.20 m', 'goto -0.20 0 0 --base --v 0.2 --timeout 12'),
                              ('turning 35 degrees', 'goto 0 0 35 --base --w 0.7 --timeout 12'),
                              ('turning back 70 degrees', 'goto 0 0 -70 --base --w 0.7 --timeout 12')):
                r = xd(cmd)
                print(f'         stuck ({stucks}); {what}: {r.get("result")}', flush=True)
                if r.get('result') == 'reached':
                    break
                time.sleep(3.0)
            else:
                xd('cmd stop')
                sys.exit(f'stop: could not get free: {r}')
            continue
        if r.get('result') != 'reached':
            xd('cmd stop')
            sys.exit(f'stop: move did not finish: {r}')
        time.sleep(a.pause)
    st = get(a.base + '/api/state')
    print('done. pose', st['pose_map'] or st['pose_odom'], 'map', st['map'] and (st['map']['w'], st['map']['h']))


if __name__ == '__main__':
    main()
