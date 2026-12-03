#!/usr/bin/env python3
"""Map the room by exploring the SLAM map: find where known free floor meets
the unknown (frontiers), plan a path to the best one that keeps the robot's
whole body clear of everything mapped, drive a short piece of it, look again.
Stops when no frontier is left that the robot can reach.

Runs on the Mac: reads Golem's web API, commands the drive node with
`xd goto` over ssh.

    uv run --with numpy --with scipy --with pillow pis/tools/explore_map.py

What counts as an obstacle: occupied cells of the SLAM map, the live lidar
scan, and things the depth camera sees between 10 and 50 cm above the floor
(below the lidar's plane), all grown by the robot's radius plus a margin.
Unknown cells are never driven through. The robot turns to face each piece
of path and drives it forwards, so the depth camera looks where it goes.

The drive node keeps its own protections (lidar guard, stall recovery, lift
detection); a gamepad stick cancels the current move.
"""
import argparse
import base64
import heapq
import io
import json
import math
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

HERE = Path(__file__).resolve().parent
MAPS = HERE.parent / 'slam' / 'maps'
ROBOT_R = 0.24           # half the robot's width over the wheels, m. (Its corners reach 0.31 m, which
                         # is what turning on the spot sweeps; planning with that plus a margin kept the
                         # robot out of aisles it fits through. Eric, 2026-11-30: reduce the buffer.)
FRONT = 0.25
ALLOWED = HERE.parent / 'slam' / 'gridmap' / 'allowed.npz'   # where the robot may be, drawn by Eric on the
                         # lidar grid (pis/tools/grid_draw.py): a mask on the 1 cm SHOP-frame grid.


def load_allowed(path=ALLOWED):
    """(mask [y, x], x0, y0, res) or None when nothing has been drawn."""
    try:
        z = np.load(path)
        return z['allowed'].astype(bool), float(z['extent'][0]), float(z['extent'][2]), float(z['res'])
    except (OSError, KeyError):
        return None


def get(url, binary=False, timeout=5):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return data if binary else json.loads(data)


def xd(args, timeout=120, tries=4):
    """Run the drive node's command tool on thor. The tool finds the node over ROS, which now and
    then fails ('no /xdrive/status'): nothing was sent in that case, so it is safe to try again."""
    err = ''
    for k in range(tries):
        p = subprocess.run([str(HERE.parent / 'thor.sh'), '/opt/xdrive_base/xdq ' + args],
                           capture_output=True, text=True, timeout=timeout)
        for line in reversed(p.stdout.strip().splitlines()):
            if line.startswith('{'):
                return json.loads(line)
        err = (p.stderr or p.stdout)[-200:].strip()
        if 'did not acknowledge' not in err and 'no fresh status' not in err:
            break
        time.sleep(1.0)
    return {'result': 'no answer', 'note': err}


class World:
    """The SLAM map as arrays, row 0 at the top (+y up), with helpers."""

    def __init__(self, base, extra, margin):
        self.st = get(base + '/api/state')
        m = self.st['map']
        if not m or self.st['pose_map'] is None:
            raise RuntimeError('no SLAM map or pose')
        img = np.asarray(Image.open(io.BytesIO(get(base + '/api/map.png', binary=True))).convert('L'))
        self.res, self.ox, self.oy = m['res'], m['origin'][0], m['origin'][1]
        self.h, self.w = img.shape
        self.free = img > 200
        self.occ = img < 60
        self.unknown = ~self.free & ~self.occ
        self.pose = self.st['pose_map']
        # Live obstacles: this scan, and what the depth camera has seen low down (kept in `extra`).
        px, py, th = self.pose
        obst = self.occ.copy()
        for bx, by in self.st['scan'] or []:
            self.mark(obst, px + math.cos(th) * bx - math.sin(th) * by, py + math.sin(th) * bx + math.cos(th) * by)
        for x, y in extra:
            self.mark(obst, x, y)
        self.allowed = self.allowed_on_map(base)
        if self.allowed is not None:
            # Outside the drawn area counts as a wall: the robot's body stays inside it, and nothing
            # out there is a place to go or to explore.
            obst |= ~self.allowed
            self.free &= self.allowed
            self.unknown &= self.allowed
        self.dist = ndimage.distance_transform_edt(~obst) * self.res        # m to the nearest obstacle
        self.blocked = self.dist < ROBOT_R + margin
        self.ok = self.free & ~self.blocked

    def allowed_on_map(self, base, drawn=None, anchor=None):
        """The drawn allowed area, looked up for every cell of this SLAM map, or None when there is
        no drawing or the grids are not anchored to this map (then nothing is restricted)."""
        drawn = drawn or load_allowed()
        if drawn is None:
            return None
        if anchor is None:
            try:
                anchor = get(base + '/api/grid/info').get('anchor')
            except (OSError, ValueError):
                anchor = None
        if not anchor:
            print('allowed area NOT applied: the grids have no anchor for this SLAM map', flush=True)
            return None
        mask, x0, y0, res = drawn
        rr, cc = np.mgrid[0:self.h, 0:self.w]
        mx = self.ox + (cc + 0.5) * self.res
        my = self.oy + (self.h - 1 - rr + 0.5) * self.res
        c, s = math.cos(anchor['rot']), math.sin(anchor['rot'])
        ix = np.floor((c * mx - s * my + anchor['x'] - x0) / res).astype(int)      # map -> shop, as gridmap.T()
        iy = np.floor((s * mx + c * my + anchor['y'] - y0) / res).astype(int)
        inside = (ix >= 0) & (ix < mask.shape[1]) & (iy >= 0) & (iy < mask.shape[0])
        out = np.zeros((self.h, self.w), bool)
        out[inside] = mask[iy[inside], ix[inside]]
        return out

    def cell(self, x, y):
        return int(self.h - 1 - (y - self.oy) / self.res), int((x - self.ox) / self.res)

    def xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (self.h - 1 - r + 0.5) * self.res

    def inside(self, r, c):
        return 0 <= r < self.h and 0 <= c < self.w

    def mark(self, grid, x, y):
        r, c = self.cell(x, y)
        if self.inside(r, c):
            grid[r, c] = True

    def frontiers(self, min_cells):
        """Groups of free, drivable cells that touch unknown: [(size, (x, y) of a cell in the group)]."""
        edge = self.ok & ndimage.binary_dilation(self.unknown, iterations=1)
        lab, n = ndimage.label(edge, structure=np.ones((3, 3)))
        out = []
        for k in range(1, n + 1):
            rr, cc = np.nonzero(lab == k)
            if len(rr) >= min_cells:
                j = np.argmin((rr - rr.mean()) ** 2 + (cc - cc.mean()) ** 2)     # the cell nearest the middle
                out.append((len(rr), self.xy(rr[j], cc[j])))
        return out

    def path(self, goal_xy):
        """A* over drivable cells from the robot to goal_xy, preferring to stay away from things.
        Returns [(x, y), ...] or None. The robot's own cell may be 'blocked' (it is next to
        something): cells within a short way of the start are allowed, so it can leave."""
        start, goal = self.cell(*self.pose[:2]), self.cell(*goal_xy)
        if not (self.inside(*start) and self.inside(*goal)):
            return None
        sr, sc = start
        escape = 0.45 / self.res
        cost_near = np.clip((0.75 - self.dist) / 0.4, 0.0, 1.0) * 3.0        # extra cost within 0.75 m of things
        best = {start: 0.0}
        came = {}
        heap = [(0.0, start)]
        steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        while heap:
            f, cur = heapq.heappop(heap)
            if cur == goal:
                break
            g = best[cur]
            if f - math.hypot(cur[0] - goal[0], cur[1] - goal[1]) > g + 1e-6:
                continue
            for dr, dc, d in steps:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not self.inside(*nxt):
                    continue
                near_start = math.hypot(nxt[0] - sr, nxt[1] - sc) < escape
                if not (self.ok[nxt] or (near_start and self.free[nxt] and self.dist[nxt] > ROBOT_R * 0.8)):
                    continue
                ng = g + d * (1.0 + cost_near[nxt])
                if ng < best.get(nxt, 1e18):
                    best[nxt] = ng
                    came[nxt] = cur
                    heapq.heappush(heap, (ng + math.hypot(nxt[0] - goal[0], nxt[1] - goal[1]), nxt))
        if goal not in came and goal != start:
            return None
        cells = [goal]
        while cells[-1] != start:
            cells.append(came[cells[-1]])
        return [self.xy(r, c) for r, c in reversed(cells)], best.get(goal, 0.0) * self.res

    def clear_line(self, a, b):
        """Is the straight line a -> b drivable all the way?"""
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res * 0.5)))
        for k in range(n + 1):
            r, c = self.cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if not self.inside(r, c) or not self.free[r, c] or self.dist[r, c] < ROBOT_R + 0.03:
                return False
        return True


def low_things(base, world):
    """Map-frame points the depth camera sees 10 to 50 cm up within 1.6 m: below the lidar's plane."""
    raw = get(base + '/api/cloud.bin?frame=map&fmt=packed&step=4&max=1800', binary=True, timeout=8)
    rec = np.frombuffer(raw, dtype=[('p', '<i2', 3), ('c', 'u1', 3)])
    p = rec['p'] / 1000.0
    if len(p) < 200:
        return []
    d = np.hypot(p[:, 0] - world.pose[0], p[:, 1] - world.pose[1])
    m = (p[:, 2] > 0.10 + 0.04 * d) & (p[:, 2] < 0.50) & (d > ROBOT_R) & (d < 1.6)
    cells = np.floor(p[m, :2] / 0.03).astype(int)
    uniq, counts = np.unique(cells, axis=0, return_counts=True)
    return [((cx + 0.5) * 0.03, (cy + 0.5) * 0.03) for (cx, cy), n in zip(uniq, counts) if n >= 3]


def publish(base, w, extra, frontiers, path, target, dead, note=''):
    """Send the planner's view to Golem's web page (POST /api/plan): where it may not drive, the
    unexplored edges, the path and the target."""
    try:
        rgba = np.zeros((w.h, w.w, 4), np.uint8)
        rgba[w.free & w.blocked] = (236, 106, 94, 90)            # too close to something to drive
        for x, y in extra:
            r, c = w.cell(x, y)
            if w.inside(r, c):
                rgba[r, c] = (190, 60, 200, 255)                 # seen low down by the depth camera
        buf = io.BytesIO(); Image.fromarray(rgba, 'RGBA').save(buf, 'PNG')
        body = json.dumps({
            't': time.time(), 'note': note, 'res': w.res, 'origin': [w.ox, w.oy], 'w': w.w, 'h': w.h,
            'clearance_m': round(float(ROBOT_R), 2),
            'overlay_png': base64.b64encode(buf.getvalue()).decode(),
            'frontiers': [[round(x, 2), round(y, 2), int(size)] for size, (x, y) in frontiers],
            'path': [[round(x, 2), round(y, 2)] for x, y in (path or [])[::3]],
            'target': [round(target[0], 2), round(target[1], 2)] if target else None,
            'dead': [[round(d[0], 2), round(d[1], 2)] for d in dead]}).encode()
        urllib.request.urlopen(urllib.request.Request(base + '/api/plan', data=body, method='POST',
                                                      headers={'Content-Type': 'application/json'}), timeout=4).read()
    except OSError:
        pass                                                      # the page is a view, not a dependency


def save_map(base, world, name):
    MAPS.mkdir(parents=True, exist_ok=True)
    (MAPS / f'{name}.png').write_bytes(get(base + '/api/map.png', binary=True))
    (MAPS / f'{name}.json').write_text(json.dumps({'res': world.res, 'origin': [world.ox, world.oy], 'w': world.w,
                                                    'h': world.h, 'pose': world.pose, 'saved': time.strftime('%F %T')}))


def vmove(base, dist=0.0, turn=0.0, v=0.3, w=0.9, aside=0.0):
    """Drive by timed velocity bursts (`xdq vel`), not `xdq goto`: a goto creeps so slowly at its end
    that with 20 lb aboard on rough concrete the wheels never bite, the drive node calls it stuck
    and turns the robot 30 degrees to 'free' it (2026-12-02 night). Firm bursts at 0.3 m/s and
    0.9 rad/s move it; the lidar guard still limits them. Returns goto-style {'result', 'start', 'end'}."""
    def pose():
        d = get(base + '/drive/status.json')
        return [d['x'], d['y'], d['yaw_deg']]
    s0 = pose()
    if turn:
        secs = abs(math.radians(turn)) / w
        xd(f'vel -- 0 0 {math.copysign(w, turn):.2f} {secs:.2f}', timeout=secs + 20)
    if dist:
        # aside: drive at this many degrees off straight ahead without turning (the X-drive can);
        # small turns are too short a burst to break the wheels loose.
        secs = abs(dist) / v
        vx, vy = math.copysign(v, dist) * math.cos(math.radians(aside)), math.copysign(v, dist) * math.sin(math.radians(aside))
        xd(f'vel -- {vx:.3f} {vy:.3f} 0 {secs:.2f}', timeout=secs + 20)
    time.sleep(0.3)
    s1 = pose()
    r = {'start': s0, 'end': s1, 'result': ''}
    r['result'] = 'reached' if done_enough(r, dist=dist, turn=turn) else 'short'
    return r


def done_enough(r, dist=0.0, turn=0.0):
    """A move counts when it got most of the way. With 20 lb aboard on rough concrete the last few
    cm crawl too slowly for the wheels to bite, and the drive node then calls the robot stuck
    (12 mm in 2.5 s) though it is at its goal (2026-12-02 evening, outside)."""
    if r.get('result') == 'reached':
        return True
    s, e = r.get('start'), r.get('end')
    if not (s and e):
        return False
    moved = math.hypot(e[0] - s[0], e[1] - s[1])
    turned = abs(math.remainder(math.radians(e[2] - s[2]), 2 * math.pi))
    # The planner looks again before every move, so part of a move is progress: half the turn, or
    # 10 cm (or 60 %) of the way.
    if dist:
        return moved >= min(0.6 * dist, 0.10)
    return turned >= 0.5 * abs(math.radians(turn))


def step_toward(base, goal, margin, step, v=0.2, w=0.7, note=''):
    """One planned move toward goal (map x, y). Returns 'there', 'moved', 'blocked' or 'failed'."""
    wd = World(base, set(), margin)
    pose = wd.pose
    if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) < 0.15:
        return 'there'
    plan = wd.path(goal)
    if not plan:
        return 'blocked'
    path, length = plan
    publish(base, wd, set(), [], path, goal, [], note or f'{length:.1f} m to go')
    here = (pose[0], pose[1])
    aim = path[min(len(path) - 1, 2)]
    for p in path:
        if math.hypot(p[0] - here[0], p[1] - here[1]) > step:
            break
        if wd.clear_line(here, p) or math.hypot(p[0] - here[0], p[1] - here[1]) < 0.3:
            aim = p
    dist = math.hypot(aim[0] - here[0], aim[1] - here[1])
    turn = math.degrees((math.atan2(aim[1] - here[1], aim[0] - here[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi)
    aside = 0.0
    if abs(turn) > 25:
        r = vmove(base, turn=turn)
        if not done_enough(r, turn=turn):
            return 'failed'
    else:
        aside = turn
    r = vmove(base, dist=dist, aside=aside)
    return 'moved' if done_enough(r, dist=dist) else 'failed'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--steps', type=int, default=150)
    ap.add_argument('--step', type=float, default=0.6, help='longest single move, m')
    ap.add_argument('--v', type=float, default=0.2)
    ap.add_argument('--w', type=float, default=0.7)
    ap.add_argument('--margin', type=float, default=0.02, help='kept between the robot and anything mapped, m')
    ap.add_argument('--min-frontier', type=float, default=0.35, help='ignore unexplored edges shorter than this, m')
    ap.add_argument('--dry-run', action='store_true', help='plan once, save a picture of the plan, do not move')
    ap.add_argument('--name', default='shop_' + time.strftime('%Y%m%d'), help='map file name in pis/slam/maps')
    a = ap.parse_args()

    extra = set()            # low obstacles from the depth camera, map frame
    dead = []                # (x, y, until step): edges that could not be reached, places that stuck.
                             # They expire: the map changes, and what was unreachable may open up.
    empty = 0                # checks in a row with nothing left to explore
    target = None
    fails = 0
    for n in range(a.steps):
        drive = get(a.base + '/drive/status.json')
        if drive['battery_mv'] < 10900:
            print(f"stop: battery {drive['battery_mv']} mV"); break
        if (drive.get('lift') or {}).get('in_hand'):
            print('robot is in hand: waiting'); time.sleep(3); continue
        try:
            w = World(a.base, extra, a.margin)
            extra.update(low_things(a.base, w))
            w = World(a.base, extra, a.margin)
        except (RuntimeError, OSError) as exc:
            print('no map yet:', exc); time.sleep(3); continue
        if n % 5 == 0:
            save_map(a.base, w, a.name)
        pose = w.pose

        # Choose where to go: keep the current target while it is still a frontier, else the best new one.
        dead = [d for d in dead if d[2] > n]
        all_fr = w.frontiers(int(a.min_frontier / w.res))
        fr = [(size, xy) for size, xy in all_fr
              if all(math.hypot(xy[0] - d[0], xy[1] - d[1]) > 0.5 for d in dead)]
        plan = None
        if target and any(math.hypot(target[0] - xy[0], target[1] - xy[1]) < 0.5 for _, xy in fr):
            near = min(fr, key=lambda f: math.hypot(target[0] - f[1][0], target[1] - f[1][1]))[1]
            plan = w.path(near)
            target = near if plan else None
        if plan is None:
            options = []
            for size, xy in sorted(fr, key=lambda f: math.hypot(f[1][0] - pose[0], f[1][1] - pose[1]))[:12]:
                p = w.path(xy)
                if p:
                    options.append((p[1] - 0.02 * size, xy, p))        # near and wide first
                else:
                    dead.append((xy[0], xy[1], n + 6))
            if not options:
                empty += 1
                publish(a.base, w, extra, all_fr, None, None, dead, 'nothing reachable just now')
                if empty >= 4 and not all_fr:
                    print(f'step {n}: no unexplored edge left. Done.'); break
                if empty >= 8:
                    print(f'step {n}: {len(all_fr)} unexplored edges remain but none can be reached with '
                          f'{ROBOT_R + a.margin:.2f} m of clearance. Done.'); break
                if empty == 2:                       # a look around often opens the map up
                    vmove(a.base, turn=120)
                time.sleep(2); continue
            empty = 0
            _, target, plan = min(options, key=lambda o: o[0])
        path, length = plan
        publish(a.base, w, extra, all_fr, path, target, dead, f'{length:.1f} m to go')
        if a.dry_run:
            # Picture of what the planner sees: grey unknown, white free, black mapped, red too close
            # to drive, blue unexplored edges, green the planned path, yellow the robot.
            img = np.zeros((w.h, w.w, 3), np.uint8) + 128
            img[w.free] = 255; img[w.free & w.blocked] = (255, 190, 190); img[w.occ] = 0
            edge = w.ok & ndimage.binary_dilation(w.unknown, iterations=1)
            img[edge] = (40, 110, 230)
            for x, y in path:
                r_, c_ = w.cell(x, y); img[max(0, r_ - 1):r_ + 2, max(0, c_ - 1):c_ + 2] = (20, 170, 90)
            r_, c_ = w.cell(pose[0], pose[1]); img[max(0, r_ - 3):r_ + 4, max(0, c_ - 3):c_ + 4] = (240, 180, 0)
            out = HERE.parent / 'scratch' / 'explore_plan.png'
            Image.fromarray(img).resize((w.w * 3, w.h * 3), Image.NEAREST).save(out)
            print(f'plan: {len(fr)} unexplored edges; target ({target[0]:+.2f}, {target[1]:+.2f}), {length:.1f} m by path, '
                  f'{len(path)} cells; robot at ({pose[0]:+.2f}, {pose[1]:+.2f}); picture {out}')
            return

        # The furthest point of the path, within one move, that can be driven to in a straight line.
        here = (pose[0], pose[1])
        aim = path[min(len(path) - 1, 2)]
        for p in path:
            if math.hypot(p[0] - here[0], p[1] - here[1]) > a.step:
                break
            if w.clear_line(here, p) or math.hypot(p[0] - here[0], p[1] - here[1]) < 0.3:
                aim = p
        dist = math.hypot(aim[0] - here[0], aim[1] - here[1])
        if dist < 0.08:                                   # as close as the path gets: this frontier is done
            dead.append((target[0], target[1], n + 15)); target = None; continue
        turn = math.degrees((math.atan2(aim[1] - here[1], aim[0] - here[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi)
        print(f'step {n}: at ({pose[0]:+.2f}, {pose[1]:+.2f}); {len(fr)} unexplored edges; going to ({target[0]:+.2f}, {target[1]:+.2f}), '
              f'{length:.1f} m by path; turn {turn:+.0f}, forward {dist:.2f}', flush=True)
        aside = 0.0
        if abs(turn) <= 25:
            aside = turn                  # drive at an angle instead (X-drive); a short turn will not start
        else:
            r = vmove(a.base, turn=turn)
            if not done_enough(r, turn=turn):
                print(f'         turn: {r.get("result")} {r.get("note", "")}', flush=True)
                fails += 1; dead.append((target[0], target[1], n + 10)); target = None
                if fails > 25:
                    print('stop: too many moves that did not finish'); break
                time.sleep(2); continue
        # Facing the way it will go: look again before moving.
        time.sleep(0.5)
        try:
            w2 = World(a.base, extra, a.margin)
            new = low_things(a.base, w2)
            extra.update(new)
            w2 = World(a.base, extra, a.margin)
            p2 = w2.pose
            hd = p2[2] + math.radians(aside)
            ahead = (p2[0] + dist * math.cos(hd), p2[1] + dist * math.sin(hd))
            while dist > 0.1 and not w2.clear_line((p2[0], p2[1]), ahead):
                dist -= 0.1
                ahead = (p2[0] + dist * math.cos(hd), p2[1] + dist * math.sin(hd))
        except (RuntimeError, OSError):
            dist = 0.0
        if dist < 0.12:
            print('         not clear that way on a second look; replanning', flush=True)
            continue
        r = vmove(a.base, dist=dist, aside=aside)
        res = r.get('result')
        print(f'         forward {dist:.2f} m: {res} in {r.get("secs", "?")} s {r.get("note", "")}', flush=True)
        if res != 'reached':
            fails += 1
            st = get(a.base + '/api/state')
            pm = st['pose_map'] or pose
            dead.append((pm[0] + 0.4 * math.cos(pm[2]), pm[1] + 0.4 * math.sin(pm[2]), n + 25))
            target = None
            if fails > 25:
                print('stop: too many moves that did not finish'); break
            time.sleep(3)
        time.sleep(0.8)
    try:
        w = World(a.base, extra, a.margin)
        save_map(a.base, w, a.name)
        known = int(w.free.sum() + w.occ.sum())
        print(f'map saved: pis/slam/maps/{a.name}.png  ({w.w * w.res:.1f} x {w.h * w.res:.1f} m, '
              f'{w.free.sum() * w.res ** 2:.1f} m2 of open floor, {len(extra)} low-obstacle cells from the depth camera)')
    except Exception as exc:
        print('could not save the map at the end:', exc)


if __name__ == '__main__':
    main()
