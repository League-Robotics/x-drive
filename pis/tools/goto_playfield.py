aprilcam #!/usr/bin/env python3
"""Drive the robot to the spot under the floor playfield camera (AprilCam on
buzzkill, camera 7), using the SLAM map for route planning.

If the camera does not see the robot's tag, the robot searches: it visits
points spread over the drivable floor, by planned paths, and asks AprilCam
after every move. Once seen, it finds which way it is facing in the
camera's coordinates by driving a short straight line and comparing the two
sightings, then moves to the point under the camera and trims the last
centimetres from live sightings.

    uv run --with numpy --with scipy --with pillow pis/tools/goto_playfield.py

Tags are read only through AprilCam's own detection (pis/tools/tag_now.sh).
"""
import argparse
import math
import subprocess
import sys
import time

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
import explore_map as em            # World (map, planner), xd, get, publish

NADIR = (-0.0598, 0.1170)           # the point under camera 7, AprilCam playfield coordinates, m


def tag(secs=1.5):
    """(x, y in m, yaw in rad, detections) from AprilCam, or None."""
    out = subprocess.run([str(em.HERE / 'tag_now.sh'), str(secs)], capture_output=True, text=True, timeout=40).stdout.split()
    if len(out) != 4 or int(out[3]) < 1:
        return None
    return float(out[0]) / 100.0, float(out[1]) / 100.0, float(out[2]), int(out[3])


def step_toward(base, goal, margin, step, v=0.2, w=0.7, note=''):
    """One planned move toward goal (map x, y). Returns 'there', 'moved', 'blocked' or 'failed'."""
    wd = em.World(base, set(), margin)
    pose = wd.pose
    if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) < 0.15:
        return 'there'
    plan = wd.path(goal)
    if not plan:
        return 'blocked'
    path, length = plan
    em.publish(base, wd, set(), [], path, goal, [], note or f'{length:.1f} m to go')
    here = (pose[0], pose[1])
    aim = path[min(len(path) - 1, 2)]
    for p in path:
        if math.hypot(p[0] - here[0], p[1] - here[1]) > step:
            break
        if wd.clear_line(here, p) or math.hypot(p[0] - here[0], p[1] - here[1]) < 0.3:
            aim = p
    dist = math.hypot(aim[0] - here[0], aim[1] - here[1])
    turn = math.degrees((math.atan2(aim[1] - here[1], aim[0] - here[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi)
    if abs(turn) > 4:
        r = em.xd(f'goto 0 0 {turn:.1f} --base --w {w} --timeout 25')
        if r.get('result') != 'reached':
            return 'failed'
    r = em.xd(f'goto {dist:.2f} 0 0 --base --v {v} --timeout 25')
    return 'moved' if r.get('result') == 'reached' else 'failed'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', default='http://192.168.4.100')
    ap.add_argument('--margin', type=float, default=0.06)
    ap.add_argument('--step', type=float, default=0.6)
    ap.add_argument('--near', type=float, nargs=2, metavar=('X', 'Y'), help='map point where the camera saw the tag before')
    ap.add_argument('--spacing', type=float, default=0.7, help='search points this far apart, m')
    a = ap.parse_args()

    TAG_TO_BASE = math.radians(90.0)     # the tag's x axis is 90 degrees clockwise of the robot's forward (measured 2026-11-30)

    def sighting(secs=2.0):
        """(playfield x, y, robot heading in playfield, map pose) or None."""
        t = tag(secs)
        if not t:
            return None
        return t[0], t[1], t[2] + TAG_TO_BASE, em.get(a.base + '/api/state')['pose_map']

    seen = sighting()
    if not seen:
        wd = em.World(a.base, set(), a.margin)
        if a.near:
            # The camera saw the tag near here before: look on rings around that point.
            cx, cy = a.near
            pts = [(cx + r * math.cos(math.radians(d)), cy + r * math.sin(math.radians(d)))
                   for r in (0.5, 0.9) for d in range(0, 360, 45)]
            pts = [p for p in pts if wd.inside(*wd.cell(*p)) and wd.ok[wd.cell(*p)]]
        else:
            pts = []
            n = max(1, int(a.spacing / wd.res))
            for r in range(n // 2, wd.h, n):
                for c in range(n // 2, wd.w, n):
                    if wd.ok[r, c]:
                        pts.append(wd.xy(r, c))
        order, cur = [], (wd.pose[0], wd.pose[1])
        while pts:
            nxt = min(pts, key=lambda p: math.hypot(p[0] - cur[0], p[1] - cur[1]))
            pts.remove(nxt); order.append(nxt); cur = nxt
        print(f'the floor camera does not see the robot; search route: {len(order)} points', flush=True)
        for k, wp in enumerate(order):
            print(f'  search point {k + 1}/{len(order)} at ({wp[0]:+.2f}, {wp[1]:+.2f})', flush=True)
            for _ in range(25):
                res = step_toward(a.base, wp, a.margin, a.step, note=f'searching for the floor camera, point {k + 1}/{len(order)}')
                seen = sighting()
                if seen or res != 'moved':
                    break
            if seen:
                break
        if not seen:
            sys.exit('search route finished: the floor camera never saw the tag')

    def under_camera(s):
        """Where the point under the camera is in the map, from one sighting: the tag gives the
        robot's place and heading in the camera's coordinates, SLAM gives them in the map."""
        px, py, hp, (mx, my, mth) = s
        rot = mth - hp                                     # playfield -> map
        ex, ey = NADIR[0] - px, NADIR[1] - py
        return (mx + math.cos(rot) * ex - math.sin(rot) * ey, my + math.sin(rot) * ex + math.cos(rot) * ey)

    goal = under_camera(seen)
    print(f'floor camera sees the tag at ({seen[0] * 100:+.1f}, {seen[1] * 100:+.1f}) cm with the robot at map '
          f'({seen[3][0]:+.2f}, {seen[3][1]:+.2f}); the point under the camera is at map ({goal[0]:+.2f}, {goal[1]:+.2f})', flush=True)

    # Follow a planned route there, correcting the goal from every new sighting.
    for k in range(30):
        res = step_toward(a.base, goal, a.margin, a.step, note='to the floor camera')
        s2 = sighting(1.5)
        if s2:
            seen, goal = s2, under_camera(s2)
        print(f'  route step {k + 1}: {res}; ' + (f'{math.hypot(NADIR[0] - seen[0], NADIR[1] - seen[1]) * 100:.0f} cm from the point under the camera'
                                               if s2 else 'tag not in view'), flush=True)
        if res != 'moved':
            break

    # The last centimetres: straight moves in the robot's own axes, from live sightings.
    for k in range(10):
        cur = sighting(1.5)
        if not cur:
            print('  tag not in view for the final approach; stopping here'); break
        ex, ey = NADIR[0] - cur[0], NADIR[1] - cur[1]
        dist = math.hypot(ex, ey)
        print(f'  {dist * 100:.1f} cm from the point under the camera', flush=True)
        if dist < 0.03:
            print('under the floor camera.'); break
        h = cur[2]
        bx = math.cos(h) * ex + math.sin(h) * ey
        by = -math.sin(h) * ex + math.cos(h) * ey
        sc = min(1.0, 0.4 / dist)
        r = em.xd(f'goto {bx * sc:.3f} {by * sc:.3f} 0 --base --v 0.15 --timeout 20')
        if r.get('result') != 'reached':
            print(f'  move did not finish: {r.get("result")} {r.get("note", "")}', flush=True)
        time.sleep(0.6)
    st = em.get(a.base + '/api/state')
    cur = tag()
    print('robot at map', st['pose_map'], '| floor camera:', None if not cur else (round(cur[0] * 100, 1), round(cur[1] * 100, 1)))


if __name__ == '__main__':
    main()
