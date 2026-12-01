"""Offline check of pis/golem_web/navigator.py on the synced count grid: fit, plan, follow, obstacle."""
import math, sys, time, types
import numpy as np, zarr
sys.path.insert(0, 'pis/golem_web')
import navigator as nv
z = zarr.open('pis/slam/gridmap/shop.zarr', mode='r')
print(list(z.keys()))
g = types.SimpleNamespace(lidar_hit=np.asarray(z['lidar_hit']), lidar_pass=np.asarray(z['lidar_pass']), stats={'saved': 1})
# fit: make "SLAM walls" from the grid itself at 5 cm, in a frame turned and shifted, with noise and a part missing
solid = (g.lidar_hit >= 6) & (g.lidar_hit > g.lidar_pass)
s5 = solid.reshape(nv.NY, 5, nv.NX, 5).sum(axis=(1, 3)) >= 4
rr, cc = np.nonzero(s5)
shop = np.c_[nv.X0 + (cc + .5) * .05, nv.Y0 + (rr + .5) * .05]
rng = np.random.default_rng(1)
for rot_deg, tx, ty, part in ((-33.64, 0.7, -1.2, 1.0), (122.0, -2.0, 0.4, 0.5), (200.0, 1.0, 1.0, 0.3)):
    keep = shop[rng.random(len(shop)) < part] if part == 1.0 else shop[shop[:, 0] < np.quantile(shop[:, 0], part)]
    rot = math.radians(rot_deg); c, s = math.cos(rot), math.sin(rot)
    # shop = R(rot) map + t  ->  map = R(-rot)(shop - t)
    m = (keep - [tx, ty]) @ np.array([[c, -s], [s, c]]) + rng.normal(0, 0.015, keep.shape)
    m = np.floor(m / 0.05) * 0.05 + 0.025
    t0 = time.time(); f = nv.match_anchor(g, m)
    print(f'true rot {nv.wrap(rot):+.4f} t ({tx:+.2f},{ty:+.2f}) part {part}: {f}  {time.time()-t0:.1f}s')
nav = nv.Navigator(g, 'pis/slam/gridmap/allowed.npz')
print('static cells', int(nav.static.sum()), 'allowed', int(nav.allowed.sum()), 'tour', nav.tour_points())
open('pis/scratch/nav_base.png', 'wb').write(nav.base_image())
# drive: a point robot that does what it is told, from the origin to the south-west and the north-west
import cv2
img = cv2.imread('pis/scratch/nav_base.png'); H = img.shape[0]
P = lambda x, y: (int((x - nv.X0) / 0.02), int(H - (y - nv.Y0) / 0.02))
pose = [0.0, 0.0, 0.0]; now = 1000.0; drive = {'note': '', 'lift': {'in_hand': False}}
goals = [(-2.7, -1.9), (-2.6, 1.8), (2.0, 0.0), (0.3, -1.9)]
nav.goto(goals)
person = None; trail = []; log = []
for i in range(4000):
    now += 0.1
    lid = np.array([[5.0, 5.0]] * 30)
    # a person steps into the west aisle when the robot first heads up it, and leaves 12 s later
    if person is None and nav.goal == goals[1] and pose[1] > -1.3 and pose[0] < -2.3:
        person = (now, (-2.62, pose[1] + 1.0)); print(f't={i/10:.1f} person steps in at {person[1]}')
    if person and now - person[0] < 12:
        a = np.linspace(0, 6.28, 20); lid = np.c_[person[1][0] + 0.12 * np.cos(a), person[1][1] + 0.12 * np.sin(a)]
    cmd = nav.tick(now, tuple(pose), lid, np.zeros((0, 2)), drive, 0.1)
    if nav.state != (log[-1][1] if log else None): log.append((i / 10, nav.state, nav.note, nav.goal)); print(log[-1], 'plan ms', round(nav.plan_ms))
    if nav.goal is None: break
    if cmd:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += (c * cmd[0] - s * cmd[1]) * 0.1; pose[1] += (s * cmd[0] + c * cmd[1]) * 0.1; pose[2] += cmd[2] * 0.1
    trail.append((pose[0], pose[1], nav.clear_at(pose[0], pose[1])))
    if i % 150 == 0 and nav.path is not None:
        cv2.polylines(img, [np.array([P(*p) for p in nav.path], np.int32)], False, (0, 160, 0), 1)
print('end', i / 10, 's', nav.state, nav.note, 'min clearance on the way', round(min(t[2] for t in trail), 3))
for x, y, _ in trail[::3]: cv2.circle(img, P(x, y), 1, (255, 80, 0), -1)
for q in goals: cv2.circle(img, P(*q), 6, (0, 0, 255), 2)
if person: cv2.circle(img, P(*person[1]), 6, (255, 0, 255), -1)
cv2.imwrite('pis/scratch/nav_sim.png', img)
