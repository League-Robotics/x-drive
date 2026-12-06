#!/usr/bin/env python3
"""Sensor API for the robot's web page. Runs on the Pi that has the lidar and
the 3D camera (vidar), next to the ROS drivers: it only subscribes to their
topics, so SLAM and the drive node keep running. The page itself is served
by nginx on thor, which proxies /api/ here.

  GET /api/state              JSON: pose (map and odom), scan, map info, age of each input
                              (the drive status is thor's own /drive/status.json)
  GET /api/frame/VIEW.jpg     VIEW = color | depth | overlay | lidar  (lidar = scan drawn on colour)
  GET /api/keyframe.zip       one colour + depth still with calibration and camera pose, for model building
  GET /api/map.png            the SLAM map, row 0 at the top (north = +y)
  POST /api/plan, GET /api/plan  a planner's view (JSON), kept for the page: path, target, edges, keep-out
  GET /api/grid/info, lidar.npz, depth.npz   the count grids in the fixed shop frame (gridmap.py)
  POST /api/grid/anchor       {x, y, rot}: SLAM map -> shop frame, from the floor camera
  POST /api/map/reset         throw the map away and start again (the robot was lifted); bumps map_epoch
  GET /api/cloud.bin          float32 x,y,z,r,g,b per point, metres, colour 0..1. Options:
                              ?step=4 (every Nth pixel) &frame=base_link|map &max=4000 (mm)
                              &fmt=packed (int16 x,y,z mm + uint8 r,g,b: 9 bytes a point).
                              Header X-Camera: the camera's x,y,z in the same frame

The camera is mounted upside down: images are turned half a turn here
(--no-flip if it is ever mounted upright). Points use TF, which already has
the mounting.
"""
import argparse
import collections
import io
import json
import math
import os
import subprocess
import sys
import threading
import time
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import rclpy.duration
import rclpy.time
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gridmap import GridMap  # noqa: E402
from navigator import AisleWalker, Localizer, Navigator, match_anchor, wrap  # noqa: E402

BASE, MAP, ODOM = 'base_link', 'map', 'odom'


def tf_matrix(t):
    """4x4 from a geometry_msgs Transform."""
    q, p = t.rotation, t.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [p.x, p.y, p.z]
    return m


def pose2d(m):
    return [round(float(m[0, 3]), 4), round(float(m[1, 3]), 4), round(math.atan2(m[1, 0], m[0, 0]), 4)]


class Sensors:
    def __init__(self, node, args):
        self.node, self.args = node, args
        self.lock = threading.Lock()
        self.msg = {}                 # name -> (wall time, message)
        self.map_png = (None, b'')    # (stamp key, png bytes)
        self.cloud_origin = [0.0, 0.0, 0.0]
        try:
            self.epoch = int(open(args.epoch_file).read())
        except (OSError, ValueError):
            self.epoch = 0
        self.grid = GridMap(args.grid_dir) if args.grid_dir else None
        if (self.grid and self.grid.saved_anchor and not self.grid.saved_anchor.get('fitted')      # a fitted one is fitted afresh
                and self.grid.saved_anchor.get('slam') == self.slam_instance()):
            self.grid.anchor = self.grid.saved_anchor          # same SLAM map as when it was set: still good
        self.grid_seen = {'scan': None, 'depth': 0.0, 'poses': collections.deque(maxlen=30), 'n': 0}
        self.plan = (0.0, b'{}')       # (wall time, JSON) last posted by a planner
        self.nav = Navigator(self.grid, args.allowed) if self.grid else None
        self.loc = Localizer(self.grid) if self.grid else None
        self.loc_n = 0
        self.walker = AisleWalker()
        self.ceiling = {'t': 0.0, 'tags': []}           # the up camera's last tags (heimdall, wired net)
        try:
            self.ceil_cfg = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ceiling_tags.json')))
        except (OSError, ValueError):
            self.ceil_cfg = None
        if self.ceil_cfg and args.ceiling_url:
            threading.Thread(target=self._ceiling_loop, daemon=True).start()
        self.tag_fix = {}              # the last wall-tag sighting outside and what it did (tag_loop)
        try:
            self.fcam = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'forwardcam_info.json')))
            threading.Thread(target=self._tag_loop, daemon=True).start()
        except (OSError, ValueError):
            self.fcam = None
        self.drive = (0.0, None)       # (wall time, the drive node's status)
        self.match = None              # last fit of SLAM's map to the count grid
        self.vel_pub = node.create_publisher(Twist, '/cmd_vel_direct', 10)
        node.create_subscription(String, 'xdrive/status', self._drive_status, 10)
        self.buf = Buffer()
        TransformListener(self.buf, node)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # The 3D camera's accelerometer: which way is up, for levelling each point cloud. The robot
        # rocks a degree or two from place to place on an uneven floor; the mount angle cannot follow that.
        self.acc = collections.deque(maxlen=200)          # (wall time, frame, (ax, ay, az))
        self.level_R, self.level_deg = np.eye(3), 0.0
        node.create_subscription(Imu, args.accel, lambda m: self.acc.append(
            (time.time(), m.header.frame_id, (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))),
            qos_profile_sensor_data)
        for name, typ, topic, qos in (
                ('color', Image, args.color, qos_profile_sensor_data),
                ('depth', Image, args.depth, qos_profile_sensor_data),
                ('info', CameraInfo, args.info, qos_profile_sensor_data),
                ('scan', LaserScan, '/scan', qos_profile_sensor_data),
                ('map', OccupancyGrid, '/map', latched)):
            node.create_subscription(typ, topic, lambda m, n=name: self._got(n, m), qos)

    def _drive_status(self, m):
        try:
            self.drive = (time.time(), json.loads(m.data))
        except ValueError:
            pass

    def _got(self, name, m):
        with self.lock:
            self.msg[name] = (time.time(), m)

    def get(self, name, max_age=None):
        with self.lock:
            t, m = self.msg.get(name, (0.0, None))
        if m is None or (max_age and time.time() - t > max_age):
            return None
        return m

    def age(self, name):
        with self.lock:
            t = self.msg.get(name, (0.0, None))[0]
        return round(time.time() - t, 2) if t else None

    def tf(self, parent, child):
        try:
            return tf_matrix(self.buf.lookup_transform(parent, child, rclpy.time.Time()).transform)
        except Exception:
            return None

    # ── images ──────────────────────────────────────────────
    def color_bgr(self):
        m = self.get('color', 3.0)
        if m is None:
            return None
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return a if m.encoding == 'bgr8' else a[:, :, ::-1]

    def depth_mm(self):
        m = self.get('depth', 3.0)
        if m is None:
            return None
        return np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)

    def depth_vis(self, d):
        lo, hi = self.args.depth_min, self.args.depth_max
        ok = (d >= lo) & (d <= hi)
        n = (np.clip((d.astype(np.float32) - lo) / (hi - lo), 0, 1) * 255).astype(np.uint8)
        vis = cv2.applyColorMap(255 - n, cv2.COLORMAP_TURBO)
        vis[~ok] = 0
        return vis, ok

    def scan_points(self):
        """Nx3 lidar hits in base_link, and their ranges."""
        s = self.get('scan', 2.0)
        t = self.tf(BASE, s.header.frame_id) if s is not None else None
        if t is None:
            return None, None
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + s.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r) & (r > max(s.range_min, self.args.self_range)) & (r < s.range_max)
        r, a = r[ok], a[ok]
        p = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r), np.ones_like(r)], 1)
        return (p @ t.T)[:, :3], r

    def frame(self, view):
        c = self.color_bgr()
        if view == 'color':
            img = c
        elif view in ('depth', 'overlay', 'combo'):
            d = self.depth_mm()
            if d is None:
                return None
            img, ok = self.depth_vis(d)
            if view == 'overlay':
                if c is None or c.shape[:2] != d.shape:
                    return None
                mix = cv2.addWeighted(c, 0.5, img, 0.5, 0)
                img = np.where(ok[:, :, None], mix, c)
            elif view == 'combo':                # colour, depth over it, and the lidar's hits on top
                if c is None or c.shape[:2] != d.shape:
                    return None
                mix = cv2.addWeighted(c, 0.55, img, 0.45, 0)
                img = self.lidar_on_color(np.ascontiguousarray(np.where(ok[:, :, None], mix, c)))
        elif view == 'lidar':
            img = None if c is None else self.lidar_on_color(c.copy())
        else:
            return None
        if img is None:
            return None
        if self.args.flip:
            img = img[::-1, ::-1]
        okj, jpg = cv2.imencode('.jpg', np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpg.tobytes() if okj else None

    def camera(self):
        """(K as fx, fy, cx, cy; base_link <- camera optical 4x4) or None."""
        info = self.get('info')
        if info is None:
            return None
        t = self.tf(BASE, info.header.frame_id)
        if t is None:
            return None
        return (info.k[0], info.k[4], info.k[2], info.k[5]), t

    def lidar_on_color(self, img):
        cam = self.camera()
        pts, rng = self.scan_points()
        if cam is None or pts is None:
            return img
        (fx, fy, cx, cy), t = cam
        p = np.c_[pts, np.ones(len(pts))] @ np.linalg.inv(t).T
        front = p[:, 2] > 0.05
        p, rng = p[front], rng[front]
        u = (fx * p[:, 0] / p[:, 2] + cx).astype(int)
        v = (fy * p[:, 1] / p[:, 2] + cy).astype(int)
        h, w = img.shape[:2]
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        n = (np.clip(rng[inside] * 1000, self.args.depth_min, self.args.depth_max) - self.args.depth_min) \
            / (self.args.depth_max - self.args.depth_min)
        cols = cv2.applyColorMap((255 - n * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
        for x, y, col in zip(u[inside], v[inside], cols):
            cv2.circle(img, (int(x), int(y)), max(3, img.shape[1] // 200), tuple(int(k) for k in col), -1)
        return img

    # ── points ──────────────────────────────────────────────
    def level(self):
        """3x3 rotation that makes base_link level by the camera's accelerometer: p_level = R @ p_base.
        Uses the last 0.4 s; keeps the previous answer while the robot is accelerating (the reading
        is then not just gravity) or if the correction would be implausibly large."""
        now = time.time()
        recent = [a for a in list(self.acc) if now - a[0] < 0.4]
        if len(recent) >= 5:
            t = self.tf(BASE, recent[-1][1])
            g = np.mean([a[2] for a in recent], axis=0)
            if t is not None and abs(np.linalg.norm(g) - 9.81) < 0.35:
                up = t[:3, :3] @ (g / np.linalg.norm(g))             # 'up' as base_link sees it
                axis = np.cross(up, [0.0, 0.0, 1.0])
                sin, cos = np.linalg.norm(axis), float(up[2])
                ang = math.atan2(sin, cos)
                if sin > 1e-6 and ang < math.radians(8.0):
                    k = axis / sin
                    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
                    self.level_R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)
                    self.level_deg = math.degrees(ang)
        return self.level_R

    def cloud(self, step=4, frame=BASE, max_mm=None, packed=False):
        """Points from the depth image, every `step` pixels, in `frame`
        (base_link, or map: placed with SLAM's pose as it is right now)."""
        d, cam = self.depth_mm(), self.camera()
        if d is None or cam is None:
            return b''
        (fx, fy, cx, cy), t = cam
        if self.args.level:
            L = np.eye(4); L[:3, :3] = self.level()
            t = L @ t
        if frame != BASE:
            world = self.tf(frame, BASE)
            if world is None:
                return b''
            t = world @ t
        d = d[::step, ::step].astype(np.float32) / 1000.0
        v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]].astype(np.float32) * step
        ok = (d > self.args.depth_min / 1000.0) & (d < (max_mm or self.args.depth_max) / 1000.0)
        z = d[ok]
        p = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z, np.ones_like(z)], 1) @ t.T
        c = self.color_bgr()
        if c is not None and c.shape[0] // step * step <= c.shape[0] and c[::step, ::step].shape[:2] == d.shape:
            rgb = c[::step, ::step][ok][:, ::-1].astype(np.float32) / 255.0
        else:
            rgb = np.full((len(z), 3), 0.7, np.float32)
        self.cloud_origin = [round(float(v), 3) for v in t[:3, 3]]      # the camera, in the cloud's frame
        if packed:      # 9 bytes a point instead of 24: int16 mm, uint8 colour (the Wi-Fi is the slow part)
            rec = np.empty(len(z), dtype=[('p', '<i2', 3), ('c', 'u1', 3)])
            rec['p'] = np.clip(np.round(p[:, :3] * 1000), -32768, 32767)
            rec['c'] = np.round(rgb * 255)
            return rec.tobytes()
        return np.hstack([p[:, :3].astype(np.float32), rgb]).tobytes()

    # ── drive by clicking the camera picture ────────────────
    STANDOFF = 0.55          # m short of a wall or object clicked (robot radius 0.24 and a margin)
    FLOOR_Z = 0.08           # a clicked point this low is the floor

    def pixel_goal(self, u, v, go=True):
        """A click at (u, v) on the combined view (as shown: turned the right way up) -> a floor goal
        in the shop frame for the navigator. Floor: that point. Higher (a wall, furniture): the
        floor STANDOFF short of it, on the line from the robot. No depth there: the pixel's ray
        followed down to the floor."""
        d, cam, nav = self.depth_mm(), self.camera(), self.nav
        if d is None or cam is None:
            return {'ok': False, 'why': 'no depth image or camera info'}
        if nav is None or nav.pose is None:
            return {'ok': False, 'why': 'the robot does not know where it is in the shop'}
        H, W = d.shape
        if self.args.flip:
            u, v = W - 1 - u, H - 1 - v
        u, v = int(round(min(max(u, 0), W - 1))), int(round(min(max(v, 0), H - 1)))
        (fx, fy, cx, cy), t = cam
        L = np.eye(4); L[:3, :3] = self.level()
        T = L @ t                                            # camera optical -> base_link, levelled
        win = d[max(0, v - 4):v + 5, max(0, u - 4):u + 5].astype(np.float32)
        win = win[(win > self.args.depth_min) & (win < self.args.depth_max)]
        how = 'depth'
        if win.size >= 5:
            z = float(np.median(win)) / 1000.0
            p = T @ np.array([(u - cx) * z / fx, (v - cy) * z / fy, z, 1.0])
        else:
            ray = T[:3, :3] @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            o = T[:3, 3]
            if ray[2] > -0.02:
                return {'ok': False, 'why': 'no depth there, and that pixel looks level or up: nothing to drive to'}
            s = -o[2] / ray[2]
            if s > 6.0:
                return {'ok': False, 'why': 'no depth there, and the floor along that ray is %.1f m away' % s}
            p = np.r_[o + s * ray, 1.0]
            how = 'ray to the floor (no depth there)'
        px, py, pz = float(p[0]), float(p[1]), float(p[2])
        r = math.hypot(px, py)
        if pz < self.FLOOR_Z:
            kind, gx, gy = 'floor', px, py
        else:
            kind = 'object %.2f m up' % pz
            k = max(0.0, r - self.STANDOFF) / max(r, 1e-6)
            gx, gy = px * k, py * k
        X, Y, th = nav.pose
        c, s_ = math.cos(th), math.sin(th)
        goal = (X + c * gx - s_ * gy, Y + s_ * gx + c * gy)
        out = {'ok': True, 'kind': kind, 'how': how, 'clicked_base': [round(px, 3), round(py, 3), round(pz, 3)],
               'goal_base': [round(gx, 3), round(gy, 3)], 'goal_shop': [round(goal[0], 3), round(goal[1], 3)],
               'distance_m': round(math.hypot(gx, gy), 2)}
        if go and math.hypot(gx, gy) > 0.08:
            nav.goto([goal])
        return out

    # ── persistent cloud: what the depth camera has seen over the last few minutes ──
    PERSIST_VOXEL, PERSIST_SECS, PERSIST_MAX = 0.04, 180.0, 150000

    def persist_tick(self):
        """Add the depth camera's points to a store of 4 cm cubes in the odometry frame: each cube
        keeps only its latest point (no pile-up of overlapping points), cubes unseen for
        PERSIST_SECS drop out. Called twice a second."""
        raw = self.cloud(step=6, frame=ODOM)
        if not raw:
            return
        a = np.frombuffer(raw, np.float32).reshape(-1, 6)
        now = time.time()
        q = np.floor(a[:, :3] / self.PERSIST_VOXEL).astype(np.int64)
        key = ((q[:, 0] + 50000) * 100000 + (q[:, 1] + 50000)) * 100000 + (q[:, 2] + 50000)
        st = getattr(self, 'persist', None)
        if st is None:
            st = {'k': np.zeros(0, np.int64), 'p': np.zeros((0, 6), np.float32), 't': np.zeros(0)}
        k = np.r_[key, st['k']]; p = np.r_[a, st['p']]; t = np.r_[np.full(len(key), now), st['t']]
        _, first = np.unique(k, return_index=True)          # the newest point of each cube comes first
        keep = first[t[first] > now - self.PERSIST_SECS]
        if len(keep) > self.PERSIST_MAX:
            keep = keep[np.argsort(-t[keep])[:self.PERSIST_MAX]]
        self.persist = {'k': k[keep], 'p': p[keep], 't': t[keep]}

    def persist_cloud(self):
        """The store, placed in base_link with the pose as it is now, packed (int16 mm, uint8 colour)."""
        st = getattr(self, 'persist', None)
        inv = self.tf(BASE, ODOM)
        if st is None or inv is None or not len(st['k']):
            return b''
        xyz = st['p'][:, :3] @ inv[:3, :3].T + inv[:3, 3]
        rec = np.empty(len(xyz), dtype=[('p', '<i2', 3), ('c', 'u1', 3)])
        rec['p'] = np.clip(np.round(xyz * 1000), -32768, 32767)
        rec['c'] = np.round(st['p'][:, 3:] * 255)
        return rec.tobytes()

    def keyframe(self):
        """One still for model building, as a zip: color.png (as the camera gives it, NOT turned
        upright, so the calibration applies), depth.png (16-bit mm, registered to colour) and
        meta.json: the calibration K, the camera's pose in the map (4x4, levelled by the
        accelerometer), the robot's map pose, and the two image timestamps."""
        cm, dm, cam = self.get('color', 2.0), self.get('depth', 2.0), self.camera()
        world = self.tf(MAP, BASE)
        if cm is None or dm is None or cam is None or world is None:
            return b''
        (fx, fy, cx, cy), t = cam
        L = np.eye(4); L[:3, :3] = self.level()
        T = world @ L @ t
        col = np.frombuffer(cm.data, np.uint8).reshape(cm.height, cm.step)[:, :cm.width * 3].reshape(cm.height, cm.width, 3)
        col = col if cm.encoding == 'bgr8' else col[:, :, ::-1]
        dep = np.frombuffer(dm.data, np.uint16).reshape(dm.height, dm.width)
        ok1, cpng = cv2.imencode('.png', np.ascontiguousarray(col))
        ok2, dpng = cv2.imencode('.png', np.ascontiguousarray(dep))
        stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        meta = {'K': [fx, fy, cx, cy], 'width': cm.width, 'height': cm.height, 'T_map_camera': T.tolist(),
                'pose_map': pose2d(world), 'chassis_tilt_deg': round(self.level_deg, 2),
                'stamp_color': stamp(cm), 'stamp_depth': stamp(dm), 'upside_down': bool(self.args.flip),
                'camera_frame': 'optical: x right, y down, z forward (of the image as stored)', 'depth_unit': 'mm'}
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, 'w', zipfile.ZIP_STORED) as z:
            z.writestr('meta.json', json.dumps(meta)); z.writestr('color.png', cpng.tobytes()); z.writestr('depth.png', dpng.tobytes())
        return buf.getvalue()

    # ── map and state ───────────────────────────────────────
    def map_image(self):
        m = self.get('map')
        if m is None:
            return b''
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        if self.map_png[0] != key:
            g = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
            img = np.full(g.shape, 128, np.uint8)             # unknown
            known = g >= 0
            img[known] = (255 - g[known].astype(np.int32) * 255 // 100).astype(np.uint8)
            ok, png = cv2.imencode('.png', img[::-1])
            self.map_png = (key, png.tobytes() if ok else b'')
        return self.map_png[1]

    # ── count grids (gridmap.py) ────────────────────────────
    def slam_instance(self):
        """Names the running SLAM map: this boot, this start of slam_toolbox, this map epoch."""
        try:
            boot = open('/proc/sys/kernel/random/boot_id').read().strip()
            since = subprocess.run(['systemctl', 'show', self.args.slam_unit, '-p', 'ActiveEnterTimestampMonotonic', '--value'],
                                   capture_output=True, text=True, timeout=3).stdout.strip()
        except Exception:
            boot, since = '?', '?'
        return f'{boot}/{since}/{self.epoch}'

    def grid_tick(self):
        """Called about 10 times a second: add the newest lidar sweep and depth frame to the grids,
        but only while the robot has been standing still (a sweep or frame taken while moving is
        smeared, and its pose is from another instant)."""
        g = self.grid
        if g is None or g.anchor is None or g.anchor.get('fitted'):
            return                    # a fitted anchor is good enough to drive by, not to add counts with
        world = self.tf(MAP, BASE)
        if world is None:
            return
        now = time.time()
        seen = self.grid_seen
        seen['poses'].append((now, world[0, 3], world[1, 3], math.atan2(world[1, 0], world[0, 0])))
        recent = [q for q in seen['poses'] if now - q[0] < 0.5]
        if len(recent) < 4 or now - recent[0][0] < 0.35:
            return
        still = (max(math.hypot(q[1] - recent[-1][1], q[2] - recent[-1][2]) for q in recent) < 0.004
                 and max(abs((q[3] - recent[-1][3] + math.pi) % (2 * math.pi) - math.pi) for q in recent) < math.radians(0.25))
        if not still:
            return
        scan = self.get('scan', 0.5)
        if scan is not None and scan is not seen['scan']:
            seen['scan'] = scan
            pts, _ = self.scan_points()
            t_laser = self.tf(BASE, scan.header.frame_id)
            if pts is not None and t_laser is not None:
                pm = np.c_[pts, np.ones(len(pts))] @ world.T
                origin = (world @ t_laser)[:2, 3]
                seen['n'] += 1
                g.add_scan(pm[:, :2], origin, passes=seen['n'] % 3 == 0)
        if now - seen['depth'] > 0.2:
            d, cam = self.depth_mm(), self.camera()
            if d is not None and cam is not None:
                seen['depth'] = now
                (fx, fy, cx, cy), t = cam
                L = np.eye(4); L[:3, :3] = self.level()
                T = world @ L @ t
                z = d[::2, ::2].astype(np.float32) / 1000.0
                v, u = np.mgrid[0:d.shape[0]:2, 0:d.shape[1]:2].astype(np.float32)
                ok = (z > 0.25) & (z < 3.5)
                zz = z[ok]
                p = np.stack([(u[ok] - cx) * zz / fx, (v[ok] - cy) * zz / fy, zz, np.ones_like(zz)], 1) @ T.T
                g.add_depth(p[:, :3])
        if g.stats['changed'] > g.stats['saved'] and now - g.stats['saved'] > 60:
            g.save()

    # ── navigation (navigator.py) ───────────────────────────
    def depth_obstacles(self):
        """Nx2 base_link x, y of depth points that stand on the floor in front of the robot (levelled
        by the accelerometer), or None when there is no fresh depth image."""
        m, cam = self.get('depth', 0.6), self.camera()
        if m is None or cam is None:
            return None
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
        (fx, fy, cx, cy), t = cam
        L = np.eye(4); L[:3, :3] = self.level()
        T = L @ t
        z = d[::4, ::4].astype(np.float32) / 1000.0
        v, u = np.mgrid[0:d.shape[0]:4, 0:d.shape[1]:4].astype(np.float32)
        ok = (z > 0.25) & (z < 2.5)
        zz = z[ok]
        if len(zz) < 200:
            return None               # covered, or dark: as good as dead
        p = np.stack([(u[ok] - cx) * zz / fx, (v[ok] - cy) * zz / fy, zz, np.ones_like(zz)], 1) @ T.T
        rng = np.hypot(p[:, 0], p[:, 1])
        keep = (p[:, 2] > 0.08 + 0.04 * rng) & (p[:, 2] < 0.50) & (rng > 0.26) & (rng < 2.0)
        return p[keep, :2]

    def odom_at(self, stamp=None, plus=0.0):
        """odom <- base_link as a 4x4, at a message's time when given (so points seen while the
        robot turns are put where they were seen), else the latest."""
        if stamp is not None:
            try:
                when = rclpy.time.Time.from_msg(stamp) + rclpy.duration.Duration(seconds=plus)
                return tf_matrix(self.buf.lookup_transform(ODOM, BASE, when).transform)
            except Exception:
                self.nav_unsynced = getattr(self, 'nav_unsynced', 0) + 1
        # The base sends no odometry while it stands idle, and after the buffer's 10 s the lookup
        # fails: the navigator showed no pose and ignored /api/nav/fit until the robot moved
        # (2026-12-04). Standing still, the last odometry is still where it is.
        m = self.tf(ODOM, BASE)
        if m is not None:
            self.last_ob = m
            return m
        return getattr(self, 'last_ob', None)

    def _ceiling_loop(self):
        import urllib.request
        while True:
            try:
                with urllib.request.urlopen(self.args.ceiling_url, timeout=2) as r:
                    d = json.load(r)
                self.ceiling = {'t': float(d.get('t', 0.0)), 'tags': d.get('tags') or []}
            except (OSError, ValueError):
                pass
            time.sleep(0.4)

    def save_loc(self, now, ob, loc):
        """Every 5 s while it has a place (fitted or by odometry): the odometry -> shop transform and the odometry pose, so that a
        restart of this API (not of the drive node: odometry would begin again) keeps the place."""
        if ob is None or loc.O is None or now - getattr(self, 'loc_saved', 0.0) < 5.0:
            return
        self.loc_saved = now
        try:
            with open(os.path.join(self.args.grid_dir or '/var/lib/golem_grid', 'loc.json'), 'w') as f:
                json.dump({'t': now, 'O': list(loc.O), 'odom': pose2d(ob)}, f)
        except OSError:
            pass

    def load_loc(self, ob):
        """At start: the saved transform, if odometry is where it was when it was saved."""
        if getattr(self, 'loc_loaded', False) or ob is None:
            return
        self.loc_loaded = True
        try:
            d = json.load(open(os.path.join(self.args.grid_dir or '/var/lib/golem_grid', 'loc.json')))
        except (OSError, ValueError):
            return
        o = pose2d(ob)
        if math.hypot(o[0] - d['odom'][0], o[1] - d['odom'][1]) < 0.3 and abs(math.remainder(o[2] - d['odom'][2], 2 * math.pi)) < 0.2:
            self.loc.O = tuple(d['O'])
            self.loc.low_since = time.time()           # unsure until a scan fits
            self.loc.info = {'how': 'carried over from before the restart (odometry unchanged)'}

    # ── outside: where along the patio, from the wall tags ─────────────────────
    # The patio is a long strip; the lidar pins x and heading there (navigator.outside_field) but not y,
    # along it, and odometry under-reads on the concrete (1.6 m off after one trip, 2026-12-05). Eric's
    # taped 25h9 tags (155 mm) are at known places: each sighting by the forward camera puts the robot
    # at the tag less the tag's offset in base_link, turned by the lidar's heading. y is taken whole;
    # x only partly (the lidar's x is better than a tag seen from the side).
    WALL_TAGS = {2: (2.667, -0.765), 3: (2.667, 2.029), 4: (2.667, 10.640)}
    TAG_RANGE, TAG_GATE = 4.5, 2.0       # m: farther tags are not used; a fix farther than the gate is not believed

    def _tag_setup(self):
        import cv2.aruco as A
        f = self.fcam
        x, y, z, w = f['base_to_optical_q_xyzw']
        self.tag_R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        self.tag_T = np.array(f['base_to_optical_t'])
        self.tag_K, self.tag_D = np.array(f['K']), np.array(f['D'])
        d = A.getPredefinedDictionary(A.DICT_APRILTAG_25h9)
        if hasattr(A, 'ArucoDetector'):
            det = A.ArucoDetector(d, A.DetectorParameters())
            self.tag_detect = lambda g: det.detectMarkers(g)[:2]
        else:                                 # OpenCV 4.6 on vidar
            prm = A.DetectorParameters_create()
            self.tag_detect = lambda g: A.detectMarkers(g, d, parameters=prm)[:2]

    def wall_tag_sightings(self, img):
        """[(id, (bx, by) the tag in base_link, range m)] for the known wall tags in a raw colour frame."""
        S = 0.155
        obj = np.array([[-S / 2, S / 2, 0], [S / 2, S / 2, 0], [S / 2, -S / 2, 0], [-S / 2, -S / 2, 0]], np.float32)
        corners, ids = self.tag_detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.ravel()):
            if int(i) not in self.WALL_TAGS:
                continue
            ok, rv, tv = cv2.solvePnP(obj, c.reshape(-1, 2).astype(np.float64), self.tag_K, self.tag_D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                b = self.tag_R @ tv.ravel() + self.tag_T
                out.append((int(i), (float(b[0]), float(b[1])), float(np.linalg.norm(tv))))
        return out

    def see_tags(self):
        """Every 25h9 tag (155 mm, Eric's wall tags) in the newest colour frame: id, where it is in base_link
        and (if the pose is known) in the shop, which way its face points, range. For surveying new tags."""
        if not hasattr(self, 'tag_detect'):
            self._tag_setup()
        m = self.get('color', 1.0)
        if m is None:
            return {'error': 'no colour frame'}
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        img = a if m.encoding == 'bgr8' else a[:, :, ::-1]
        ob = self.odom_at(m.header.stamp)
        here = self.loc.shop(pose2d(ob)) if (self.loc and ob is not None) else None
        S = 0.155
        obj = np.array([[-S / 2, S / 2, 0], [S / 2, S / 2, 0], [S / 2, -S / 2, 0], [-S / 2, -S / 2, 0]], np.float32)
        corners, ids = self.tag_detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        out = []
        for c, i in zip(corners, ids.ravel() if ids is not None else []):
            ok, rv, tv = cv2.solvePnP(obj, c.reshape(-1, 2).astype(np.float64), self.tag_K, self.tag_D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            b = self.tag_R @ tv.ravel() + self.tag_T
            n = (self.tag_R @ cv2.Rodrigues(rv)[0])[:, 2]          # the tag's z axis in base_link: out of its face
            e = {'id': int(i), 'base': [round(float(b[0]), 3), round(float(b[1]), 3), round(float(b[2]), 3)],
                 'range_m': round(float(np.linalg.norm(tv)), 3), 'side_px': round(float(np.mean(np.linalg.norm(np.diff(np.r_[c.reshape(-1, 2), c.reshape(-1, 2)[:1]], axis=0), axis=1))), 1)}
            if here is not None:
                x, y, th = here
                cs, sn = math.cos(th), math.sin(th)
                e['shop'] = [round(x + cs * b[0] - sn * b[1], 3), round(y + sn * b[0] + cs * b[1], 3)]
                # (wall_tags.py's sign is the other way: it read tag 5, which faces north, as 178 degrees)
                e['facing_deg'] = round(math.degrees(math.atan2(sn * n[0] + cs * n[1], cs * n[0] - sn * n[1])), 1)
            out.append(e)
        return {'t': time.time(), 'pose': None if here is None else [round(v, 3) for v in here], 'tags': out,
                'loc_score': self.loc.score if self.loc else None}

    def _tag_loop(self):
        try:
            self._tag_setup()
        except Exception as e:
            self.tag_fix = {'error': 'no tag detector: %s' % e}
            return
        pend = None                           # a big correction waits for a second sighting that agrees
        while True:
            time.sleep(1.0)
            try:
                loc, now = self.loc, time.time()
                m = self.get('color', 1.0)
                if loc is None or loc.lost(now) or m is None:
                    continue
                o0, o1 = self.odom_at(m.header.stamp), self.odom_at(m.header.stamp, 0.25)
                if o0 is None or o1 is None:
                    continue
                p0, p1 = pose2d(o0), pose2d(o1)
                here = loc.shop(p0)
                if here is None or here[0] < 2.3:   # only on the patio (the tags face it); inside, the grid does it
                    continue
                if abs(wrap(p1[2] - p0[2])) > math.radians(3) or math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.08:
                    continue                  # turning or moving fast: the frame is smeared and its time uncertain
                a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
                img = a if m.encoding == 'bgr8' else a[:, :, ::-1]
                best = None
                for tid, (bx, by), rng in self.wall_tag_sightings(img):
                    if rng > self.TAG_RANGE or (best and best[2] < rng):
                        continue
                    best = (tid, (bx, by), rng)
                if best is None:
                    continue
                tid, (bx, by), rng = best
                th = here[2]
                c, s = math.cos(th), math.sin(th)
                tx, ty = self.WALL_TAGS[tid]
                fx, fy = tx - (c * bx - s * by), ty - (s * bx + c * by)
                dx, dy = fx - here[0], fy - here[1]
                rec = {'t': round(now, 2), 'tag': tid, 'range_m': round(rng, 2), 'off_m': [round(dx, 3), round(dy, 3)],
                       'pose_was': [round(v, 3) for v in here]}
                if math.hypot(dx, dy) > self.TAG_GATE:
                    self.tag_fix = dict(rec, applied=False, why='more than %.1f m from the pose: not believed' % self.TAG_GATE)
                    continue
                if math.hypot(dx, dy) > 0.3 and not (pend and math.hypot(fx - pend[0], fy - pend[1]) < 0.2 and now - pend[2] < 10):
                    pend = (fx, fy, now)
                    self.tag_fix = dict(rec, applied=False, why='waiting for a second sighting')
                    continue
                pend = None
                kx = 0.5 if abs(math.atan2(by, bx)) < math.radians(30) else 0.2    # x mostly from the lidar
                new = (here[0] + kx * dx, here[1] + dy, th)
                loc._set_from(new, p0)
                loc.low_since = None
                self.tag_fix = dict(rec, applied=True, pose_now=[round(v, 3) for v in new])
                loc.info = dict(loc.info, how='tag %d + lidar' % tid)
            except Exception as e:
                self.tag_fix = {'t': round(time.time(), 2), 'error': '%s: %s' % (type(e).__name__, str(e)[:200])}

    def ceiling_sightings(self, now):
        """Known ceiling tags in the up camera's newest frame (under a second old), as (tag x, tag y,
        (forward, left) offset of the tag from base_link): camera height, turn and mirror from
        ceiling_tags.json (tools/ceiling_survey.py)."""
        c = self.ceil_cfg
        if not c or now - self.ceiling['t'] > 1.0 or now < getattr(self, 'no_ceiling_until', 0.0):
            return []
        D = c['ceiling_m'] - c['camera_height_m']
        yaw = math.radians(c['camera_yaw_deg'])
        cy, sy = math.cos(yaw), math.sin(yaw)
        out = []
        for t in self.ceiling['tags']:
            known = c['tags'].get(str(t.get('id')))
            if t.get('family') != '25h9' or not known or not t.get('ray'):
                continue
            u, v = t['ray'][0] * D, (-t['ray'][1] if c.get('mirrored') else t['ray'][1]) * D
            out.append((known['x'], known['y'], (cy * u - sy * v + 0.06, sy * u + cy * v)))
        return out

    def nav_tick(self, dt):
        """One step of navigation. The pose in the shop comes from the Localizer (odometry, kept
        on the saved count grid by the lidar), not from SLAM's map, which bends as it grows."""
        nav, loc = self.nav, self.loc
        now = time.time()
        ob = self.odom_at()
        pose = lidar = depth = origin = cam = None
        scan = self.get('scan', 0.5)
        pts = rng = tl = obs = None
        if scan is not None and ob is not None:
            pts, rng = self.scan_points()
            tl = self.tf(BASE, scan.header.frame_id)
            obs = self.odom_at(scan.header.stamp, 0.5 * (scan.scan_time or 0.1))
            if pts is None or len(pts) < 20 or tl is None or obs is None:
                pts = None
        prev = getattr(self, 'nav_prev', None)
        yaw_o = math.atan2(ob[1, 0], ob[0, 0]) if ob is not None else 0.0
        rate = abs(math.remainder(yaw_o - prev[1], 2 * math.pi)) / max(1e-3, now - prev[0]) if prev else 0.0
        # A restart of the drive node starts odometry again at (0, 0). A step of 0.4 m alone is not one:
        # with vidar loaded (~7) ticks came over a second apart while driving at 0.3-0.45 m/s, and the
        # pose was dropped on the patio again and again (2026-12-04 afternoon).
        step = math.hypot(ob[0, 3] - prev[2], ob[1, 3] - prev[3]) if prev is not None and ob is not None else 0.0
        jumped = step > 0.4 and (math.hypot(ob[0, 3], ob[1, 3]) < 0.3 or step > 0.4 + 0.8 * (now - prev[0]))
        # A tick with no odometry keeps the last place: storing (0, 0) made the next tick look like a
        # jump of the full distance from odometry's origin and dropped the pose on the patio (2026-12-04).
        if ob is not None:
            self.nav_prev = (now, yaw_o, ob[0, 3], ob[1, 3])
        elif prev is not None:
            self.nav_prev = (now, prev[1], prev[2], prev[3])
        if jumped:
            loc.O = None                       # the drive node restarted: odometry began again
        self.loc_n += 1
        self.load_loc(ob)
        walk = None
        if pts is not None and scan is not getattr(self, 'loc_scan', None):
            if loc.lost(now):
                # Lost: gather what the lidar sees into a local map, and while the robot is still
                # try the ceiling tags (with the lidar picking the heading) and then the whole grid.
                if rate < 0.6:
                    loc.remember(pts[:, :2], pose2d(obs))
                moving = self.walker.on and now >= getattr(self.walker, 'pause_until', 0.0)
                if nav.v == 0.0 and rate < 0.05 and not moving and self.loc_n % 10 == 0 and now >= getattr(self, 'no_fit_until', 0.0):
                    sight = self.ceiling_sightings(now)
                    if not (sight and loc.try_ceiling(sight, loc.local_map(pose2d(obs)), pose2d(obs))):
                        loc.find(pts[:, :2], pose2d(obs))
                    self.loc_scan = scan
                    if not loc.lost(now) and self.walker.on:
                        self.walker.stop('found myself (%s)' % loc.info.get('how'))
                if loc.lost(now) and self.walker.on:
                    walk = self.walker.cmd(now, pts[:, :2], pose2d(ob))
                    self.walk_cmd = (now, walk)
            elif rate < 0.6 and self.loc_n % 3 == 0:
                loc.update(pts[:, :2], pose2d(obs), now)
                self.loc_scan = scan
                if loc.unsure(now):
                    # Going by odometry: keep gathering, and when still, try the ceiling tags and the
                    # whole grid; a fit far from where odometry says is taken only if unmistakable.
                    loc.remember(pts[:, :2], pose2d(obs))
                    if nav.v == 0.0 and rate < 0.05 and self.loc_n % 30 == 0:
                        sight = self.ceiling_sightings(now)
                        if not (sight and loc.try_ceiling(sight, loc.local_map(pose2d(obs)), pose2d(obs))):
                            loc.find(pts[:, :2], pose2d(obs), near=loc.shop(pose2d(obs)))
                else:
                    loc.forget()
                self.save_loc(now, ob, loc)
        if walk is None and self.walker.on and loc.lost(now) and now - getattr(self, 'walk_cmd', (0.0, None))[0] < 0.3:
            walk = self.walk_cmd[1]            # between scans: keep the last command
        # Outside the shop the saved grid has little to fit the lidar to, and the OTOS under-reads
        # distance on the concrete out there (61 % less than the wheels, 2026-12-02), so with 'hold'
        # on and an anchor tying SLAM's map to the shop, follow SLAM wherever the fit is poor.
        a = self.grid.anchor
        here = loc.shop(pose2d(ob)) if ob is not None else None
        # Only out past the north wall (shop x > 2.55): inside, a bad anchor must never override the
        # lidar localiser (2026-12-02 it did, and the navigator drove off course).
        if (getattr(loc, 'hold', False) and a is not None and not a.get('fitted') and ob is not None
                and here is not None and here[0] > 2.55 and rate < 0.6):
            # (any fit score: out there the shop grid's few cells fit a scan at 0.7 to 0.8 and the
            # nudges walked the pose 0.5 m off along the patio, 2026-12-03)
            wm = self.tf(MAP, BASE)
            if wm is not None:
                c, s = math.cos(a['rot']), math.sin(a['rot'])
                sp = (c * wm[0, 3] - s * wm[1, 3] + a['x'], s * wm[0, 3] + c * wm[1, 3] + a['y'],
                      math.atan2(wm[1, 0], wm[0, 0]) + a['rot'])
                loc._set_from(sp, pose2d(ob))
                loc.info = dict(loc.info, how='SLAM (outside)')
        if ob is not None and not loc.lost(now):
            def shop4(m):                      # odom 4x4 -> shop 4x4
                c, s = math.cos(loc.O[2]), math.sin(loc.O[2])
                return np.array([[c, -s, 0, loc.O[0]], [s, c, 0, loc.O[1]], [0, 0, 1, 0], [0, 0, 0, 1]]) @ m
            S = shop4(ob)
            pose = (S[0, 3], S[1, 3], math.atan2(S[1, 0], S[0, 0]))
            # Turning: a pose a few ms out puts far points in the wrong place, so trust near ones only.
            reach = 9.0 if rate < 0.35 else 1.2
            if pts is not None:
                near = pts[rng < reach]
                Ss = shop4(obs)
                lidar = (np.c_[near[:, :2], np.zeros(len(near)), np.ones(len(near))] @ Ss.T)[:, :2]
                origin = (Ss @ tl)[:2, 3]
            dm = self.get('depth', 0.6)
            dp = self.depth_obstacles()
            if dp is not None and dm is not None:
                od = self.odom_at(dm.header.stamp)
                if od is not None:
                    Sd = shop4(od)
                    dp = dp[np.hypot(dp[:, 0], dp[:, 1]) < min(reach, 2.0)]
                    depth = (np.c_[dp, np.zeros(len(dp)), np.ones(len(dp))] @ Sd.T)[:, :2]
                    c = self.camera()
                    if rate < 0.35 and c is not None:
                        C = Sd @ c[1]
                        cam = (C[0, 3], C[1, 3], math.atan2(Sd[1, 0], Sd[0, 0]))
        drive = self.drive[1] if now - self.drive[0] < 2.5 else None
        nav.refresh_static()
        nav.refresh_floor()
        cmd = nav.tick(now, pose, lidar, depth, drive, dt, origin, cam)
        if walk is not None:                   # lost and walking the aisles to find itself
            cmd = walk
        elif self.walker.on and not loc.lost(now):
            self.walker.stop('found myself (%s)' % loc.info.get('how'))
        tele = getattr(self, 'teleop', (0.0, None))
        if now - tele[0] < 0.3:                # driven by keys on the page: their command wins while held
            cmd = tele[1]
        elif tele[1] is not None:
            self.teleop, cmd = (0.0, None), (0.0, 0.0, 0.0)   # keys let go: stop once
        self.floor_log(now, ob, loc, nav, cmd)
        if cmd is not None:
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = float(cmd[0]), float(cmd[1]), float(cmd[2])
            self.vel_pub.publish(m)

    def floor_log(self, now, ob, loc, nav, cmd):
        """A line per tick while the robot is being driven or has just been: odometry pose, the
        odometry -> shop transform, and which way is up by the 3D camera's accelerometer. Joined
        by time with the drive node's own log (wheel speeds, hub IMU) to map the floor's slope and
        where the wheels slip: pis/tools/floor_map.py."""
        if cmd is not None and any(cmd):
            self.floor_t = now
        if ob is None or loc.O is None or now - getattr(self, 'floor_t', 0.0) > 3.0:
            return
        f = getattr(self, 'floor_f', None)
        if f is None:
            f = self.floor_f = open(self.args.floor_log, 'a')
            if f.tell() == 0:
                f.write('wall,ox,oy,oth,Ox,Oy,Orot,score,state,cx,cy,cw,bias,aligned,goal,upx,upy,upz,limit,off\n')
        up = (0.0, 0.0, 0.0)
        recent = [a for a in list(self.acc) if now - a[0] < 0.3]
        if len(recent) >= 5:
            t = self.tf(BASE, recent[-1][1])
            if t is not None:
                up = t[:3, :3] @ np.mean([a[2] for a in recent], axis=0)
        c = cmd or (0.0, 0.0, 0.0)
        f.write('%.3f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%.3f,%s,%.3f,%.3f,%.3f,%.3f,%d,%d,%.4f,%.4f,%.4f,%s,%.3f\n' % (
            now, ob[0, 3], ob[1, 3], math.atan2(ob[1, 0], ob[0, 0]), loc.O[0], loc.O[1], loc.O[2], loc.score,
            nav.state, c[0], c[1], c[2], nav.bias if now < nav.bias_until else 0.0, 1 if nav.aligned else 0,
            len(nav.queue), up[0], up[1], up[2], nav.limit if nav.state == 'driving' else nav.state, nav.off_now))
        f.flush()

    def fit_anchor(self, apply=True):
        """Fit SLAM's map to the count grid (navigator.match_anchor). Sets the anchor, marked
        'fitted', when the fit is good and clearly better than any other rotation."""
        m = self.get('map')
        if m is None or self.grid is None or getattr(self, 'resetting', False):
            return None
        gr = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        rr, cc = np.nonzero(gr >= 65)
        pts = np.c_[m.info.origin.position.x + (cc + 0.5) * m.info.resolution,
                    m.info.origin.position.y + (rr + 0.5) * m.info.resolution]
        fit = match_anchor(self.grid, pts)
        if fit is None:
            self.match = {'ok': False, 'why': 'too little map yet (%d wall cells)' % len(pts)}
            return self.match
        fit['ok'] = bool(fit['score'] >= self.args.fit_score and fit['runner_up'] <= 0.85 * fit['score'])
        fit['walls'] = len(pts)
        self.match = fit
        if fit['ok'] and apply:
            self.grid.set_anchor({'x': fit['x'], 'y': fit['y'], 'rot': fit['rot'], 'fitted': True,
                                  'score': fit['score'], 'slam': self.slam_instance()})
        return fit

    def reset_map(self, why=''):
        """Throw the SLAM map away and start a new one (the robot was moved by hand). Restarts
        slam_toolbox; `map_epoch` in /api/state counts these so listeners can start afresh too."""
        self.epoch += 1
        try:
            with open(self.args.epoch_file, 'w') as f:
                f.write(str(self.epoch))
        except OSError:
            pass
        with self.lock:
            self.msg.pop('map', None)
        self.map_png = (None, b'')
        self.resetting = True                                 # no fitting to the old map while SLAM restarts
        if self.grid:
            self.grid.save(); self.grid.clear_anchor()       # the anchor belonged to the old map
        self.node.get_logger().info(f'map reset {self.epoch}: {why}')
        subprocess.Popen(['sudo', '-n', 'systemctl', 'restart', self.args.slam_unit])
        # This node does not find the restarted slam_toolbox again (no /map, no map pose, seen
        # 2026-11-30), but a fresh process does: leave once SLAM is up, and systemd restarts us.
        threading.Timer(15.0, lambda: os._exit(0)).start()
        return self.epoch

    def state(self):
        self.level()
        gs = None if self.grid is None else {'anchored': self.grid.anchor is not None, 'scans': self.grid.stats['scans'],
                                              'depth_frames': self.grid.stats['depth_frames']}
        out = {'t': round(time.time(), 2), 'grid': gs, 'map_epoch': self.epoch, 'plan_t': round(self.plan[0], 2), 'chassis_tilt_deg': round(self.level_deg, 2),
               'age': {n: self.age(n) for n in ('color', 'depth', 'scan', 'map')}}
        for name, parent in (('pose_map', MAP), ('pose_odom', ODOM)):
            t = self.tf(parent, BASE)
            out[name] = pose2d(t) if t is not None else None
        pts, _ = self.scan_points()
        out['scan'] = None if pts is None else np.round(pts[:, :2], 3).tolist()      # base_link x, y
        out['scan_z'] = None if pts is None or not len(pts) else round(float(pts[0, 2]), 3)
        m = self.get('map')
        if m is not None:
            i = m.info
            out['map'] = {'w': i.width, 'h': i.height, 'res': i.resolution,
                          'origin': [i.origin.position.x, i.origin.position.y],
                          'key': f'{m.header.stamp.sec}.{m.header.stamp.nanosec}'}
        else:
            out['map'] = None
        return out


def make_handler(sensors):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        def send(self, body, ctype, code=200, extra=None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path.split('?')[0] == '/api/plan':        # a planner's view, for the page to draw
                n = int(self.headers.get('Content-Length', 0))
                if 0 < n < 2_000_000:
                    sensors.plan = (time.time(), self.rfile.read(n))
                    self.send(b'{}', 'application/json')
                else:
                    self.send(b'too big', 'text/plain', 413)
            elif self.path.split('?')[0] == '/api/grid/anchor' and sensors.grid:
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 10000 else {}
                if a_.get('clear'):
                    sensors.grid.clear_anchor()
                else:
                    sensors.grid.count_from_x = float(a_['count_from_x']) if a_.get('count_from_x') is not None else None
                    sensors.grid.set_anchor({'x': float(a_['x']), 'y': float(a_['y']), 'rot': float(a_['rot']),
                                             'rms': a_.get('rms'), 'n': a_.get('n'), 'slam': sensors.slam_instance()})
                self.send(json.dumps(sensors.grid.info()['anchor']).encode(), 'application/json')
            elif self.path.split('?')[0] == '/api/nav/turn' and sensors.nav:
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 10000 else {}
                deg = max(-360.0, min(360.0, float(a_.get('deg', 45))))
                ok = sensors.nav.turn(deg)
                self.send(json.dumps({'ok': ok, 'why': '' if ok else 'the robot does not know which way it faces'}).encode(), 'application/json')
            elif self.path.split('?')[0] == '/api/nav/goto_pixel' and sensors.nav:
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 10000 else {}
                self.send(json.dumps(sensors.pixel_goal(float(a_['u']), float(a_['v']), go=a_.get('go', True))).encode(), 'application/json')
            elif self.path.split('?')[0] == '/api/nav/vel' and sensors.nav:
                # Keyboard driving from the page: {vx, vy, wz} (m/s forward, left; rad/s left), sent
                # every 0.1 s while a key is held; lapses 0.3 s after the last one (and the drive
                # node stops 0.5 s after its last command), so a lost page cannot run the robot on.
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 10000 else {}
                cl = lambda v, m: max(-m, min(m, float(v or 0.0)))
                c = (cl(a_.get('vx'), 0.45), cl(a_.get('vy'), 0.35), cl(a_.get('wz'), 1.4))
                if any(c):
                    if sensors.nav.goal is not None:
                        sensors.nav.stop('driven by keys')
                    sensors.walker.stop('driven by keys')
                sensors.teleop = (time.time(), c)
                self.send(b'{}', 'application/json')
            elif self.path.split('?')[0] in ('/api/nav/goto', '/api/nav/tour', '/api/nav/stop', '/api/nav/fit', '/api/nav/floor') and sensors.nav:
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 100000 else {}
                what = self.path.split('?')[0].rsplit('/', 1)[1]
                if what == 'stop':
                    sensors.walker.stop('stopped from the page')
                    sensors.nav.stop('stopped from the page')
                    sensors.vel_pub.publish(Twist())
                elif what == 'goto':
                    sensors.nav.goto(a_['points'] if 'points' in a_ else [(a_['x'], a_['y'])], loop=bool(a_.get('loop')),
                                     spin=bool(a_.get('spin')), vmax=a_.get('vmax'), flyby=bool(a_.get('flyby')))
                    if sensors.loc.lost(time.time()) and not sensors.walker.on:
                        sensors.walker.start(time.time())     # find itself first, then go
                elif what == 'tour':
                    pts = a_.get('points') or sensors.nav.tour_points(float(a_.get('spacing', 0.9)))
                    if pts:
                        sensors.nav.goto(pts, loop=bool(a_.get('loop', True)), spin=bool(a_.get('spin')), vmax=a_.get('vmax'), flyby=bool(a_.get('flyby')))
                        if sensors.loc.lost(time.time()) and not sensors.walker.on:
                            sensors.walker.start(time.time())
                elif what == 'floor':             # {use: true|false}: square up to the surveyed floor, or not
                    sensors.nav.use_floor = bool(a_.get('use', True))
                    sensors.nav.drive4 = bool(a_.get('drive4', True))
                    sensors.nav.face_forward = bool(a_.get('face_forward', True))
                    sensors.nav.track = bool(a_.get('track', True))
                    if a_.get('v_rough'):
                        sensors.nav.v_rough = min(0.5, max(0.05, float(a_['v_rough'])))
                elif what == 'fit' and 'hold' in a_:      # keep the place by odometry when the fit goes poor (outside)
                    sensors.loc.hold = bool(a_['hold'])
                elif what == 'fit' and 'rot' in a_:   # told exactly where it is (from tags or marks): take it
                    ob = sensors.odom_at()
                    if ob is not None:
                        sensors.loc._set_from((float(a_['x']), float(a_['y']), float(a_['rot'])), pose2d(ob))
                        sensors.loc.low_since = None
                        sensors.loc.info = dict(sensors.loc.info, how='set by hand')
                elif what == 'fit':               # 'Find myself': drop the place in the shop and fit a scan afresh
                    sensors.nav.stop('finding myself')
                    sensors.loc.O = None
                    sensors.loc.hint = (float(a_['x']), float(a_['y'])) if 'x' in a_ else None
                    sensors.loc.forget()
                    if a_.get('no_ceiling'):         # a test of finding itself by the lidar alone
                        sensors.no_ceiling_until = time.time() + float(a_['no_ceiling'])
                    if a_.get('no_fit'):             # a test of the aisle walk: no fitting for this many s
                        sensors.no_fit_until = time.time() + float(a_['no_fit'])
                    if a_.get('walk', 'x' not in a_):  # no hint: walk the aisles until it knows
                        sensors.walker.start(time.time())
                self.send(json.dumps(sensors.nav.snapshot(time.time())).encode(), 'application/json')
            elif self.path.split('?')[0] == '/api/grid/save' and sensors.grid:
                sensors.grid.save()
                self.send(b'{}', 'application/json')
            elif self.path.split('?')[0] == '/api/grid/clear' and sensors.grid:
                sensors.grid.clear(self.path.partition('what=')[2] or 'all')
                self.send(b'{}', 'application/json')
            elif self.path.split('?')[0] == '/api/map/reset':
                n = sensors.reset_map(self.path.partition('?')[2])
                self.send(json.dumps({'map_epoch': n}).encode(), 'application/json')
            else:
                self.send(b'not found', 'text/plain', 404)

        def do_GET(self):
            path = self.path.split('?')[0]
            try:
                if path == '/api/state':
                    self.send(json.dumps(sensors.state()).encode(), 'application/json')
                elif path.startswith('/api/frame/') and path.endswith('.jpg'):
                    jpg = sensors.frame(path[len('/api/frame/'):-4])
                    self.send(jpg or b'no frames', 'image/jpeg' if jpg else 'text/plain', 200 if jpg else 503)
                elif path == '/api/map.png':
                    png = sensors.map_image()
                    self.send(png or b'no map', 'image/png' if png else 'text/plain', 200 if png else 503)
                elif path == '/api/keyframe.zip':
                    z = sensors.keyframe()
                    self.send(z or b'not ready', 'application/zip' if z else 'text/plain', 200 if z else 503)
                elif path == '/api/grid/info' and sensors.grid:
                    self.send(json.dumps(sensors.grid.info()).encode(), 'application/json')
                elif path == '/api/grid/lidar.npz' and sensors.grid:
                    self.send(sensors.grid.lidar_npz(), 'application/octet-stream')
                elif path == '/api/grid/depth.npz' and sensors.grid:
                    self.send(sensors.grid.depth_npz(), 'application/octet-stream')
                elif path == '/api/nav' and sensors.nav:
                    out = sensors.nav.snapshot(time.time())
                    out['anchor'] = sensors.grid.anchor
                    out['fit'] = sensors.match
                    out['loc'] = dict(sensors.loc.info, known=not sensors.loc.lost(time.time()), score=sensors.loc.score,
                                      odometry=sensors.loc.unsure(time.time()))
                    out['unsynced'] = getattr(sensors, 'nav_unsynced', 0)
                    out['tag_fix'] = sensors.tag_fix
                    out['walk'] = {'on': sensors.walker.on, 'note': sensors.walker.note}
                    self.send(json.dumps(out).encode(), 'application/json')
                elif path == '/api/tags/see' and sensors.fcam:
                    self.send(json.dumps(sensors.see_tags()).encode(), 'application/json')
                elif path == '/api/nav/base.png' and sensors.nav:
                    self.send(sensors.nav.base_image(), 'image/png')
                elif path == '/api/nav/floor.png' and sensors.nav:
                    try:
                        self.send(open(os.path.join(sensors.args.grid_dir, 'floor.png'), 'rb').read(), 'image/png')
                    except OSError:
                        self.send(b'no floor map yet', 'text/plain', 404)
                elif path == '/api/nav/tour' and sensors.nav:
                    self.send(json.dumps(sensors.nav.tour_points()).encode(), 'application/json')
                elif path == '/api/nav/tour_legs' and sensors.nav:          # {stops, legs}: the drive between stops
                    self.send(json.dumps(sensors.nav.tour()).encode(), 'application/json')
                elif path == '/api/plan':
                    self.send(sensors.plan[1], 'application/json')
                elif path == '/api/cloud_persist.bin':
                    self.send(sensors.persist_cloud(), 'application/octet-stream')
                elif path == '/api/cloud.bin':
                    q = dict(kv.split('=', 1) for kv in self.path.partition('?')[2].split('&') if '=' in kv)
                    body = sensors.cloud(step=max(1, int(q.get('step', 4))), frame=q.get('frame', BASE),
                                         max_mm=float(q['max']) if 'max' in q else None,
                                         packed=q.get('fmt') == 'packed')
                    # Where the camera was, for free-space carving: every point is seen along a
                    # straight line from here.
                    self.send(body, 'application/octet-stream',
                              extra={'X-Camera': ','.join(str(v) for v in sensors.cloud_origin)} if body else None)
                else:
                    self.send(b'not found', 'text/plain', 404)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:                      # keep serving; say what broke
                try:
                    self.send(repr(exc).encode(), 'text/plain', 500)
                except OSError:
                    pass
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8081)
    ap.add_argument('--color', default='/camera/color/image_raw')
    ap.add_argument('--depth', default='/camera/depth/image_raw', help='16UC1 mm, registered to colour')
    ap.add_argument('--info', default='/camera/color/camera_info')
    ap.add_argument('--depth-min', type=float, default=200.0, help='mm')
    ap.add_argument('--depth-max', type=float, default=4000.0, help='mm')
    ap.add_argument('--self-range', type=float, default=0.30, help='lidar hits nearer than this are the robot')
    ap.add_argument('--slam-unit', default='xdrive-slam.service', help='restarted by POST /api/map/reset')
    ap.add_argument('--epoch-file', default='/var/tmp/golem_map_epoch')
    ap.add_argument('--accel', default='/camera/gyro_accel/sample', help="the 3D camera's IMU (sensor_msgs/Imu)")
    ap.add_argument('--no-level', dest='level', action='store_false',
                    help='do not level point clouds with the accelerometer')
    ap.add_argument('--ceiling-url', default='http://10.77.0.155/ceiling/tags.json',
                    help="the up camera's tags (heimdall, over the robot's wired net); '' = do not use them")
    ap.add_argument('--grid-dir', default='/var/lib/golem_grid', help="where the count grids are kept ('' = no grids)")
    ap.add_argument('--allowed', default='/var/lib/golem_grid/allowed.npz',
                    help='where the robot may be: a mask on the 1 cm shop grid (pis/tools/grid_draw.py)')
    ap.add_argument('--floor-log', default='/var/lib/golem_grid/floor_log.csv',
                    help='pose and tilt while driving, for the floor map (pis/tools/floor_map.py)')
    ap.add_argument('--fit-score', type=float, default=1.0,
                    help="accept a fit of SLAM's map to the count grid at or above this (2 = perfect)")
    ap.add_argument('--no-flip', dest='flip', action='store_false', help='camera is mounted upright')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('golem_sensor_api')
    sensors = Sensors(node, args)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def grid_loop():
        while True:
            try:
                sensors.grid_tick()
            except Exception as exc:
                node.get_logger().warning(f'grid: {exc!r}', throttle_duration_sec=10.0)
            time.sleep(0.09)
    def nav_loop():
        last, fit_t = time.time(), 0.0
        while True:
            t0 = time.time()
            try:
                sensors.nav_tick(min(0.3, t0 - last))
            except Exception as exc:
                node.get_logger().warning(f'nav: {exc!r}', throttle_duration_sec=5.0)
            last = t0
            time.sleep(max(0.0, 0.1 - (time.time() - t0)))
    def persist_loop():
        while True:
            try:
                sensors.persist_tick()
            except Exception as exc:
                node.get_logger().warning(f'persist: {exc!r}', throttle_duration_sec=10.0)
            time.sleep(0.5)
    threading.Thread(target=persist_loop, daemon=True).start()
    if sensors.grid:
        threading.Thread(target=grid_loop, daemon=True).start()
        threading.Thread(target=nav_loop, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(sensors))
    srv.daemon_threads = True
    node.get_logger().info(f'sensor API on http://{args.host}:{args.port}/api/state')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
