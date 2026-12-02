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
from navigator import Localizer, Navigator, match_anchor  # noqa: E402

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
        elif view in ('depth', 'overlay'):
            d = self.depth_mm()
            if d is None:
                return None
            img, ok = self.depth_vis(d)
            if view == 'overlay':
                if c is None or c.shape[:2] != d.shape:
                    return None
                mix = cv2.addWeighted(c, 0.5, img, 0.5, 0)
                img = np.where(ok[:, :, None], mix, c)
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
            cv2.circle(img, (int(x), int(y)), 3, tuple(int(k) for k in col), -1)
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
        return self.tf(ODOM, BASE)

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
        jumped = prev is not None and ob is not None and math.hypot(ob[0, 3] - prev[2], ob[1, 3] - prev[3]) > 0.4
        self.nav_prev = (now, yaw_o, ob[0, 3] if ob is not None else 0.0, ob[1, 3] if ob is not None else 0.0)
        if jumped:
            loc.O = None                       # the drive node restarted: odometry began again
        self.loc_n += 1
        if pts is not None and scan is not getattr(self, 'loc_scan', None):
            if loc.lost(now):
                if nav.v == 0.0 and rate < 0.05 and self.loc_n % 10 == 0:
                    loc.find(pts[:, :2], pose2d(obs))
                    self.loc_scan = scan
            elif rate < 0.6 and self.loc_n % 3 == 0:
                loc.update(pts[:, :2], pose2d(obs), now)
                self.loc_scan = scan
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
                f.write('wall,ox,oy,oth,Ox,Oy,Orot,score,state,cx,cy,cw,bias,aligned,goal,upx,upy,upz\n')
        up = (0.0, 0.0, 0.0)
        recent = [a for a in list(self.acc) if now - a[0] < 0.3]
        if len(recent) >= 5:
            t = self.tf(BASE, recent[-1][1])
            if t is not None:
                up = t[:3, :3] @ np.mean([a[2] for a in recent], axis=0)
        c = cmd or (0.0, 0.0, 0.0)
        f.write('%.3f,%.4f,%.4f,%.5f,%.4f,%.4f,%.5f,%.3f,%s,%.3f,%.3f,%.3f,%.3f,%d,%d,%.4f,%.4f,%.4f\n' % (
            now, ob[0, 3], ob[1, 3], math.atan2(ob[1, 0], ob[0, 0]), loc.O[0], loc.O[1], loc.O[2], loc.score,
            nav.state, c[0], c[1], c[2], nav.bias if now < nav.bias_until else 0.0, 1 if nav.aligned else 0,
            len(nav.queue), up[0], up[1], up[2]))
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
                    sensors.grid.set_anchor({'x': float(a_['x']), 'y': float(a_['y']), 'rot': float(a_['rot']),
                                             'rms': a_.get('rms'), 'n': a_.get('n'), 'slam': sensors.slam_instance()})
                self.send(json.dumps(sensors.grid.info()['anchor']).encode(), 'application/json')
            elif self.path.split('?')[0] in ('/api/nav/goto', '/api/nav/tour', '/api/nav/stop', '/api/nav/fit', '/api/nav/floor') and sensors.nav:
                n = int(self.headers.get('Content-Length', 0))
                a_ = json.loads(self.rfile.read(n)) if 0 < n < 100000 else {}
                what = self.path.split('?')[0].rsplit('/', 1)[1]
                if what == 'stop':
                    sensors.nav.stop('stopped from the page')
                    sensors.vel_pub.publish(Twist())
                elif what == 'goto':
                    sensors.nav.goto(a_['points'] if 'points' in a_ else [(a_['x'], a_['y'])], loop=bool(a_.get('loop')),
                                     spin=bool(a_.get('spin')))
                elif what == 'tour':
                    pts = a_.get('points') or sensors.nav.tour_points(float(a_.get('spacing', 0.9)))
                    if pts:
                        sensors.nav.goto(pts, loop=bool(a_.get('loop', True)), spin=bool(a_.get('spin')))
                elif what == 'floor':             # {use: true|false}: square up to the surveyed floor, or not
                    sensors.nav.use_floor = bool(a_.get('use', True))
                elif what == 'fit':               # 'Find myself': drop the place in the shop and fit a scan afresh
                    sensors.nav.stop('finding myself')
                    sensors.loc.O = None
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
                    out['loc'] = dict(sensors.loc.info, known=not sensors.loc.lost(time.time()), score=sensors.loc.score)
                    out['unsynced'] = getattr(sensors, 'nav_unsynced', 0)
                    self.send(json.dumps(out).encode(), 'application/json')
                elif path == '/api/nav/base.png' and sensors.nav:
                    self.send(sensors.nav.base_image(), 'image/png')
                elif path == '/api/nav/floor.png' and sensors.nav:
                    try:
                        self.send(open(os.path.join(sensors.args.grid_dir, 'floor.png'), 'rb').read(), 'image/png')
                    except OSError:
                        self.send(b'no floor map yet', 'text/plain', 404)
                elif path == '/api/nav/tour' and sensors.nav:
                    self.send(json.dumps(sensors.nav.tour_points()).encode(), 'application/json')
                elif path == '/api/plan':
                    self.send(sensors.plan[1], 'application/json')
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
