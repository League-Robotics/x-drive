#!/usr/bin/env python3
"""Ask the garage's AprilCam daemons directly (no relay): run with AprilCam's own Python.

The voice agent (agent.py) runs this as a subprocess, because AprilCam's client lives in
its own venv on heimdall (/var/lib/aprilcam/.local/share/pipx/venvs/aprilcam). Detection
is AprilCam's own; nothing here decodes tags from frames.

  aprilcam_look.py cameras                 every daemon's cameras, which are plugged in
  aprilcam_look.py tags DAEMON CAMERA       tags the camera sees now (JSON, world in metres)
  aprilcam_look.py robot DAEMON CAMERA TAG  where it sees the robot's tag (shop frame, heading)
  aprilcam_look.py frame DAEMON CAMERA OUT  one JPEG frame, at most 1280 px wide, to OUT
  aprilcam_look.py serve 127.0.0.1:8099     the same over HTTP, keeping connections open (fast):
      GET /cameras   GET /tags?daemon=&camera=   GET /robot?daemon=&camera=&tag=   GET /frame.jpg?daemon=&camera=

Daemons are reached on the Robot Garage network: buzzkill at 192.168.5.23 (its garage-side
port; buzzkill.home is its house address, which the robot cannot reach), angst at 192.168.4.26.
Output is one line of JSON; errors are {"error": ...} with exit status 1.
"""
import json
import math
import sys
import time

DAEMONS = {'buzzkill': '192.168.5.23', 'angst': '192.168.4.26'}
TAG_TO_BASE = math.radians(90.0)     # the robot's tag (36h11 #62): its x axis is 90 deg clockwise of forward


def connect(name):
    from aprilcam.client.discovery import Discovery
    return Discovery().connect(DAEMONS.get(name, name))


_conn = {}


def daemon(name):
    if name not in _conn:
        _conn[name] = connect(name)
    return _conn[name]


def cameras():
    res = {}
    for name in DAEMONS:
        try:
            res[name] = [{'camera': str(c.number), 'name': c.name, 'plugged_in': bool(getattr(c, 'present', False))}
                         for c in daemon(name).list_cameras()]
        except Exception as e:
            _conn.pop(name, None)
            res[name] = {'error': f'{type(e).__name__}: {str(e)[:120]}'}
    return res


def tags(dname, cam):
    f = daemon(dname).get_tags(cam)
    return {'daemon': dname, 'camera': cam, 't': getattr(f, 'timestamp', None), 'tags': [
        {'id': t.tag.number, 'family': str(t.tag.family).split('.')[-1].lower(),
         'world_m': None if t.world is None else [round(t.world.x / 100, 3), round(t.world.y / 100, 3)],
         'yaw_deg': None if t.yaw_rad is None else round(math.degrees(t.yaw_rad), 1)} for t in f.tags]}


def robot(dname, cam, tag):
    d, seen, t0 = daemon(dname), [], time.time()
    while time.time() - t0 < 1.2:          # a few frames, averaged
        for t in d.get_tags(cam).tags:
            if t.tag.number == tag and 'april' in str(t.tag.family).lower() and t.world is not None:
                seen.append((t.world.x / 100, t.world.y / 100, t.yaw_rad))
        time.sleep(0.15)
    if not seen:
        return {'daemon': dname, 'camera': cam, 'tag': tag, 'sees_robot': False}
    x = sum(s[0] for s in seen) / len(seen)
    y = sum(s[1] for s in seen) / len(seen)
    yaw = math.atan2(sum(math.sin(s[2]) for s in seen), sum(math.cos(s[2]) for s in seen)) + TAG_TO_BASE
    return {'daemon': dname, 'camera': cam, 'tag': tag, 'sees_robot': True, 'x': round(x, 3), 'y': round(y, 3),
            'heading_rad': round(math.atan2(math.sin(yaw), math.cos(yaw)), 4), 'detections': len(seen)}


def frame_jpeg(dname, cam):
    import cv2
    import numpy as np
    fr = daemon(dname).get_frame(cam, encoding='jpeg')
    data = getattr(fr, 'data', None) or getattr(fr, 'image', None) or getattr(fr, 'jpeg', None)
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if isinstance(data, (bytes, bytearray)) else data
    h, w = img.shape[:2]
    if w > 1280:
        img = cv2.resize(img, (1280, round(h * 1280 / w)), interpolation=cv2.INTER_AREA)
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


def serve(addr):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import parse_qs, urlparse
    import threading
    lock = threading.Lock()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, body, ctype='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            dn, cam = q.get('daemon', 'buzzkill'), q.get('camera', '7')
            try:
                with lock:
                    if u.path == '/cameras':
                        return self.reply(200, cameras())
                    if u.path == '/tags':
                        return self.reply(200, tags(dn, cam))
                    if u.path == '/robot':
                        return self.reply(200, robot(dn, cam, int(q.get('tag', 62))))
                    if u.path == '/frame.jpg':
                        return self.reply(200, frame_jpeg(dn, cam), 'image/jpeg')
                return self.reply(404, {'error': 'not found'})
            except Exception as e:
                _conn.pop(dn, None)          # reconnect next time
                return self.reply(502, {'error': f'{type(e).__name__}: {str(e)[:300]}'})

    host, port = addr.rsplit(':', 1)
    ThreadingHTTPServer((host, int(port)), H).serve_forever()


def out(obj, code=0):
    print(json.dumps(obj))
    sys.exit(code)


def main():
    if len(sys.argv) < 2:
        out({'error': __doc__}, 1)
    what = sys.argv[1]
    try:
        if what == 'serve':
            serve(sys.argv[2] if len(sys.argv) > 2 else '127.0.0.1:8099')
        if what == 'cameras':
            out(cameras())
        dname, cam = sys.argv[2], sys.argv[3]
        if what == 'tags':
            out(tags(dname, cam))
        if what == 'robot':
            out(robot(dname, cam, int(sys.argv[4])))
        if what == 'frame':
            open(sys.argv[4], 'wb').write(frame_jpeg(dname, cam))
            out({'daemon': dname, 'camera': cam, 'file': sys.argv[4]})
        out({'error': f'unknown request {what}'}, 1)
    except SystemExit:
        raise
    except Exception as e:
        out({'error': f'{type(e).__name__}: {str(e)[:300]}'}, 1)


if __name__ == '__main__':
    main()
