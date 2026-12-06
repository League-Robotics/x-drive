#!/usr/bin/env python3
"""golem-health: runs on the front Pi (heimdall). Collects the beacons every Pi
sends (golem_beacon.py), checks vidar's sensor API and thor's drive status over
the wired network, and serves the result at /health.json (through nginx) for the
robot's page, so a missing Pi shows as such and not as a page full of errors.

Every change (a Pi goes quiet or comes back, a reboot, new power flags, the API
stops or starts answering) is appended as one JSON line to the event log.

  health.py --udp 0.0.0.0:8097 --http 127.0.0.1:8098 --log /var/log/golem_health.jsonl
"""
import argparse
import collections
import json
import socket
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# What each Pi does, for the page's banner.
ROLES = {'heimdall': 'the page and the voice agent',
         'thor': 'the drive node',
         'vidar': 'the lidar, the depth camera, SLAM and the navigator'}
LOSS = {'heimdall': 'no page and no voice agent',
        'thor': 'no drive node, so the robot cannot move',
        'vidar': 'no lidar, depth camera, SLAM or navigator'}
LOST_AFTER = 15.0


class Health:
    def __init__(self, log_path, hosts):
        self.lock = threading.Lock()
        self.log_path = log_path
        self.hosts = {h: {'up': None, 'seen': None, 'uptime_s': None, 'throttled': None, 'flags': [], 'load': None}
                      for h in hosts}
        self.checks = {}
        self.events = collections.deque(maxlen=50)

    def event(self, what, **kw):
        e = dict(t=round(time.time(), 1), time=time.strftime('%Y-%m-%d %H:%M:%S'), what=what, **kw)
        self.events.append(e)
        print(json.dumps(e), flush=True)
        try:
            with open(self.log_path, 'a') as f:
                f.write(json.dumps(e) + '\n')
        except OSError:
            pass

    def beacon(self, m):
        h = m.get('host')
        if not h:
            return
        with self.lock:
            s = self.hosts.setdefault(h, {'up': None, 'seen': None, 'uptime_s': None, 'throttled': None, 'flags': [], 'load': None})
            if s['up'] is not True:
                self.event('up', host=h, uptime_s=m.get('uptime_s'))
            elif s['uptime_s'] is not None and m.get('uptime_s', 0) < s['uptime_s']:
                self.event('rebooted', host=h, uptime_s=m.get('uptime_s'))
            if m.get('throttled') != s['throttled'] and m.get('throttled') is not None:
                self.event('power flags', host=h, throttled=hex(m['throttled']), flags=m.get('flags'))
            s.update(up=True, seen=time.time(), uptime_s=m.get('uptime_s'), throttled=m.get('throttled'),
                     flags=m.get('flags') or [], load=m.get('load'))

    def sweep(self):
        now = time.time()
        with self.lock:
            for h, s in self.hosts.items():
                quiet = s['seen'] is None or now - s['seen'] > LOST_AFTER
                if quiet and s['up'] is not False:
                    if s['up'] is True or now - START > LOST_AFTER:
                        self.event('down', host=h, last_seen_s=None if s['seen'] is None else round(now - s['seen'], 1))
                        s['up'] = False

    def check(self, name, url, ok_fn):
        try:
            with urllib.request.urlopen(url, timeout=2.5) as r:
                d = json.loads(r.read())
            r = {'ok': True, **ok_fn(d)}
        except Exception as ex:
            r = {'ok': False, 'error': str(ex)[:120]}
        with self.lock:
            old = self.checks.get(name)
            if old is None or old['ok'] != r['ok']:
                self.event('answering' if r['ok'] else 'not answering', check=name, error=r.get('error'))
            self.checks[name] = dict(r, at=round(time.time(), 1))

    def snapshot(self):
        now = time.time()
        with self.lock:
            hosts = {h: dict(s, role=ROLES.get(h, ''), seen_s=None if s['seen'] is None else round(now - s['seen'], 1))
                     for h, s in self.hosts.items()}
            for s in hosts.values():
                s.pop('seen')
            problems = []
            for h, s in hosts.items():
                if s['up'] is False:
                    problems.append(f"{h} is not answering: {LOSS.get(h, 'its services are gone')}")
                elif 'under-voltage now' in s['flags']:
                    problems.append(f'{h}: under-voltage now')
            for name, c in self.checks.items():
                host = name.split(' ')[0]
                if not c['ok'] and hosts.get(host, {}).get('up') is not False:
                    problems.append(f'{name} is not answering ({c.get("error", "")})')
            return {'t': round(now, 1), 'ok': not problems, 'problems': problems, 'hosts': hosts,
                    'checks': dict(self.checks), 'events': list(self.events)[-20:]}


START = time.time()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--udp', default='0.0.0.0:8097')
    p.add_argument('--http', default='127.0.0.1:8098')
    p.add_argument('--log', default='/var/log/golem_health.jsonl')
    p.add_argument('--hosts', default='heimdall,thor,vidar')
    p.add_argument('--api', default='http://10.77.0.144:8081/api/state')
    p.add_argument('--drive', default='http://10.77.0.156:8082/status.json')
    a = p.parse_args()
    H = Health(a.log, a.hosts.split(','))
    H.event('started')

    def udp():
        h, port = a.udp.rsplit(':', 1)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((h, int(port)))
        while True:
            data, _ = s.recvfrom(4096)
            try:
                H.beacon(json.loads(data))
            except ValueError:
                pass

    def probes():
        while True:
            H.check('vidar sensor API', a.api,
                    lambda d: {'scan_age_s': (d.get('age') or {}).get('scan'), 'depth_age_s': (d.get('age') or {}).get('depth')})
            H.check('thor drive status', a.drive,
                    lambda d: {'state': d.get('state'), 'battery_mv': d.get('battery_mv')})
            H.sweep()
            time.sleep(3)

    threading.Thread(target=udp, daemon=True).start()
    threading.Thread(target=probes, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def do_GET(self):
            if self.path.split('?')[0] in ('/', '/health.json'):
                b = json.dumps(H.snapshot()).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(b)))
                self.end_headers()
                self.wfile.write(b)
            else:
                self.send_error(404)

    h, port = a.http.rsplit(':', 1)
    ThreadingHTTPServer((h, int(port)), Handler).serve_forever()


if __name__ == '__main__':
    main()
