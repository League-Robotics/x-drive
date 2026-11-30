#!/usr/bin/env python3
"""xdq: command the drive node on this Pi without ROS. Same commands and the
same one-line JSON result as xd, but it talks to xdrive_base over its
localhost UDP port and reads the status file the node writes, so it starts
at once and does not depend on ROS discovery.

  xdq status
  xdq goto X Y YAW_DEG [--v M/S] [--w RAD/S] [--base] [--timeout S]
  xdq vel VX VY WZ SECONDS
  xdq cmd stop|zero|calibrate
"""
import argparse
import json
import math
import os
import socket
import sys
import time

p = argparse.ArgumentParser()
p.add_argument('what', choices=('status', 'goto', 'vel', 'cmd'))
p.add_argument('args', nargs='*')
p.add_argument('--v', type=float)
p.add_argument('--w', type=float)
p.add_argument('--base', action='store_true')
p.add_argument('--timeout', type=float, default=40.0)
p.add_argument('--port', type=int, default=8083)
p.add_argument('--status-file', default='/run/xdrive_base/status.json')
a = p.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(0.5)


def send(msg):
    """True if the node acknowledged."""
    for _ in range(4):
        sock.sendto(json.dumps(msg).encode(), ('127.0.0.1', a.port))
        try:
            if sock.recvfrom(64)[0] == b'ok':
                return True
        except (socket.timeout, OSError):
            pass
    return False


def status(max_age=3.0):
    for _ in range(30):
        try:
            if time.time() - os.path.getmtime(a.status_file) < max_age:
                return json.load(open(a.status_file))
        except (OSError, ValueError):
            pass
        time.sleep(0.2)
    sys.exit('no fresh status file: is xdrive-base running?')


if a.what == 'status':
    print(json.dumps(status()))
elif a.what == 'cmd':
    print(json.dumps({'sent': send({'cmd': a.args[0]})}))
elif a.what == 'vel':
    vx, vy, wz, secs = (float(v) for v in a.args[:4])
    end = time.time() + secs
    while time.time() < end:
        send({'vel': [vx, vy, wz]})
        time.sleep(0.1)
    send({'vel': [0.0, 0.0, 0.0]})
    print(json.dumps(status()))
else:
    x, y, yaw = float(a.args[0]), float(a.args[1]), math.radians(float(a.args[2]))
    s0 = status()
    g = dict(x=x, y=y, yaw=yaw, frame='base' if a.base else 'odom')
    if a.base and abs(yaw) <= math.pi:          # make it mean the same thing if it has to be sent twice
        th0 = math.radians(s0['yaw_deg'])
        g = dict(frame='odom', x=s0['x'] + x * math.cos(th0) - y * math.sin(th0),
                 y=s0['y'] + x * math.sin(th0) + y * math.cos(th0), yaw=th0 + yaw)
    if a.v:
        g['v'] = a.v
    if a.w:
        g['w'] = a.w
    if not send({'goto': g}):
        sys.exit('xdrive_base did not acknowledge the goal')
    t0, seen_goal, s = time.time(), False, s0
    while time.time() - t0 < a.timeout:
        time.sleep(0.2)
        s = status()
        seen_goal = seen_goal or s['state'] == 'goal'
        if seen_goal and s['state'] != 'goal':
            break
        if not seen_goal and s['state'] == 'reached' and time.time() - t0 > 1.5:
            break
        if not seen_goal and s['state'] in ('idle', 'stuck') and time.time() - t0 > 2.5:
            break                                 # the goal was dropped at once (in hand, battery, stuck)
    else:
        send({'cmd': 'stop'})
        time.sleep(0.6)
    time.sleep(0.6)
    s = status()
    print(json.dumps(dict(result=s['state'], secs=round(time.time() - t0, 1), note=s['note'],
                          start=[s0['x'], s0['y'], s0['yaw_deg']], end=[s['x'], s['y'], s['yaw_deg']],
                          battery_mv=s['battery_mv'])))
