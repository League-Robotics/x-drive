#!/usr/bin/env python3
"""golem-beacon: runs on every Pi on the robot. Every few seconds it sends the
front Pi (heimdall) one UDP datagram over the robot's wired network: this Pi's
name, uptime and Raspberry Pi power flags (vcgencmd get_throttled). heimdall's
golem-health counts a Pi as down when its datagrams stop.

It also logs every change of the power flags to the journal, so an
under-voltage leaves a record on this Pi even if the power then goes.

  golem_beacon.py --to 10.77.0.155:8097 --every 5
"""
import argparse
import json
import socket
import subprocess
import time

FLAGS = {0: 'under-voltage now', 1: 'clock capped now', 2: 'throttled now', 3: 'temperature limit now',
         16: 'under-voltage since boot', 17: 'clock capped since boot', 18: 'throttled since boot',
         19: 'temperature limit since boot'}


def decode(v):
    return [name for bit, name in FLAGS.items() if v is not None and v >> bit & 1]


def throttled():
    try:
        out = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=3).stdout
        return int(out.strip().split('=')[1], 16)
    except Exception:
        return None


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--to', default='10.77.0.155:8097')
    p.add_argument('--every', type=float, default=5.0)
    a = p.parse_args()
    host, port = a.to.rsplit(':', 1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    name = socket.gethostname()
    last = 'unset'
    while True:
        t = throttled()
        if t != last:
            print(f'power flags {t if t is None else hex(t)}: {", ".join(decode(t)) or "none"}', flush=True)
            last = t
        with open('/proc/uptime') as f:
            up = float(f.read().split()[0])
        with open('/proc/loadavg') as f:
            load = float(f.read().split()[0])
        msg = {'host': name, 'uptime_s': round(up), 'load': load, 'throttled': t, 'flags': decode(t), 't': time.time()}
        try:
            sock.sendto(json.dumps(msg).encode(), (host, int(port)))
        except OSError:
            pass                      # wired network not up yet: keep trying
        time.sleep(a.every)


if __name__ == '__main__':
    main()
