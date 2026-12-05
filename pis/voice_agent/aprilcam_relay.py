#!/usr/bin/env python3
"""AprilCam -> Golem: where the garage's floor camera (buzzkill camera 7) sees the robot.

Runs on buzzkill, as the aprilcam user with AprilCam's own Python, and pushes the
robot's tag (36h11 #62) to the voice agent on the robot (POST /voice/aprilcam).
It pushes because the robot's network cannot open connections to the house network
(sajak's firewall: robot -> lan blocked, lan -> robot allowed).

Detection is AprilCam's own (its daemon's tag stream); nothing here reads frames.
Camera 7's world frame is the shop frame (origin under the camera, cm here, metres
there); the robot's heading is the tag's yaw + 90 degrees (pis/tools/goto_playfield.py).

  sudo -u aprilcam ~aprilcam/.local/share/pipx/venvs/aprilcam/bin/python aprilcam_relay.py \\
      --camera 7 --tag 62 --to http://192.168.4.100/voice/aprilcam

Sends {"seen": true, "x", "y" (m, shop frame), "heading" (rad), "n" (detections averaged),
"t" (AprilCam's timestamp), "camera", "tag"} at most --hz times a second while the tag is in view,
and {"seen": false, ...} every --beat seconds otherwise (so the agent knows the relay is alive).
"""
import argparse
import json
import math
import sys
import time
import urllib.request

from aprilcam.client.discovery import Discovery

TAG_TO_BASE = math.radians(90.0)     # the tag's x axis is 90 degrees clockwise of the robot's forward


def post(url, body):
    try:
        req = urllib.request.Request(url, data=json.dumps(body).encode(), method='POST',
                                     headers={'Content-Type': 'application/json'})
        urllib.request.urlopen(req, timeout=2).read()
        return True
    except Exception as e:
        print(f'post: {e}', file=sys.stderr, flush=True)
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='7')
    ap.add_argument('--tag', type=int, default=62)
    ap.add_argument('--to', default='http://192.168.4.100/voice/aprilcam')
    ap.add_argument('--hz', type=float, default=2.0, help='most pushes a second while seen')
    ap.add_argument('--beat', type=float, default=5.0, help='push "not seen" this often, s')
    a = ap.parse_args()
    base = dict(camera=a.camera, tag=a.tag, source='aprilcam on buzzkill')
    while True:
        try:
            daemon = Discovery().connect()
            stream = daemon.stream_tags(a.camera)
            print(f'streaming camera {a.camera}, tag {a.tag} -> {a.to}', flush=True)
            acc, last_push, last_seen = [], 0.0, 0.0
            for frame in stream:
                now = time.time()
                for tg in frame.tags:
                    if tg.tag.number == a.tag and 'april' in str(tg.tag.family).lower() and tg.world is not None:
                        acc.append((tg.world.x / 100.0, tg.world.y / 100.0, tg.yaw_rad, frame.timestamp))
                        last_seen = now
                if acc and now - last_push >= 1.0 / a.hz:
                    x = sum(s[0] for s in acc) / len(acc)
                    y = sum(s[1] for s in acc) / len(acc)
                    yaw = math.atan2(sum(math.sin(s[2]) for s in acc), sum(math.cos(s[2]) for s in acc))
                    post(a.to, dict(base, seen=True, x=round(x, 4), y=round(y, 4),
                                    heading=round(math.atan2(math.sin(yaw + TAG_TO_BASE), math.cos(yaw + TAG_TO_BASE)), 4),
                                    n=len(acc), t=round(acc[-1][3], 3)))
                    acc, last_push = [], now
                elif not acc and now - max(last_push, last_seen) >= a.beat:
                    post(a.to, dict(base, seen=False, t=round(now, 3)))
                    last_push = now
        except Exception as e:
            print(f'AprilCam stream: {e}; again in 5 s', file=sys.stderr, flush=True)
            time.sleep(5)


if __name__ == '__main__':
    main()
