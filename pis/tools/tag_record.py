#!/usr/bin/env python3
"""Record AprilCam's detections of one tag as CSV: one row per camera frame,
with the daemon's own timestamp (Unix seconds). Runs where the AprilCam daemon
is (buzzkill), with the daemon's Python:

  ssh buzzkill 'cd /tmp && sudo -u aprilcam ~aprilcam/.local/share/pipx/venvs/aprilcam/bin/python -u - 7 62 30' \
      < pis/tools/tag_record.py > tag.csv

Arguments: camera, AprilTag number, seconds. World x, y are AprilCam's, in cm
(+x east, +y north), yaw in radians counter-clockwise from east.
"""
import sys
import time

from aprilcam.client.discovery import Discovery

camera, number, secs = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
daemon = Discovery().connect()
print('t,frame,px,py,wx,wy,yaw', flush=True)
t_end = time.time() + secs
stream = daemon.stream_tags(camera)
try:
    for frame in stream:
        for tag in frame.tags:
            if tag.tag.number == number and 'april' in str(tag.tag.family).lower() and tag.world is not None:
                print(f'{frame.timestamp:.4f},{frame.frame_index},{tag.pixel.x:.2f},{tag.pixel.y:.2f},'
                      f'{tag.world.x:.3f},{tag.world.y:.3f},{tag.yaw_rad:.5f}', flush=True)
        if time.time() > t_end:
            break
finally:
    close = getattr(stream, 'close', None) or getattr(stream, 'cancel', None)
    if close:
        close()
