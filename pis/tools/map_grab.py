#!/usr/bin/env python3
"""Fetch slam_toolbox's current /map and the robot's pose in it, as JSON on
stdout: {"w","h","res","origin":[x,y],"pose":[x,y,yaw] or null,"data":[...]}
(data: -1 unknown, 0 free .. 100 occupied, row 0 at the bottom).
Runs on a Pi with ROS:  ssh vidar 'source /opt/ros/kilted/setup.bash; ROS_DOMAIN_ID=42 python3 -' < pis/tools/map_grab.py
"""
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('map_grab')
got = []
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid, '/map', got.append, qos)
buf = Buffer()
TransformListener(buf, node)
end = time.time() + 20
pose = None
while time.time() < end and (not got or pose is None):
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        t = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        pose = [t.translation.x, t.translation.y,
                math.atan2(2 * t.rotation.w * t.rotation.z, 1 - 2 * t.rotation.z ** 2)]
    except Exception:
        pass
if not got:
    sys.exit('no /map')
m = got[-1]
print(json.dumps(dict(w=m.info.width, h=m.info.height, res=m.info.resolution,
                      origin=[m.info.origin.position.x, m.info.origin.position.y], pose=pose, data=list(m.data))))
