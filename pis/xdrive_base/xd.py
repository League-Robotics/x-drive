#!/usr/bin/env python3
"""xd: talk to xdrive_base from a shell on the robot.

  xd status [SECS]                      print /xdrive/status (once, or for SECS)
  xd goto X Y YAW_DEG [--v M/S] [--w RAD/S] [--base] [--timeout S]
                                        go to a pose (odom frame; --base = relative
                                        to where the robot is now) and wait for it
  xd vel VX VY WZ SECS                  body velocity for SECS, then stop
  xd cmd stop|zero|calibrate
  xd scan                               nearest lidar return in 12 sectors (base_link)

On thor:  /opt/xdrive_base/xd  (wrapper that sets up ROS)
"""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('what', choices=('status', 'goto', 'vel', 'cmd', 'scan'))
p.add_argument('args', nargs='*')
p.add_argument('--v', type=float)
p.add_argument('--w', type=float)
p.add_argument('--base', action='store_true')
p.add_argument('--timeout', type=float, default=40.0)
a = p.parse_args()

rclpy.init()
node = rclpy.create_node('xd_cli')
status = []
node.create_subscription(String, '/xdrive/status', lambda m: status.append(json.loads(m.data)), 10)
goto_pub = node.create_publisher(String, '/xdrive/goto', 10)
cmd_pub = node.create_publisher(String, '/xdrive/cmd', 10)
vel_pub = node.create_publisher(Twist, '/cmd_vel_direct', 10)


def spin(secs):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def wait_status(secs=15.0):      # discovery on thor sometimes takes well over 5 s (2026-11-30)
    n = len(status)
    end = time.time() + secs
    while len(status) == n and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(status) == n:
        sys.exit('no /xdrive/status: is xdrive-base running?')
    return status[-1]


def wait_sub(pub, secs=5.0):
    end = time.time() + secs
    while pub.get_subscription_count() == 0 and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if pub.get_subscription_count() == 0:
        sys.exit('xdrive_base is not listening')
    spin(0.2)


if a.what == 'status':
    end = time.time() + (float(a.args[0]) if a.args else 0)
    print(json.dumps(wait_status()))
    while time.time() < end:
        print(json.dumps(wait_status()))
elif a.what == 'goto':
    x, y, yaw = float(a.args[0]), float(a.args[1]), math.radians(float(a.args[2]))
    g = dict(x=x, y=y, yaw=yaw, frame='base' if a.base else 'odom')
    if a.v:
        g['v'] = a.v
    if a.w:
        g['w'] = a.w
    s0 = wait_status()
    wait_sub(goto_pub)
    # A goal published the moment the node is discovered is sometimes lost (seen 2026-11-30:
    # the tool saw the node's subscription, the node never got the message). So send it again
    # until the status shows it was taken. For that the goal must mean the same thing each
    # time: a --base goal is turned into an odom one here, from the pose in the status.
    # (Not for more than half a turn: an odom-frame yaw is taken the short way round.)
    if a.base and abs(yaw) <= math.pi:
        th0 = math.radians(s0['yaw_deg'])
        g = dict(g, frame='odom', x=s0['x'] + x * math.cos(th0) - y * math.sin(th0),
                 y=s0['y'] + x * math.sin(th0) + y * math.cos(th0), yaw=th0 + yaw)
    resend = g['frame'] == 'odom'
    goto_pub.publish(String(data=json.dumps(g)))
    t0 = time.time()
    seen_goal = False
    s = s0
    sent = 1
    while time.time() - t0 < a.timeout:
        s = wait_status()
        seen_goal = seen_goal or s['state'] == 'goal'
        if resend and not seen_goal and s['state'] != 'reached' and sent < 6:
            goto_pub.publish(String(data=json.dumps(g)))
            sent += 1
        if seen_goal and s['state'] != 'goal':
            break
        if not seen_goal and s['state'] == 'reached' and time.time() - t0 > 1.5:
            break
    else:
        cmd_pub.publish(String(data='stop'))
        spin(0.3)
    spin(0.8)
    s = wait_status()
    print(json.dumps(dict(result=s['state'], secs=round(time.time() - t0, 1), note=s['note'],
                          start=[s0['x'], s0['y'], s0['yaw_deg']], end=[s['x'], s['y'], s['yaw_deg']],
                          battery_mv=s['battery_mv'], imu=s['imu'])))
elif a.what == 'vel':
    vx, vy, wz, secs = (float(v) for v in a.args[:4])
    wait_sub(vel_pub)
    m = Twist()
    m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
    end = time.time() + secs
    while time.time() < end:
        vel_pub.publish(m)
        spin(0.05)
    vel_pub.publish(Twist())
    spin(1.5)
    print(json.dumps(wait_status()))
elif a.what == 'cmd':
    wait_sub(cmd_pub)
    cmd_pub.publish(String(data=a.args[0]))
    spin(3.5 if a.args[0] != 'stop' else 0.5)
    print(json.dumps(wait_status()))
elif a.what == 'scan':
    got = []
    node.create_subscription(LaserScan, '/scan', got.append, qos_profile_sensor_data)
    end = time.time() + 5
    while not got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        sys.exit('no /scan')
    m = got[-1]
    sect = [float('inf')] * 12
    for i, r in enumerate(m.ranges):
        if r == r and 0.30 <= r < 50:
            ang = (m.angle_min + i * m.angle_increment + math.pi) % (2 * math.pi)   # laser zero is to the rear
            k = int(((math.degrees(ang) + 15) % 360) // 30)
            sect[k] = min(sect[k], r)
    print(json.dumps({f'{k * 30}': round(v, 2) for k, v in enumerate(sect)}))
