#!/usr/bin/env python3
"""xdrive_base: the X-drive's drive node. Owns the REV hub (so it replaces
revhub.service on thor) and closes the loop on the OTOS.

  in   /cmd_vel            geometry_msgs/Twist   body velocity; x forward, y left, z CCW,
                                                 multiplied by --cmd-linear / --cmd-angular
       /cmd_vel_direct     geometry_msgs/Twist   the same in m/s and rad/s, y left, z CCW, unscaled
       /xdrive/goto        std_msgs/String JSON  {"x":m,"y":m,"yaw":rad,"v":m/s,"w":rad/s,
                                                  "frame":"odom"|"base"}  (v, w, frame optional)
       /goal_pose          geometry_msgs/PoseStamped (frame odom)
       /xdrive/cmd         std_msgs/String       "stop", "zero" (new odom origin), "calibrate"
       /scan               sensor_msgs/LaserScan obstacle guard
  out  /odom               nav_msgs/Odometry and TF odom -> base_link
       /imu                sensor_msgs/Imu       hub BNO055
       /wheel_states       sensor_msgs/JointState
       /xdrive/status      std_msgs/String JSON  2 Hz: pose, state, battery, IMU check, guard

One thread owns the hub and runs the control loop (encoders, OTOS, hub IMU,
wheel targets, each tick); the other does ROS. Control logic is control.py.
Exit code 1 on a hub fault: systemd restarts the service, which is the
recovery.
"""
import argparse
import faulthandler
import json
import logging
import math
import os
import signal
import socket
import sys
import threading
import time
import urllib.request

import rhsp
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pidf  # noqa: E402
from control import (Config, Controller, Estimator, ImuCheck, LiftDetector, Recovery, SlipDetector, StuckDetector, TractionSeeker, WheelLoop, friction_share, guard_scale,  # noqa: E402
                     rot, wheels, wrap)
from otos import OTOS  # noqa: E402
from revhub.bno055 import HubBNO055  # noqa: E402

log = logging.getLogger('xdrive_base')
FAULT_BITS = int(rhsp.ModuleStatusBits.KeepAliveTimeout) | int(rhsp.ModuleStatusBits.FailSafe)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    c = Config()
    p.add_argument('--hz', type=float, default=25.0)
    p.add_argument('--cmd-linear', type=float, default=1.0, help='m/s per unit of /cmd_vel linear')
    p.add_argument('--cmd-angular', type=float, default=1.0, help='rad/s per unit of /cmd_vel angular')
    p.add_argument('--cmd-flip-y', action='store_true', help='/cmd_vel linear.y is to the right')
    p.add_argument('--cmd-flip-yaw', action='store_true', help='/cmd_vel angular.z is clockwise')
    p.add_argument('--cmd-timeout', type=float, default=0.5)
    p.add_argument('--otos-scalars', default='30,-7', help='OTOS linear,angular scalar (0.1 %% a step)')
    p.add_argument('--otos-signal', type=lambda v: int(v, 0), default=None,
                   help='OTOS signal process config byte (bit 1 = accelerometer); default: leave the chip\'s')
    p.add_argument('--mount', default=f'{c.mount_x},{c.mount_y},{math.degrees(c.mount_yaw)}',
                   help='OTOS in base_link: x m, y m, yaw deg')
    p.add_argument('--gains', default=f'{c.k_fwd},{c.k_strafe},{c.k_rot}',
                   help='wheel counts/s per m/s forward, per m/s sideways, per rad/s')
    p.add_argument('--v-max', type=float, default=c.v_max)
    p.add_argument('--w-max', type=float, default=c.w_max)
    p.add_argument('--a-lin', type=float, default=c.a_lin)
    p.add_argument('--a-ang', type=float, default=c.a_ang)
    p.add_argument('--kp-pos', type=float, default=c.kp_pos)
    p.add_argument('--kp-yaw', type=float, default=c.kp_yaw)
    p.add_argument('--ref-delay', type=float, default=c.ref_delay, help='s the wheels lag a command')
    p.add_argument('--no-hold', action='store_true', help='coast when not commanded')
    p.add_argument('--bno-scale', type=float, default=1.0 / 0.992, help='true angle / hub IMU angle')
    p.add_argument('--guard', choices=('on', 'off'), default='on')
    p.add_argument('--guard-stop', type=float, default=0.50, help='m from the lidar')
    p.add_argument('--guard-slow', type=float, default=0.90)
    p.add_argument('--laser-yaw', type=float, default=180.0, help='scan zero direction in base_link, deg')
    p.add_argument('--cmd-port', type=int, default=8083,
                   help='localhost UDP port for JSON commands from tools on this Pi (xdq); 0 = none')
    p.add_argument('--debug-stalls', type=float, default=0.0, metavar='SECS',
                   help='print every thread\'s stack when a control tick takes longer than this (0 = off)')
    p.add_argument('--lift-action', choices=('report', 'stop'), default='report',
                   help="when the IMU says a hand has the robot: 'report' only shows it in the status; "
                        "'stop' also cuts the wheels, drops the goal and calls --lift-hook on set-down. "
                        "'report' until the detector has been checked against real lifts")
    p.add_argument('--lift-reset-m', type=float, default=0.35,
                   help='call --lift-hook only if the height excursion while handled was at least this (m)')
    p.add_argument('--lift-hook', default='',
                   help='URL to POST when the robot has been picked up and put down somewhere else '
                        '(the map is void): gets dz and height in metres')
    p.add_argument('--wheel-loop', choices=('host', 'hub'), default='hub',
                   help="wheel speed loop: 'host' = in this node, no wind-up (control.WheelLoop); "
                        "'hub' = the hub firmware's PID, which winds up when a wheel is held")
    p.add_argument('--wheel-pidf', default='',
                   help='hub wheel velocity loop P,I,D,F with feed-forward (hub firmware 1.8 or later). '
                        "REV's recipe: F = 32767 / top speed in counts/s, P = 0.1 F, I = 0.1 P. Measured "
                        '2026-11-30 (wheel_sysid.py): top speed 2690 at 11.6 V, so 1.22,0.122,0,12.18. '
                        'Empty: the legacy PID of --wheel-pid')
    p.add_argument('--wheel-pid', default='20,6,0',
                   help='hub wheel velocity loop P,I,D, written at every start (the hub keeps the last one '
                        'written until it loses power). 10,3,0 is the hub\'s own (slow to start a wheel). Stepping all four wheels '
                        'at 80,12,0 browned out the Pis on 2026-11-30.')
    p.add_argument('--battery-stop-mv', type=int, default=10400, help='refuse to drive below this')
    p.add_argument('--traction', choices=('on', 'off'), default='on',
                   help='while driven by velocity commands, turn toward a heading where all four wheels bear when a pair spins')
    p.add_argument('--log', default='', help='CSV of every tick (for tuning)')
    p.add_argument('--status-file', default='', help='also write the /xdrive/status JSON here, twice a second')
    return p.parse_args(argv)


class Base:
    def __init__(self, a):
        self.a = a
        mx, my, myaw = (float(x) for x in a.mount.split(','))
        kf, ks, kr = (float(x) for x in a.gains.split(','))
        self.cfg = Config(mount_x=mx, mount_y=my, mount_yaw=math.radians(myaw), k_fwd=kf, k_strafe=ks,
                          k_rot=kr, v_max=a.v_max, w_max=a.w_max, a_lin=a.a_lin, a_ang=a.a_ang,
                          kp_pos=a.kp_pos, kp_yaw=a.kp_yaw, hold=not a.no_hold,
                          ref_delay=a.ref_delay)
        self.est = Estimator(self.cfg)
        self.ctl = Controller(self.cfg)
        self.check = ImuCheck(a.bno_scale)
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.twist = (0.0, 0.0, 0.0)
        self.twist_t = 0.0
        self.pending = []                 # commands from ROS for the control thread
        self.scan = None                  # (t, ranges, angle_min, angle_inc)
        self.snap = None                  # latest state for the ROS thread
        self.battery_mv = 0
        self.guard = 1.0
        self.note = ''
        self.lift = LiftDetector()
        self.recover = Recovery()
        self.slips = 0
        self.hub = self.vels = self.otos = self.imu = None
        self.failed = False
        if a.log and os.path.exists(a.log):           # keep the last run's log: a restart mid-survey lost it (2026-12-02)
            os.replace(a.log, a.log + '.prev')
        self.logf = open(a.log, 'w') if a.log else None
        if self.logf:
            self.logf.write('wall,state,x,y,th,vx,vy,wz,rx,ry,rth,spx,spy,spw,ux,uy,uw,w0,w1,w2,w3,'
                            'm0,m1,m2,m3,bno,diff,guard,tick_ms,upx,upy,gyx,gyy,lax,lay,imu_new,trac,seek\n')

    # ── hub ────────────────────────────────────────────────────────────
    def open_session(self):
        port = rhsp.enumerate_hubs()[0]
        s = serial.Serial(port, 460800, timeout=0.2)
        s.reset_input_buffer(); s.reset_output_buffer(); s.close()
        # A lost reply costs one timeout before the retry: answers take 2 to 10 ms, so 60 ms is plenty
        # (at 150 ms a single lost reply was a 4-tick stall, seen after the 1.8.2 update).
        hub = rhsp.connect(port, timeout=0.06)
        hub.start_keepalive(interval=0.5)
        hub.init_peripherals()
        for ch in range(4):
            hub.motors[ch].reset_encoder()
        self.hub = hub
        self.attach_motors()
        if self.a.wheel_loop == 'hub':
            try:        # the hub refuses the legacy read (NACK 2) while a motor is in PIDF mode
                was = hub.motors[0].get_velocity_pid()
            except rhsp.errors.NackError:
                was = ()
            if self.a.wheel_pid:
                pid = [float(x) for x in self.a.wheel_pid.split(',')]
                for ch in range(4):
                    hub.motors[ch].set_velocity_pid(*pid)
            if self.a.wheel_pidf:
                # Firmware 1.8+: feed-forward does the steady work, so P and I can be small and a
                # held wheel stores little (control.WheelLoop's docstring has the wind-up numbers).
                p_, i_, d_, f_ = (float(x) for x in self.a.wheel_pidf.split(','))
                for ch in range(4):
                    pidf.set_velocity_pidf(hub, ch, p_, i_, d_, f_)
                log.info('wheel speed loop: the hub firmware with feed-forward, P I D F = %s (algorithm %d)',
                         tuple(round(v, 3) for v in pidf.get_velocity_pidf(hub, 0)[:4]),
                         pidf.get_velocity_pidf(hub, 0)[4])
            else:
                log.info('wheel speed loop: the hub firmware, PID was %s, now %s', tuple(round(v, 3) for v in was),
                         tuple(round(v, 3) for v in hub.motors[0].get_velocity_pid()))
        else:
            log.info('wheel speed loop: in this node (model feed-forward kS %.2f V, kV %.2f mV, kA %.3f mV; kp %.4f V per count/s; no integral)',
                     WheelLoop.kS, WheelLoop.kV * 1000, WheelLoop.kA * 1000, WheelLoop.kp)
        hub.get_module_status(clear=True)
        self.hub = hub
        self.battery_mv = hub.battery_voltage_mv()
        self.imu = HubBNO055(hub)
        self.imu.begin()
        ls, as_ = (int(x) for x in self.a.otos_scalars.split(','))
        self.otos = OTOS(hub, 0, ls, as_, self.a.otos_signal)
        self.otos.begin()
        time.sleep(1.0)                    # let the robot settle before the gyro calibration
        drift = self.otos.calibrate_gyro()
        self.otos.reset_tracking()
        log.info('hub %s, battery %d mV, OTOS scalars %s, gyro drift after calibration %+.3f deg/s',
                 port, self.battery_mv, self.a.otos_scalars, math.degrees(drift))

    def on_set_down(self, e):
        """The robot was handled and is at rest again. If it left its surface (floor <-> bench,
        or carried somewhere), odometry and the map no longer describe where it is: tell the
        map's owner to start again."""
        log.info('handled for %.1f s: height change %+.2f m (peak %.2f)%s; surface now %+.2f m',
                 e['secs'], e['dz'], e['peak'], '' if e['moved'] else ', did not leave the surface',
                 self.lift.height)
        # Only a real lift voids the map. A bump or a shove also reads as 'handled' (2026-11-30: a
        # 1.5 s jolt mid-tour gave +0.19 m and threw the map away), so ask for a bench-sized excursion.
        # And for one that lasted: jolts at 0.4 m/s read as up to +0.37 m in 2.3 s (2026-12-02), and
        # the reset that followed took the navigator down in the middle of a lap and left it lost.
        if e['peak'] >= self.a.lift_reset_m and e['secs'] >= 3.0 and self.a.lift_hook and self.a.lift_action == 'stop':
            url = self.a.lift_hook + ('&' if '?' in self.a.lift_hook else '?') + \
                'dz=%.2f&height=%.2f' % (e['dz'], self.lift.height)

            def call():
                try:
                    urllib.request.urlopen(urllib.request.Request(url, method='POST'), timeout=4).read()
                except Exception as exc:
                    log.warning('lift hook %s failed: %s', url, exc)
            threading.Thread(target=call, daemon=True).start()

    def attach_motors(self):
        """Put the four motors under the chosen speed loop (also after a hub fail-safe)."""
        hub = self.hub
        if self.a.wheel_loop == 'hub':
            self.vels = [rhsp.HubVelocityController(hub, ch) for ch in range(4)]
            for c in self.vels:
                c.attach()
        else:
            for ch in range(4):
                hub.motors[ch].set_mode(rhsp.MotorMode.CONSTANT_POWER, float_at_zero=False)
                hub.motors[ch].set_power(0)
                hub.motors[ch].enable()
            self.loops = [WheelLoop() for _ in range(4)]
            self.power = [None] * 4

    def command_wheels(self, out, applied):
        """out: wheel speed targets, counts/s. applied: what was last asked for (shared with the caller)."""
        if self.a.wheel_loop == 'hub':
            for ch in range(4):
                v = int(round(out[ch] / 5.0)) * 5
                if v != applied[ch]:
                    self.vels[ch].command(v)
                    applied[ch] = v
            return
        volts = (self.battery_mv or 12000) / 1000.0
        for ch in range(4):
            target = int(round(out[ch] / 5.0)) * 5
            p = int(self.loops[ch].step(target, self.wheel_meas[ch], self.wheel_dt, volts,
                                        self.wheel_share[ch]) * 32767)
            if p != self.power[ch]:
                self.hub.motors[ch].set_power(p)
                self.power[ch] = p
            applied[ch] = target

    def run(self):
        a, period = self.a, 1.0 / self.a.hz
        applied = [None] * 4
        tick = 0
        fails = 0
        still_since = time.monotonic()
        still_h = None
        worst = 0.0
        imu = None
        quiet_since = time.monotonic()
        imu_warned = 0.0
        recal_at = 0.0
        slow_warned = 0.0
        stuck = StuckDetector()
        slip = SlipDetector()
        seek = self.seek = TractionSeeker()
        seek.enabled = a.traction == 'on'
        stuck_until = 0.0
        wheel_t = time.monotonic()
        self.wheel_meas, self.wheel_dt = [0] * 4, period
        self.wheel_share = [0.0] * 4
        self.ctl.reset((0.0, 0.0, 0.0))
        while not self.stop.is_set():
            t0 = time.monotonic()
            if a.debug_stalls:      # a C-level timer: prints every thread's stack if this tick runs long
                faulthandler.cancel_dump_traceback_later()
                faulthandler.dump_traceback_later(a.debug_stalls, file=sys.stderr)
            try:
                bulk = self.hub.bulk_input()
                now = time.monotonic()
                self.wheel_meas = [int(getattr(bulk, f'motor{c}_velocity')) for c in range(4)]
                self.wheel_dt, wheel_t = min(0.2, now - wheel_t), now
                t_bulk = time.monotonic()
                sample = self.otos.sample()
                t_otos = time.monotonic()
                # An IMU read costs 15 ms of the tick: every third tick while driving, every tick
                # while the wheels are idle or a hand has the robot (the lift estimate needs the rate).
                idle = all((v or 0) == 0 for v in applied)
                fresh_imu = imu is None or tick % 3 == 0 or idle or self.lift.handled
                if fresh_imu:
                    imu = self.imu.sample()
                    lifted = self.lift.update(imu.t, imu.accel, imu.lin_accel, imu.gyro, imu.tilt_deg)
                    if lifted:
                        self.on_set_down(lifted)
                fails = 0
                t_read = time.monotonic()
            except Exception as exc:
                fails += 1
                if fails in (1, 10):
                    log.warning('sensor read failed (%d in a row): %s', fails, exc)
                if fails >= 25:
                    log.error('hub or OTOS gone; exiting for a restart')
                    self.failed = True
                    self.stop.set()
                    break
                try:
                    self.command_wheels([0, 0, 0, 0], applied)
                except Exception:
                    pass
                time.sleep(period)
                continue
            # Truly still: wheels commanded to and measured at zero for a second, hub gyro quiet.
            wheels_quiet = (all((v or 0) == 0 for v in applied)
                            and all(getattr(bulk, f'motor{c}_velocity') == 0 for c in range(4)))
            if not wheels_quiet:
                quiet_since = t0
            still = (wheels_quiet and t0 - quiet_since > 1.0 and abs(imu.gyro[2]) < 0.4)
            pose = self.est.update(sample, still)
            if fresh_imu:
                self.check.update(t0, self.est.th, math.radians(imu.yaw_deg))
            diff, rate = self.check.diff, self.check.rate
            # Commands from the ROS thread.
            with self.lock:
                pending, self.pending = self.pending, []
                twist = self.twist if t0 - self.twist_t < a.cmd_timeout else (0.0, 0.0, 0.0)
                scan = self.scan
            for kind, arg in pending:
                if kind in ('goto', 'stop'):
                    self.recover.reset()             # a new instruction replaces any recovery under way
                if kind == 'goto':
                    x, y, yaw = arg['x'], arg['y'], arg['yaw']
                    if arg.get('frame', 'odom') == 'base':
                        dx, dy = rot(x, y, pose[2])
                        x, y, yaw = pose[0] + dx, pose[1] + dy, pose[2] + yaw
                    else:
                        yaw = pose[2] + wrap(yaw - pose[2])
                    self.ctl.set_goal(x, y, yaw, arg.get('v'), arg.get('w'))
                elif kind == 'stop':
                    self.ctl.reset(pose)
                elif kind in ('traction_on', 'traction_off'):
                    seek.enabled = kind == 'traction_on'
                    log.info('traction seeking %s', 'on' if seek.enabled else 'off')
                elif kind == 'zero' or kind == 'calibrate':
                    self.command_wheels([0, 0, 0, 0], applied)
                    time.sleep(0.5)
                    drift = self.otos.calibrate_gyro()
                    log.info('OTOS gyro calibrated on request: drift %+.3f deg/s', math.degrees(drift))
                    if kind == 'zero':
                        self.otos.reset_tracking()
                        self.est = Estimator(self.cfg)
                        self.check = ImuCheck(a.bno_scale)
                        pose = self.est.update(self.otos.sample())
                    self.ctl.reset(pose)
            # Obstacle guard: limit the translation the reference is asked for.
            scale = 1.0
            if a.guard == 'on':
                if self.ctl.goal is not None:
                    gx, gy = rot(self.ctl.goal.x - pose[0], self.ctl.goal.y - pose[1], -pose[2])
                else:
                    gx, gy = twist[0], twist[1]
                if scan is not None and t0 - scan[0] < 1.0:
                    scale = guard_scale(scan[1], scan[2], scan[3], math.radians(a.laser_yaw), gx, gy,
                                        a.guard_stop, a.guard_slow)
                elif self.ctl.goal is not None:
                    scale = 0.0                        # no fresh scan: a goal does not move
            in_hand = self.lift.handled and a.lift_action == 'stop'
            picked_up = imu.tilt_deg > 20.0 or in_hand
            low = 0 < self.battery_mv < a.battery_stop_mv
            if picked_up or low:
                # In someone's hands (or tipped, or flat battery): wheels off, and forget the goal
                # and the place being held, so nothing lunges when it is put down.
                self.ctl.reset(pose)
                u = (0.0, 0.0, 0.0)
                self.note = 'in hand' if in_hand else 'tilted' if picked_up else 'battery low'
            else:
                if t0 < stuck_until:                # after a stuck stop: ignore commands for a moment
                    twist = (0.0, 0.0, 0.0)
                # Driven by velocity commands (the navigator, the gamepad) and a pair of wheels has
                # no grip: turn toward a heading where all four bear, whatever turn was asked for.
                self.seek_wz = None
                if self.ctl.goal is None:
                    self.seek_wz = seek.update(t0, self.wheel_dt, self.wheel_meas,
                                               wheels(self.cfg, self.est.vx, self.est.vy, self.est.wz),
                                               math.hypot(twist[0], twist[1]) > 0.06,
                                               math.hypot(self.est.vx, self.est.vy) / max(1e-3, math.hypot(self.ctl.sp[0], self.ctl.sp[1])))
                    if self.seek_wz is not None:
                        twist = (twist[0], twist[1], self.seek_wz)
                u = self.ctl.step(period, pose, twist, scale)
                if self.ctl.goal_reached(pose) and self.recover.active:
                    nxt = self.recover.next(pose)            # a step of a recovery done: the next one
                    if nxt:
                        self.ctl.set_goal(*nxt)
                if self.recover.active and self.ctl.goal is None:
                    self.recover.reset()                     # the stick took over, or the goal went away
                self.note = 'blocked' if scale == 0.0 else ''
                # Two ways a goal stops making progress: wheels turning much faster than the robot
                # moves (no grip), or driven for a while with the robot still.
                why = None
                if self.ctl.goal is not None and slip.update(
                        t0, self.wheel_meas, wheels(self.cfg, self.est.vx, self.est.vy, self.est.wz)):
                    why = 'wheels slipping'
                if stuck.update(t0, pose, u):
                    why = 'driven %.1f s without moving' % stuck.secs
                if why:
                    nxt = self.recover.start(self.ctl.goal, pose) if self.ctl.goal is not None else None
                    if nxt:
                        self.slips += 1
                        log.warning('%s (wheels %s): turning %.0f degrees to get off it, try %d of %d',
                                    why, self.wheel_meas, math.degrees(self.recover.turn), self.recover.n,
                                    self.recover.tries)
                        self.ctl.set_goal(*nxt)
                    else:
                        log.warning('stuck: %s (wheels %s); stopping', why, self.wheel_meas)
                        self.recover.reset()
                        self.ctl.reset(pose)
                        self.ctl.state = 'stuck'
                        u = (0.0, 0.0, 0.0)
                        stuck_until = t0 + 2.0
                if seek.active:
                    self.note = (self.note + ' ' if self.note else '') + 'turning for grip'
                if self.recover.active:
                    self.note = (self.note + ' ' if self.note else '') + 'getting unstuck (%s)' % self.recover.phase
                if t0 < stuck_until:
                    self.note = 'stuck: stopped'
                if abs(rate) > math.radians(0.15):          # 20 s average
                    self.note = (self.note + ' ' if self.note else '') + 'IMUs disagree'
                    if t0 - imu_warned > 60.0:
                        imu_warned = t0
                        log.warning('OTOS and hub IMU headings are drifting apart at %+.2f deg/s', math.degrees(rate))
            out = wheels(self.cfg, *u)
            self.wheel_share = friction_share(self.cfg, *u)
            t_ctl = time.monotonic()
            try:
                self.command_wheels(out, applied)
            except Exception as exc:
                log.warning('motor command failed: %s', exc)
            t_cmd = time.monotonic()
            # Idle housekeeping: gyro drift at rest, battery, hub status.
            # The recalibration blocks this loop for about 1.7 s, so only with no goal and no command.
            moving = (any(abs(o) > 1 for o in out) or abs(self.est.wz) > 0.01
                      or self.ctl.goal is not None or any(abs(v) > 1e-6 for v in twist))
            if moving:
                still_since, still_h = t0, None
            elif still_h is None and t0 - still_since > 1.0:
                still_h = (t0, self.est.th + self.est.th_dropped)
            elif still_h is not None and t0 - still_h[0] > 6.0:
                # th alone never creeps at rest (the estimator drops it), so
                # add the dropped part back to see the OTOS's own drift.
                drift = (self.est.th + self.est.th_dropped - still_h[1]) / (t0 - still_h[0])
                if abs(drift) > math.radians(0.02) and t0 - recal_at > 60.0:
                    recal_at = t0
                    log.info('OTOS heading drifting %+.3f deg/s at rest: recalibrating', math.degrees(drift))
                    d2 = self.otos.calibrate_gyro()
                    log.info('  drift now %+.3f deg/s', math.degrees(d2))
                    self.ctl.reset(self.est.update(self.otos.sample()))
                still_h = (time.monotonic(), self.est.th + self.est.th_dropped)
            tick += 1
            if tick % int(a.hz) == 0:
                try:
                    self.battery_mv = self.hub.battery_voltage_mv()
                    st = int(self.hub.get_module_status(clear=True).status_bits)
                    if st & FAULT_BITS:
                        log.warning('hub fail-safe (status %s): re-enabling motors', hex(st))
                        self.attach_motors()
                        applied = [None] * 4
                except Exception as exc:
                    log.warning('hub status read failed: %s', exc)
            dt = time.monotonic() - t0
            worst = max(dt, worst * 0.995)
            if dt > 0.15 and t0 - slow_warned > 0.5:      # a late tick leaves the wheels on their last command
                slow_warned = t0
                log.warning('slow tick %.0f ms: hub inputs %.0f, OTOS %.0f, IMU %.0f, control %.0f, wheel commands %.0f, '
                            'housekeeping %.0f (state %s)', dt * 1000, (t_bulk - t0) * 1000, (t_otos - t_bulk) * 1000,
                            (t_read - t_otos) * 1000, (t_ctl - t_read) * 1000, (t_cmd - t_ctl) * 1000,
                            (time.monotonic() - t_cmd) * 1000, self.ctl.state)
                log.warning('  OTOS I2C since the last report: %d busy answers, slow calls %s',
                            self.otos.dev.busy, self.otos.dev.slow[-6:])
                self.otos.dev.busy, self.otos.dev.slow = 0, []
            mv = [int(getattr(bulk, f'motor{c}_velocity')) for c in range(4)]
            self.snap = dict(t=time.time(), pose=pose, vel=(self.est.vx, self.est.vy, self.est.wz),
                             state=self.ctl.state, ref=tuple(self.ctl.ref), err=self.ctl.err, imu=imu,
                             enc=[int(getattr(bulk, f'motor{c}_encoder')) for c in range(4)], mv=mv,
                             applied=list(applied), diff=diff, rate=rate, guard=scale, worst=worst,
                             bno=self.check.bno, otos_wz=sample[5], dropped=self.est.th_dropped)
            self.guard = scale
            if self.logf:
                r, sp = self.ctl.ref, self.ctl.sp
                self.logf.write(
                    f'{time.time():.4f},{self.ctl.state},{pose[0]:.5f},{pose[1]:.5f},{pose[2]:.5f},'
                    f'{self.est.vx:.4f},{self.est.vy:.4f},{self.est.wz:.4f},{r[0]:.5f},{r[1]:.5f},{r[2]:.5f},'
                    f'{sp[0]:.4f},{sp[1]:.4f},{sp[2]:.4f},{u[0]:.4f},{u[1]:.4f},{u[2]:.4f},'
                    + ','.join(f'{o:.0f}' for o in out) + ',' + ','.join(str(m) for m in mv)
                    + f',{self.check.bno:.5f},{diff:.5f},{scale:.2f},{dt * 1000:.1f}'
                    # Which way is up as the hub's IMU sees it (chip x, y; the floor's slope under the
                    # robot, plus how the hub is mounted), roll and pitch rates, and acceleration with
                    # gravity taken out: for the floor map (pis/tools/floor_map.py).
                    + (lambda q: f',{2 * (q[1] * q[3] - q[0] * q[2]):.5f},{2 * (q[2] * q[3] + q[0] * q[1]):.5f}')(imu.quat)
                    + f',{imu.gyro[0]:.2f},{imu.gyro[1]:.2f},{imu.lin_accel[0]:.2f},{imu.lin_accel[1]:.2f},{int(fresh_imu)}'
                    + f',{seek.d:.0f},{(9.0 if getattr(self, "seek_wz", None) is None else self.seek_wz):.2f}\n')
                if tick % 25 == 0:
                    self.logf.flush()
            self.stop.wait(max(0.0, period - dt))
        try:
            self.command_wheels([0, 0, 0, 0], applied)
            self.hub.fail_safe()
            self.hub.__exit__(None, None, None)
        except Exception:
            pass

    # ── ROS ────────────────────────────────────────────────────────────
    def ros_thread(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster
        from rclpy.signals import SignalHandlerOptions
        a = self.a
        # SIGTERM is ours (main): rclpy must not tear its context down under the loop below.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('xdrive_base')
        odom_pub = node.create_publisher(Odometry, 'odom', 10)
        imu_pub = node.create_publisher(Imu, 'imu', 10)
        js_pub = node.create_publisher(JointState, 'wheel_states', 10)
        st_pub = node.create_publisher(String, 'xdrive/status', 10)
        tfb = TransformBroadcaster(node)

        def on_twist(m):
            y = -m.linear.y if a.cmd_flip_y else m.linear.y
            z = -m.angular.z if a.cmd_flip_yaw else m.angular.z
            with self.lock:
                self.twist = (m.linear.x * a.cmd_linear, y * a.cmd_linear, z * a.cmd_angular)
                self.twist_t = time.monotonic()

        def on_goto(m):
            try:
                g = json.loads(m.data)
                g = dict(g, x=float(g.get('x', 0.0)), y=float(g.get('y', 0.0)), yaw=float(g.get('yaw', 0.0)))
            except Exception as exc:
                log.warning('bad goto %r: %s', m.data, exc)
                return
            with self.lock:
                self.pending.append(('goto', g))

        def on_pose(m):
            q = m.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with self.lock:
                self.pending.append(('goto', dict(x=m.pose.position.x, y=m.pose.position.y, yaw=yaw)))

        def on_cmd(m):
            if m.data in ('stop', 'zero', 'calibrate', 'traction_on', 'traction_off'):
                with self.lock:
                    self.pending.append((m.data, None))

        def on_scan(m):
            with self.lock:
                self.scan = (time.monotonic(), list(m.ranges), m.angle_min, m.angle_increment)

        node.create_subscription(Twist, '/cmd_vel', on_twist, 10)
        def on_direct(m):                      # SI, REP-103, no scaling: tools and navigation
            with self.lock:
                self.twist = (m.linear.x, m.linear.y, m.angular.z)
                self.twist_t = time.monotonic()

        node.create_subscription(Twist, '/cmd_vel_direct', on_direct, 10)
        node.create_subscription(String, 'xdrive/goto', on_goto, 10)
        node.create_subscription(PoseStamped, '/goal_pose', on_pose, 10)
        node.create_subscription(String, 'xdrive/cmd', on_cmd, 10)
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        names = ['front_left', 'front_right', 'rear_left', 'rear_right']
        last_t = 0.0
        n = 0
        # A command channel that does not depend on ROS discovery, for tools on this Pi (xdq):
        # JSON datagrams on localhost. {"goto": {...}} as /xdrive/goto, {"cmd": "stop"},
        # {"vel": [vx, vy, wz]} as /cmd_vel_direct. (On thor, a fresh ROS tool often failed to
        # find this node at all, 2026-11-30.)
        udp = None
        if a.cmd_port:
            udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udp.bind(('127.0.0.1', a.cmd_port))
            udp.setblocking(False)
        while not self.stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.01)
            while udp is not None:
                try:
                    data, peer = udp.recvfrom(4096)
                except (BlockingIOError, OSError):
                    break
                try:
                    msg = json.loads(data)
                    if 'goto' in msg:
                        g = msg['goto']
                        g = dict(g, x=float(g.get('x', 0.0)), y=float(g.get('y', 0.0)), yaw=float(g.get('yaw', 0.0)))
                        with self.lock:
                            self.pending.append(('goto', g))
                    elif msg.get('cmd') in ('stop', 'zero', 'calibrate'):
                        with self.lock:
                            self.pending.append((msg['cmd'], None))
                    elif 'vel' in msg:
                        with self.lock:
                            self.twist = tuple(float(v) for v in msg['vel'][:3])
                            self.twist_t = time.monotonic()
                    udp.sendto(b'ok', peer)
                except Exception as exc:
                    log.warning('bad command datagram %r: %s', data[:80], exc)
            s = self.snap
            if s is None or s['t'] == last_t:
                continue
            last_t = s['t']
            n += 1
            now = node.get_clock().now().to_msg()
            x, y, th = s['pose']
            qz, qw = math.sin(th / 2), math.cos(th / 2)
            od = Odometry()
            od.header.stamp = now
            od.header.frame_id = 'odom'
            od.child_frame_id = 'base_link'
            od.pose.pose.position.x, od.pose.pose.position.y = x, y
            od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
            od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = s['vel']
            od.pose.covariance[0] = od.pose.covariance[7] = 1e-3
            od.pose.covariance[35] = 1e-3
            odom_pub.publish(od)
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = 'odom'
            tf.child_frame_id = 'base_link'
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            tfb.sendTransform(tf)
            m = s['imu']
            im = Imu()
            im.header.stamp = now
            im.header.frame_id = 'imu_link'
            im.orientation.w, im.orientation.x, im.orientation.y, im.orientation.z = m.quat
            (im.angular_velocity.x, im.angular_velocity.y,
             im.angular_velocity.z) = (math.radians(g) for g in m.gyro)
            im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = m.accel
            imu_pub.publish(im)
            js = JointState()
            js.header.stamp = now
            js.name = names
            js.position = [float(e) for e in s['enc']]
            js.velocity = [float(v) for v in s['mv']]
            js_pub.publish(js)
            if n % max(1, int(a.hz / 2)) == 0:
                st = String()
                st.data = json.dumps(dict(
                    state=s['state'], note=self.note, x=round(x, 4), y=round(y, 4),
                    yaw_deg=round(math.degrees(th), 2),
                    vel=[round(v, 3) for v in s['vel']],
                    err_mm_deg=[round(s['err'][0] * 1000, 1), round(s['err'][1] * 1000, 1),
                                round(math.degrees(s['err'][2]), 2)],
                    battery_mv=self.battery_mv, guard=round(s['guard'], 2),
                    imu=dict(otos_minus_hub_deg=round(math.degrees(s['diff']), 2),
                             otos_creep_dropped_deg=round(math.degrees(s['dropped']), 3),
                             drifting_apart_deg_s=round(math.degrees(s['rate']), 3),
                             hub_tilt_deg=round(m.tilt_deg, 1)),
                    unstuck=dict(turns=self.slips, now=self.recover.phase),
                    traction=dict(on=self.seek.enabled, active=self.seek.active, holding=time.monotonic() < self.seek.hold_until,
                                  d=round(self.seek.d), found=self.seek.count, gave_up=self.seek.failed),
                    lift=dict(in_hand=self.lift.handled, surface_m=round(self.lift.height, 2),
                              count=self.lift.count, last=self.lift.last),
                    worst_tick_ms=round(s['worst'] * 1000, 1)))
                st_pub.publish(st)
                if a.status_file:          # for the web page (nginx serves it): no DDS hop
                    try:
                        with open(a.status_file + '.tmp', 'w') as f:
                            f.write(st.data)
                        os.replace(a.status_file + '.tmp', a.status_file)
                    except OSError:
                        pass
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    logging.basicConfig(stream=sys.stdout, level=logging.INFO, format='[%(levelname)s] [%(name)s]: %(message)s')
    a = parse_args(argv)
    b = Base(a)
    signal.signal(signal.SIGTERM, lambda *_: b.stop.set())
    signal.signal(signal.SIGINT, lambda *_: b.stop.set())
    b.open_session()
    ros = threading.Thread(target=b.ros_thread, daemon=True, name='ros')
    ros.start()
    log.info('ready: %.0f Hz, v max %.2f m/s, w max %.2f rad/s, hold %s, guard %s',
             a.hz, a.v_max, a.w_max, not a.no_hold, a.guard)
    b.run()
    b.stop.set()
    ros.join(2.0)
    return 1 if b.failed else 0


if __name__ == '__main__':
    sys.exit(main())
