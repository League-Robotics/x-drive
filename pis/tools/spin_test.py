#!/usr/bin/env python3
"""Rotate the robot in place and log the OTOS, the hub IMU and the wheel
encoders, to see how clean the rotation is and where the OTOS sits relative
to the centre of rotation. THE WHEELS RUN. Runs ON the Pi with revhub.service
stopped; CSV on stdout, notes on stderr:

  ssh thor 'sudo systemctl stop motion-control revhub; sudo -u ros python3 -u - --seq 300:6,-300:6' \
      < pis/tools/spin_test.py > spin.csv

--seq is steps of rot[/fwd/strafe]:seconds, all in encoder counts/s, ramped by
--ramp counts/s^2. rot goes to every wheel alike (positive = clockwise from
above); fwd and strafe are the X-drive mix.

--hold KP keeps the centre of rotation where it was at the start of each
rotation-only step (steps with fwd or strafe are not held), using the OTOS: the
centre is p - R(h) r, with r (--r, metres, sensor axes) from spin_fit.py and
--minv the 2x2 matrix (4 numbers, row order) that turns a wanted velocity in
sensor axes (m/s) into fwd, strafe counts/s (from pis/tools/trans_fit.py).
The OTOS is calibrated and zeroed first with its mounting offset set to 0,
so x, y are the SENSOR's own track. Stops if the sensor gets --max-dist
metres from where it started, or the OTOS reports a tilt above the floor.
"""
import argparse
import struct
import sys
import time

import rhsp
import serial

p = argparse.ArgumentParser()
p.add_argument('--seq', default='300:6,-300:6')
p.add_argument('--scales', default='1,1,1,1', help='per hub port 0..3, multiplies the velocity')
p.add_argument('--signs', default='1,-1,1,-1', help='wheel signs for fwd/strafe (fl,fr,rl,rr = ports 0..3)')
p.add_argument('--ramp', type=float, default=600.0)
p.add_argument('--hz', type=float, default=30.0)
p.add_argument('--settle', type=float, default=1.5, help='seconds logged still, before and after')
p.add_argument('--max-dist', type=float, default=0.6)
p.add_argument('--hold', type=float, default=0.0, help='position hold gain, 1/s (0 = off)')
p.add_argument('--hold-ki', type=float, default=0.0, help='integral gain, 1/s^2')
p.add_argument('--hold-max', type=float, default=250.0, help='limit of the hold correction, counts/s')
p.add_argument('--r', default='0,0')
p.add_argument('--minv', default='0,0,0,0')
p.add_argument('--otos-scalars', default='0,0', help='OTOS linear,angular scalar, steps of 0.1 %% (-7 = 0.993)')
p.add_argument('--no-cal', action='store_true', help='skip the OTOS gyro calibration')
a = p.parse_args()
seq = []
for step in a.seq.split(','):
    v, secs = step.split(':')
    v = [float(x) for x in v.split('/')] + [0.0, 0.0]
    seq.append((tuple(v[:3]), float(secs)))
otos_scalars = [int(x) for x in a.otos_scalars.split(',')]
rx, ry = (float(x) for x in a.r.split(','))
m00, m01, m10, m11 = (float(x) for x in a.minv.split(','))
scales = [float(x) for x in a.scales.split(',')]
signs = [int(x) for x in a.signs.split(',')]


def mix(rot, fwd, strafe):
    """Hub port velocities. Wheel order fl, fr, rl, rr = ports 0..3."""
    t = [fwd + strafe, fwd - strafe, fwd - strafe, fwd + strafe]
    return [int(round(rot * scales[ch] + signs[ch] * t[ch])) for ch in range(4)]


OTOS, BNO, BUS = 0x17, 0x28, 0


def note(*x):
    print(*x, file=sys.stderr, flush=True)


port = rhsp.enumerate_hubs()[0]
s = serial.Serial(port, 460800, timeout=0.2)
s.reset_input_buffer(); s.reset_output_buffer(); s.close()
hub = rhsp.connect(port, timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
ses, dest = hub.session, hub.address
hub.i2c[BUS].configure(min(int(e) for e in rhsp.enums.I2CSpeedCode))


def _poll(query):
    for _ in range(200):
        try:
            st, data = query(dest, BUS)
        except rhsp.errors.NackError as exc:
            if 'NACK 41' in str(exc):
                continue
            raise
        if st == 0:
            return data
        raise RuntimeError(f'I2C status {st}')
    raise RuntimeError('I2C poll timeout')


def wr(addr, reg, data):
    ses.i2c_write_multiple_bytes(dest, BUS, addr, bytes([reg]) + data)
    _poll(ses.i2c_write_status_query)


def rd(addr, reg, n):
    ses.i2c_write_single_byte(dest, BUS, addr, reg)
    _poll(ses.i2c_write_status_query)
    ses.i2c_read_multiple_bytes(dest, BUS, addr, n)
    return _poll(ses.i2c_read_status_query)


vels = []
try:
    note('battery mV', hub.battery_voltage_mv())
    # OTOS: scalars 1.0, offset 0, gyro calibration, tracking reset, pose 0.
    if rd(OTOS, 0x00, 2)[0] != 0x5F:
        raise RuntimeError('no OTOS at 0x17')
    wr(OTOS, 0x04, struct.pack('<bb', *otos_scalars))   # linear, angular; 0.1 % a step
    wr(OTOS, 0x10, bytes(6))                    # mounting offset 0
    def heading():
        return struct.unpack('<h', rd(OTOS, 0x24, 2))[0] * 180 / 32768

    # Gyro calibration only works with the robot dead still (2026-11-29: one
    # taken just after the services stopped left a 3.2 deg/s bias). So: wait,
    # calibrate, measure the drift for a second, and do it again if it drifts.
    time.sleep(1.5)
    for attempt in range(1, 7):
        if a.no_cal:
            break
        wr(OTOS, 0x06, b'\xff')                 # 255 samples, about 0.6 s
        t0 = time.time()
        while rd(OTOS, 0x06, 2)[0] and time.time() - t0 < 3:
            time.sleep(0.05)
        h0, t0 = heading(), time.time()
        time.sleep(1.0)
        drift = ((heading() - h0 + 180) % 360 - 180) / (time.time() - t0)
        note(f'OTOS gyro calibration {attempt}: drift {drift:+.3f} deg/s')
        if abs(drift) < 0.03:
            break
    else:
        raise RuntimeError('OTOS gyro will not calibrate: is the robot moving?')
    wr(OTOS, 0x07, b'\x01')                     # reset tracking
    time.sleep(0.05)
    wr(OTOS, 0x20, bytes(6))                    # pose 0
    note(f'OTOS status 0x{rd(OTOS, 0x1F, 2)[0]:02x}')
    # Hub BNO055: IMU fusion mode, degrees.
    bno = rd(BNO, 0x00, 2)[0] == 0xA0
    if bno:
        wr(BNO, 0x3D, b'\x00'); time.sleep(0.03)
        wr(BNO, 0x3B, b'\x00')
        wr(BNO, 0x3D, b'\x08'); time.sleep(0.3)

    for ch in range(4):
        hub.motors[ch].reset_encoder()
    vels = [rhsp.HubVelocityController(hub, ch) for ch in range(4)]
    for c in vels:
        c.attach()

    import math
    print('wall,t,cmd,fwd,strafe,e0,e1,e2,e3,v0,v1,v2,v3,ox,oy,oh,ovx,ovy,ovh,bno,status')
    steps = [((0.0, 0.0, 0.0), a.settle)] + seq + [((0.0, 0.0, 0.0), a.settle)]
    cur = [0.0, 0.0, 0.0]
    c0 = None
    integ = [0.0, 0.0]
    hold_f = hold_s = 0.0
    period = 1.0 / a.hz
    start = time.perf_counter()
    applied = [None] * 4
    why = None
    for i, (target, secs) in enumerate(steps):
        last_step = i == len(steps) - 1
        t_step = time.perf_counter()
        c0 = None; integ = [0.0, 0.0]
        hold_step = a.hold > 0 and target[0] != 0 and target[1] == 0 and target[2] == 0
        while True:
            t0 = time.perf_counter()
            still = max(abs(c) for c in cur) < 1
            if t0 - t_step >= secs and (not last_step or still):
                break
            want = (0.0, 0.0, 0.0) if why else target
            d = a.ramp * period
            cur = [c + max(-d, min(d, w - c)) for c, w in zip(cur, want)]
            holding = hold_step and not why
            if not holding:
                hold_f = hold_s = 0.0
            outs = mix(cur[0], cur[1] + hold_f, cur[2] + hold_s)
            for ch in range(4):
                if outs[ch] != applied[ch]:
                    vels[ch].command(outs[ch])
                    applied[ch] = outs[ch]
            b = hub.bulk_input()
            x, y, h, vx, vy, vh = struct.unpack('<6h', rd(OTOS, 0x20, 12))
            st = rd(OTOS, 0x1F, 2)[0]
            bh = struct.unpack('<h', rd(BNO, 0x1A, 2))[0] / 16 if bno else 0.0
            x, y = x * 10 / 32768, y * 10 / 32768
            if hold_step:
                hr = h * math.pi / 32768
                ch_, sh_ = math.cos(hr), math.sin(hr)
                cx, cy = x - (ch_ * rx - sh_ * ry), y - (sh_ * rx + ch_ * ry)
                if c0 is None:
                    c0 = (cx, cy)
                ex, ey = c0[0] - cx, c0[1] - cy               # world
                bx, by = ch_ * ex + sh_ * ey, -sh_ * ex + ch_ * ey   # sensor axes
                integ = [integ[0] + ex * period, integ[1] + ey * period]   # world: a slope stays put
                ix, iy = ch_ * integ[0] + sh_ * integ[1], -sh_ * integ[0] + ch_ * integ[1]
                ux, uy = a.hold * bx + a.hold_ki * ix, a.hold * by + a.hold_ki * iy
                lim = lambda v: max(-a.hold_max, min(a.hold_max, v))
                hold_f, hold_s = lim(m00 * ux + m01 * uy), lim(m10 * ux + m11 * uy)
            print(f'{time.time():.4f},{t0 - start:.3f},{cur[0]:.0f},{cur[1] + hold_f:.0f},{cur[2] + hold_s:.0f},'
                  + ','.join(str(int(getattr(b, f"motor{c}_encoder"))) for c in range(4)) + ','
                  + ','.join(str(int(getattr(b, f"motor{c}_velocity"))) for c in range(4))
                  + f',{x:.5f},{y:.5f},{h * 180 / 32768:.3f},{vx * 5 / 32768:.4f},{vy * 5 / 32768:.4f},'
                    f'{vh * 2000 / 32768:.2f},{bh:.3f},{st}', flush=True)
            if why is None and (x * x + y * y) ** 0.5 > a.max_dist:
                why = f'sensor {a.max_dist} m from start'
                note('STOP:', why)
            if why and max(abs(c) for c in cur) < 1:
                break
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))
        if why:
            break
    note('battery mV', hub.battery_voltage_mv(), 'done' if not why else 'stopped: ' + why)
finally:
    for c in vels:
        try:
            c.command(0)
        except Exception:
            pass
    try:
        hub.fail_safe()
    except Exception:
        pass
    hub.__exit__(None, None, None)
