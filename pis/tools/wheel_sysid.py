#!/usr/bin/env python3
"""Measure what the wheel motors need ON THE FLOOR, the way WPILib's SysId
does: a slow power ramp (quasistatic: friction and speed-per-volt) and a
power step (dynamic: how fast the speed responds), each in both directions.
The robot TURNS IN PLACE (all four wheels the same way), so it stays on its
spot: it needs about 0.4 m clear all round, nothing else.

Open loop: no speed controller is involved. Runs on thor with xdrive-base
stopped. Prints CSV: t, phase, power, battery_mV, enc0..3, vel0..3.

    python3 wheel_sysid.py [--max 0.40] [--ramp 0.05] [--step 0.30] > sysid.csv

Stops by itself on a low battery or a runaway wheel. Fit with wheel_sysid_fit.py.
"""
import argparse
import sys
import time

import rhsp

ap = argparse.ArgumentParser()
ap.add_argument('--max', type=float, default=0.40, help='top of the ramp, fraction of full power')
ap.add_argument('--ramp', type=float, default=0.05, help='power per second')
ap.add_argument('--step', type=float, default=0.30)
ap.add_argument('--step-secs', type=float, default=1.2)
ap.add_argument('--battery-stop', type=int, default=10800)
a = ap.parse_args()
assert a.max <= 0.6 and a.step <= 0.5, 'keep it gentle: four motors at once'

hub = rhsp.connect(rhsp.enumerate_hubs()[0], timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
for ch in range(4):
    hub.motors[ch].reset_encoder()
    hub.motors[ch].set_mode(rhsp.MotorMode.CONSTANT_POWER, float_at_zero=False)
    hub.motors[ch].set_power(0)
    hub.motors[ch].enable()
t0 = time.monotonic()
state = {'sent': None, 'mv': hub.battery_voltage_mv(), 'mv_t': 0.0}
print('t,phase,power,battery_mV,enc0,enc1,enc2,enc3,vel0,vel1,vel2,vel3')


def tick(phase, power):
    now = time.monotonic() - t0
    q = int(round(power * 32767 / 64.0)) * 64               # only resend when it changes visibly
    if q != state['sent']:
        for ch in range(4):
            hub.motors[ch].set_power(q)
        state['sent'] = q
    b = hub.bulk_input()
    if now - state['mv_t'] > 0.5:
        state['mv'], state['mv_t'] = hub.battery_voltage_mv(), now
    enc = [int(getattr(b, f'motor{c}_encoder')) for c in range(4)]
    vel = [int(getattr(b, f'motor{c}_velocity')) for c in range(4)]
    print('%.4f,%s,%.4f,%d,%s,%s' % (now, phase, q / 32767.0, state['mv'], ','.join(map(str, enc)), ','.join(map(str, vel))))
    if state['mv'] < a.battery_stop or max(abs(v) for v in vel) > 2400:
        raise RuntimeError(f'abort: battery {state["mv"]} mV, speeds {vel}')


def hold(phase, power, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        tick(phase, power)


try:
    for sign, name in ((1, 'cw'), (-1, 'ccw')):
        start = time.monotonic()
        while (p := (time.monotonic() - start) * a.ramp) < a.max:
            tick('ramp_' + name, sign * p)
        start = time.monotonic()
        while (f := 1.0 - (time.monotonic() - start) / 0.6) > 0:      # come down gently
            tick('down_' + name, sign * a.max * f)
        hold('rest', 0.0, 1.5)
    for sign, name in ((1, 'cw'), (-1, 'ccw'), (1, 'cw'), (-1, 'ccw')):
        hold('step_' + name, sign * a.step, a.step_secs)
        hold('coast_' + name, 0.0, 1.5)
except Exception as exc:
    print('# ' + str(exc), file=sys.stderr)
finally:
    for ch in range(4):
        try:
            hub.motors[ch].set_power(0)
        except Exception:
            pass
    hub.fail_safe()
    hub.__exit__(None, None, None)
