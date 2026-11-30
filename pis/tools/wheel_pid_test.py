#!/usr/bin/env python3
"""Step response of the hub's wheel velocity loop for several PID settings.

DANGER TO THE PIS: this steps all four wheels at once. With PID 80,12,0 it
browned out the robot's supply on 2026-11-30 (thor and heimdall rebooted,
vidar stayed off). Settings with P over 40 are refused; xdrive-base is the
name of the service to stop now (the line below is right).

THE WHEELS RUN: every wheel gets the same speed (the robot turns in place),
alternating direction. Runs ON thor with xdrive-base stopped:
  ./pis/thor.sh 'sudo systemctl stop xdrive-base; sudo -u ros python3 -u - 10,3,0 30,6,0; sudo systemctl start xdrive-base' < pis/tools/wheel_pid_test.py
Prints, per setting: delay until the wheels first move, time to 80 % of the
target, overshoot, and ripple once settled. Leaves the LAST setting in the hub
until the hub is power cycled or a setting is written again.
"""
import statistics
import sys
import time

import rhsp
import serial

TARGET, SECS = 300, 1.6
sets = [tuple(float(x) for x in a.split(',')) for a in sys.argv[1:]] or [(10, 3, 0)]
if any(p > 40 or i > 12 for p, i, d in sets):
    sys.exit('refused: P over 40 or I over 12 browned out the Pis on 2026-11-30')
port = rhsp.enumerate_hubs()[0]
s = serial.Serial(port, 460800, timeout=0.2)
s.reset_input_buffer(); s.reset_output_buffer(); s.close()
hub = rhsp.connect(port, timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
vels = [rhsp.HubVelocityController(hub, ch) for ch in range(4)]
try:
    sign = 1
    for pid in sets:
        for ch in range(4):
            hub.motors[ch].set_velocity_pid(*pid)
        for c in vels:
            c.attach()
        time.sleep(0.5)
        rows = []
        t0 = time.perf_counter()
        for c in vels:
            c.command(sign * TARGET)
        while time.perf_counter() - t0 < SECS:
            b = hub.bulk_input()
            rows.append((time.perf_counter() - t0, [sign * int(getattr(b, f'motor{c}_velocity')) for c in range(4)]))
        for c in vels:
            c.command(0)
        time.sleep(1.0)
        mean = [(t, statistics.mean(v), min(v), max(v)) for t, v in rows]
        delay = next((t for t, m, lo, hi in mean if hi > 0), None)
        t80 = next((t for t, m, lo, hi in mean if m >= 0.8 * TARGET), None)
        all80 = next((t for t, m, lo, hi in mean if lo >= 0.8 * TARGET), None)
        peak = max(hi for t, m, lo, hi in mean)
        tail = [m for t, m, lo, hi in mean if t > SECS - 0.5]
        print(f'PID {pid}: first motion {delay and round(delay * 1000)} ms, mean at 80% {t80 and round(t80 * 1000)} ms, '
              f'every wheel at 80% {all80 and round(all80 * 1000)} ms, peak {peak} of {TARGET}, '
              f'settled mean {statistics.mean(tail):.0f} sd {statistics.pstdev(tail):.0f}, {len(rows) / SECS:.0f} samples/s', flush=True)
        sign = -sign
finally:
    for c in vels:
        try:
            c.command(0)
        except Exception:
            pass
    hub.fail_safe()
    hub.__exit__(None, None, None)
