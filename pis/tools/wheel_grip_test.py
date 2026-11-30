#!/usr/bin/env python3
"""Turn each wheel forward slowly, one at a time, under the hub's speed PID,
while someone grips it: is the wheel fixed to its motor? Logs motor speed
(encoder, on the motor) and motor current. A wheel that can be held still
while the speed stays up and the current stays low is slipping on its shaft.

Runs on thor with xdrive-base stopped:
    sudo systemctl stop xdrive-base; python3 wheel_grip_test.py; sudo systemctl start xdrive-base
"""
import sys
import time

import rhsp

NAMES = ('front-left', 'front-right', 'rear-left', 'rear-right')     # hub motor ports 0..3
SIGNS = (1, -1, 1, -1)                                                # forward
TARGET = int(sys.argv[1]) if len(sys.argv) > 1 else 200               # counts/s (537.7 counts a wheel turn)
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0
ONLY = [int(c) for c in sys.argv[3].split(',')] if len(sys.argv) > 3 else range(4)

hub = rhsp.connect(rhsp.enumerate_hubs()[0], timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
print(f'battery {hub.battery_voltage_mv()} mV, target {TARGET} counts/s')
try:
    for ch in ONLY:
        ctl = rhsp.HubVelocityController(hub, ch)
        hub.motors[ch].set_velocity_pid(20, 6, 0)
        ctl.attach()
        ctl.command(SIGNS[ch] * TARGET)
        rows, t0 = [], time.monotonic()
        while time.monotonic() - t0 < SECS:
            v = SIGNS[ch] * int(getattr(hub.bulk_input(), f'motor{ch}_velocity'))
            rows.append((time.monotonic() - t0, v, hub.motors[ch].get_current_ma()))
            time.sleep(0.05)
        ctl.command(0)
        hub.motors[ch].set_power(0)
        r = [x for x in rows if x[0] > 1.0]
        sp = [x[1] for x in r]; cur = [x[2] for x in r]
        print(f'{NAMES[ch]:12s} speed mean {sum(sp)/len(sp):5.0f} min {min(sp):5d} max {max(sp):5d} | '
              f'current mean {sum(cur)/len(cur):5.0f} mA, peak {max(cur):5d} mA')
        # one line a second: speed / current
        sec = {}
        for t, v, c in rows:
            sec.setdefault(int(t), []).append((v, c))
        print('   per second (speed/current mA): ' + '  '.join(
            f'{sum(v for v, _ in s)//len(s)}/{max(c for _, c in s)}' for _, s in sorted(sec.items())), flush=True)
        time.sleep(4.0)
finally:
    for ch in range(4):
        try:
            hub.motors[ch].set_power(0)
        except Exception:
            pass
    hub.fail_safe()
    hub.__exit__(None, None, None)
