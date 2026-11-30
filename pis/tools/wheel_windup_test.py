#!/usr/bin/env python3
"""Compare wheel speed loops for integral wind-up, on ONE wheel that someone
grips and lets go in each phase. Reports, per phase: speed while held, peak
current, and how far the speed overshoots after release.

Phases (each turns until the wheel is gripped for a second and let go, 4 s apart):
  hub 20,6,0    the hub's firmware loop as xdrive_base set it (2026-11-30)
  hub 10,3,0    the hub's own default
  hub 20,0,0    firmware loop, no integral
  host          our loop: power = feed-forward + P * error + clamped integral

Runs on thor with xdrive-base stopped:  python3 wheel_windup_test.py [port] [counts/s]
"""
import os
import sys
import time

import rhsp

NAMES = ('front-left', 'front-right', 'rear-left', 'rear-right')
SIGNS = (1, -1, 1, -1)
CH = int(sys.argv[1]) if len(sys.argv) > 1 else 0
TARGET = int(sys.argv[2]) if len(sys.argv) > 2 else 200
WAIT = float(os.environ.get('WAIT', 45.0)); PERIOD = float(os.environ.get('PERIOD', 0.02))                # each phase turns until gripped and released, at most this long
PHASES = sys.argv[3].split(',') if len(sys.argv) > 3 else None     # hub phases by their I gain, e.g. 0 ; host always runs
FREE_SPEED = 2800.0        # counts/s at full power, 12 V (312 rpm, 537.7 counts a turn): feed-forward slope
FULL = 32767


def run(hub, label, step):
    """step(target, measured, dt) is called every tick for the host loop; None for the hub's loop."""
    m = hub.motors[CH]
    rows, t0, last = [], time.monotonic(), time.monotonic()
    recent, slow_since, held_for, released = [], None, 0.0, None
    while time.monotonic() - t0 < WAIT:
        v = int(getattr(hub.bulk_input(), f'motor{CH}_velocity'))
        now = time.monotonic()
        # Wait for a grip (average of the last 8 readings under half speed for 1 s), then stop 3 s after release.
        recent = (recent + [SIGNS[CH] * v])[-8:]
        slow = now - t0 > 1.5 and sum(recent) / len(recent) < 0.5 * TARGET
        if slow:
            slow_since = slow_since or now
            held_for, released = now - slow_since, None
        elif held_for >= 1.0:
            released = released or now
            if now - released > 3.0:
                break
        else:
            slow_since = None
        if step:
            m.set_power(int(max(-1.0, min(1.0, step(SIGNS[CH] * TARGET, v, now - last))) * FULL))
        last = now
        rows.append((now - t0, SIGNS[CH] * v, m.get_current_ma()))
        time.sleep(max(0.0, PERIOD - (time.monotonic() - now)))
    return rows


def report(label, rows):
    # Every sample, for charts: t, speed (counts/s, forward positive), current (mA).
    path = '/tmp/windup_' + ''.join(ch if ch.isalnum() or ch in '.-' else '_' for ch in label) + '.csv'
    try:
        with open(path, 'w') as f:
            f.write('t,speed,current_mA,target\n' + ''.join('%.4f,%d,%d,%d\n' % (r[0], r[1], r[2], TARGET) for r in rows))
        print('     raw samples:', path)
    except OSError:
        pass
    sm = [(rows[i][0], sum(r[1] for r in rows[max(0, i - 7):i + 1]) / len(rows[max(0, i - 7):i + 1]), rows[i][2]) for i in range(len(rows))]
    held = [r for r in sm if r[0] > 1.5 and r[1] < 0.5 * TARGET]          # gripped = slowed to under half speed
    line = f'{label:12s}'
    series = {}
    for t, v, c in rows:
        series.setdefault(int(t * 2), []).append((v, c))
    trace = ' '.join(f'{sum(v for v, _ in q) // len(q)}/{max(c for _, c in q) // 100 / 10:.1f}' for _, q in sorted(series.items()))
    if not held:
        print(line + ' not gripped (speed never fell below half)\n     speed/amps each 0.5 s: ' + trace); return
    t_last = held[-1][0]
    after = [r for r in sm if t_last < r[0] < t_last + 2.5]
    peak = max((r[1] for r in after), default=0)
    over = [r for r in after if r[1] > 1.25 * TARGET]
    settle = (over[-1][0] - t_last) if over else 0.0
    print(line + f' held {held[-1][0] - held[0][0]:.1f} s: lowest speed {min(r[1] for r in held):5.0f}, peak current {max(r[2] for r in held):5d} mA | '
          f'after release: peak {peak:5.0f} ({peak / TARGET:.1f}x target), above 1.25x for {settle:.2f} s', flush=True)
    print('     speed/amps each 0.5 s: ' + trace, flush=True)


hub = rhsp.connect(rhsp.enumerate_hubs()[0], timeout=0.15)
hub.start_keepalive(interval=0.5)
hub.init_peripherals()
volts = hub.battery_voltage_mv() / 1000.0
print(f'{NAMES[CH]} wheel, target {TARGET} counts/s, battery {volts:.2f} V. Grip and release once in each phase.')
try:
    if os.environ.get('PIDF'):
        # Hub firmware 1.8+ with feed-forward: PIDF="P,I,D,F;P,I,D,F" tests each in turn and stops.
        sys.path.insert(0, os.environ.get('PIDF_PATH', '/opt/xdrive_base'))
        import pidf
        for spec in os.environ['PIDF'].split(';'):
            vals = [float(x) for x in spec.split(',')]
            ctl = rhsp.HubVelocityController(hub, CH)
            ctl.attach()
            pidf.set_velocity_pidf(hub, CH, *vals)
            ctl.command(SIGNS[CH] * TARGET)
            rows = run(hub, spec, None)
            ctl.command(0); ctl.detach()
            hub.motors[CH].set_power(0)
            report('PIDF ' + spec, rows)
            time.sleep(4.0)
        raise SystemExit
    for pid in [q for q in ((20, 6, 0), (10, 3, 0), (20, 0, 0)) if PHASES is None or str(q[1]) in PHASES]:
        ctl = rhsp.HubVelocityController(hub, CH)
        hub.motors[CH].set_velocity_pid(*pid)
        ctl.attach()
        ctl.command(SIGNS[CH] * TARGET)
        rows = run(hub, str(pid), None)
        ctl.command(0); ctl.detach()
        hub.motors[CH].set_power(0)
        report('hub %d,%d,%d' % pid, rows)
        time.sleep(4.0)

    # Host loop. Feed-forward does the steady work; P adds push when the wheel is slowed; the
    # integral only trims and is clamped, so a held wheel cannot store up a surge.
    import os
    # Loop gain is KP * FREE_SPEED: 1/1500 gives 1.9 and is steady; 1/500 (5.6) oscillated violently
    # (2026-11-30). Keep it under about 2.
    KP = 1.0 / float(os.environ.get('KP_DIV', 1500)); KI = 1.0 / float(os.environ.get('KI_DIV', 800))
    I_MAX = float(os.environ.get('I_MAX', 0.05)); FRICTION = float(os.environ.get('FRICTION', 0.02))
    ZONE = float(os.environ.get('ZONE', 60))          # counts/s
    state = {'i': 0.0}

    def step(target, v, dt):
        err = target - v
        # Anti-wind-up: integrate only near the target. A held wheel (large error) leaves the
        # integral where it was, so there is nothing stored to throw the wheel forward on release.
        if abs(err) < max(ZONE, 0.5 * abs(target)):
            state['i'] = max(-I_MAX, min(I_MAX, state['i'] + KI * err * dt))
        ff = (target / FREE_SPEED) * (12.0 / volts) + (FRICTION if target > 0 else -FRICTION if target < 0 else 0.0)
        return ff + KP * err + state['i']

    hub.motors[CH].set_mode(rhsp.MotorMode.CONSTANT_POWER)
    hub.motors[CH].set_power(0)
    hub.motors[CH].enable()
    rows = run(hub, 'host', step)
    hub.motors[CH].set_power(0)
    report('host loop', rows)
    free = [r[1] for r in rows if r[2] < 1500 and r[0] > 1.0]
    if free:
        print(f'             host loop free-running speed: mean {sum(free) / len(free):.0f} of {TARGET}')
finally:
    for ch in range(4):
        try:
            hub.motors[ch].set_power(0)
        except Exception:
            pass
    hub.fail_safe()
    hub.__exit__(None, None, None)
