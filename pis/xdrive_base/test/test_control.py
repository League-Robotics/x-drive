"""Controller against a simple simulated robot: wheels 10 % stronger than the
gains say, a first-order lag, and a steady sideways creep while turning."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from control import (Config, Controller, Estimator, ImuCheck, StuckDetector, guard_scale,  # noqa: E402
                     rot, wheels, wrap)

DT = 0.04


class Sim:
    def __init__(self, cfg):
        self.cfg, self.pose, self.v = cfg, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]

    def step(self, w):
        c = self.cfg                           # invert wheels(): ports -> body velocity
        r = sum(w) / 4.0
        t = [(w[i] - r) * c.signs[i] for i in range(4)]
        f, s = (t[0] + t[1] + t[2] + t[3]) / 4.0, (t[0] - t[1] - t[2] + t[3]) / 4.0
        cmd = [1.1 * f / c.k_fwd, -1.1 * s / c.k_strafe, -1.1 * r / c.k_rot]
        self.v = [v + (u - v) * 0.4 for v, u in zip(self.v, cmd)]
        dx, dy = rot(self.v[0], self.v[1], self.pose[2])
        self.pose[0] += (dx + 0.004 * self.v[2]) * DT
        self.pose[1] += dy * DT
        self.pose[2] += self.v[2] * DT


def run(ctl, sim, secs, twist=None):
    for _ in range(int(secs / DT)):
        u = ctl.step(DT, tuple(sim.pose), twist)
        ctl.goal_reached(tuple(sim.pose))
        sim.step(wheels(ctl.cfg, *u))


def test_goal_is_reached():
    cfg = Config(); ctl, sim = Controller(cfg), Sim(cfg)
    ctl.set_goal(0.5, -0.3, math.radians(90), v=0.2)
    run(ctl, sim, 8)
    assert ctl.state == 'reached', ctl.state
    assert math.hypot(sim.pose[0] - 0.5, sim.pose[1] + 0.3) < 0.012
    assert abs(wrap(sim.pose[2] - math.radians(90))) < math.radians(1.2)


def test_velocity_is_tracked_and_stops_held():
    cfg = Config(); ctl, sim = Controller(cfg), Sim(cfg)
    run(ctl, sim, 3, (0.2, 0.0, 0.0))
    assert abs(sim.v[0] - 0.2) < 0.01 and ctl.state == 'velocity'
    assert abs(sim.pose[0] - 0.2 * 3) < 0.09          # accel ramp costs a little distance
    run(ctl, sim, 2, None)
    assert ctl.state == 'idle' and abs(sim.v[0]) < 0.005
    sim.pose[1] += 0.05                               # a shove sideways is pushed back
    run(ctl, sim, 3, None)
    assert abs(sim.pose[1]) < 0.006


def test_spin_in_place_stays_put():
    cfg = Config(); ctl, sim = Controller(cfg), Sim(cfg)
    run(ctl, sim, 12, (0.0, 0.0, 1.0))
    assert math.hypot(sim.pose[0], sim.pose[1]) < 0.01


def test_guard_and_wheels_and_imu_check():
    ranges = [2.0] * 360
    ranges[180] = 0.4                                   # laser angle 0 at index 180; laser zero is to the rear
    inc = math.radians(1.0)
    assert guard_scale(ranges, -math.pi, inc, math.pi, -0.2, 0.0) == 0.0      # obstacle behind, backing up
    assert guard_scale(ranges, -math.pi, inc, math.pi, 0.2, 0.0) == 1.0       # driving away from it
    assert max(abs(w) for w in wheels(Config(), 5.0, 0.0, 0.0)) <= Config().max_wheel + 1e-6
    chk = ImuCheck(bno_scale=1.0)
    for i in range(500):
        d, r = chk.update(i * DT, 0.001 * i * DT, 0.0)
    assert abs(r - 0.001) < 1e-4


def test_estimator_mount_and_still():
    cfg = Config(); est = Estimator(cfg)
    assert max(abs(v) for v in est.update((0, 0, 0, 0, 0, 0))) < 1e-9
    # Robot turns 90 degrees in place: the sensor swings round the centre, the base does not move.
    m = (cfg.mount_x, cfg.mount_y)
    sx, sy = rot(*m, math.pi / 2)                       # sensor position in odom after the turn
    dx, dy = rot(sx - m[0], sy - m[1], -cfg.mount_yaw)   # as the OTOS reports it (its own start frame)
    x, y, th = est.update((dx, dy, math.pi / 2, 0, 0, 0))
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(th - math.pi / 2) < 1e-9
    # Creep while still is dropped; real turning afterwards is not.
    est.update((dx, dy, math.pi / 2 + 0.01, 0, 0, 0), still=True)
    assert abs(est.th - math.pi / 2) < 1e-9 and abs(est.th_dropped - 0.01) < 1e-9
    est.update((dx, dy, math.pi / 2 + 0.03, 0, 0, 0))
    assert abs(est.th - (math.pi / 2 + 0.02)) < 1e-9


def test_stuck_detector():
    d = StuckDetector(secs=2.5)
    assert not any(d.update(i * DT, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) for i in range(200))     # not driven
    d = StuckDetector(secs=2.5)
    assert not any(d.update(i * DT, (0.1 * i * DT, 0.0, 0.0), (0.1, 0.0, 0.0)) for i in range(200))  # moving
    d = StuckDetector(secs=2.5)
    hits = [i for i in range(200) if d.update(i * DT, (0.5, 0.0, 0.0), (0.2, 0.0, 0.0))]      # driven, still
    assert hits and abs(hits[0] * DT - 2.5) < 0.1
    d = StuckDetector(secs=2.5)
    assert not any(d.update(i * DT, (0.0, 0.0, 0.5 * i * DT), (0.0, 0.0, 0.5)) for i in range(200))  # turning


def test_wheel_loop_does_not_wind_up():
    """Against the measured motor model: reaches its speed, follows a ramp, and a wheel
    held still for 3 s comes back with only a brief, small overshoot (no integral to unwind)."""
    from control import WheelLoop
    loop, v, dt, volts = WheelLoop(), 0.0, 0.04, 11.6
    seen_delay = [0.0, 0.0]                 # the hub's speed reading is about a tick and a half old
    peak_after, fast = 0.0, []
    for k in range(int(12 / dt)):
        t = k * dt
        target = min(200.0, 400.0 * t)                    # ramp up over 0.5 s
        power = loop.step(target, seen_delay[0], dt, volts)
        if 4.0 <= t < 7.0:
            v = 0.0
        else:   # dv/dt = (V - kS - kV v) / kA, integrated over the tick
            drive = power * volts - ((loop.kS * (loop.breakaway if v < 1 else 1.0)) if power > 0 else 0.0)
            v_ss = max(0.0, drive) / loop.kV
            v += (v_ss - v) * (1 - math.exp(-dt * loop.kV / loop.kA))
        seen_delay = [seen_delay[1], v]
        if t >= 7.0:
            peak_after = max(peak_after, v)
            if v > 1.25 * 200:
                fast.append(t)
        if abs(t - 3.9) < dt / 2:
            assert abs(v - 200) < 10, v
    assert peak_after < 1.6 * 200, peak_after           # the hub's loop: 1.6x to 5x, for 0.5 to 1.5 s
    assert len(fast) <= 3, fast                           # and for 0.5 to 1.5 s
    assert abs(v - 200) < 10, v
    assert loop.step(0, 50, dt) == 0.0


def test_lift_detector_estimates_bench_height():
    """0.9 m up in 1.5 s (smooth), with a sensor bias; then a nudge that goes nowhere."""
    import math
    from control import LiftDetector
    d, dt, bias, events = LiftDetector(), 0.04, 0.08, []

    def feed(t, az, tilt=3.0, rate=0.0):
        e = d.update(t, (0.0, 0.0, 9.81 + az + bias), (0.0, 0.0, az + bias), (rate, 0.0, 0.0), tilt)
        if e:
            events.append(e)

    t = 0.0
    while t < 2.0:                                   # at rest
        feed(t, 0.0); t += dt
    assert not d.handled
    T, H = 1.5, 0.9                                  # z = H * (s - sin(2 pi s) / (2 pi)), s = time / T
    t0 = t
    while t - t0 < T:
        s = (t - t0) / T
        feed(t, H * 2 * math.pi * math.sin(2 * math.pi * s) / T ** 2, tilt=3.0 + 6 * math.sin(math.pi * s)); t += dt
    assert d.handled
    while t - t0 < T + 3.0:                          # set down, quiet
        feed(t, 0.0); t += dt
    assert len(events) == 1 and events[0]['moved'], events
    assert abs(events[0]['dz'] - H) < 0.2, events
    assert abs(d.height - H) < 0.2
    t0 = t                                           # a shove on the bench: tilts, goes nowhere
    while t - t0 < 0.6:
        feed(t, 0.0, tilt=3.0 + 12 * math.sin(math.pi * (t - t0) / 0.6), rate=40.0); t += dt
    while t - t0 < 3.5:
        feed(t, 0.0); t += dt
    assert len(events) == 2 and not events[1]['moved'], events
    assert abs(d.height - H) < 0.2


def test_slip_detector_and_recovery():
    from control import Goal, Recovery, SlipDetector
    d = SlipDetector()
    # driving normally: wheels a little ahead of the body while it speeds up
    assert not any(d.update(k * 0.04, [300, -300, 300, -300], [220, -220, 220, -220]) for k in range(50))
    # one diagonal pair spinning, robot still
    hits = [d.update(2 + k * 0.04, [700, 0, 0, -800], [0, 0, 0, 0]) for k in range(20)]
    assert hits.index(True) in (15, 16) and not any(hits[:15])
    # a single slipping wheel is not enough
    assert not any(d.update(4 + k * 0.04, [700, 0, 0, 0], [0, 0, 0, 0]) for k in range(40))

    r = Recovery(tries=2)
    goal = Goal(1.0, 0.5, 0.2, 0.2, 1.0)
    step = r.start(goal, (0.4, 0.1, 0.0))
    assert r.active and step[:2] == (0.4, 0.1) and abs(step[2] - math.radians(30)) < 1e-9     # turn where it stands
    step = r.next((0.4, 0.1, 0.52))
    assert step[:3] == (1.0, 0.5, 0.52)                         # on to the same place, keeping the new heading
    step = r.start(Goal(*step), (0.7, 0.3, 0.52))              # slips again on the way: turn further
    assert abs(step[2] - (0.52 + math.radians(30))) < 1e-9
    assert r.next((0.7, 0.3, 1.04))[:3] == (1.0, 0.5, 1.04)
    assert r.next((1.0, 0.5, 1.04)) == (1.0, 0.5, 0.2, 0.2, 1.0)   # there: now the heading that was asked for
    assert r.next((1.0, 0.5, 0.2)) is None and not r.active
    r.start(goal, (0, 0, 0)); r.start(goal, (0, 0, 0))
    assert r.start(goal, (0, 0, 0)) is None                    # out of tries



def test_traction_seeker_turns_until_grip_and_holds():
    from control import TractionSeeker
    sk = TractionSeeker()
    t, out = 0.0, []
    # fl and rr spin 600 counts/s faster than the motion calls for; the robot makes a third of the speed asked
    for i in range(40):
        t += 0.04
        out.append(sk.update(t, 0.04, [900, 20, 20, 900], [300, 20, 20, 300], True, 0.3))
    assert out[0] is None and sk.active and out[-1] == sk.w
    # grip comes back
    for i in range(10):
        t += 0.04
        r = sk.update(t, 0.04, [310, 20, 20, 310], [300, 20, 20, 300], True, 0.9)
    assert not sk.active and r == 0.0 and sk.count == 1
    # speeding up with nothing wrong: wheels lead, but the robot is making its speed
    sk.reset()
    for i in range(40):
        t += 0.04
        assert sk.update(t + 5, 0.04, [900, 20, 20, 900], [300, 20, 20, 300], True, 0.9) is None
