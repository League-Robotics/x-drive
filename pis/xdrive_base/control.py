"""Pose estimate and motion control for the X-drive. Pure logic: no ROS, no
hub, so it runs in tests on any machine.

Frames (REP-103): base_link is the robot's centre of rotation, x forward,
y left, yaw counter-clockwise. odom is where base_link was when tracking was
last reset. Units: metres, radians, seconds; wheels in encoder counts/s.

How motion is controlled: every command becomes a REFERENCE pose that moves
(at the commanded body velocity, or along a speed-limited path to a goal).
The wheels get the reference's velocity as feed-forward plus a proportional
pull of the measured pose (OTOS) toward the reference. So a velocity command
is tracked exactly on average, a stopped robot holds its place and heading,
and a goal is reached at the speed asked for.
"""
import math
from dataclasses import dataclass, field


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


@dataclass
class Config:
    # OTOS in base_link: position (m) and the direction of its x axis (rad).
    mount_x: float = 0.1369
    mount_y: float = 0.1624
    mount_yaw: float = math.radians(44.0)
    # Wheel speed (counts/s) per unit body velocity, measured 2026-11-29.
    k_fwd: float = 1315.0          # per m/s forward
    k_strafe: float = 1385.0       # per m/s sideways
    k_rot: float = 473.0           # per rad/s
    signs: tuple = (1, -1, 1, -1)  # hub ports 0..3 = fl, fr, rl, rr
    max_wheel: float = 1500.0
    # Limits.
    v_max: float = 0.40
    w_max: float = 1.5
    a_lin: float = 0.5
    a_ang: float = 2.5
    # Pull toward the reference.
    kp_pos: float = 2.0            # (m/s) per m
    kp_yaw: float = 3.0            # (rad/s) per rad
    lead_pos: float = 0.10         # the reference never gets further ahead than this
    lead_yaw: float = 0.30
    dead_pos: float = 0.003        # no correction inside these, robot at rest
    dead_yaw: float = math.radians(0.3)
    goal_tol_pos: float = 0.01
    goal_tol_yaw: float = math.radians(1.0)
    hold: bool = True              # hold position and heading when not commanded
    ki_pos: float = 2.0            # 1/s^2; integral pull, only while the reference is at rest:
    ki_yaw: float = 3.0            # the wheels do not start on a small command (stiction)
    i_max_pos: float = 0.08        # m/s the integral may add
    i_max_yaw: float = 0.4         # rad/s
    ref_delay: float = 0.16        # s the wheels lag a command; the robot is compared with the
                                   # reference this long ago, so that lag is not chased as error


class Estimator:
    """base_link pose and body velocity from OTOS samples."""

    def __init__(self, cfg):
        self.cfg = cfg
        self._h_last = None
        self.th = 0.0
        self.th_dropped = 0.0          # OTOS heading creep ignored while still
        self.x = self.y = 0.0
        self.vx = self.vy = self.wz = 0.0

    def update(self, sample, still=False):
        """still: the wheels are stopped and the hub's gyro says the robot is
        not turning. The OTOS gyro creeps a little at rest (0.2 degrees in
        10 minutes, 2026-11-30) and the hub IMU does not, so heading changes
        the OTOS reports while still are dropped."""
        c = self.cfg
        xs, ys, h, vxs, vys, wz = sample
        if self._h_last is None:
            self._h_last = h
        if still:
            self.th_dropped += wrap(h - self._h_last)
            wz = 0.0
        else:
            self.th += wrap(h - self._h_last)
        self._h_last = h
        px, py = rot(xs, ys, c.mount_yaw)                 # sensor, in odom, less its start
        mx, my = rot(c.mount_x, c.mount_y, self.th)
        self.x, self.y = c.mount_x + px - mx, c.mount_y + py - my
        vx, vy = rot(vxs, vys, c.mount_yaw)               # sensor velocity in odom
        vx, vy = vx + wz * my, vy - wz * mx               # less the swing about the centre
        self.vx, self.vy = rot(vx, vy, -self.th)          # body frame
        self.wz = wz
        return self.x, self.y, self.th


@dataclass
class Goal:
    x: float
    y: float
    yaw: float
    v: float
    w: float
    speed: float = 0.0             # along the path, now
    spin: float = 0.0


@dataclass
class Controller:
    cfg: Config
    ref: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    sp: list = field(default_factory=lambda: [0.0, 0.0, 0.0])     # body velocity of the reference
    goal: Goal = None
    state: str = 'idle'            # idle, velocity, goal, reached
    err: tuple = (0.0, 0.0, 0.0)
    past: list = field(default_factory=list)                     # recent references, oldest first
    integ: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # odom x, y and yaw

    def reset(self, pose):
        self.ref = list(pose)
        self.past = []
        self.integ = [0.0, 0.0, 0.0]
        self.sp = [0.0, 0.0, 0.0]
        self.goal = None
        self.state = 'idle'

    def set_goal(self, x, y, yaw, v=None, w=None):
        c = self.cfg
        self.goal = Goal(x, y, yaw, min(v or c.v_max, c.v_max), min(w or c.w_max, c.w_max),
                         speed=math.hypot(self.sp[0], self.sp[1]), spin=abs(self.sp[2]))
        self.state = 'goal'

    def step(self, dt, pose, twist=None, scale=1.0):
        """One tick. twist: commanded body velocity or None. scale: 0..1 from
        the obstacle guard, limits translation of the reference. Returns body
        velocity (vx, vy, wz) to send to the wheels."""
        c = self.cfg
        x, y, th = pose
        if twist is not None and any(abs(v) > 1e-4 for v in twist):
            self.goal = None
            self.state = 'velocity'
        if self.goal is not None:
            self._advance_goal(dt, scale)
        else:
            tw = twist or (0.0, 0.0, 0.0)
            want = (max(-c.v_max, min(c.v_max, tw[0])) * scale,
                    max(-c.v_max, min(c.v_max, tw[1])) * scale,
                    max(-c.w_max, min(c.w_max, tw[2])))
            lim = (c.a_lin * dt, c.a_lin * dt, c.a_ang * dt)
            self.sp = [s + max(-l, min(l, w - s)) for s, w, l in zip(self.sp, want, lim)]
            dx, dy = rot(self.sp[0], self.sp[1], self.ref[2])
            self.ref[0] += dx * dt
            self.ref[1] += dy * dt
            self.ref[2] += self.sp[2] * dt
            if self.state == 'velocity' and not any(abs(s) > 1e-4 for s in self.sp):
                self.state = 'idle'
        # Keep the reference within reach of the robot.
        ex, ey = self.ref[0] - x, self.ref[1] - y
        d = math.hypot(ex, ey)
        if d > c.lead_pos:
            sx, sy = x + ex * c.lead_pos / d - self.ref[0], y + ey * c.lead_pos / d - self.ref[1]
            self.ref[0] += sx
            self.ref[1] += sy
            self.past = [[p[0] + sx, p[1] + sy, p[2]] for p in self.past]
        eth = self.ref[2] - th
        if abs(eth) > c.lead_yaw:
            st = th + math.copysign(c.lead_yaw, eth) - self.ref[2]
            self.ref[2] += st
            self.past = [[p[0], p[1], p[2] + st] for p in self.past]
        # The robot is compared with where the reference was ref_delay ago.
        self.past.append(list(self.ref))
        keep = int(round(c.ref_delay / dt)) + 1
        del self.past[:-keep]
        was = self.past[0]
        ex, ey, eth = was[0] - x, was[1] - y, was[2] - th
        self.err = (ex, ey, eth)
        moving = any(abs(s) > 1e-4 for s in self.sp)
        if moving:
            self.integ = [0.0, 0.0, 0.0]
        else:
            if not c.hold:
                self.ref = [x, y, th]
                return 0.0, 0.0, 0.0
            if math.hypot(ex, ey) < c.dead_pos and abs(eth) < c.dead_yaw:
                self.integ = [0.0, 0.0, 0.0]
                return 0.0, 0.0, 0.0
            lp, ly = c.i_max_pos / c.ki_pos, c.i_max_yaw / c.ki_yaw
            self.integ = [max(-lp, min(lp, self.integ[0] + ex * dt)),
                          max(-lp, min(lp, self.integ[1] + ey * dt)),
                          max(-ly, min(ly, self.integ[2] + eth * dt))]
        ix, iy = rot(self.integ[0], self.integ[1], -th)
        bx, by = rot(ex, ey, -th)                           # error in the body frame
        fx, fy = rot(self.sp[0], self.sp[1], self.ref[2] - th)
        return (fx + c.kp_pos * bx + c.ki_pos * ix, fy + c.kp_pos * by + c.ki_pos * iy,
                self.sp[2] + c.kp_yaw * eth + c.ki_yaw * self.integ[2])

    def _advance_goal(self, dt, scale):
        c, g = self.cfg, self.goal
        dx, dy = g.x - self.ref[0], g.y - self.ref[1]
        dist = math.hypot(dx, dy)
        want = min(g.v * scale, math.sqrt(2 * c.a_lin * dist))
        g.speed += max(-c.a_lin * dt, min(c.a_lin * dt, want - g.speed))
        step = min(g.speed * dt, dist)
        vx = vy = 0.0
        if dist > 1e-6:
            self.ref[0] += dx / dist * step
            self.ref[1] += dy / dist * step
            vx, vy = dx / dist * step / dt, dy / dist * step / dt
        dyaw = g.yaw - self.ref[2]            # not wrapped: a goal may be several turns away
        want = min(g.w, math.sqrt(2 * c.a_ang * abs(dyaw)))
        g.spin += max(-c.a_ang * dt, min(c.a_ang * dt, want - g.spin))
        turn = math.copysign(min(g.spin * dt, abs(dyaw)), dyaw)
        self.ref[2] += turn
        bx, by = rot(vx, vy, -self.ref[2])
        self.sp = [bx, by, turn / dt]
        if dist - step < 1e-4 and abs(dyaw - turn) < 1e-4:
            self.sp = [0.0, 0.0, 0.0]

    def goal_reached(self, pose):
        c, g = self.cfg, self.goal
        if g is None:
            return False
        ok = (math.hypot(g.x - pose[0], g.y - pose[1]) < c.goal_tol_pos
              and abs(g.yaw - pose[2]) < c.goal_tol_yaw
              and not any(abs(s) > 1e-4 for s in self.sp))
        if ok:
            self.ref = [g.x, g.y, g.yaw]
            self.goal = None
            self.state = 'reached'
        return ok


def wheels(cfg, vx, vy, wz):
    """Hub port velocities (counts/s) for a body velocity. Scaled down
    together if any wheel would pass max_wheel."""
    f = cfg.k_fwd * vx
    s = -cfg.k_strafe * vy                    # the mix's strafe is to the right
    r = -cfg.k_rot * wz                       # all ports positive turns clockwise
    t = [f + s, f - s, f - s, f + s]
    out = [r + cfg.signs[i] * t[i] for i in range(4)]
    peak = max(abs(o) for o in out)
    if peak > cfg.max_wheel:
        out = [o * cfg.max_wheel / peak for o in out]
    return out


class ImuCheck:
    """Compares the OTOS heading with the hub IMU's. Both are gyros that
    start from zero, so only how their difference CHANGES means anything."""

    def __init__(self, bno_scale=1.0 / 0.992, window=20.0):
        self.bno_scale = bno_scale
        self.window = window
        self._bno_last = None
        self.bno = 0.0                 # unwrapped, scale-corrected
        self.hist = []                 # (t, otos - bno)
        self.diff = 0.0
        self.rate = 0.0                # rad/s the two are drifting apart
        self._base = None

    def update(self, t, th_otos, bno_yaw):
        if self._bno_last is None:
            self._bno_last = bno_yaw
        self.bno += wrap(bno_yaw - self._bno_last) * self.bno_scale
        self._bno_last = bno_yaw
        d = th_otos - self.bno
        if self._base is None:
            self._base = d
        self.diff = d - self._base
        self.hist.append((t, self.diff))
        while self.hist and t - self.hist[0][0] > self.window:
            self.hist.pop(0)
        if len(self.hist) > 10 and t - self.hist[0][0] > 2.0:
            self.rate = (self.hist[-1][1] - self.hist[0][1]) / (t - self.hist[0][0])
        return self.diff, self.rate


def guard_scale(ranges, angle_min, angle_inc, laser_yaw, vx, vy,
                stop=0.50, slow=0.90, cone=math.radians(40), self_range=0.30):
    """0..1 limit on translation from a laser scan: 0 when something is within
    `stop` metres of the lidar in the direction of travel (inside +-cone), 1
    beyond `slow`. laser_yaw is the scan's zero direction in base_link."""
    if math.hypot(vx, vy) < 1e-3:
        return 1.0
    d = math.atan2(vy, vx)
    nearest = float('inf')
    for i, r in enumerate(ranges):
        if not (r == r) or r < self_range or r == float('inf'):
            continue
        if abs(wrap(angle_min + i * angle_inc + laser_yaw - d)) <= cone and r < nearest:
            nearest = r
    if nearest <= stop:
        return 0.0
    return min(1.0, (nearest - stop) / (slow - stop))


class StuckDetector:
    """True when the wheels have been asked to move the robot for `secs` and
    it has not moved: wheels spinning without grip, or pushing on something.
    (2026-11-30: two diagonal wheels spun for 35 s with the robot still.)"""

    def __init__(self, secs=2.5, min_cmd=0.06, min_turn_cmd=0.25, min_move=0.012, min_turn=math.radians(2.0)):
        self.secs, self.min_cmd, self.min_turn_cmd = secs, min_cmd, min_turn_cmd
        self.min_move, self.min_turn = min_move, min_turn
        self.hist = []                 # (t, x, y, th) while being driven

    def update(self, t, pose, u):
        driven = math.hypot(u[0], u[1]) > self.min_cmd or abs(u[2]) > self.min_turn_cmd
        if not driven:
            self.hist = []
            return False
        self.hist.append((t, pose[0], pose[1], pose[2]))
        while len(self.hist) > 1 and t - self.hist[1][0] >= self.secs:
            self.hist.pop(0)
        t0, x0, y0, th0 = self.hist[0]
        if t - t0 < self.secs:
            return False
        stuck = (math.hypot(pose[0] - x0, pose[1] - y0) < self.min_move
                 and abs(pose[2] - th0) < self.min_turn)
        if stuck:
            self.hist = []
        return stuck


class SlipDetector:
    """True when two or more wheels have been turning much faster than the
    robot's own measured motion calls for, for `secs`: they are spinning
    without grip. On an uneven floor the rigid frame can rest on one diagonal
    pair of wheels and the other pair spins (2026-11-30: 620 commanded, 700 to
    840 measured, robot still).

    measured: wheel speeds from the encoders. expected: what the wheels would
    be doing for the body velocity the odometry reports, wheels(cfg, vx, vy, wz).
    """

    def __init__(self, secs=0.6, excess=200.0, wheels_needed=2):
        self.secs, self.excess, self.wheels_needed = secs, excess, wheels_needed
        self.since = None

    def update(self, t, measured, expected):
        slipping = sum(1 for m, e in zip(measured, expected) if abs(m) - abs(e) > self.excess)
        if slipping < self.wheels_needed:
            self.since = None
            return False
        if self.since is None:
            self.since = t
        if t - self.since < self.secs:
            return False
        self.since = None
        return True


class TractionSeeker:
    """Turn the robot, while it is being driven, to a heading at which all four wheels bear.

    The frame is rigid and the floor is not flat: where the floor is warped under the wheels the
    robot stands on one diagonal pair and one more wheel. The two wheels of a diagonal pair roll
    along the same line, so with one pair light the robot can only push along the other pair's
    line: asked to go any other way it goes slowly and sideways, or the light pair just spins.
    How warped the floor is under the wheels goes as sin 2(heading - h0): at h0 and every quarter
    turn from it all four bear. So a good heading is never more than 45 degrees away, and turning
    toward it shows at once in the wheels.

    Measured here as d = (fl + rr) - (fr + rl) of how much faster each wheel turns than the
    robot's own motion (from the odometry) calls for: large either way means one pair is spinning.
    That alone is not enough: speeding up, the wheels lead the measured motion and d passes
    `on` 15 to 30 % of the time with nothing wrong (laps of 2026-12-02). So it also needs the
    robot to be making under 60 % of the speed asked for (`speed`: measured / asked).
    When both hold for `secs`, update() returns a turn rate to use in place of the commanded one;
    it flips direction once if d grows instead of shrinking; when |d| falls under `off` it holds
    the heading (returns 0) for `hold` seconds so whoever is steering does not turn straight back.
    Returns None when it has nothing to say.
    """

    def __init__(self, on=300.0, off=120.0, secs=0.3, w=0.7, hold=1.5, tau=0.2):
        self.on, self.off, self.secs, self.w, self.hold, self.tau = on, off, secs, w, hold, tau
        self.enabled = True
        self.d = 0.0
        self.dir = 1.0
        self.count = self.failed = 0
        self.reset()

    def reset(self):
        self.active, self.since, self.hold_until, self.cool_until = False, None, 0.0, 0.0
        self.flipped, self.turned, self.start_mag, self.t_start = False, 0.0, 0.0, 0.0
        self.good = 0.0

    def update(self, t, dt, measured, expected, driven, speed=0.0):
        ex = [abs(m) - abs(e) for m, e in zip(measured, expected)]
        d = (ex[0] + ex[3]) - (ex[1] + ex[2])
        self.d += (d - self.d) * min(1.0, dt / self.tau)
        mag = abs(self.d)
        if not driven or not self.enabled:
            self.reset()
            return None
        if not self.active:
            if t < self.hold_until:
                return 0.0
            if mag > self.on and speed < 0.6 and t >= self.cool_until:
                self.since = self.since if self.since is not None else t
                if t - self.since >= self.secs:
                    self.active, self.flipped, self.turned = True, False, 0.0
                    self.start_mag, self.t_start = mag, t
            else:
                self.since = None
            if not self.active:
                return None
        self.good = self.good + dt if speed > 0.8 else 0.0
        if mag < self.off or self.good > 0.3:           # the pair has grip again, or the robot is moving as asked
            self.active, self.since = False, None
            self.hold_until = t + self.hold
            self.count += 1
            return 0.0
        self.turned += self.w * dt
        if not self.flipped and t - self.t_start > 0.6 and mag > 1.2 * self.start_mag:
            self.dir, self.flipped, self.turned = -self.dir, True, 0.0
        if self.turned > math.radians(100.0):          # a good heading is within 45: this is not that
            self.active, self.since = False, None
            self.cool_until = t + 3.0
            self.failed += 1
            return None
        return self.dir * self.w


class Recovery:
    """What to do when a goal stops making progress (wheels slipping, or
    driven without moving): turn in place a little, which moves the wheels
    off the high spots they were bridging, carry on to the same place with
    the new heading, and only then turn to the heading that was asked for.
    Each new stall on the way turns a bit further; after `tries` it gives up.

    start() and next() return the next goal as (x, y, yaw, v, w), or None.
    """

    def __init__(self, turn=math.radians(30.0), tries=4, w=0.8):
        self.turn, self.tries, self.w = turn, tries, w
        self.reset()

    def reset(self):
        self.final, self.phase, self.n = None, None, 0

    @property
    def active(self):
        return self.phase is not None

    def start(self, goal, pose):
        if self.final is None:
            self.final = (goal.x, goal.y, goal.yaw, goal.v, goal.w)
        self.n += 1
        if self.n > self.tries:
            return None
        self.phase = 'turn'
        return (pose[0], pose[1], pose[2] + self.turn, self.final[3], self.w)

    def next(self, pose):
        """The current step was reached."""
        if self.phase == 'turn':
            self.phase = 'go'
            return (self.final[0], self.final[1], pose[2], self.final[3], self.final[4])
        if self.phase == 'go':
            self.phase = 'final'
            return self.final
        self.reset()
        return None


class WheelLoop:
    """Speed loop for one wheel, run by the node: feed-forward from a measured
    motor model plus a small proportional correction, and no integral (the
    WPILib recipe: SimpleMotorFeedforward + P).

        volts = kS * sign(target) + kV * target + kA * target acceleration
                + kp * (target - measured)

    Why not the hub's own loop: its integral winds up. A wheel held for two
    seconds at 200 counts/s came back at 1000 to 1100 for up to 1.5 s with
    P 20, I 6, and still at 300 to 540 with feed-forward and I 1 to 2
    (firmware 1.8.2); and its feed-forward has no friction term, so small
    commands do nothing until the integral builds. With no integral there is
    nothing to wind up, and friction is in the feed-forward.

    The model is from pis/tools/wheel_sysid.py on the floor, 2026-11-30 (all
    four wheels within 2 %): kS 0.87 V, kV 3.97 mV per count/s, kA 0.160 mV
    per count/s^2 (time constant 40 ms). That run TURNS IN PLACE. Translating
    takes twice the friction voltage (1.5 to 2.0 V, from the applied volts and
    measured speeds of a tracking run with only the turning figure, when the
    wheels ran at half their commanded speed), hence kS_translating and `share`. kp: at 25 Hz one volt moves the speed
    158 counts/s in a tick, and with a tick or two of delay the loop gain
    kp * 158 must stay well under 1; 0.3 is used. The proportional term is
    also all that a held wheel can add (0.38 V at 200 counts/s), so on release
    it runs about a third fast for a tick or two. (Earlier attempts without the model:
    gain 1.9 hunted, 5.6 thrashed, and a feed-forward taken from a wheel in
    the air could not move the robot.)

    Speeds in encoder counts/s; returns power -1..1.
    """
    kS = 0.87                # V: friction with the robot turning in place (each wheel rolls in its own plane)
    kS_translating = 1.75    # V: driving straight or sideways, every wheel is also dragged across its rollers
    breakaway = 1.35         # times more to start a wheel that is at rest (2.4 to 2.5 V seen without motion)
    at_rest = 15.0           # counts/s
    kV = 3.97e-3             # V per count/s
    kA = 0.160e-3            # V per count/s^2
    kp = 0.3 / 158.0         # V per count/s of error
    ramp = 30.0              # counts/s over which the friction term comes in (no buzz around zero)
    a_max = 4000.0           # counts/s^2: cap on the acceleration term

    def __init__(self):
        self.last = 0.0

    def reset(self):
        self.last = 0.0

    def step(self, target, measured, dt, volts=12.0, share=0.0):
        """share: how much of this wheel's commanded speed comes from the robot translating
        (0 = turning in place, 1 = driving straight or sideways); see friction_share()."""
        acc = max(-self.a_max, min(self.a_max, (target - self.last) / dt)) if dt > 0 else 0.0
        self.last = target
        if target == 0:
            return 0.0                       # the hub brakes the motor at zero power
        ks = self.kS + (self.kS_translating - self.kS) * max(0.0, min(1.0, share))
        if abs(measured) < self.at_rest:
            ks *= self.breakaway             # not turning yet: it takes more to start than to keep going
        v = (ks * max(-1.0, min(1.0, target / self.ramp)) + self.kV * target + self.kA * acc
             + self.kp * (target - measured))
        return max(-1.0, min(1.0, v / max(volts, 9.0)))


def friction_share(cfg, vx, vy, wz):
    """For each wheel, the part of its commanded speed that is the robot translating."""
    wt, wr = wheels(cfg, vx, vy, 0.0), wheels(cfg, 0.0, 0.0, wz)
    return [abs(a) / (abs(a) + abs(b)) if abs(a) + abs(b) > 1e-6 else 0.0 for a, b in zip(wt, wr)]


class LiftDetector:
    """Notices the robot being picked up and estimates how far up or down it
    was moved (floor <-> workbench), from the hub IMU alone.

    Handling starts on a clear sign that a hand has the robot: a vertical
    acceleration, a change of tilt, or a roll/pitch rate that driving on a
    flat floor does not produce. It ends when the IMU has been quiet for
    `settle` seconds. The height change is the double integral of the
    vertical acceleration over the episode (with a second of history from
    before the trigger), corrected so that the vertical speed is zero at the
    end, as it must be for a robot that was at rest before and after.

    update() returns None, or once per episode a dict:
      dz      height change, m (+ up)        peak   largest excursion, m
      secs    how long it was handled        moved  True if it left its surface
    Accuracy is rough (tens of cm): enough to tell bench from floor, not to
    measure the bench.
    """
    a_start = 1.5        # m/s^2 vertical, for `a_count` samples in a row
    a_count = 3
    tilt_start = 8.0     # degrees away from the resting tilt
    rate_start = 30.0    # deg/s roll or pitch
    a_quiet, rate_quiet, settle = 0.5, 2.0, 1.5
    history = 1.0        # s of samples kept from before the trigger
    moved_m = 0.12       # an excursion over this means it left the surface

    def __init__(self):
        self.handled = False
        self.buf = []            # (t, vertical acceleration) while idle: the last `history` seconds
        self.ep = []             # the same, for the current episode
        self.rest_tilt = None
        self.hits = 0
        self.quiet_since = None
        self.height = 0.0        # running estimate of the surface's height above where it started
        self.count = 0
        self.last = None

    @staticmethod
    def vertical(accel, lin):
        g = [a - b for a, b in zip(accel, lin)]
        n = math.sqrt(sum(c * c for c in g)) or 1.0
        return sum(l * c for l, c in zip(lin, g)) / n

    def update(self, t, accel, lin, gyro, tilt):
        az = self.vertical(accel, lin)
        rate = max(abs(gyro[0]), abs(gyro[1]))
        if not self.handled:
            self.buf.append((t, az))
            while self.buf and t - self.buf[0][0] > self.history:
                self.buf.pop(0)
            if self.rest_tilt is None:
                self.rest_tilt = tilt
            self.hits = self.hits + 1 if abs(az) > self.a_start else 0
            if (self.hits >= self.a_count or abs(tilt - self.rest_tilt) > self.tilt_start
                    or rate > self.rate_start):
                self.handled, self.ep, self.buf, self.quiet_since, self.hits = True, list(self.buf), [], None, 0
            elif abs(az) < self.a_quiet and rate < self.rate_quiet:
                self.rest_tilt += 0.05 * (tilt - self.rest_tilt)     # follow slow changes at rest
            return None
        self.ep.append((t, az))
        quiet = abs(az) < self.a_quiet and rate < self.rate_quiet and max(abs(g) for g in gyro) < self.rate_quiet
        self.quiet_since = (self.quiet_since or t) if quiet else None
        if self.quiet_since is None or t - self.quiet_since < self.settle:
            return None
        # Set down. Integrate, forcing the vertical speed to end at zero.
        ep = [e for e in self.ep if e[0] <= self.quiet_since + 0.2]
        span = ep[-1][0] - ep[0][0]
        v = 0.0
        for (t0, a0), (t1, a1) in zip(ep, ep[1:]):
            v += 0.5 * (a0 + a1) * (t1 - t0)
        bias = v / span if span > 0 else 0.0
        v = z = peak = 0.0
        for (t0, a0), (t1, a1) in zip(ep, ep[1:]):
            dt = t1 - t0
            v1 = v + (0.5 * (a0 + a1) - bias) * dt
            z += 0.5 * (v + v1) * dt
            v = v1
            peak = max(peak, abs(z))
        moved = peak > self.moved_m
        if moved:
            self.height += z
            if abs(self.height) < 0.25:
                self.height = 0.0           # back where it started, within what this can tell
        self.count += 1
        self.last = dict(dz=round(z, 2), peak=round(peak, 2), secs=round(span, 1), moved=moved)
        self.handled, self.ep, self.rest_tilt, self.quiet_since = False, [], tilt, None
        return self.last

