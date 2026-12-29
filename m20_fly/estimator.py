"""Where is the drone now? Combines tag fixes, ground motion and the sticks we sent.

Pictures arrive late. The filter therefore stays at the capture time of the last picture,
and state() plays the sticks sent since then forward to now. How the drone answers its
sticks comes from control.toml, as in control.py.

Each of x, y, z and heading has its own small Kalman filter for position, speed and
drift: speed the sticks don't explain, such as wind.
"""
import math
import threading
from collections import deque

import numpy as np

from m20_sim.protocol import CENTER

from .control import Config, wrap
from .types import Controls, PoseFix, State

STEP = 0.02
KEEP = 20.0             # seconds of sticks kept; longer than any video gap in the capture
FIX_NOISE = 0.02        # metres added to a fix's own error, for tilt and lens errors
HEADING_NOISE = math.radians(1.5)
FLOW_NOISE = 0.10       # m/s between pictures 1/13 s apart; tilting looks like moving
FLOW_EVERY = 1 / 13     # pictures closer together than this give a rougher speed
FLOW_SHORTEST = 0.03    # seconds; closer ones arrived bunched up, so their times are wrong
FLOW_TURN_NOISE = math.radians(4)       # per second
SIGMAS = 5.0            # a fix further off than this, and than NEAR, is not believed
NEAR = 0.3              # metres
DISBELIEVED = 5         # after this many in a row, the filter is wrong instead: start again
MAX_DRIFT = 0.6         # m/s
SLIDE_FOR = 0.25        # seconds. When motions are refused as too fast for this long, and agree with each other
AGREE = 0.6             # to within this many m/s, they are believed. On 2026-12-29 the drone slid over 1 m
AGREE_WITHIN = 0.4      # at 1.4 m/s while every motion was refused. Leaning looks as fast, but is over sooner.
                        # A gap longer than AGREE_WITHIN seconds between two of them starts the count again
AGREED_NOISE = 0.15     # m/s


class _Axis:
    """Position, speed and drift along one axis."""

    def __init__(self, tau, speed_noise, drift_noise):
        self.tau, self.speed_noise, self.drift_noise = tau, speed_noise, drift_noise
        self.reset(0.0, 1.0, 1.0, 0.3)

    def reset(self, position, *sigmas):
        self.x = np.array([position, 0.0, 0.0])
        self.P = np.diag(np.square(sigmas))

    def step(self, dt, asked):
        """`asked` is the speed the sticks ask for."""
        fade = math.exp(-dt / self.tau)
        F = np.array([[1, self.tau * (1 - fade), dt - self.tau * (1 - fade)],
                      [0, fade, 1 - fade], [0, 0, 1]])
        self.x = F @ self.x + asked * F[:, 2] * (1, 1, 0)
        self.P = F @ self.P @ F.T + np.diag(
            [0, self.speed_noise ** 2 * dt, self.drift_noise ** 2 * dt])

    def see(self, which, difference, noise):
        """Correct with a measurement of position (0) or speed (1), `difference` from ours."""
        gain = self.P[:, which] / (self.P[which, which] + noise ** 2)
        self.x = self.x + gain * difference
        self.P = self.P - np.outer(gain, self.P[which])
        self.x[2] = max(-MAX_DRIFT, min(MAX_DRIFT, self.x[2]))


class Estimator:
    """Safe to use from several threads."""

    def __init__(self, config=None):
        c = self.config = config or Config.load()
        self._axes = (_Axis(c.roll.tau, 0.25, 0.06), _Axis(c.roll.tau, 0.25, 0.06),
                      _Axis(c.throttle.tau, 0.25, 0.02), _Axis(c.yaw.tau, math.radians(20), 0.0))
        self._sent = deque()            # (time, Controls)
        self._time = self._used = None  # the filter's time, and when a fix was last used
        self._disbelieved = 0
        self._refused = []              # (start, end, vx, vy) of the latest motions, all too fast to believe
        self._lock = threading.Lock()

    @property
    def drift(self):
        """Speed over the ground (x, y) that the sticks don't explain."""
        with self._lock:
            return (float(self._axes[0].x[2]), float(self._axes[1].x[2])) if self._time else (0.0, 0.0)

    def sent(self, time, controls: Controls):
        """Tell it about every set of sticks sent."""
        with self._lock:
            self._sent.append((time, controls))
            while self._sent[0][0] < time - KEEP:
                self._sent.popleft()

    def add_fix(self, fix: PoseFix, now):
        """Use a fix. Return False if it wasn't believed or came too late."""
        with self._lock:
            if self._time is None:
                self._restart(fix, now)
                return True
            if fix.time < self._time - 1e-9:
                return False
            self._advance(fix.time)
            noise = fix.error + FIX_NOISE
            place = fix.x, fix.y, fix.z
            off = [p - a.x[0] for p, a in zip(place, self._axes)]
            allowed = [max(NEAR, SIGMAS * math.sqrt(a.P[0, 0] + noise ** 2)) for a in self._axes[:3]]
            turn = self._axes[3]
            turned = wrap(fix.heading - turn.x[0])
            if (any(abs(o) > a for o, a in zip(off, allowed))
                    or abs(turned) > max(0.35, SIGMAS * math.sqrt(turn.P[0, 0] + HEADING_NOISE ** 2))):
                self._disbelieved += 1
                if self._disbelieved < DISBELIEVED:
                    return False
                self._restart(fix, now)
                return True
            for axis, o in zip(self._axes, off):
                axis.see(0, o, noise)
            turn.see(0, turned, HEADING_NOISE)
            self._used, self._disbelieved = now, 0
            return True

    def add_motion(self, motion):
        """Use the ground motion between two pictures."""
        with self._lock:
            if self._time is None or motion.end < self._time - 1e-9:
                return
            self._advance(motion.end)
            x, y, z, turn = self._axes
            dt = motion.end - motion.start
            if z.x[0] < 0.3 or dt < FLOW_SHORTEST:
                return                  # near the ground, height errors matter too much
            rough = max(1.0, FLOW_EVERY / dt)
            right, forward = (m * z.x[0] / dt for m in (motion.right, motion.forward))
            heading = turn.x[0] - motion.turned / 2
            s, k = math.sin(heading), math.cos(heading)
            seen = ((x, right * k + forward * s, FLOW_NOISE), (y, forward * k - right * s, FLOW_NOISE),
                    (z, motion.climb * z.x[0] / dt, 3 * FLOW_NOISE),
                    (turn, motion.turned / dt, FLOW_TURN_NOISE))
            off = [(axis, speed - axis.x[1], noise * rough) for axis, speed, noise in seen]
            wrong = [abs(o) > SIGMAS * math.hypot(noise, math.sqrt(axis.P[1, 1])) for axis, o, noise in off]
            before, self._refused = self._refused, []
            if any(wrong[2:]):
                return                  # one part wrong, so don't trust the rest
            if any(wrong):
                vx, vy = seen[0][1], seen[1][1]
                if before and motion.end - before[-1][1] > AGREE_WITHIN:
                    before = []
                while before and any(max(abs(vx - b[2]), abs(vy - b[3])) > AGREE for b in before):
                    before = before[1:]
                self._refused = [*before, (motion.start, motion.end, vx, vy)]
                if motion.end - self._refused[0][0] < SLIDE_FOR - 1e-6:
                    return
                self._refused = []
                for axis, speed in (x, vx), (y, vy):    # a real slide: start again from its speed
                    axis.x[1] = speed
                    axis.P[1, :] = axis.P[:, 1] = 0
                    axis.P[1, 1] = AGREED_NOISE ** 2
                off = off[2:]
            for axis, o, noise in off:
                axis.see(1, o, noise)

    def state(self, now):
        """The State at `now`, or None before the first fix."""
        with self._lock:
            if self._time is None:
                return None
            means = [a.x for a in self._axes]
            for dt, asked in self._steps(self._time, now, lambda: means[3][0]):
                means = [_glide(a.tau, x, dt, v) for a, x, v in zip(self._axes, means, asked)]
            (x, vx, _), (y, vy, _), (z, vz, _), (heading, *_) = (map(float, m) for m in means)
            return State(now, x, y, z, vx, vy, vz, wrap(heading), max(0.0, now - self._used))

    # -- inside, with the lock held --
    def _restart(self, fix, now):
        self._time = fix.time
        for axis, at in zip(self._axes, (fix.x, fix.y, fix.z)):
            axis.reset(at, fix.error + FIX_NOISE, 0.5, 0.3)
        self._axes[3].reset(fix.heading, HEADING_NOISE, 0.5, 0.0)
        self._used, self._disbelieved = now, 0

    def _advance(self, time):
        for dt, asked in self._steps(self._time, time, lambda: self._axes[3].x[0]):
            for axis, v in zip(self._axes, asked):
                axis.step(dt, v)
        self._time = max(self._time, time)

    def _steps(self, start, end, heading):
        """Yield (dt, speeds asked for in x, y, z and turning) from `start` to `end`."""
        count = math.ceil((end - start) / STEP - 1e-6)
        if count <= 0:
            return
        dt, c = (end - start) / count, self.config
        axes = c.roll, c.pitch, c.throttle, c.yaw
        names = "roll", "pitch", "throttle", "yaw"
        first = start - max(a.delay for a in axes) - STEP
        # Only the newest sticks matter, so look from the end.
        recent = []
        for item in reversed(self._sent):
            recent.append(item)
            if item[0] <= first:
                break
        recent.reverse()
        for i in range(count):
            when, asked = start + (i + 0.5) * dt, []
            for axis, name in zip(axes, names):
                units = 0
                for sent, controls in recent:
                    if sent > when - axis.delay:
                        break
                    units = getattr(controls, name) - CENTER
                asked.append(units * axis.gain)
            right, forward, up, turn = asked
            s, k = math.sin(heading()), math.cos(heading())
            yield dt, (right * k + forward * s, forward * k - right * s, up, turn)


def _glide(tau, x, dt, asked):
    fade, goal = math.exp(-dt / tau), asked + x[2]
    return (x[0] + goal * dt + (x[1] - goal) * tau * (1 - fade), goal + (x[1] - goal) * fade, x[2])
