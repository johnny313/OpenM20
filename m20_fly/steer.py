"""Work out where the drone is between tags, and steer it to a target.

`Position` turns tag fixes and the sticks we sent into a `State`. `Steer` turns a `State`
and a target into `Controls`. They only meet through types.py, so either can be replaced
(PLAN.md phases 2A and 2B); tests/test_steer.py holds the tests a replacement must pass.
"""
import math
from collections import deque

import numpy as np

from .types import Controls, State

CENTRE = 128
SPEED = 3 / 127         # m/s per stick unit; the simulator's, invented. `measure` finds the real one
LAG = 0.4               # seconds for the speed to build up
DELAY = 0.0             # seconds before the video shows any answer to the sticks
YAW_SPEED = math.radians(1.05)      # rad/s per stick unit, measured on the real M20
YAW_LAG = 0.35
STEP = 0.02


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def to_ground(forward, right, heading):
    """Turn a (forward, right) vector into ground (x, y). Also takes arrays."""
    s, c = np.sin(heading), np.cos(heading)
    return forward * s + right * c, forward * c - right * s


class Position:
    """A Kalman filter for position and drift. Drift is whatever speed the sticks don't
    explain, such as wind; between tags it is assumed to stay as it was."""

    NOISE = 0.03            # metres, the least error a fix is given
    WANDER = 0.02 ** 2      # how fast position and drift may change by themselves

    def __init__(self, speed=SPEED, lag=LAG, delay=DELAY):
        self.speed, self.lag, self.delay = speed, lag, delay
        self._time, self._controls, self._waiting = None, Controls(), deque()
        self._pushed = np.zeros(2)          # speed the sticks cause, m/s on the ground
        self._turning, self._known = 0.0, False
        self._place, self._drift = np.zeros(2), np.zeros(2)
        self._heading = self._z = 0.0
        self._spread = np.zeros((2, 2))
        self._fix_time, self._past = float("-inf"), deque(maxlen=200)

    def sent(self, controls, now):
        """Call often, with the sticks being sent from `now` on."""
        self._advance(now)
        self._waiting.append((now + self.delay, controls))

    def fix(self, f):
        """Use a PoseFix. It may be older than the last call to sent()."""
        if f.time <= self._fix_time:
            return
        self._fix_time = f.time
        seen, noise = np.array([f.x, f.y]), max(f.error, self.NOISE) ** 2
        if not self._known:
            self._known, self._place, self._heading, self._z = True, seen, f.heading, f.z
            self._spread = np.diag([noise, 0.3 ** 2])
            self._past.clear()
            return
        then = next((p for p in reversed(self._past) if p[0] <= f.time), None)
        place, heading = then[1:] if then else (self._place, self._heading)
        gain = self._spread[0] / (self._spread[0, 0] + noise)
        wrong, turned = seen - place, 0.3 * wrap(f.heading - heading)
        self._place = self._place + gain[0] * wrong
        self._drift = self._drift + gain[1] * wrong
        self._spread = self._spread - np.outer(gain, self._spread[0])
        self._heading = wrap(self._heading + turned)
        self._z += 0.3 * (f.z - self._z)
        self._past = deque(((t, p + gain[0] * wrong, wrap(h + turned)) for t, p, h in self._past),
                           maxlen=self._past.maxlen)

    def state(self, now):
        """The State at `now`, or None before the first fix."""
        self._advance(now)
        if not self._known:
            return None
        speed = self._pushed + self._drift
        return State(now, *map(float, self._place), float(self._z), *map(float, speed), 0.0,
                     float(self._heading), now - self._fix_time)

    def _advance(self, now):
        if self._time is None:
            self._time = now
        while (dt := min(STEP, now - self._time)) > 1e-6:
            self._time += dt
            while self._waiting and self._waiting[0][0] <= self._time:
                self._controls = self._waiting.popleft()[1]
            c = self._controls
            want = self.speed * np.array(to_ground(c.pitch - CENTRE, c.roll - CENTRE, self._heading))
            self._pushed = self._pushed + (want - self._pushed) * min(1, dt / self.lag)
            self._turning += ((c.yaw - CENTRE) * YAW_SPEED - self._turning) * min(1, dt / YAW_LAG)
            if self._known:
                self._heading = wrap(self._heading + self._turning * dt)
                self._place = self._place + (self._pushed + self._drift) * dt
                move = np.array([[1, dt], [0, 1]])
                self._spread = move @ self._spread @ move.T + np.eye(2) * self.WANDER * dt
                self._past.append((self._time, self._place, self._heading))


class Steer:
    """Fly towards a target, slowly. Height is left to the drone."""

    PULL = 0.5              # m/s wanted per metre away
    TOP = 0.5               # m/s, along each ground axis
    TRIM = 0.3              # how fast to make up for a speed that isn't the one wanted
    MOST_TRIM = 0.5         # m/s
    TURN = 1.0              # rad/s per radian

    def __init__(self, speed=SPEED, limit=30):
        self.speed, self.limit = speed, limit
        self._trim, self._time = np.zeros(2), None

    def controls(self, state, target, now):
        """Controls to fly to `target`, (x, y, heading)."""
        dt = min(0.1, now - self._time) if self._time is not None else 0
        self._time = now
        away = np.array(target[:2]) - (state.x, state.y)
        want = np.clip(self.PULL * away, -self.TOP, self.TOP)
        push = want + self._trim
        s, c = math.sin(state.heading), math.cos(state.heading)
        pitch = (push[0] * s + push[1] * c) / self.speed
        roll = (push[0] * c - push[1] * s) / self.speed
        if max(abs(pitch), abs(roll)) < self.limit:     # else more trim couldn't be used
            self._trim = np.clip(self._trim + self.TRIM * dt * (want - (state.vx, state.vy)),
                                 -self.MOST_TRIM, self.MOST_TRIM)
        yaw = self.TURN * wrap(target[2] - state.heading) / YAW_SPEED
        stick = lambda v: CENTRE + round(max(-self.limit, min(self.limit, v)))
        return Controls(roll=stick(roll), pitch=stick(pitch), yaw=stick(yaw))


def measure(sent, fixes):
    """Fit how the drone answered the sticks, from [(time, Controls)] and [PoseFix].

    Returns (m/s per stick unit, lag, delay, steady drift (x, y), misfit), or None. The
    delay includes the video's. The misfit is 1 when the fixes are as good as they claim.
    """
    if len(sent) < 2 or len(fixes) < 10:
        return None
    times = np.arange(sent[0][0], fixes[-1].time, STEP)
    if len(times) < 2:
        return None
    at = np.clip(np.searchsorted([t for t, _ in sent], times, "right") - 1, 0, None)
    seen = np.array([f.time for f in fixes])
    heading = np.interp(times, seen, np.unwrap([f.heading for f in fixes]))
    forward = np.array([c.pitch - CENTRE for _, c in sent], float)[at]
    right = np.array([c.roll - CENTRE for _, c in sent], float)[at]
    push = np.stack(to_ground(forward, right, heading))
    if not np.abs(push).any():
        return None
    lags = np.arange(0.1, 1.25, 0.05)
    speed, moved = np.zeros((2, len(lags))), np.zeros((2, len(lags)))
    trail = np.zeros((2, len(lags), len(times)))
    for i in range(len(times)):
        speed = speed + (push[:, i, None] - speed) * np.minimum(1, STEP / lags)
        moved = moved + speed * STEP
        trail[:, :, i] = moved
    place, best = np.concatenate([[f.x for f in fixes], [f.y for f in fixes]]), None
    trust = 1 / np.maximum([f.error for f in fixes] * 2, Position.NOISE)
    one, t, none = np.ones(len(seen)), seen - seen[0], np.zeros(len(seen))
    for k, lag in enumerate(lags):
        for delay in np.arange(0, 0.65, 0.05):
            x, y = (np.interp(seen - delay, times, trail[j, k], left=0) for j in (0, 1))
            table = np.stack([np.concatenate(p) for p in
                              ((x, y), (t, none), (none, t), (one, none), (none, one))], axis=1)
            fit = np.linalg.lstsq(table * trust[:, None], place * trust, rcond=None)[0]
            total = (((table @ fit - place) * trust) ** 2).sum()
            # Short pushes hardly tell lag from speed, so lean towards the lag we expect.
            cost = total + ((lag - LAG) / 0.15) ** 2
            if best is None or cost < best[0]:
                best = cost, (float(fit[0]), float(lag), float(delay),
                              (float(fit[1]), float(fit[2])), math.sqrt(total / len(place)))
    return best[1]
