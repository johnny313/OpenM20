"""Steering for the sparse-tag test: milestone 2's estimator and controller, set up with the
speed that stage 2 measured, because control.toml holds the simulator's invented ones.

Everything here works in the time of the video: the drone is where the newest picture shows
it. The delay between the sticks and what the video shows is measured together with the speed.
"""
import math
from dataclasses import replace

import numpy as np

from .control import Config, Controller, Target
from .estimator import Estimator

CENTRE = 128
SPEED = 3 / 127         # m/s per stick unit; the simulator's, invented. `measure` finds the real one
LAG = 0.4               # seconds for the speed to build up
DELAY = 0.0             # seconds before the video shows any answer to the sticks
STEP = 0.02
LEAST_NOISE = 0.03      # metres, the least error a fix is given when measuring


def to_ground(forward, right, heading):
    """Turn a (forward, right) vector into ground (x, y). Also takes arrays."""
    s, c = np.sin(heading), np.cos(heading)
    return forward * s + right * c, forward * c - right * s


class Steering:
    """Position from tags, ground motion and sent sticks; sticks from position."""

    def __init__(self, speed=SPEED, lag=LAG, delay=DELAY, limit=30):
        c = Config.load()
        axis = lambda a: replace(a, gain=speed, tau=lag, delay=delay, limit=limit)
        c = replace(c, roll=axis(c.roll), pitch=axis(c.pitch),
                    yaw=replace(c.yaw, delay=max(c.yaw.delay, delay), limit=limit))
        self.estimator, self.controller = Estimator(c), Controller(c)

    def sent(self, controls, now):
        self.estimator.sent(now, controls)

    def motion(self, motion):
        self.estimator.add_motion(motion)

    def fix(self, fix, now):
        self.estimator.add_fix(fix, now)

    def state(self, now):
        """The State at `now`, or None before the first fix."""
        return self.estimator.state(now)

    def controls(self, state, target):
        """Controls to fly to `target`, (x, y, heading). Height is left to the drone."""
        x, y, heading = target
        c = self.controller.update(state, Target(x, y, state.z, heading), self.estimator.drift)
        return replace(c, throttle=CENTRE)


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
    trust = 1 / np.maximum([f.error for f in fixes] * 2, LEAST_NOISE)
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
