"""Steering for the sparse-tag test: milestone 2's estimator and controller, set up with the
speed the real drone showed, because control.toml holds the simulator's invented ones.

Everything here works in the time of the video: the drone is where the newest picture shows
it. The delay between the sticks and what the video shows is measured together with the speed.
"""
import math
from collections import deque
from dataclasses import replace

import numpy as np

from m20_sim.protocol import CENTER

from .control import Config, Controller, Target
from .estimator import Estimator

SPEED = 3 / 127         # m/s per stick unit; the simulator's, invented. `measure` finds the real one
LAG = 0.4               # seconds for the speed to build up
DELAY = 0.0             # seconds before the video shows any answer to the sticks
YAW_LIMIT = 30          # stick units
GAINS = dict(position_gain=0.6, velocity_gain=2.4)      # a little firmer than control.toml
SLEW = 6                # stick units per update. Each jump of the sticks makes the drone lean, and if that
                        # shows 0.05 s earlier or later than expected, it looks like moving. In simulated
                        # calm air, this and softer gains cut the wobble from up to 0.4 m to about 0.15 m
STEP = 0.02
LEAN = 0.0024           # radians the drone leans per stick unit: 4.1 degrees at 30. The camera leans too, so
                        # 3 m up everything seems to jump 0.2 m the wrong way. Seen in every stretch of three
                        # flights on 2026-12-28 and 29; the drone's acceleration implies the same
LEAN_TIME = 0.1         # seconds to lean over
LEAST_NOISE = 0.03      # metres, the least error a fix is given when measuring
TRACK_NOISE = 0.01      # metres, the error of ground tracking from one picture to the next


def to_ground(forward, right, heading):
    """Turn a (forward, right) vector into ground (x, y). Also takes arrays."""
    s, c = np.sin(heading), np.cos(heading)
    return forward * s + right * c, forward * c - right * s


class Steering:
    """Position from tags, ground motion and sent sticks; sticks from position."""

    def __init__(self, speed=SPEED, lag=LAG, delay=DELAY, limit=30):
        c = Config.load()
        axis = lambda a: replace(a, gain=speed, tau=lag, delay=delay, limit=limit)
        c = replace(c, **GAINS, roll=axis(c.roll), pitch=axis(c.pitch),
                    yaw=replace(c.yaw, delay=max(c.yaw.delay, delay), limit=min(limit, YAW_LIMIT)))
        self.estimator, self.controller = Estimator(c), Controller(c, SLEW)
        self._delay, self._leans = delay, deque(maxlen=1000)    # (time, stick, lean by then)

    def sent(self, controls, now):
        self.estimator.sent(now, controls)
        stick = np.array([controls.pitch - CENTER, controls.roll - CENTER], float)
        self._leans.append((now, stick, self._lean(now)))

    def _lean(self, time):
        """How far the sticks had made it lean (forward, right), in stick units."""
        for began, stick, lean in reversed(self._leans):
            if began <= time:
                return stick + (lean - stick) * math.exp((began - time) / LEAN_TIME)
        return np.zeros(2)

    def level_fix(self, fix):
        """The fix without the error from leaning."""
        x, y = to_ground(*(self._lean(fix.time - self._delay) * LEAN * fix.z), fix.heading)
        return replace(fix, x=fix.x + float(x), y=fix.y + float(y))

    def level_motion(self, motion):
        """The motion without the part that is only leaning."""
        forward, right = (self._lean(motion.end - self._delay)
                          - self._lean(motion.start - self._delay)) * LEAN
        return replace(motion, forward=motion.forward + float(forward), right=motion.right + float(right))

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
        return replace(c, throttle=CENTER)


def measure(sent, fixes, motions=(), expected=LAG):
    """Fit how the drone answered the sticks, from [(time, Controls)], [PoseFix] and [Motion].

    Returns (m/s per stick unit, lag, delay, steady drift (x, y), misfit), or None. The
    delay includes the video's. `expected` is the likely lag. The misfit is 1 when the fixes are as good as they claim.
    """
    if len(sent) < 2 or len(fixes) < 10:
        return None
    times = np.arange(sent[0][0], fixes[-1].time, STEP)
    if len(times) < 2:
        return None
    at = np.clip(np.searchsorted([t for t, _ in sent], times, "right") - 1, 0, None)
    seen = np.array([f.time for f in fixes])
    heading = np.interp(times, seen, np.unwrap([f.heading for f in fixes]))
    forward = np.array([c.pitch - CENTER for _, c in sent], float)[at]
    right = np.array([c.roll - CENTER for _, c in sent], float)[at]
    push = np.stack(to_ground(forward, right, heading))
    if not np.abs(push).any():
        return None
    lags = np.arange(0.1, 1.65, 0.05)
    speed, moved = np.zeros((2, len(lags))), np.zeros((2, len(lags)))
    trail = np.zeros((2, len(lags), len(times)))
    for i in range(len(times)):
        speed = speed + (push[:, i, None] - speed) * np.minimum(1, STEP / lags)
        moved = moved + speed * STEP
        trail[:, :, i] = moved
    place, best = np.concatenate([[f.x for f in fixes], [f.y for f in fixes]]), None
    trust = 1 / np.maximum([f.error for f in fixes] * 2, LEAST_NOISE)
    # Ground tracking adds the distance moved between pictures: one tag alone is a noisy guide.
    motions = [m for m in motions if m.start >= seen[0] and m.end <= seen[-1]]
    start, end = np.array([(m.start, m.end) for m in motions]).reshape(-1, 2).T
    height = np.interp(end, seen, [f.z for f in fixes])
    went = np.concatenate(to_ground(np.array([m.forward for m in motions]) * height,
                                    np.array([m.right for m in motions]) * height,
                                    np.interp(end, times, heading)))
    place, trust = np.append(place, went), np.append(trust, np.full(len(went), 1 / TRACK_NOISE))
    took, still = end - start, np.zeros(len(motions))
    one, t, none = np.ones(len(seen)), seen - seen[0], np.zeros(len(seen))
    for k, lag in enumerate(lags):
        for delay in np.arange(0, 0.65, 0.05):
            x, y = (np.interp(seen - delay, times, trail[j, k], left=0) for j in (0, 1))
            dx, dy = (np.interp(end - delay, times, trail[j, k], left=0)
                      - np.interp(start - delay, times, trail[j, k], left=0) for j in (0, 1))
            table = np.stack([np.concatenate(p) for p in
                              ((x, y, dx, dy), (t, none, took, still), (none, t, still, took),
                               (one, none, still, still), (none, one, still, still))], axis=1)
            fit = np.linalg.lstsq(table * trust[:, None], place * trust, rcond=None)[0]
            miss = ((table @ fit - place) * trust) ** 2
            total, fixes_miss = miss.sum(), miss[:2 * len(seen)].mean()
            # Short pushes hardly tell lag from speed, so lean towards the lag we expect.
            cost = total + ((lag - expected) / 0.3) ** 2
            if best is None or cost < best[0]:
                best = cost, (float(fit[0]), float(lag), float(delay),
                              (float(fit[1]), float(fit[2])), math.sqrt(fixes_miss))
    return best[1]
