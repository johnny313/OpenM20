"""Steer to a position: State and Target in, stick Controls out.

Position error gives the velocity to ask for, and velocity error gives the sticks.
Sticks act late, so each axis is first predicted forward by its delay, using the
sticks already sent. Expects `State` to describe now; video delay is the estimator's job.

This only steers. When to take off, land or give up belongs to the mission.
"""
import math
import tomllib
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from m20_sim.protocol import CENTER

from .link import STALE_AFTER
from .types import Controls, State

CONFIG = Path(__file__).with_name("control.toml")
AXES = "roll", "pitch", "throttle", "yaw"
STEP = 0.01             # seconds per prediction step


@dataclass(frozen=True)
class Axis:
    gain: float         # m/s (rad/s for yaw) per stick unit
    delay: float
    tau: float
    limit: float

    def __post_init__(self):
        if not (self.gain > 0 and self.delay >= 0 and self.tau > 0 and 0 < self.limit <= 127):
            raise ValueError(f"impossible axis settings: {self}")


@dataclass(frozen=True)
class Config:
    speed: float
    turn: float         # rad/s
    position_gain: float
    velocity_gain: float
    heading_gain: float
    turn_gain: float
    roll: Axis
    pitch: Axis
    throttle: Axis
    yaw: Axis

    @classmethod
    def load(cls, path=CONFIG):
        """Read a file like control.toml. Its degrees become radians."""
        with open(path, "rb") as f:
            raw = tomllib.load(f)
        raw["turn"] = math.radians(raw["turn"])
        raw["yaw"]["gain"] = math.radians(raw["yaw"]["gain"])
        return cls(**{k: Axis(**v) if k in AXES else v for k, v in raw.items()})


@dataclass(frozen=True)
class Target:
    x: float
    y: float
    z: float
    heading: float = 0.0


def wrap(angle):
    """The same angle between -pi and pi."""
    return math.remainder(angle, math.tau)


class Controller:
    """Call update() at about 20 Hz and send the result. reset() after anyone else steered.

    With `slew`, roll and pitch change by at most so many stick units per update."""

    def __init__(self, config=None, slew=None):
        self.config, self.slew = config or Config.load(), slew
        axes = [getattr(self.config, a) for a in AXES]
        # Long enough for the prediction, and for turn speed to forget where it started.
        self._keep = max(a.delay for a in axes) + 6 * self.config.yaw.tau
        self.reset()

    def reset(self):
        """Forget the sticks sent so far."""
        self._sent = deque()        # (time, {axis: stick units from centre})

    def update(self, state: State, target: Target, drift=(0.0, 0.0)) -> Controls:
        """`drift` is speed over the ground (x, y) that the sticks don't explain, such as wind."""
        c, now = self.config, state.time
        if self._sent and not 0 <= now - self._sent[-1][0] <= STALE_AFTER:
            self.reset()            # the link has centred the sticks meanwhile
        while len(self._sent) > 1 and self._sent[1][0] < now - self._keep:
            self._sent.popleft()

        # Turning. State has no turn speed, so work it out from the sticks sent.
        _, turning = self._predict("yaw", 0.0, now - self._keep, now)
        turned, later = self._predict("yaw", turning, now, now + c.yaw.delay)
        error = wrap(target.heading - state.heading - turned)
        want = max(-c.turn, min(c.turn, c.heading_gain * error))
        units = {"yaw": self._stick("yaw", later, want, c.turn_gain)}

        # Moving. Work along the drone's own axes, as they will point when the sticks act.
        heading = state.heading + self._predict(
            "yaw", turning, now, now + max(c.roll.delay, c.pitch.delay))[0]
        s, k = math.sin(heading), math.cos(heading)
        along = lambda x, y, z: {"roll": x * k - y * s, "pitch": x * s + y * k, "throttle": z}
        error = along(target.x - state.x, target.y - state.y, target.z - state.z)
        speed = along(state.vx, state.vy, state.vz)
        # From here on, speeds are through the air: the drift comes on top by itself.
        air = along(*drift, 0.0)
        for axis in error:
            speed[axis] -= air[axis]
            error[axis] -= air[axis] * getattr(c, axis).delay
            moved, speed[axis] = self._predict(axis, speed[axis], now, now + getattr(c, axis).delay)
            error[axis] -= moved
        want = {axis: c.position_gain * e for axis, e in error.items()}
        fast = max(1.0, math.hypot(*want.values()) / c.speed)
        for axis in error:
            units[axis] = self._stick(axis, speed[axis], want[axis] / fast - air[axis], c.velocity_gain)

        if self.slew:       # both together, to keep the direction of the change
            old = self._sent[-1][1] if self._sent else dict.fromkeys(AXES, 0)
            change = {axis: units[axis] - old[axis] for axis in ("roll", "pitch")}
            share = min(1.0, self.slew / (math.hypot(*change.values()) or 1))
            units.update({axis: round(old[axis] + share * d) for axis, d in change.items()})

        self._sent.append((now, units))
        return Controls(**{axis: CENTER + u for axis, u in units.items()})

    def _stick(self, axis, speed, want, gain):
        a = getattr(self.config, axis)
        units = (speed + a.tau * gain * (want - speed)) / a.gain
        return round(max(-a.limit, min(a.limit, units)))

    def _predict(self, axis, speed, start, end):
        """Return (distance, speed) at `end` for an axis that has `speed` at `start`."""
        a, distance = getattr(self.config, axis), 0.0
        steps = math.ceil((end - start) / STEP - 1e-6)
        if steps <= 0:
            return distance, speed
        dt = (end - start) / steps
        fade = math.exp(-dt / a.tau)
        sent = iter(self._sent)
        coming, units = next(sent, None), 0
        for i in range(steps):
            when = start + (i + 0.5) * dt - a.delay
            while coming and coming[0] <= when:
                units, coming = coming[1][axis], next(sent, None)
            goal = units * a.gain
            distance += goal * dt + (speed - goal) * a.tau * (1 - fade)
            speed = goal + (speed - goal) * fade
        return distance, speed
