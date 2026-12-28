"""Fly a mission: take off, visit the waypoints, land, and act on every failsafe.

Call step() at about 20 Hz and send the Controls it returns. It has no clock, socket or
thread of its own.

Take off and land are one button, so a second press undoes the first. The mission
therefore presses at most twice: once to take off and once to land. If the drone may
still be flying after that, or the link is lost, it hands over to the pilot instead of pressing again.
"""
import math
import tomllib
from dataclasses import dataclass, replace
from enum import StrEnum
from pathlib import Path

from m20_sim.protocol import CENTER

from .control import Controller, Target
from .link import NO_REPLY
from .tags import Grid
from .types import Controls

CONFIG = Path(__file__).with_name("mission.toml")

TAKEOFF_TIME = 3.0      # from the press until we steer
STALE = 0.5             # no position this long: stop and hold by the estimate alone
LOST = 5.0              # no position (so also no video) this long: land
CLIMB_TIME = 2.5        # without a position after take off, climb this long to find a tag,
CLIMB = Controls(throttle=208)          # quickly, before the wind carries it off: 0.6 m/s
NO_TAG = 10.0           # no position this long after take off: land
DISAGREE = 0.25         # m/s between the speed the sticks ask for and the one we see
BLOCKED_AFTER = 1.0
BLOCKED_LAND = 5.0
AT_LIMIT = 2.0          # sticks at their limit this long: too much wind, land
MAX_FLIGHT = 300.0
LAND_TIME = 6.0         # a landing takes 3.5 to 4 s
DOWN = 0.5              # below this height it has landed, as far as we can see


class Phase(StrEnum):
    READY = "READY"
    TAKING_OFF = "TAKING_OFF"
    ACQUIRE = "ACQUIRE"
    HOLD = "HOLD"
    GOTO = "GOTO"
    BLOCKED = "BLOCKED"
    LOST = "LOST"
    LANDING = "LANDING"
    LANDED = "LANDED"
    MANUAL = "MANUAL"       # the pilot has it, and keeps it
    STOPPED = "STOPPED"


@dataclass(frozen=True)
class Plan:
    waypoints: tuple[Target, ...]
    fence: tuple[tuple[float, float], ...]      # x, y, z ranges
    grid: Grid = Grid()
    hold: float = 3.0
    close: float = 0.3

    def __post_init__(self):
        if not self.waypoints:
            raise ValueError("a mission needs a waypoint")
        for w in self.waypoints:
            if not self.inside(w):
                raise ValueError(f"waypoint outside the geofence: {w}")

    def inside(self, p):
        return all(low <= v <= high for v, (low, high) in zip((p.x, p.y, p.z), self.fence))

    @classmethod
    def load(cls, path=CONFIG):
        with open(path, "rb") as f:
            raw = tomllib.load(f)
        return cls(tuple(Target(w["x"], w["y"], w["z"], math.radians(w.get("heading", 0)))
                         for w in raw["waypoints"]),
                   tuple(tuple(raw["geofence"][a]) for a in "xyz"),
                   Grid(**raw["tags"]), raw["hold"], raw["close"])


class Mission:
    """`press` pushes the take off/land button and returns False if it was refused
    (Link.press_toggle). `stop` is the emergency stop (Link.emergency_stop)."""

    def __init__(self, plan, press, stop, controller=None):
        self.plan, self.press, self.stop = plan, press, stop
        self.control = controller or Controller()
        self.phase, self.reason, self.log = Phase.READY, "", []
        self.waypoint = 0
        self._pressed = None            # when the button was pressed for take off
        self._landing = None            # when it was pressed to land
        self._arrived = self._blocked = self._agreed = self._last = None
        self._since = {}                # condition -> when it became true
        self._expected = [0.0, 0.0]     # speed to the right and forwards the sticks ask for

    @property
    def done(self):
        return self.phase in (Phase.LANDED, Phase.MANUAL, Phase.STOPPED)

    def step(self, now, state=None, reply_age=math.inf, pilot=None, stop=False, drift=(0.0, 0.0)):
        """`state` is the newest State or None, `reply_age` the seconds since the drone's
        last reply, `pilot` the pilot's Controls if they touched anything, `drift` the
        estimator's."""
        self._drift = drift
        dt, self._last = now - (self._last if self._last is not None else now), now
        if stop:
            self.stop()
            self._go(Phase.STOPPED, now, "emergency stop")
        if self.phase == Phase.STOPPED:
            return Controls()
        if pilot is not None:
            self._go(Phase.MANUAL, now, "pilot input")
        if self.phase == Phase.MANUAL:
            return pilot or Controls()
        age = state.fix_age + max(0.0, now - state.time) if state else math.inf

        if self.phase == Phase.READY:
            if reply_age < NO_REPLY and self.press():
                self._pressed = now
                self._go(Phase.TAKING_OFF, now)
            return Controls()
        if self.phase == Phase.LANDING:
            self._land(now, state, age)
            return Controls()
        if self.phase == Phase.LANDED:
            return Controls()

        flown = now - self._pressed
        if reply_age >= NO_REPLY:
            # It lands itself when it stops hearing us, and a press could make it take off again.
            self._go(Phase.MANUAL, now, "link lost: it may have landed. Pilot, look and take over")
            return Controls()
        if flown > MAX_FLIGHT:
            return self._start_landing(now, "flown too long")
        if self.phase == Phase.TAKING_OFF:
            if flown < TAKEOFF_TIME:
                return Controls()
            self._go(Phase.ACQUIRE, now)
        if age > STALE:
            if self.phase == Phase.ACQUIRE:
                if flown > NO_TAG:
                    return self._start_landing(now, "no tag after take off")
                if flown < TAKEOFF_TIME + CLIMB_TIME:
                    return CLIMB        # too low to see a whole tag from most places
                self._forget()
                return Controls()
            if self.phase != Phase.LOST:
                self._go(Phase.LOST, now, "no position")
                self._forget()
                self._stay = Target(state.x, state.y, state.z, state.heading)
            if age > LOST:
                return self._start_landing(now, "no position or video")
            if not self.plan.inside(state):
                return self._start_landing(now, "drifting out of the geofence without a position")
            # The estimate goes on from the sticks and the learned wind. Centred sticks would let the
            # wind carry the drone off: 1.7 m in one gate run. Height is left to the drone.
            return replace(self.control.update(state, self._stay, self._drift), throttle=CENTER)
        if not self.plan.inside(state):
            return self._start_landing(now, "outside the geofence")
        if self.phase in (Phase.ACQUIRE, Phase.LOST):
            self._go(Phase.GOTO, now)

        if self._check_blocked(now, state, dt):
            return Controls()
        if self.phase == Phase.LANDING:
            return Controls()
        return self._steer(now, state)

    # -- flying --
    def _steer(self, now, state):
        target = self.plan.waypoints[self.waypoint]
        near = math.dist((state.x, state.y, state.z), (target.x, target.y, target.z)) < self.plan.close
        if not near:
            self._arrived = None
            self._go(Phase.GOTO, now)
        elif self._arrived is None:
            self._arrived = now
            self._go(Phase.HOLD, now)
        elif now - self._arrived >= self.plan.hold:
            self._arrived = None
            if self.waypoint + 1 == len(self.plan.waypoints):
                return self._start_landing(now, "mission complete")
            self.waypoint += 1
            self._go(Phase.GOTO, now)
            target = self.plan.waypoints[self.waypoint]
        sticks, c = self.control.update(state, target, self._drift), self.control.config
        full = any(abs(getattr(sticks, a) - CENTER) >= getattr(c, a).limit
                   for a in ("roll", "pitch", "throttle"))
        if self._lasted("limit", full, now) >= AT_LIMIT:
            return self._start_landing(now, "sticks at their limit (wind)")
        self._sticks = sticks
        return sticks

    def _check_blocked(self, now, state, dt):
        """True while blocked. Compares the speed the sticks ask for with the one we see."""
        c, s, k = self.control.config, math.sin(state.heading), math.cos(state.heading)
        sent = self._sticks if self.phase != Phase.BLOCKED else Controls()
        for i, (stick, axis) in enumerate(((sent.roll, c.roll), (sent.pitch, c.pitch))):
            self._expected[i] += ((stick - CENTER) * axis.gain - self._expected[i]) * min(1, dt / axis.tau)
        vx, vy = state.vx - self._drift[0], state.vy - self._drift[1]
        seen = vx * k - vy * s, vx * s + vy * k
        off = math.dist(seen, self._expected) > DISAGREE
        wrong, right = self._lasted("wrong", off, now), self._lasted("right", not off, now)
        if self.phase != Phase.BLOCKED:
            if self._blocked is not None and now - self._agreed > BLOCKED_LAND:
                self._blocked = None            # it has flown freely since
            if wrong < BLOCKED_AFTER:
                return False
            # Centred sticks always look clear, so time it from the first of several tries.
            self._blocked = now if self._blocked is None else self._blocked
            self._go(Phase.BLOCKED, now, "it doesn't move as told")
            self._since.clear()
            self.control.reset()
        if now - self._blocked >= BLOCKED_LAND:
            self._start_landing(now, "blocked")
            return True
        if right >= BLOCKED_AFTER and self._since:
            self._agreed = now
            self._forget()
            self._go(Phase.GOTO, now)
        return self.phase == Phase.BLOCKED

    _sticks = Controls()

    def _forget(self):
        """The sticks were centred, so start steering afresh."""
        self.control.reset()
        self._since.clear()
        self._arrived, self._sticks, self._expected = None, Controls(), [0.0, 0.0]

    def _lasted(self, name, true, now):
        """Seconds `true` has held without a break."""
        if not true:
            self._since.pop(name, None)
            return 0.0
        return now - self._since.setdefault(name, now)

    # -- landing --
    def _start_landing(self, now, why):
        self._go(Phase.LANDING, now, why)
        self._land(now, None, math.inf)
        return Controls()

    def _land(self, now, state, age):
        if self._landing is None:
            # Refused only just after the take off press; nothing was sent, so ask again.
            if self.press():
                self._landing = now
        elif now - self._landing >= LAND_TIME:
            if age <= STALE and state.z > DOWN:
                self._go(Phase.MANUAL, now, "still flying after landing: pilot, take over")
            elif self.reason in (
                    "no position or video", "no tag after take off",
                    "drifting out of the geofence without a position"):
                self._go(Phase.MANUAL, now, "can't see whether it landed: pilot, take over")
            else:
                self._go(Phase.LANDED, now)

    def _go(self, phase, now, why=""):
        if phase != self.phase:
            self.phase, self.reason = phase, why
            self.log.append((now, phase, why))
