"""Things that make flying harder, each switched on alone and repeatable with a seed.

The video gaps are real: they come from the 2026-12-24 flight. LIGHT_WIND is fitted to flights
of 2026-12-28 and 29. The rest is INVENTED.
"""
import json
import math
import random
from dataclasses import dataclass
from pathlib import Path

GAPS = Path(__file__).with_name("gaps.json")
AVOID_EVERY = 5.0, 20.0     # seconds between avoidance overrides
AVOID_FOR = 0.5, 2.0


@dataclass
class Conditions:
    wind: float = 0.0           # m/s the air carries the drone along, from a random direction
    gusts: float = 0.0          # m/s, 1 sigma of the change on top
    video_delay: float = 0.0    # seconds from the camera to the network
    video_gaps: bool = False    # the real flight's gaps, starting at a random point in it
    frame_loss: float = 0.0     # chance of losing each whole picture
    command_loss: float = 0.0   # chance of losing each packet we send to the drone
    avoidance: bool = False     # the drone sometimes ignores roll and pitch and stops
    gust_time: float = 2.0      # seconds a gust lasts, roughly
    turning: float = 0.0        # deg/s the drone turns by itself, left or right for a whole flight


# How far the real drone wandered in 0.5 to 4 s with the sticks centred, from ground tracking at an
# assumed 2.8 m. Beyond 4 s it wandered less than this, but there are few such stretches.
# It turned 0.3 deg/s in one flight and hardly at all in the other. Gusts of 0.3 explain the ground tracking
# and 0.35 this wandering; with 0.45, stages failed most like the real ones of 2026-12-29 12:32.
LIGHT_WIND = Conditions(gusts=0.35, gust_time=0.5, turning=0.3)


class Weather:
    """The conditions during one flight. Time starts at the first step."""

    def __init__(self, conditions=None, seed=None):
        c = self.conditions = conditions or Conditions()
        # One generator each, so that switching one thing on doesn't change the others.
        self._gust, self._gap, self._frame, self._command, self._avoid, turn = (
            random.Random(f"{seed} {name}" if seed is not None else None)
            for name in ("gust", "gap", "frame", "command", "avoid", "turn"))
        angle = self._gust.uniform(0, math.tau)
        self._mean = c.wind * math.sin(angle), c.wind * math.cos(angle)
        self._extra = [0.0, 0.0]
        self.turning = c.turning * turn.choice((-1, 1))     # deg/s
        self._start = None
        self._stop_from = self._stop_to = 0.0
        self._gaps, self._length, self._from = (), 1.0, 0.0
        if c.video_gaps:
            data = json.loads(GAPS.read_text())
            self._gaps, self._length = data["gaps"], data["length"]
            self._from = self._gap.uniform(0, self._length)
        self.wind = 0.0, 0.0
        self.avoiding = False

    def step(self, dt, now):
        c = self.conditions
        if self._start is None:
            self._start = now
            self._next_stop(now)
        if c.gusts:
            fade = math.exp(-dt / c.gust_time)
            for i in (0, 1):
                self._extra[i] = (self._extra[i] * fade
                                  + self._gust.gauss(0, c.gusts * math.sqrt(1 - fade ** 2)))
        self.wind = self._mean[0] + self._extra[0], self._mean[1] + self._extra[1]
        if c.avoidance:
            self.avoiding = self._stop_from <= now < self._stop_to
            if now >= self._stop_to:
                self._next_stop(now)

    def _next_stop(self, now):
        self._stop_from = now + self._avoid.uniform(*AVOID_EVERY)
        self._stop_to = self._stop_from + self._avoid.uniform(*AVOID_FOR)

    def loses_frame(self, now):
        at = (self._from + now - (now if self._start is None else self._start)) % self._length
        lost = self._frame.random() < self.conditions.frame_loss
        return lost or any(start < at < start + size for start, size in self._gaps)

    def loses_command(self):
        return self._command.random() < self.conditions.command_loss
