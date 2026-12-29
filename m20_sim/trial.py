"""Course stages flown against the flight model, without video or network, faster than real time.

Used by tests/test_course.py and scripts/stage_trials.py. The camera leans with the drone,
and every tag inside the picture is read, unless the weather loses the whole picture.
"""
import math
from dataclasses import replace

import numpy as np

from m20_fly import course as C
from m20_fly.flow import Motion
from m20_fly.tags import EDGE
from m20_fly.types import Controls

from . import protocol as P
from .sim import REAL, FlightModel

GRID = C.STRIP
CORNERS = 0.3           # pixels, 1 sigma, the usual error of a tag's corners
BAD_CORNERS = 0.15, 1.5 # in this share of pictures it is this instead. Together these give about the jumps
                        # between positions that the flight of 2026-12-29 12:32 had


def tags_seen(m, rng, locator):
    """{ID: corners} the camera would see, with errors like those in real flights."""
    camera, r = locator.camera, math.radians(m.yaw)
    s, c = math.sin(r), math.cos(r)
    flat = np.array([[c, -s, 0], [-s, -c, 0], [0, 0, -1.0]])
    cp, sp = math.cos(-m.lean_forward), math.sin(-m.lean_forward)       # as in ground.view
    cr, sr = math.cos(-m.lean_right), math.sin(-m.lean_right)
    turn = (np.array([[cr, 0, -sr], [0, 1, 0], [sr, 0, cr]])
            @ np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]]) @ flat)
    out, noise = {}, BAD_CORNERS[1] if rng.random() < BAD_CORNERS[0] else CORNERS
    for tag in GRID.ids:
        p = (camera.matrix @ turn @ (GRID.corners(tag) - (m.x, m.y, m.z)).T).T
        p = p[:, :2] / p[:, 2:]
        if (p >= EDGE).all() and (p <= (camera.width - 1 - EDGE, camera.height - 1 - EDGE)).all():
            out[tag] = p + rng.normal(0, noise, p.shape)
    return out


class Tracker:
    """Ground tracking without pictures, so that tests are quick: how the view moves, plus noise."""
    NOISE = 0.0025          # metres per metre of height, from picture to picture

    def __init__(self):
        self.old, self.rng = None, np.random.default_rng(3)

    def update(self, frame, hide=()):
        (x, y, z, yaw), time, old = frame.image, frame.captured, self.old
        self.old = x, y, z, yaw, time
        if old is None or time - old[4] > 0.5:
            return None
        dx, dy, r = x - old[0], y - old[1], math.radians(old[3])
        noise = self.rng.normal(0, self.NOISE, 2)
        return Motion(old[4], time, (dx * math.cos(r) - dy * math.sin(r)) / z + noise[0],
                      (dx * math.sin(r) + dy * math.cos(r)) / z + noise[1], z / old[2] - 1,
                      math.radians(yaw - old[3]))


class Flight:
    """The simulated drone, 3 m up, with a Course flying it."""

    def __init__(self, scale=1.0, delay=0.15, y=0.0, seed=1, weather=None, flow=Tracker,
                 moves=REAL, **parts):
        self.m = FlightModel(replace(moves, max_speed=moves.max_speed * scale), True, weather)
        self.m.mode, self.m.z, self.m.y = "flying", 3.0, y
        self.now, self.delay, self.rng = 100.0, delay, np.random.default_rng(seed)
        self.events, self.pictures, self.track = [], [], []
        self.seeing, self.blind_y, self.tick = True, None, 0
        self.frame_at = self.now
        self.c = C.Course(lambda name, **kw: self.events.append((name, kw)), flow=flow,
                          sharpness=lambda image: math.inf, **parts)
        self.run(0.6)

    def run(self, seconds):
        """Fly for `seconds`, or until a running stage ends."""
        end, was = self.now + seconds, self.c.stage
        while self.now < end and (self.c.stage or not was):
            self.now += 0.01
            self.tick += 1
            if self.tick % 8 == 0 and self.seeing and not self.m.weather.loses_frame(self.now):
                self.pictures.append((self.now, tags_seen(self.m, self.rng, self.c.locator),
                                      self.picture()))
            while self.pictures and self.pictures[0][0] <= self.now - self.delay:
                _, seen, image = self.pictures.pop(0)
                self.c.see(seen, self.now, self.now, image)    # the delay is unknown to the software
                self.frame_at = self.now
            if self.tick % 5 == 0:
                controls = self.c.step(self.now, self.now - self.frame_at) or Controls()
                assert not (controls.takeoff or controls.land or controls.stop)
                if not self.m.weather.loses_command():
                    self.m.command(P.GL, controls, self.now)
            self.m.step(0.01, self.now)
            self.track.append((self.m.x, self.m.y, self.c.stage))

    def picture(self):
        """What Tracker needs: the place the camera looks at, height and heading."""
        m, r = self.m, math.radians(self.m.yaw)
        forward, right = -m.z * math.tan(m.lean_forward), -m.z * math.tan(m.lean_right)
        return (m.x + forward * math.sin(r) + right * math.cos(r),
                m.y + forward * math.cos(r) - right * math.sin(r), m.z, m.yaw)

    def stage(self, number, seconds=200):
        assert self.c.start(number, self.now), self.c.note
        self.run(seconds)
        assert self.c.stage is None
        return next(kw for name, kw in reversed(self.events) if name == "stage end")
