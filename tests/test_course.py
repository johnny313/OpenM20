"""The sparse-tag test flown against the simulator's flight model, faster than real time."""
import math

import numpy as np
import pytest

from m20_fly import course as C
from m20_fly.steer import SPEED
from m20_fly.tags import EDGE, TagLocator
from m20_fly.types import Controls
from m20_sim import protocol as P
from m20_sim.conditions import Weather
from m20_sim.sim import FlightModel, Policy

GRID = C.STRIP


def tags_seen(m, rng, locator):
    """{ID: corners} the camera would see, with the corner error measured on real footage."""
    camera, r = locator.camera, math.radians(m.yaw)
    s, c = math.sin(r), math.cos(r)
    turn = np.array([[c, -s, 0], [-s, -c, 0], [0, 0, -1.0]])
    out = {}
    for tag in GRID.ids:
        p = (camera.matrix @ turn @ (GRID.corners(tag) - (m.x, m.y, m.z)).T).T
        p = p[:, :2] / p[:, 2:]
        if (p >= EDGE).all() and (p <= (camera.width - 1 - EDGE, camera.height - 1 - EDGE)).all():
            out[tag] = p + rng.normal(0, 0.3, p.shape)
    return out


def steady(wind):
    """Weather with this wind (x, y), instead of one from a random direction."""
    w = Weather()
    w._mean = wind
    return w


class Flight:
    """The simulated drone, 3 m up, with a Course flying it."""

    def __init__(self, scale=1.0, wind=(0, 0), delay=0.0, y=0.0, seed=1, weather=None, **parts):
        self.m = FlightModel(Policy(max_speed=3 * scale), True, weather or steady(wind))
        self.m.mode, self.m.z, self.m.y = "flying", 3.0, y
        self.now, self.delay, self.rng = 100.0, delay, np.random.default_rng(seed)
        self.events, self.pictures, self.track = [], [], []
        self.seeing, self.blind_y, self.tick = True, None, 0
        self.frame_at = self.now
        self.c = C.Course(lambda name, **kw: self.events.append((name, kw)), **parts)
        self.run(0.6)

    def run(self, seconds):
        """Fly for `seconds`, or until a running stage ends."""
        end, was = self.now + seconds, self.c.stage
        while self.now < end and (self.c.stage or not was):
            self.now += 0.01
            self.tick += 1
            if self.tick % 8 == 0 and self.seeing and not self.m.weather.loses_frame(self.now):
                self.pictures.append((self.now, tags_seen(self.m, self.rng, self.c.locator)))
            while self.pictures and self.pictures[0][0] <= self.now - self.delay:
                _, seen = self.pictures.pop(0)
                self.c.see(seen, self.now, self.now)    # the delay is unknown to the software
                self.frame_at = self.now
            if self.tick % 5 == 0:
                controls = self.c.step(self.now, self.now - self.frame_at) or Controls()
                assert not (controls.takeoff or controls.land or controls.stop)
                if not self.m.weather.loses_command():
                    self.m.command(P.GL, controls, self.now)
            self.m.step(0.01, self.now)
            self.track.append((self.m.x, self.m.y, self.c.stage))

    def stage(self, number, seconds=200):
        assert self.c.start(number, self.now), self.c.note
        self.run(seconds)
        assert self.c.stage is None
        return next(kw for name, kw in reversed(self.events) if name == "stage end")


def ready(**kw):
    """A flight that has done stage 2."""
    f = Flight(**kw)
    f.stage(2)
    assert f.c.speed, f.c.note
    return f


CONDITIONS = [(scale, wind) for scale in (0.45, 1.0, 2.2) for wind in ((0, 0), (0.2, 0), (0.0, 0.2))]


@pytest.mark.parametrize("scale, wind", CONDITIONS)
def test_every_stage_in_all_conditions(scale, wind):
    f = ready(scale=scale, wind=wind, delay=0.3)
    assert f.c.speed == pytest.approx(SPEED * scale, rel=0.2)
    f.m.x = f.m.y = 0.0
    f.run(0.6)
    begin = len(f.track)
    assert f.stage(3)["done"]
    late = np.array([t[:2] for t in f.track[begin + 800:]])
    assert np.hypot(*late.T).max() < 0.35
    for number in (4, 5, 6, 7):
        begin = len(f.track)
        end = f.stage(number)
        path = np.array([t[:2] for t in f.track[begin:]])
        print(scale, wind, number, end, f"aside {np.abs(path[:, 0]).max():.2f}",
              [round(math.hypot(kw["dx"], kw["dy"]), 2) for n, kw in f.events if n == "found"][-4:])
        assert np.abs(path[:, 0]).max() < C.ASIDE + 0.2
        assert end["done"] or number > 5 and end["why"] in ("expected tag not found",
                                                            "too far off the line", "no tag in view")
        if not end["done"]:
            assert f.c.step(f.now, 0) is None       # the pilot has it
            f.m.x, f.m.y = 0.0, f.c.row_y(11)
            f.run(0.6)


def test_hidden_tags_never_reach_the_steering():
    used = []

    class Spy(C.Position):
        def fix(self, f):
            used.append(f.tag_ids)
            super().fix(f)
    f = ready(position=Spy)
    f.m.x, f.m.y = 0.0, f.c.row_y(11)
    f.run(0.6)
    used.clear()
    assert f.stage(7)["done"]
    assert {i for ids in used for i in ids} == {0, 1, 22, 23}


def test_a_tag_that_never_shows_up_ends_the_stage():
    f = ready()
    f.m.x, f.m.y = 0.0, f.c.row_y(11)
    f.run(0.6)
    f.c._allowed = lambda seen: {i: c for i, c in seen.items() if i in (22, 23)}
    end = f.stage(6)
    assert not end["done"] and end["why"] == "expected tag not found"
    assert f.m.y < f.c.row_y(6) + 1.6       # it didn't fly on for long


def test_limits_hand_over_to_the_pilot():
    def stopped(change):
        f = ready()
        assert f.c.start(3, f.now)
        f.run(1)
        change(f)
        f.run(5)
        assert f.c.stage is None and "You have control" in f.c.note
        return f.events[-1][1]["why"]
    assert stopped(lambda f: setattr(f, "seeing", False)) == "no video"
    assert stopped(lambda f: setattr(f.m, "z", 4.6)).startswith("height")
    assert stopped(lambda f: setattr(f.m, "x", 1.08)) == "too far off the line"
    assert stopped(lambda f: setattr(f.m, "y", 20.0)) == "no tag in view"
    assert stopped(lambda f: f.c.cancel("pilot", f.now)) == "pilot"


def test_stages_refuse_a_bad_start():
    f = Flight()
    assert not f.c.start(3, f.now) and "stage 2" in f.c.note
    f.stage(2)
    f.m.y = 0.0
    f.run(0.6)
    assert not f.c.start(7, f.now) and "start of the strip" in f.c.note
    f.m.yaw = 40
    f.run(0.6)
    assert not f.c.start(3, f.now) and "turn" in f.c.note
    f.m.z, f.m.y, f.m.yaw = 1.5, f.c.row_y(11), 0
    f.run(0.6)
    assert not f.c.start(1, f.now) and "height" in f.c.note


def test_untested_speed_is_refused():
    f = Flight(scale=3.0)
    f.stage(2)
    assert f.c.speed is None
    assert not f.c.start(3, f.now) and "OUTSIDE" not in f.c.note


@pytest.mark.parametrize("gone", [(1.1, 0, 0), (0, 2.6, 0), (0, 0, 0.6)])
def test_after_a_link_drop_one_press_is_held_back(gone):
    c = C.Course()
    c.watch(0.3, 1.9, 0.1, 10)          # normal pauses
    assert c.may_press(10)
    c.watch(*gone, 20)
    assert not c.may_press(21)
    assert c.may_press(22)              # looked, pressed again
    c.watch(*gone, 30)
    assert not c.may_press(31)
    assert not c.may_press(40)          # too slow: warned again
