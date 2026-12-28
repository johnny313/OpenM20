"""The sparse-tag test flown against the simulator's flight model, faster than real time."""
import math

import cv2
import numpy as np
import pytest

from m20_fly import course as C
from m20_fly.flow import Flow, Motion
from m20_fly.steer import SPEED, Steering
from m20_fly.tags import EDGE, Grid, TagLocator
from m20_fly.types import Controls
from m20_sim import protocol as P
from m20_sim.ground import view
from m20_sim.conditions import Weather
from m20_sim.sim import FlightModel, Policy

GRID = C.STRIP
START = GRID.rows - 1       # the row where the strip starts
FAR, NEAR = GRID.ids[0], GRID.ids[-1]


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


class Tracker:
    """Ground tracking without pictures, so that tests are quick: true motion plus noise."""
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


def steady(wind):
    """Weather with this wind (x, y), instead of one from a random direction."""
    w = Weather()
    w._mean = wind
    return w


class Flight:
    """The simulated drone, 3 m up, with a Course flying it."""

    def __init__(self, scale=1.0, wind=(0, 0), delay=0.0, y=0.0, seed=1, weather=None, flow=Tracker, **parts):
        self.m = FlightModel(Policy(max_speed=3 * scale), True, weather or steady(wind))
        self.m.mode, self.m.z, self.m.y = "flying", 3.0, y
        self.now, self.delay, self.rng = 100.0, delay, np.random.default_rng(seed)
        self.events, self.pictures, self.track = [], [], []
        self.seeing, self.blind_y, self.tick = True, None, 0
        self.frame_at = self.now
        self.c = C.Course(lambda name, **kw: self.events.append((name, kw)), flow=flow, **parts)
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
        return self.m.x, self.m.y, self.m.z, self.m.yaw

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
        f.m.x, f.m.y = 0.0, 0.0 if number == 4 else f.c.row_y(START)     # the pilot lines up
        f.run(0.6)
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
            f.m.x, f.m.y = 0.0, f.c.row_y(START)
            f.run(0.6)


def test_hidden_tags_never_reach_the_steering():
    used = []

    class Spy(Steering):
        def fix(self, f, now):
            used.append(f.tag_ids)
            super().fix(f, now)
    f = ready(steering=Spy)
    f.m.x, f.m.y = 0.0, f.c.row_y(START)
    f.run(0.6)
    used.clear()
    assert f.stage(7)["done"]
    assert {i for ids in used for i in ids} == {FAR, NEAR}


@pytest.mark.parametrize("x, y, yaw", [(0, -1.9, 0), (0.35, -1.2, 0.1), (-0.5, 0.8, -0.2), (0.1, 1.9, 0)])
def test_hidden_pages_are_not_tracked(x, y, yaw):
    """Tracking must see bare ground where a hidden tag lies, even one cut off by the edge."""
    kept = []

    class Spy(Flow):
        def update(self, frame, hide=()):
            out = super().update(frame, hide)
            kept.append(self._hidden)
            return out
    c = C.Course(flow=Spy)
    c.speed, c.lag, c.delay = SPEED, 0.4, 0.0
    image = view(x, y, 3.0, yaw, grid=GRID)
    begin = view(0, GRID.centre(NEAR)[1], 3.0, 0.0, grid=GRID)
    c.see(c.locator.detect(begin), 0, 0, begin)
    assert c.start(7, 0), c.note
    c.see(c.locator.detect(image), 0.1, 0.1, image)
    visible = np.zeros((352, 640), bool)        # every pixel that a hidden tag's sheet changes
    bare = view(x, y, 3.0, yaw, grid=Grid(1, 1, size=0.17, spacing=0.6), camera=c.locator.camera)
    different = np.abs(image.astype(int) - bare).max(axis=2) > 30
    near_ends = c.locator.camera.matrix @ np.array([[math.cos(yaw), -math.sin(yaw), 0],
                                                    [-math.sin(yaw), -math.cos(yaw), 0], [0, 0, -1.0]])
    for tag in (FAR, NEAR, "middle"):        # those may be tracked; the bare picture has one too
        px, py = (0, 0) if tag == "middle" else GRID.centre(tag)
        p = near_ends @ (px - x, py - y, -3.0)
        column, row = p[:2] / p[2]
        cv2.circle(visible_mask := visible.astype(np.uint8), (round(column), round(row)), 50, 1, -1)
        visible |= visible_mask.astype(bool)
    different &= ~visible
    assert different.sum() > 500                # there was something to hide
    assert not (kept[-1][different] > 0).any()


def test_no_tracking_when_the_hidden_pages_cannot_be_placed():
    c = C.Course(flow=Tracker)
    c.speed, c.lag, c.delay = SPEED, 0.4, 0.0
    begin = view(0, GRID.centre(NEAR)[1], 3.0, 0.0, grid=GRID)
    c.see(c.locator.detect(begin), 0, 0, (0, 0, 3, 0))
    assert c.start(7, 0)
    c.see(c.locator.detect(begin), 0.1, 0.1, (0, 0, 3, 0))
    before = c.flow
    c.see({}, 0.2, 0.2, (0, 0, 3, 0))
    assert c.flow is not before and c.flow.old is None


def test_a_tag_that_never_shows_up_ends_the_stage():
    f = ready()
    f.m.x, f.m.y = 0.0, f.c.row_y(START)
    f.run(0.6)
    f.c._allowed = lambda seen: {i: c for i, c in seen.items() if i == NEAR}
    end = f.stage(6)
    assert not end["done"] and end["why"] == "expected tag not found"
    assert f.m.y < f.c.row_y(START - 4) + 1.6       # it didn't fly on for long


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
    assert stopped(lambda f: setattr(f.m, "x", 0.85)) == "too far off the line"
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
    f.m.z, f.m.y, f.m.yaw = 1.5, f.c.row_y(START), 0
    f.run(0.6)
    assert not f.c.start(1, f.now) and "height" in f.c.note


def test_untested_speed_is_refused():
    f = Flight(scale=3.0)
    f.stage(2)
    assert f.c.speed is None
    assert not f.c.start(3, f.now) and "OUTSIDE" not in f.c.note


@pytest.mark.parametrize("gone", [(2.6, 0), (0, 0.6)])
def test_after_a_link_drop_one_press_is_held_back(gone):
    c = C.Course()
    c.watch(1.9, 0.1, 10)          # normal pauses
    assert c.may_press(10)
    c.watch(*gone, 20)
    assert not c.may_press(21)
    assert c.may_press(22)              # looked, pressed again
    c.watch(*gone, 30)
    assert not c.may_press(31)
    assert c.may_press(39)              # the pilot has 10 s to look
    c.watch(*gone, 50)
    assert not c.may_press(51)
    assert not c.may_press(62)          # too slow: warned again


def test_tags_out_of_order_stop_and_refuse_stages():
    f = ready()
    seen = tags_seen(f.m, f.rng, f.c.locator)
    a, b = sorted(seen)[:2]
    swapped = {**seen, a: seen[b], b: seen[a]}
    assert f.c.start(1, f.now)
    for _ in range(C.OUT_OF_PLACE - 1):
        f.c.see(swapped, f.now, f.now, None)
    assert f.c.stage and not f.c.misplaced          # one bad picture is not enough
    f.c.see(swapped, f.now, f.now, None)
    assert f.c.step(f.now, 0) is None and f"{a} and {b}" in f.c.note
    assert not f.c.start(1, f.now) and f"{a} and {b}" in f.c.note
    f.c.see(seen, f.now, f.now, None)               # put right
    assert f.c.start(1, f.now)
