"""The sparse-tag test flown against the simulator's flight model, faster than real time."""
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from m20_fly import course as C
from m20_fly import steer
from m20_fly.flow import Flow
from m20_fly.steer import Steering
from m20_fly.tags import Grid
from m20_sim.ground import view
from m20_sim.conditions import Weather
from m20_sim.sim import REAL
from m20_sim.trial import Flight, Tracker, tags_seen

GRID = C.STRIP
SPEED = REAL.max_speed / 127
START = GRID.rows - 1       # the row where the strip starts
FAR, NEAR = GRID.ids[0], GRID.ids[-1]


def steady(wind):
    """Weather with this wind (x, y), instead of one from a random direction."""
    w = Weather()
    w._mean = wind
    return w


def ready(wind=(0, 0), **kw):
    """A flight over the middle of the strip."""
    return Flight(weather=steady(wind), **kw)


def lined_up(c, y, now=0.1):
    """Start stage 7 and skip its lining up."""
    assert c.start(7, now), c.note
    assert c._lining_up
    c._lined_up(SimpleNamespace(x=0, y=y), now)


def measured(f):
    return next(kw for name, kw in reversed(f.events) if name == "measured")["speed"]


CONDITIONS = [(scale, wind) for scale in (0.6, 1.0, 1.4) for wind in ((0, 0), (0.2, 0), (0.0, 0.2))]


@pytest.mark.parametrize("scale, wind", CONDITIONS)
def test_every_stage_in_all_conditions(scale, wind):
    f = ready(scale=scale, wind=wind, delay=0.2)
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
            used.append((self.now_testing(), f.tag_ids))
            super().fix(f, now)
    f = ready(steering=Spy)
    Spy.now_testing = lambda self: not f.c._lining_up
    f.m.x, f.m.y = 0.4, f.c.row_y(START - 2)
    f.run(0.6)
    assert f.stage(7)["done"]
    ids = lambda testing: {i for t, tags in used if t == testing for i in tags}
    assert ids(True) == {FAR, NEAR}
    assert len(ids(False)) >= 3                 # lining up may use them all
    names = [name for name, _ in f.events if name != "nav"]
    assert names[:2] == ["stage", "lined up"] and "found" not in names[:names.index("lined up")]


# The first four places are where the real flight of 2026-12-29 14:19 was refused or lost the tags.
@pytest.mark.parametrize("x, y, yaw", [(0.67, -2.92, 0), (0.72, -2.64, 3), (0.33, -2.52, 20), (0.55, -2.59, -4),
                                       (0.5, 0, -30), (-0.6, 2.6, 0)])
def test_lines_up_from_anywhere_over_the_strip(x, y, yaw):
    f = ready(wind=(0.1, 0.1))
    f.m.x, f.m.y, f.m.yaw = x, y, yaw
    f.run(0.6)
    assert f.c.start(7, f.now), f.c.note
    assert "lining up" in f.c.note
    while f.c._lining_up:
        f.run(0.1)
    assert f.c.stage and "go" in f.c.note, f.c.note
    assert abs(f.m.x) < 0.45 and abs(f.m.y - f.c._home) < 0.45 and abs(math.remainder(f.m.yaw, 360)) < 12
    assert NEAR in f.c._seen


def test_gives_up_when_it_cannot_line_up(monkeypatch):
    monkeypatch.setattr(C, "STEADY", (0.35, 0.0, 0.2))
    f = ready()
    end = f.stage(5)
    assert end["why"] == "could not line up" and end["seconds"] == pytest.approx(C.LINE_UP_LIMIT, abs=0.2)
    assert f.c.step(f.now, 0) is None and "You have control" in f.c.note
    assert "lined up" not in [name for name, _ in f.events]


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
    image = view(x, y, 3.0, yaw, grid=GRID)
    begin = view(0, GRID.centre(NEAR)[1], 3.0, 0.0, grid=GRID)
    c.see(c.locator.detect(begin), 0, 0, begin)
    lined_up(c, -2.6)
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
    c = C.Course(flow=Tracker, sharpness=lambda image: math.inf)
    begin = view(0, GRID.centre(NEAR)[1], 3.0, 0.0, grid=GRID)
    c.see(c.locator.detect(begin), 0, 0, (0, 0, 3, 0))
    lined_up(c, -2.6)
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


def test_measuring_keeps_to_the_line_and_heading():
    for scale in (0.6, 1.0, 1.4):
        f = Flight(scale=scale, delay=0.2, weather=steady((0.1, 0)))
        f.m.x, f.m.yaw = 0.4, 12
        f.run(0.6)
        assert f.stage(2)["done"]
        assert abs(f.m.x) < 0.4 and abs(math.remainder(f.m.yaw, 360)) < 5
        assert measured(f) == pytest.approx(SPEED * scale, rel=0.25)


def test_tracking_the_ground_bridges_unreadable_tags():
    def lasts(flow):
        f = ready(flow=flow)
        assert f.c.start(3, f.now)
        f.run(1)
        f.c.locator.solve = lambda seen, time: None         # in view, but too blurred to read
        began = f.now
        f.run(10)
        assert f.events[-1][1]["why"] == "no tag in view"
        return f.now - began

    class Blind(Tracker):
        def update(self, frame, hide=()):
            return None
    assert lasts(Tracker) == pytest.approx(C.NO_TAG_TRACKED, abs=0.2)
    f = Flight()
    f.c._new_flow = Blind
    assert f.c.start(3, f.now)
    f.c.locator.solve = lambda seen, time: None
    began = f.now
    f.run(10)
    assert f.now - began == pytest.approx(C.NO_TAG, abs=0.2)


def test_drifting_off_the_line_without_tags_ends_the_stage():
    f = ready()
    assert f.c.start(3, f.now)
    f.run(1)
    f.c.locator.solve = lambda seen, time: None
    f.m.weather._mean = (2.0, 0.0)
    f.run(10)
    assert f.events[-1][1]["why"] == "too far off the line"


def test_blurred_pictures_refuse_a_stage():
    fixtures = Path(__file__).parent / "fixtures"
    good = [cv2.imread(str(p)) for p in sorted((fixtures / "stones").glob("*-tag*.jpg"))]
    dusk = [cv2.imread(str(p)) for p in sorted((fixtures / "dusk").glob("*.jpg"))]
    assert len(good) > 5 and len(dusk) > 5
    tag = tags_seen(Flight().m, np.random.default_rng(1), C.TagLocator(GRID))
    for images, starts in ((good, True), (dusk, False)):
        c = C.Course()
        for i, image in enumerate(images):
            c.see(tag, i / 13, i / 13, image)
        assert c.start(1, len(images) / 13) == starts, c.note
        assert starts or "more light" in c.note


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
    f.m.yaw = 40
    f.run(0.6)
    assert not f.c.start(3, f.now) and "turn" in f.c.note
    f.m.yaw = 60                                    # too far even for the stages that line up
    f.run(0.6)
    assert not f.c.start(7, f.now) and "turn" in f.c.note
    f.m.z, f.m.y, f.m.yaw = 1.5, f.c.row_y(START), 0
    f.run(0.6)
    assert not f.c.start(1, f.now) and "height" in f.c.note
    f.m.z = 2.4                                     # allowed in flight, but too low to start
    f.run(0.6)
    assert not f.c.start(1, f.now) and "climb" in f.c.note
    f.m.z = 2.6
    f.run(0.6)
    assert f.c.start(1, f.now), f.c.note


def test_a_far_goal_does_not_weaken_line_keeping():
    f = ready(delay=0.2)
    f.m.x, f.m.y = 0.5, f.c.row_y(START)
    f.run(0.6)
    assert f.c.start(4, f.now)
    f.run(4)
    assert f.c.stage and abs(f.m.x) < 0.2


@pytest.mark.parametrize("scale", [0.6, 1.0, 1.4])
def test_holds_from_off_centre(scale):
    f = Flight(scale=scale, delay=0.2, weather=steady((0.1, 0.05)))
    f.m.x, f.m.y = 0.3, -0.3
    f.run(0.6)
    begin = len(f.track)
    assert f.stage(3)["done"]
    late = np.array([t[:2] for t in f.track[begin + 1000:]])
    assert np.hypot(*late.T).max() < 0.35


def test_leaning_is_not_mistaken_for_moving(monkeypatch):
    """The camera leans with the drone. Taking that for moving made it swing on 2026-12-29."""
    def swings():
        f = Flight(scale=1.4, moves=replace(REAL, tilt=7), weather=steady((0.1, 0.1)))
        f.m.x = 0.4
        f.run(0.6)
        assert f.c.start(3, f.now)
        begin = len(f.track)
        f.run(30)
        return f.events[-1][1]["done"], np.abs([t[0] for t in f.track[begin + 500:]] or [1]).max()
    done, aside = swings()
    assert done and aside < 0.3
    monkeypatch.setattr(steer, "LEAN", 0.0)
    done, aside = swings()
    assert not done or aside > 0.4


def test_a_much_livelier_drone_is_refused():
    f = Flight(scale=3.0)
    f.stage(2)
    assert not f.c.start(3, f.now) and "much livelier" in f.c.note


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
