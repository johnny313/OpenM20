"""`cli.py course` over the network against the simulator, flown by key presses."""
import json
import math
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from m20_fly import cli, course
from m20_fly.pilot import LOOK
from m20_fly.replay import Replay
from m20_sim import protocol as P
from m20_sim.sim import REAL


@pytest.fixture(autouse=True)
def no_screen(monkeypatch, tmp_path):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    monkeypatch.chdir(tmp_path)


def fly(monkeypatch, d, plan, first=lambda tap, until: None):
    """Run `course` while plan(tap, hold, free, until, flight) presses keys. Return its log."""
    problems, flights, over, pilots = [], [], threading.Event(), []

    def until(condition, seconds=10):
        end = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > end:
                raise AssertionError(f"timed out; drone {d.model.mode} z={d.model.z:.2f}, "
                                     f"course: {flights[0].note}")
            time.sleep(0.01)

    def pilot():
        import pygame
        code = pygame.key.key_code
        post = lambda kind, key: pygame.event.post(pygame.event.Event(kind, key=code(key)))
        hold = lambda key: post(pygame.KEYDOWN, key)
        free = lambda key: post(pygame.KEYUP, key)
        tap = lambda key: (hold(key), free(key))
        try:
            until(lambda: flights and flights[0].fix is None and d.viewers)
            first(tap, until)
            tap("space")
            until(lambda: d.model.mode == "flying")
            hold("w")
            until(lambda: d.model.z > 2.9)
            free("w")
            time.sleep(1)
            plan(tap, hold, free, until, flights[0])
        except AssertionError as e:
            problems.append(str(e))
        tap("escape")
        if not over.wait(0.5):          # a late key would reach the next test's window
            tap("escape")

    class Window(cli.Window):
        def __init__(self, title):
            super().__init__(title)
            pilots.append(threading.Thread(target=pilot, daemon=True))
            pilots[0].start()

    class Kept(course.Course):
        def __init__(self, *a):
            super().__init__(*a)
            flights.append(self)

    class Button(cli.Pilot):
        def __init__(self, *a):
            super().__init__(*a)
            flights[0].pilot = self
    monkeypatch.setattr(cli, "Pilot", Button)
    monkeypatch.setattr(cli, "Window", Window)
    monkeypatch.setattr(cli, "Course", Kept)
    code = cli.main(["course", "--control-port", str(d.cfg.control_port),
                     "--rtsp-port", str(d.cfg.rtsp_port)])
    over.set()
    pilots[0].join(5)
    assert not problems and code == 0
    run = next(Path("runs").iterdir())
    assert "Code:" in (run / "notes.md").read_text()
    return run, [json.loads(x) for x in (run / "events.jsonl").read_text().splitlines()]


def strip(drone, **kw):
    g = course.STRIP
    return drone(variant=P.GL, model_id=101, policy=REAL, camera="down", hud=False, columns=g.columns,
                 rows=g.rows, spacing=g.spacing, first=g.first, truth="truth.jsonl", **kw)


def test_takeover_and_link_drop(drone, monkeypatch, capsys):
    d = strip(drone)

    def plan(tap, hold, free, until, flight):
        tap("2")
        until(lambda: flight.stage)
        until(lambda: not flight.stage, 15)
        tap("3")
        until(lambda: flight.stage)
        time.sleep(1)
        hold("up")                              # the pilot takes over
        until(lambda: not flight.stage, 1)
        until(lambda: d.model.controls.pitch == 173, 1)
        free("up")
        tap("3")
        until(lambda: flight.stage)
        d._flight = d._video = d._replies = lambda _: None      # the radio link is gone
        until(lambda: d.model.mode == "ground", 12)
        assert flight.pilot.may_have_landed and not flight.stage
        del d._flight, d._video, d._replies
        time.sleep(2)
        tap("space")
        time.sleep(2)
        assert d.model.mode == "ground", "one press made it take off"
    _, events = fly(monkeypatch, d, plan)
    names = [e["event"] for e in events]
    whys = [e["why"] for e in events if e["event"] == "stage end"]
    assert whys[:2] == ["", "pilot"] and whys[2] in ("no video", "link lost (replies)")
    assert "link lost" in names and "press held back" in names and names.count("toggle") == 1
    assert LOOK.startswith("LINK LOST")


def test_lost_video_does_not_stop_a_landing(monkeypatch, drone):
    """As on 2026-12-28: the video goes, the drone flies on, and the first press must land it."""
    d = strip(drone)

    def plan(tap, hold, free, until, flight):
        tap("1")
        until(lambda: flight.stage)
        d._video = lambda _: None
        until(lambda: not flight.stage, 3)
        time.sleep(3)
        assert d.model.mode == "flying" and not flight.pilot.may_have_landed
        tap("space")
        until(lambda: d.model.mode == "ground", 8)
    _, events = fly(monkeypatch, d, plan)
    names = [e["event"] for e in events]
    assert names.count("toggle") == 2 and "press held back" not in names and "link lost" not in names
    assert any(e["event"] == "video lost" and "no video" in e["why"] for e in events)


def test_camera_keys_work_only_on_the_ground(monkeypatch, drone):
    d = strip(drone)
    asked = lambda: [data for data in sent if data[:1] in (b"\6", b"\x09")]
    sent, send = [], cli.Link._send
    monkeypatch.setattr(cli.Link, "_send", lambda self, data: (sent.append(data), send(self, data)))

    def first(tap, until):
        for n, key in enumerate("cvc", 1):
            tap(key)
            until(lambda: len(asked()) == n)
            time.sleep(1.5)                     # the video reconnects
            until(lambda: d.viewers)

    def plan(tap, hold, free, until, flight):
        tap("c")
        time.sleep(0.5)
        until(lambda: flight.fix)               # and pictures still arrive
        tap("space")
        until(lambda: d.model.mode == "ground")
    _, events = fly(monkeypatch, d, plan, first)
    assert asked() == [b"\x06\x02", b"\x09\x02", b"\x06\x01"]
    assert [(e["what"], e["number"]) for e in events if e["event"] == "switch"] == [
        ("camera", 2), ("screen", 2), ("camera", 1)]
    assert any(e["event"] == "fix" for e in events)


def test_after_an_emergency_stop_it_knows_that_it_flies_again(monkeypatch, drone):
    d, sent, send = strip(drone), [], cli.Link._send
    monkeypatch.setattr(cli.Link, "_send", lambda self, data: (sent.append(data), send(self, data)))

    def plan(tap, hold, free, until, flight):
        tap("x")
        until(lambda: d.model.mode == "ground")
        time.sleep(2.2)                         # the link refuses a press this soon after a stop
        tap("space")
        until(lambda: d.model.mode == "flying")
        tap("c")
        until(lambda: "only on the ground" in flight.pilot.note, 1)
        tap("escape")
        time.sleep(0.5)
        assert "FLYING" in flight.pilot.note and not flight.pilot.quit
        assert d.model.mode == "flying"
        tap("space")
        until(lambda: d.model.mode == "ground")
    fly(monkeypatch, d, plan)
    assert not [data for data in sent if data[:1] == b"\6"]


def test_failing_vision_leaves_the_pilot_in_control(monkeypatch, drone):
    d = strip(drone)

    def plan(tap, hold, free, until, flight):
        tap("1")
        until(lambda: flight.stage)

        def fail(image):
            raise RuntimeError("broken")
        flight.locator.detect = fail
        until(lambda: not flight.stage, 2)
        hold("up")
        until(lambda: d.model.controls.pitch == 173, 1)
        free("up")
        tap("space")
        until(lambda: d.model.mode == "ground")
    _, events = fly(monkeypatch, d, plan)
    assert [e["why"] for e in events if e["event"] == "stage end"] == ["vision failed"]
    assert sum(e["event"] == "vision failed" for e in events) == 1


@pytest.mark.slow
def test_the_whole_flight(drone, monkeypatch):
    """All seven stages, with wind and video delay. The rehearsal for the real flight."""
    from m20_sim.conditions import Conditions
    # With the rest of the way this makes about 0.18 s; the real drone has 0.15
    d = strip(drone, seed=1, conditions=Conditions(wind=0.07, gusts=0.05, video_delay=0.1))

    def plan(tap, hold, free, until, flight):
        def nudge(axis, less, more, goal):      # as the pilot would, back to the line
            away = lambda: getattr(d.model, axis) - goal
            if abs(away()) > 0.3:
                key = less if away() > 0 else more
                hold(key)
                until(lambda: abs(away()) < 0.3)
                free(key)
                time.sleep(1)

        for number in range(1, 8):
            nudge("x", "left", "right", 0)
            nudge("y", "down", "up", 0 if number < 5 else flight.row_y(course.STRIP.rows - 1))
            tap(str(number))
            until(lambda: flight.stage, 3)
            until(lambda: not flight.stage, 100)
            print(flight.note)
        tap("space")
        until(lambda: d.model.mode == "ground")
    run, events = fly(monkeypatch, d, plan)
    ends = [e for e in events if e["event"] == "stage end"]
    assert [e["stage"] for e in ends] == list(range(1, 8))
    assert ends[0]["done"] or ends[0]["why"] == "too far off the line"      # drifted, uncorrected
    assert all(e["done"] for e in ends[1:5])

    steps = np.diff([e["time"] for e in events if e["event"] == "nav"])
    print(f"steering steps: 99% under {np.percentile(steps, 99) * 1000:.0f} ms")
    assert np.percentile(steps, 99) < 0.15      # the link centres the sticks after 0.3 s
    far = [e for e in events if e["event"] == "found" and e["after"] > 2]
    off, blind = (np.median([math.hypot(e[a + "dx"], e[a + "dy"]) for e in far]) for a in ("", "blind_"))
    print(f"{len(far)} gaps over 2 s: typically {off:.2f} m off, {blind:.2f} m without tracking")
    assert off < 0.3

    truth = [json.loads(line) for line in Path("truth.jsonl").read_text().splitlines()[:-1]]
    column = lambda k: np.array([r[k] for r in truth])
    fixes = [e for e in events if e["event"] == "fix"]

    def misses(events):
        when = np.array([e["time"] - e["age"] * (e["event"] == "fix") for e in events]) - 0.2   # video delay
        return np.hypot(*(np.array([e[k] for e in events]) - np.interp(when, column("time"), column(k))
                          for k in "xy"))
    miss, steering = misses(fixes), misses([e for e in events if e["event"] == "nav"])
    several = np.array([len(e["tags"]) > 1 for e in fixes])     # with one, tilt is a guess
    print(f"{len(fixes)} fixes, median error {np.median(miss[several]) * 100:.1f} cm with two tags in "
          f"view ({several.mean():.0%}), {np.median(miss[~several]) * 100:.1f} cm with one")
    print(f"the steering's own position: median error {np.median(steering) * 100:.1f} cm")
    assert np.median(miss[several]) < 0.15 and np.median(miss[~several]) < 0.4
    assert np.median(steering) < 0.15
    assert ends[0]["time"] - ends[0]["seconds"] > truth[0]["time"]
    assert ends[-1]["time"] < truth[-1]["time"]
    pictures = sum(kind == "jpeg" for _, kind, _ in Replay(run / "packets.pcap").events())
    assert pictures > 1500 and not math.isnan(miss.max())
