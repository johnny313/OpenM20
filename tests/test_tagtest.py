"""The tag test must recover known values from a made-up camera."""
import threading
import time

import cv2
import numpy as np
import pytest
from PIL import Image

from m20_fly import cli, tagtest as T
from m20_sim import protocol as P

FOCAL, BEHIND = 930.0, 0.04       # deliberately not our estimate
PAGE = cv2.resize(np.array(T.sheet()), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
PX_PER_MM = 150 / 25.4


def look(distance, shift=(0, 0), blur=0.6, noise=3, rng=np.random.default_rng(0)):
    """The page seen square-on from `distance`, moved by `shift` pixels."""
    s = FOCAL / (distance + BEHIND) / 1000 / PX_PER_MM * 3          # drawn 3x larger
    h, w = PAGE.shape
    place = np.array([[s, 0, 3 * (320 + shift[0]) - s * w / 2],
                      [0, s, 3 * (176 + shift[1]) - s * h / 2], [0, 0, 1.0]])
    big = cv2.warpPerspective(PAGE, place, (1920, 1056), flags=cv2.INTER_AREA, borderValue=110)
    image = cv2.GaussianBlur(cv2.resize(big, (640, 352), interpolation=cv2.INTER_AREA), (0, 0), blur)
    image = np.clip(image + rng.normal(0, noise, image.shape), 0, 255).astype(np.uint8)
    return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


def test_page_is_true_size_and_every_tag_reads():
    found = T.TagLocator().detect_all(np.array(T.sheet()))
    assert set(found) == set(T.MM)
    for tag, corners in found.items():
        assert T._side(corners) / 300 * 25.4 == pytest.approx(T.MM[tag], abs=0.4)


def test_recovers_focal_length_and_lens_position():
    points = []
    for d in (1, 1.5, 2, 3):
        _, sizes, errors = T.study([(i / 13, look(d)) for i in range(6)])
        points.append((d, np.median(sizes)))
    focal, behind, misfit = T.fit_focal(points)
    assert focal == pytest.approx(FOCAL, rel=0.01)
    assert behind == pytest.approx(BEHIND, abs=0.02)
    assert misfit < 0.01


def test_focal_needs_two_distances():
    assert T.fit_focal([(1, 160), (1.1, 150)]) is None


def test_misses_are_counted_but_tags_outside_the_picture_are_not():
    sightings, _, _ = T.study([(i / 13, look(3)) for i in range(6)])
    tiny = [s for s in sightings if s.tag == 104]
    assert len(tiny) == 6 and not any(s.found for s in tiny)       # about 7 px: too small
    assert all(s.found for s in sightings if s.tag == T.MAIN)
    sightings, _, _ = T.study([(i / 13, look(1, shift=(0, 80))) for i in range(6)])
    assert {s.tag for s in sightings} == {T.MAIN}                  # the small row is cut off


def test_a_missed_main_tag_is_counted_from_its_neighbours():
    frames = [(i / 13, look(2)) for i in range(7)]
    frames[3] = (3 / 13, np.full((352, 640, 3), 90, np.uint8))
    sightings, _, _ = T.study(frames)
    assert [s.found for s in sightings if s.tag == T.MAIN].count(False) == 1


def test_speed():
    sightings, _, _ = T.study([(i / 13, look(2, shift=(20 * i - 60, 0))) for i in range(7)])
    assert np.median([s.speed for s in sightings]) == pytest.approx(260, rel=0.05)


def test_smallest_reliable_needs_every_larger_size_too():
    assert T.smallest_reliable([(20, 25, 99, 100), (30, 35, 50, 100), (40, 50, 99, 100),
                                (60, 80, 100, 100), (80, 120, 1, 2)]) == 40
    assert T.smallest_reliable([(60, 80, 5, 100)]) is None


def test_plan_prefers_closer_tags():
    rows = {(s, z): (none, one, good) for s, z, none, one, good
            in T.plan(1050, 0.2, 40, spacings=(0.5, 0.75), n=150)}
    assert rows[0.75, 2.0][0] > 0.15 > 0.03 > rows[0.5, 2.0][0]
    assert rows[0.5, 3.0][2] > 0.9


def test_record_and_report(drone, tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    monkeypatch.chdir(tmp_path)
    d = drone(transport="classic", variant=P.GL, model_id=101)
    real = cli.Window

    class Pressed(real):
        def __init__(self, title):
            super().__init__(title)
            threading.Thread(target=self.press, daemon=True).start()

        def press(self):
            for _ in range(20):         # ignored until there is video
                time.sleep(0.2)
                if not self.pg.get_init():
                    return
                self.pg.event.post(self.pg.event.Event(self.pg.KEYDOWN, key=self.pg.K_SPACE))
    monkeypatch.setattr(cli, "Window", Pressed)
    for distance in (1, 2):
        picture = Image.fromarray(look(distance))
        d._picture = lambda: picture
        assert cli.main(["tagtest", "record", "--distance", str(distance), "--seconds", "2.5",
                         "--control-port", str(d.cfg.control_port),
                         "--rtsp-port", str(d.cfg.rtsp_port)]) == 0
    assert not d.log                    # no flight frames: it can't move the drone
    capsys.readouterr()
    assert cli.main(["tagtest", "report"]) == 0
    out = capsys.readouterr().out
    focal = float(out.split("focal length ")[1].split(" ")[0])
    assert focal == pytest.approx(FOCAL, rel=0.02)
    assert "Corner error" in out and "0.75 m" in out
    print(out)
