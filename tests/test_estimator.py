"""Flow and estimator against the simulator's true position, with 300 ms old pictures."""
import math
import random
import subprocess
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import pytest

from m20_fly.control import Controller, Target, wrap
from m20_fly.estimator import Estimator
from m20_fly.flow import Flow, Motion
from m20_fly.replay import Replay
from m20_fly.tags import TagLocator, tag_image
from m20_fly.types import Frame, PoseFix
from m20_sim import protocol as P
from m20_sim.conditions import Conditions, Weather
from m20_sim.ground import view
from m20_sim.sim import FlightModel

DT, DELAY = 0.01, 0.3
ROUTE = [Target(0, 0, 3), Target(1, 0.5, 3), Target(-0.5, 0.75, 3, math.radians(90))]


def fly(seconds, look, conditions=None, seed=1, seen=lambda t: True):
    """Fly the route by the estimate. look(model, time) gives (fix, motion) for a picture.

    Return [(seconds, metres off, radians off, distance to target, estimator drift)].
    """
    m, e, control = FlightModel(measured=True, weather=Weather(conditions, seed)), Estimator(), Controller()
    m.mode, m.z = "flying", 2.5
    coming, log, start = deque(), [], 100.0
    for i in range(round(seconds / DT)):
        now, t = start + i * DT, i * DT
        if i % 8 == 0 and seen(t):
            coming.append((now + DELAY, look(m, now)))
        while coming and coming[0][0] <= now + 1e-9:
            fix, motion = coming.popleft()[1]
            if motion:
                e.add_motion(motion)
            if fix:
                e.add_fix(fix, now)
        if i % 5 == 0:
            s, target = e.state(now), ROUTE[min(len(ROUTE) - 1, int(t / 10))]
            c = control.update(s, target, e.drift) if s else P.Controls()
            e.sent(now, c)
            m.command(P.GL, c, now)
            if s:
                log.append((t, math.dist((s.x, s.y, s.z), (m.x, m.y, m.z)),
                            abs(wrap(s.heading - math.radians(m.yaw))),
                            math.dist((m.x, m.y, m.z), (target.x, target.y, target.z)), e.drift))
        m.step(DT, now)
    return log


def noisy(seed=0):
    r = random.Random(seed)
    return lambda m, now: (PoseFix(now, m.x + r.gauss(0, 0.02), m.y + r.gauss(0, 0.02), m.z + r.gauss(0, 0.03),
                                   wrap(math.radians(m.yaw) + r.gauss(0, 0.01)), (1,), 0.03), None)


def rendered(tags=True):
    locator, flow = TagLocator(), Flow()

    def look(m, now):
        frame = Frame(view(m.x, m.y, m.z, math.radians(m.yaw)), now, now)
        return locator.locate(frame) if tags else None, flow.update(frame)
    return look


def worst(log, after, column=1):
    return max(row[column] for row in log if row[0] >= after)


def test_within_15_cm_from_rendered_video():
    log = fly(30, rendered())
    assert worst(log, 2) < 0.15 and worst(log, 2, 2) < math.radians(8)
    for end in (10, 20, 30):
        assert max(d for t, _, _, d, _ in log if end - 1 < t < end) < 0.2


def test_wind_is_learned_and_corrected():
    log = fly(30, noisy(), Conditions(wind=0.3))
    mean = Weather(Conditions(wind=0.3), 1)._mean
    assert math.dist(log[-1][4], mean) < 0.1
    assert worst(log, 3) < 0.15
    assert max(d for t, _, _, d, _ in log if t > 27) < 0.2


def test_a_video_gap():
    log = fly(20, noisy(), Conditions(wind=0.2), seen=lambda t: not 8 < t < 10)
    assert worst(log, 3) < 0.5              # it only has the sticks and the learned wind
    assert worst(log, 12) < 0.15


def test_motion_alone_carries_on_between_tags():
    look, flow_only = rendered(), {"on": False}
    locator_look = look

    def without_tags(m, now):
        fix, motion = locator_look(m, now)
        return (None if 5 < now - 100 < 8 else fix), motion
    log = fly(12, without_tags, Conditions(wind=0.3, gusts=0.1))
    assert max(e for t, e, *_ in log if 5 < t < 8.3) < 0.3


@pytest.mark.parametrize("move, field, sign", [
    (dict(x=0.4), "right", 1), (dict(y=0.3), "forward", 1),
    (dict(z=3.15), "climb", 1), (dict(heading=0.05), "turned", 1), (dict(heading=-0.05), "turned", -1)])
def test_flow_signs_and_size(move, field, sign):
    flow, place = Flow(), dict(x=0.3, y=0.2, z=3.0, heading=0.0)
    flow.update(Frame(view(**place), 0, 0))
    motion = flow.update(Frame(view(**{**place, **move}), 0.1, 0.1))
    size = 0.1 / 3 if field in ("right", "forward") else 0.05
    assert getattr(motion, field) == pytest.approx(sign * size, rel=0.08)
    for other in {"right", "forward", "climb", "turned"} - {field}:
        assert abs(getattr(motion, other)) < 0.004


def test_one_wrong_fix_is_ignored_but_a_real_jump_is_not():
    e = Estimator()
    at = lambda t, x: PoseFix(t, x, 0, 3, 0, (1,), 0.02)
    for i in range(20):
        assert e.add_fix(at(i * 0.08, 0.0), i * 0.08)
    assert not e.add_fix(at(1.6, 1.5), 1.6)
    assert e.state(1.6).x == pytest.approx(0, abs=0.05)
    used = [e.add_fix(at(1.7 + i * 0.08, 1.5), 1.7 + i * 0.08) for i in range(6)]
    assert used[-1] and e.state(2.1).x == pytest.approx(1.5, abs=0.05)


def test_fix_age_counts_from_use_and_old_fixes_are_dropped():
    e = Estimator()
    assert e.state(1) is None
    e.add_fix(PoseFix(10.0, 0, 0, 3, 0, (1,), 0.02), 10.3)
    assert e.state(10.4).fix_age == pytest.approx(0.1)
    assert not e.add_fix(PoseFix(9.0, 0, 0, 3, 0, (1,), 0.02), 10.4)


def test_bunched_pictures_dont_look_like_speed():
    e = Estimator()
    for i in range(20):
        e.add_fix(PoseFix(i * 0.08, 0, 0, 3, 0, (1,), 0.02), i * 0.08)
    # 3 cm of movement, but the capture times say it took 5 ms; then a plainly wrong match.
    e.add_motion(Motion(1.52, 1.525, 0.01, 0, 0, 0))
    e.add_motion(Motion(1.525, 1.6, 0, 0, 0.3, 0))
    s = e.state(1.7)
    assert max(map(abs, (s.vx, s.vy, s.vz))) < 0.05


def test_a_fast_slide_is_believed_once_it_lasts():
    """As on 2026-12-29, when it slid over 1 m to the right and every motion was refused."""
    def after(*speeds):
        e = Estimator()
        for i in range(20):
            e.add_fix(PoseFix(i * 0.08, 0, 0, 3, 0, (1,), 0.02), i * 0.08)
        for i, speed in enumerate(speeds):
            e.add_motion(Motion(1.52 + i * 0.08, 1.6 + i * 0.08, speed * 0.08 / 3, 0, 0, 0))
        return e.state(1.52 + len(speeds) * 0.08).vx
    assert abs(after(2.5)) < 0.1                    # one alone may be a wrong match
    assert abs(after(2.5, 2.4)) < 0.1               # two may be the drone leaning over
    assert abs(after(2.5, -2.5, 2.5, -2.5)) < 0.1   # these disagree
    assert abs(after(2.5, 2.5, 0.0, 2.5, 2.5)) < 0.1    # and these don't last
    assert after(2.5, 2.4, 2.5, 2.4) == pytest.approx(2.4, abs=0.2)


@pytest.mark.slow
def test_yaw_response_in_the_real_flight(tmp_path):
    """The two large turns with the camera pointing down, seen by picture motion alone.

    The estimator isn't scored here: it already contains the yaw response.
    """
    folder = Path(__file__).parent.parent / "captures/2026-12-24-flysky"
    parts = b"".join((folder / f"flight-video.pcap.tar.xz.part{i}").read_bytes() for i in (0, 1))
    subprocess.run(["tar", "xJ", "-C", tmp_path], input=parts, check=True)
    e, flow, pairs = Estimator(), Flow(), []
    for when, kind, value in Replay(next(tmp_path.glob("*.pcap"))).events():
        if kind == "controls":
            e.sent(when, value)
        elif kind == "jpeg" and (720 < when < 725 or 795 < when < 801):
            motion = flow.update(Frame(cv2.imdecode(np.frombuffer(value[0], np.uint8), 1), value[1], when))
            if e._time is None:
                e._restart(PoseFix(value[1], 0, 0, 3, 0, (1,), 0.02), when)
            if motion:
                # What the yaw model alone expects between these two pictures.
                e._advance(motion.start)
                before = e._axes[3].x[0]
                e._advance(motion.end)
                pairs.append((math.degrees(e._axes[3].x[0] - before), math.degrees(motion.turned)))
        elif when > 802:
            break
    asked, seen = np.array([p for p in pairs if abs(p[0]) > 0.3]).T
    assert len(asked) > 30
    assert np.median(seen / asked) == pytest.approx(1, abs=0.1)
    assert np.corrcoef(asked, seen)[0, 1] > 0.93


def test_flow_ignores_what_it_is_told_to_hide():
    """A tag that slides over plain ground counts as motion only while it isn't hidden."""
    def picture(shift):
        image = np.full((352, 640, 3), 120, np.uint8)
        image[90:250, 200 + shift:360 + shift] = tag_image(3)[..., None]
        return image
    cover = [np.array([[180, 70], [400, 70], [400, 270], [180, 270]])]
    for hide, found in ((), True), (cover, False):
        flow = Flow()
        flow.update(Frame(picture(0), 0.0, 0.0), hide)
        assert (flow.update(Frame(picture(6), 0.1, 0.1), hide) is not None) == found
