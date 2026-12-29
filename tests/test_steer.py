"""What the sparse-tag test needs from its steering. Add any other version to KINDS."""
import math

import numpy as np
import pytest

from m20_fly import steer as S
from m20_fly.control import wrap
from m20_fly.flow import Motion
from m20_fly.types import Controls, PoseFix, State

KINDS = [S.Steering]
SPEED = S.SPEED


def fix(t, x=0.0, y=0.0, heading=0.0, error=0.03):
    return PoseFix(t, x, y, 3.0, heading, (0, 1), error)


def at(x=0.0, y=0.0, heading=0.0, vx=0.0, vy=0.0, time=0.0):
    return State(time, x, y, 3.0, vx, vy, 0.0, heading, 0.1)


def drive(p, controls, start, seconds, fixes=None):
    """Send `controls` for a while. fixes(t) gives (x, y, heading) at 12 Hz."""
    for i in range(round(seconds * 100)):
        t = start + i / 100
        if i % 5 == 0:
            p.sent(controls, t)
        if fixes and i % 8 == 0:
            p.fix(fix(t, *fixes(t)), t)
    return start + seconds


@pytest.mark.parametrize("new", KINDS)
class TestPosition:
    def test_nothing_before_the_first_fix(self, new):
        p = new()
        p.sent(Controls(), 0)
        assert p.state(0.1) is None

    @pytest.mark.parametrize("controls, x, y", [
        (Controls(pitch=148), 0, 1), (Controls(pitch=108), 0, -1),
        (Controls(roll=148), 1, 0), (Controls(roll=108), -1, 0)])
    def test_carries_on_between_tags(self, new, controls, x, y):
        p = new()
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, 0))
        t = drive(p, controls, t, 4)
        s = p.state(t)
        far = 20 * SPEED * (4 - S.LAG)
        assert (s.x, s.y) == pytest.approx((x * far, y * far), abs=0.08)
        assert (s.vx, s.vy) == pytest.approx((x * 20 * SPEED, y * 20 * SPEED), abs=0.05)
        assert s.z == pytest.approx(3) and s.fix_age == pytest.approx(4, abs=0.2) and s.time == t

    def test_forward_follows_the_heading(self, new):
        p = new()
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, math.pi / 2))       # faces +x
        t = drive(p, Controls(pitch=148), t, 3)
        s = p.state(t)
        assert s.x > 0.8 and abs(s.y) < 0.1

    def test_yaw_above_centre_turns_clockwise(self, new):
        p = new()
        t = drive(p, Controls(), 0, 2, lambda t: (0, 0, 0))
        t = drive(p, Controls(yaw=158), t, 1)
        assert 10 < math.degrees(p.state(t).heading) < 32

    def test_wind_is_learned_and_remembered(self, new):
        p = new()
        t = drive(p, Controls(), 0, 6, lambda t: (0.2 * t, 0, 0))
        t = drive(p, Controls(), t, 5)
        s = p.state(t)
        assert s.x == pytest.approx(0.2 * t, abs=0.15) and s.vx == pytest.approx(0.2, abs=0.04)

    def test_a_new_tag_corrects_it(self, new):
        p = new()
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, 0))
        t = drive(p, Controls(), t, 6)
        t = drive(p, Controls(), t, 1.5, lambda t: (0.5, -0.4, 0.1))
        s = p.state(t)
        assert (s.x, s.y, s.heading) == pytest.approx((0.5, -0.4, 0.1), abs=0.1)
        assert s.fix_age < 0.2

    def test_a_late_fix_counts_at_its_own_time(self, new):
        p = new()
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, 0))
        t = drive(p, Controls(pitch=158), t, 3)
        before = p.state(t)
        then = t - 0.3
        p.fix(fix(then, 0, before.y - 0.3 * 30 * SPEED), t)
        assert p.state(t).y == pytest.approx(before.y, abs=0.05)

    def test_heading_wraps(self, new):
        p = new()
        rng = np.random.default_rng(0)
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, wrap(math.pi + rng.normal(0, 0.02))))
        assert abs(p.state(t).heading) > 3.0


@pytest.mark.parametrize("new", KINDS)
class TestSteer:
    @pytest.mark.parametrize("heading", [0, 0.6, math.pi / 2, math.pi, -2])
    @pytest.mark.parametrize("target", [(1, 0), (-1, 0), (0, 1), (0, -1)])
    def test_pushes_towards_the_target(self, new, heading, target):
        c = new().controls(at(heading=heading), (*target, heading))
        x, y = S.to_ground(c.pitch - 128, c.roll - 128, heading)
        push = np.array([x, y]) / np.hypot(x, y)
        assert push @ target > 0.95

    def test_stays_put_on_target(self, new):
        assert new().controls(at(), (0, 0, 0)) == Controls()

    def test_within_limits_and_no_buttons(self, new):
        steer = new(limit=30)
        for i in range(400):
            c = steer.controls(at(50, -50, 2, time=i / 20), (0, 0, -2))
            assert all(98 <= v <= 158 for v in (c.roll, c.pitch, c.yaw))
            assert c.throttle == 128 and not (c.takeoff or c.land or c.stop or c.flip)

    @pytest.mark.parametrize("heading, target, side", [(0, 0.5, 1), (0, -0.5, -1), (3.0, -3.0, 1)])
    def test_turns_the_short_way(self, new, heading, target, side):
        assert (new().controls(at(heading=heading), (0, 0, target)).yaw - 128) * side > 0

    def test_makes_up_for_wind(self, new):
        """On target but carried to the right, it leans to the left, by about the right amount."""
        p = new()
        t = drive(p, Controls(), 0, 8, lambda t: (0.2 * (t - 8), 0, 0))
        assert p.controls(p.state(t), (0, 0, 0)).roll - 128 == pytest.approx(-0.2 / SPEED, abs=4)

    def test_ground_motion_shows_a_gust(self, new):
        """Without a tag, seeing the ground slide must move the estimate."""
        p = new()
        t = drive(p, Controls(), 0, 3, lambda t: (0, 0, 0))
        for i in range(39):
            p.sent(Controls(), t)
            p.motion(Motion(t, t + 1 / 13, 0.3 / 13 / 3, 0, 0, 0))      # 0.3 m/s, 3 m up
            t += 1 / 13
        s = p.state(t)
        assert s.x == pytest.approx(0.9, abs=0.15) and abs(s.y) < 0.05 and s.fix_age > 2.5


def test_measure_needs_a_push():
    sent = [(i / 20, Controls()) for i in range(100)]
    assert S.measure(sent, [fix(i / 12) for i in range(60)]) is None
    assert S.measure([], []) is None


@pytest.mark.parametrize("heading", [0.0, 1.0, -2.0])
def test_removes_the_error_from_leaning(heading):
    p = S.Steering(delay=0.15)
    p.sent(Controls(), 0.0)
    p.sent(Controls(pitch=158, roll=108), 1.0)          # forward and left
    lean = 30 * S.LEAN * 3, -20 * S.LEAN * 3            # metres at 3 m
    s, c = math.sin(heading), math.cos(heading)
    seen = -(lean[0] * s + lean[1] * c), -(lean[0] * c - lean[1] * s)       # where it seems to be
    level = p.level_fix(fix(2.0, *seen, heading))
    assert (level.x, level.y) == pytest.approx((0, 0), abs=0.005)
    early = p.level_fix(fix(1.1, 0.5, 0.5, heading))    # the video doesn't show the push yet
    assert (early.x, early.y) == (0.5, 0.5)
    jump = p.level_motion(Motion(1.1, 2.0, -lean[1] / 3, -lean[0] / 3, 0.0, 0.0))
    assert (jump.forward, jump.right) == pytest.approx((0, 0), abs=0.002)
