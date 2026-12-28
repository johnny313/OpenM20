"""The take off/land button and the keys, without a window or network."""
import pytest

from m20_fly.pilot import LOOK, Pilot


class Drone:
    """Stands in for Link."""
    def __init__(self):
        self.last_reply_time, self.stalls, self.up, self.accepts, self.stops = 0.0, [], True, True, 0

    def press_toggle(self):
        return self.accepts

    def emergency_stop(self):
        self.stops += 1

    def alive(self):
        return self.up


class Keys:
    held = set()

    def __init__(self):
        self.new = []

    def pressed(self):
        new, self.new = self.new, []
        return new


@pytest.fixture
def pilot():
    p = Pilot(Drone(), Keys())
    p.tap = lambda now, *keys, **kw: (p.window.new.extend(keys), p.keys(now, **kw))[1]
    return p


def drop(p, gone, now):
    """Lose replies or sending at `now`."""
    p.link.last_reply_time = now - 2.6 if gone == "replies" else now
    if gone == "sending":
        p.link.stalls.append((now, 0.6))
    assert p.watch(now) == gone
    p.link.last_reply_time = now


@pytest.mark.parametrize("gone", ["replies", "sending"])
def test_after_a_link_drop_one_press_is_held_back(pilot, gone):
    p = pilot
    assert p.press(10) and p.flying
    p.link.last_reply_time = 10
    p.link.stalls.append((10, 0.15))
    assert p.watch(11.9) is None            # normal pauses
    drop(p, gone, 20)
    assert p.flying is None and LOOK in p.alert(20)
    assert not p.press(21)
    assert p.press(22)                      # looked, pressed again
    drop(p, gone, 30)
    assert not p.press(31)
    assert p.press(39)                      # the pilot has 10 s to look
    drop(p, gone, 50)
    assert not p.press(51)
    assert not p.press(62)                  # too slow: warned again


def test_a_link_drop_before_take_off_does_not_matter(pilot):
    pilot.link.stalls.append((1, 0.9))
    assert pilot.watch(99) is None and pilot.press(99) and pilot.flying


def test_escape_warns_in_the_air_but_not_on_the_ground(pilot):
    p = pilot
    p.tap(10, "space")
    p.tap(20, "escape")
    assert not p.quit and "FLYING" in p.note
    p.tap(24, "escape")                     # too slow to count as the second
    assert not p.quit
    p.tap(26, "escape")
    assert p.quit
    p.quit = False
    p.tap(30, "space")
    p.tap(40, "escape")
    assert p.quit


def test_an_emergency_stop_means_it_is_down(pilot):
    p = pilot
    p.tap(10, "space")
    p.tap(12, "x")
    assert p.link.stops == 1 and p.flying is False
    p.tap(20, "space")
    assert p.flying
    p.tap(30, "escape")
    assert not p.quit and "FLYING" in p.note


def test_an_emergency_stop_without_a_link_settles_nothing(pilot):
    pilot.tap(10, "space")
    pilot.link.up = False
    pilot.tap(12, "x")
    assert pilot.flying is None


def test_refused_and_disallowed_presses_change_nothing(pilot):
    pilot.link.accepts = False
    pilot.tap(10, "space")
    assert pilot.flying is False
    pilot.link.accepts = True
    assert pilot.tap(11, "space", space=False) == ["space"]
    assert pilot.flying is False


def test_video_loss_is_shown_only_in_the_air(pilot):
    assert pilot.alert(5, video=False) == ""
    pilot.press(10)
    assert "NO VIDEO" in pilot.alert(11, video=False) and pilot.alert(11) == ""
