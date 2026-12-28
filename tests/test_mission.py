"""The mission and every failsafe in PLAN.md, on the simulator's flight model and a fake clock."""
import math
from dataclasses import replace

import pytest

from m20_fly import mission as M
from m20_fly.control import Target, wrap
from m20_fly.mission import Mission, Phase, Plan
from m20_fly.types import State
from m20_sim import protocol as P
from m20_sim.sim import FlightModel

DT = 0.01
FENCE = (-2.5, 2.5), (-2.5, 2.5), (0, 4)
FAR = Plan((Target(2, 0, 2),), FENCE)


class World:
    """Drone, link and position source. Set the flags to break things."""

    def __init__(self, plan=FAR):
        self.m, self.now, self.start = FlightModel(measured=True), 50.0, 50.0
        self.video = self.heard = self.replies = True
        self.wind, self.wall = (0, 0), math.inf
        self.fixed, self.replied, self.known = -math.inf, 50.0, None
        self.pressed, self.stopped, self.presses = -math.inf, -math.inf, 0
        self.sent, self.drift = P.Controls(), (0, 0)
        self.mission = Mission(plan, self.press, self.stop)

    def press(self):                    # as Link.press_toggle
        if self.now - self.pressed < 2:
            return False
        self.pressed, self.presses = self.now, self.presses + 1
        return True

    def stop(self):
        self.stopped = self.now

    def fly(self, seconds, until=lambda: False, **inputs):
        """Step until `until()` or the time is up. Return the seconds it took."""
        began, m = self.now, self.m
        while self.now - began < seconds and not until():
            if round((self.now - self.start) / DT) % 5 == 0:
                if m.z > 0.3:           # without video the estimator goes on from sticks and wind
                    self.fixed = self.now if self.video else self.fixed
                    self.known = State(self.now, m.x, m.y, m.z, m.vx, m.vy, m.vz,
                                       wrap(math.radians(m.yaw)), 0.0)
                if self.replies:
                    self.replied = self.now
                state = self.known and replace(self.known, time=self.now, fix_age=self.now - self.fixed)
                self.sent = self.mission.step(self.now, state, self.now - self.replied,
                                              drift=self.drift, **inputs)
                frame = replace(self.sent, takeoff=self.now - self.pressed < 1,
                                stop=self.now - self.stopped < 1)
                if self.heard:
                    m.command(*P.decode_flight(P.encode_flight(P.GL, frame)), self.now)
            m.step(DT, self.now)
            if m.mode == "flying":
                m.x, m.y = m.x + self.wind[0] * DT, m.y + self.wind[1] * DT
            if m.x > self.wall:
                m.x, m.vx = self.wall, 0.0
            self.now += DT
        return self.now - began

    def reach(self, phase, seconds=30):
        took = self.fly(seconds, lambda: self.mission.phase == phase)
        assert self.mission.phase == phase, self.mission.log
        return took

    @property
    def phases(self):
        return [p for _, p, _ in self.mission.log]

    def why(self, phase):
        return next(why for _, p, why in self.mission.log if p == phase)

    def assert_lands(self, why):
        self.reach(Phase.LANDING)
        assert self.mission.reason == why
        self.fly(8)
        assert self.m.mode == "ground" and self.presses == 2


def flying(plan=FAR):
    w = World(plan)
    w.reach(Phase.GOTO)
    return w


def centred(c):
    return (c.roll, c.pitch, c.throttle, c.yaw) == (128,) * 4


def test_whole_mission():
    w = World(Plan.load())
    w.reach(Phase.LANDED, 90)
    assert w.phases[:4] == [Phase.TAKING_OFF, Phase.ACQUIRE, Phase.GOTO, Phase.HOLD]
    assert w.phases.count(Phase.HOLD) == 3 and w.why(Phase.LANDING) == "mission complete"
    assert Phase.BLOCKED not in w.phases and Phase.LOST not in w.phases
    assert w.m.mode == "ground" and w.presses == 2
    w.fly(20)
    assert w.m.mode == "ground" and w.presses == 2


def test_no_take_off_without_replies():
    w = World()
    w.replies, w.replied = False, -math.inf
    w.fly(5)
    assert w.mission.phase == Phase.READY and w.presses == 0


# -- one test or more for each row of the failsafe table --
@pytest.mark.parametrize("phase", [Phase.TAKING_OFF, Phase.GOTO, Phase.LANDING])
def test_pilot_input_takes_over_at_once_for_good(phase):
    w = World()
    if phase == Phase.LANDING:
        w.reach(Phase.GOTO)
        w.m.y = 2.6                     # outside the geofence
    w.reach(phase)
    presses, mine = w.presses, P.Controls(roll=150)
    w.fly(0.06, pilot=mine)
    assert w.mission.phase == Phase.MANUAL and w.sent == mine
    w.fly(10)
    assert w.mission.phase == Phase.MANUAL and centred(w.sent) and w.presses == presses


def test_short_position_loss_stops_the_drone_and_recovers():
    w = flying()
    w.fly(1)
    w.video = False
    assert 0.45 < w.reach(Phase.LOST) < 0.65
    x, y = w.m.x, w.m.y
    w.fly(2)
    assert math.dist((x, y), (w.m.x, w.m.y)) < 0.3
    assert w.mission.phase == Phase.LOST and w.presses == 1
    w.video = True
    w.reach(Phase.GOTO, 0.2)
    w.reach(Phase.LANDED)


def test_long_position_or_video_loss_lands():
    w = flying()
    w.video = False
    assert 4.9 < w.fly(20, lambda: w.mission.phase == Phase.LANDING) < 5.2
    w.assert_lands("no position or video")
    assert w.mission.phase == Phase.MANUAL and "can't see" in w.mission.reason


def windy(w, speed):
    """Wind along y, which the estimator has learned."""
    w.m.weather.wind = 0.0, speed
    w.m.weather.step = lambda dt, now: None
    w.drift = 0, speed


def test_known_wind_does_not_carry_it_off_without_a_position():
    w = flying()
    windy(w, 0.4)
    w.fly(1)
    w.video = False
    w.reach(Phase.LOST)
    y = w.m.y
    w.reach(Phase.LANDING)
    assert w.mission.reason == "no position or video"
    assert abs(w.m.y - y) < 0.4             # centred sticks: 1.8 m
    assert w.sent.throttle == 128


def test_drifting_out_of_the_fence_without_a_position_lands_early():
    w = flying()
    w.m.y = 2.3
    w.fly(0.1)
    w.video = False
    w.reach(Phase.LOST)
    w.m.y = 2.6
    assert w.reach(Phase.LANDING) < 0.1
    w.assert_lands("drifting out of the geofence without a position")
    assert w.mission.phase == Phase.MANUAL and "can't see" in w.mission.reason


def test_no_tag_after_take_off_lands():
    w = World()
    w.video = False
    assert 9.9 < w.reach(Phase.LANDING) < 10.3
    w.assert_lands("no tag after take off")
    assert w.mission.phase == Phase.MANUAL      # it never saw where it was


def test_lost_replies_hand_over_without_a_press():
    w = flying()
    w.replies = False
    assert 2.4 < w.reach(Phase.MANUAL) < 2.7
    assert "link lost" in w.mission.reason and centred(w.sent)
    w.fly(10)
    assert w.presses == 1 and w.m.mode == "flying"      # it still hears us, so it hovers


def test_link_lost_during_take_off_hands_over():
    w = World()
    w.reach(Phase.TAKING_OFF)
    w.replies = False
    w.reach(Phase.MANUAL)
    assert "link lost" in w.mission.reason and w.presses == 1


def test_link_lost_both_ways_never_presses():
    w = flying()
    w.replies = w.video = w.heard = False
    w.fly(15)
    assert w.m.mode == "ground" and w.presses == 1      # it landed itself, unable to hear us
    w.replies = w.video = w.heard = True
    w.fly(20)
    assert w.m.mode == "ground" and w.presses == 1


def test_blocked_centres_the_sticks_then_lands():
    w = flying()
    w.wall = 0.5
    w.reach(Phase.BLOCKED)
    first = w.now
    w.fly(0.06)
    assert centred(w.sent)
    w.reach(Phase.LANDING)
    assert w.mission.reason == "blocked" and w.now - first < 8
    w.assert_lands("blocked")


def test_known_wind_is_not_a_wall():
    """0.4 m/s is over the blocked limit, but the estimator has learned it as drift."""
    w = World()
    w.wind = w.drift = (-0.4, 0)
    # The harness adds wind to the position only, so give the mission the speed it would see.
    real = w.mission.step
    w.mission.step = lambda now, state, *a, **k: real(
        now, state and replace(state, vx=state.vx - 0.4), *a, **k)
    w.reach(Phase.LANDED, 60)
    assert Phase.BLOCKED not in w.phases and w.why(Phase.LANDING) == "mission complete"


def test_blocked_and_clear_again_carries_on():
    w = flying()
    w.wall = 0.5
    w.reach(Phase.BLOCKED)
    w.wall = math.inf
    w.reach(Phase.LANDED)
    assert w.phases.count(Phase.BLOCKED) == 1 and w.why(Phase.LANDING) == "mission complete"


def test_geofence_lands():
    w = flying()
    w.m.y = 2.6
    w.assert_lands("outside the geofence")


def test_sticks_at_the_limit_land(monkeypatch):
    monkeypatch.setattr(M, "DISAGREE", math.inf)        # wind also looks like being blocked
    w = flying()
    c = w.mission.control.config
    w.mission.control.config = replace(c, pitch=replace(c.pitch, limit=3), roll=replace(c.roll, limit=3))
    assert 1.9 < w.reach(Phase.LANDING) < 2.3
    w.assert_lands("sticks at their limit (wind)")


def test_flight_time_limit(monkeypatch):
    monkeypatch.setattr(M, "MAX_FLIGHT", 8.0)
    w = World(replace(FAR, hold=100))
    w.assert_lands("flown too long")


def test_still_flying_after_landing_hands_over():
    w = flying()
    w.m._land = lambda why, now: None       # it ignores the press
    w.m.y = 2.6
    w.reach(Phase.MANUAL)
    assert "still flying" in w.mission.reason
    w.fly(20)
    assert w.presses == 2


def test_emergency_stop():
    w = flying()
    w.fly(0.06, stop=True)
    assert w.mission.phase == Phase.STOPPED and w.stopped > 0
    w.fly(5)
    assert w.m.mode == "ground" and w.presses == 1


def test_known_risk_land_can_make_a_self_landed_drone_take_off():
    """Not wanted, but accepted: the choice is to land when video is lost for long. Lost
    replies hand over to the pilot instead, but here they still arrive.

    The drone stops hearing us while its replies still arrive, so it lands by itself. We press
    "land" for the missing video just as it hears us again. The button is a toggle.
    Bench tests (3A) must show what a real M20 does; change this test with the rule.
    """
    w = flying()
    w.video = w.heard = False
    w.fly(4.8)
    assert w.m.mode == "ground"             # by itself
    w.heard = True
    w.fly(1.5)
    assert w.m.mode == "takeoff"


def test_plan_is_checked():
    with pytest.raises(ValueError):
        Plan((Target(9, 0, 2),), FENCE)
    with pytest.raises(ValueError):
        Plan((), FENCE)
