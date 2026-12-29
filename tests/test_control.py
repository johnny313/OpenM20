"""Control against the simulator's flight model on a fake clock, using its true position."""
import math
import subprocess
import sys
from collections import deque
from dataclasses import replace
from pathlib import Path

import pytest

from m20_fly.control import Axis, Config, Controller, Target, wrap
from m20_fly.types import State
from m20_sim import protocol as P
from m20_sim.sim import FlightModel, Policy

DT = 0.01
CONFIG = Config.load()


class Flight:
    def __init__(self, heading=0, config=CONFIG, lag=0.0, policy=None):
        """`lag` seconds pass before the drone hears any command. `heading` is in degrees."""
        self.m, self.now, self.lag = FlightModel(policy, measured=True), 100.0, lag
        self.m.mode, self.m.z, self.m.yaw = "flying", 2.0, heading % 360
        self.control, self.coming = Controller(config), deque()

    def state(self):
        m = self.m
        return State(self.now, m.x, m.y, m.z, m.vx, m.vy, m.vz, wrap(math.radians(m.yaw)), 0.0)

    def fly(self, target, seconds):
        """Return [(seconds, distance to target, speed, heading error, controls)]."""
        log, m = [], self.m
        for i in range(round(seconds / DT)):
            if i % 5 == 0:
                c = self.control.update(self.state(), target)
                self.coming.append((self.now + self.lag, c))
            while self.coming and self.coming[0][0] <= self.now + 1e-9:
                # Over the wire format, so rounding counts.
                m.command(*P.decode_flight(P.encode_flight(P.GL, self.coming.popleft()[1])), self.now)
            m.step(DT, self.now)
            self.now += DT
            log.append((i * DT, math.dist((m.x, m.y, m.z), (target.x, target.y, target.z)),
                        math.hypot(m.vx, m.vy, m.vz),
                        abs(wrap(target.heading - math.radians(m.yaw))), c))
        return log


def worst(log, after, column=1):
    return max(row[column] for row in log if row[0] >= after)


def slower(config, delay):
    """The same drone, expected to act `delay` seconds later."""
    axes = {a: replace(getattr(config, a), delay=getattr(config, a).delay + delay)
            for a in ("roll", "pitch", "throttle", "yaw")}
    return replace(config, **axes)


@pytest.mark.parametrize("heading", [0, 90, 200, 315])
def test_reaches_a_waypoint_and_holds(heading):
    log = Flight(heading).fly(Target(1.2, -0.9, 2.5, math.radians(heading)), 60)
    assert worst(log, 10) < 0.1
    assert worst(log, 0, column=3) < math.radians(3)


@pytest.mark.parametrize("start, end", [(350, 20), (20, 350), (0, 170), (90, 270)])
def test_turns_the_short_way_while_moving(start, end):
    f = Flight(start)
    log = f.fly(Target(1, 1, 2, math.radians(end)), 20)
    turn = abs(wrap(math.radians(end - start)))
    assert worst(log, 0, column=3) < turn + math.radians(2)
    assert worst(log, 12) < 0.1 and worst(log, 12, column=3) < math.radians(2)


def test_speed_and_stick_limits():
    log = Flight(30).fly(Target(5, 5, 4, math.radians(-150)), 20)
    assert 0.45 < worst(log, 0, column=2) < 0.55
    for *_, c in log:
        assert max(abs(c.roll - 128), abs(c.pitch - 128)) <= 45
        assert abs(c.throttle - 128) <= CONFIG.throttle.limit and abs(c.yaw - 128) <= CONFIG.yaw.limit

    weak = {a: replace(getattr(CONFIG, a), limit=10) for a in ("roll", "pitch", "throttle", "yaw")}
    c = Controller(replace(CONFIG, **weak)).update(
        State(0, 0, 0, 2, 0, 0, 0, 0, 0), Target(9, 9, 9, 2))
    assert (c.roll, c.pitch, c.throttle, c.yaw) == (138, 138, 138, 138)


@pytest.mark.parametrize("strength", [0.7, 1.0, 1.3])
def test_late_commands_and_a_wrong_model(strength):
    policy = Policy(max_speed=3 * strength, climb_speed=strength)
    f = Flight(45, slower(CONFIG, 0.25), lag=0.25, policy=policy)
    log = f.fly(Target(1.5, 1, 2.5, math.radians(135)), 40)
    assert worst(log, 12) < 0.3
    assert worst(log, 0) < math.dist((0, 0, 2), (1.5, 1, 2.5)) + 0.1


def test_prediction_matches_the_flight():
    """What the controller expects after the delay is what the drone then does."""
    f = Flight(0, slower(CONFIG, 0.3), lag=0.3)
    target = Target(0, 3, 2)
    f.fly(target, 1.0)                  # still speeding up
    y, vy, c = f.m.y, f.m.vy, f.control
    moved, speed = c._predict("pitch", vy, f.now, f.now + 0.3)
    f.fly(target, 0.3)
    assert moved > 0.05
    assert f.m.y - y == pytest.approx(moved, abs=0.01)
    assert f.m.vy == pytest.approx(speed, abs=0.02)


def test_a_pause_forgets_the_old_sticks():
    c, target = Controller(slower(CONFIG, 0.3)), Target(3, 3, 3, 1)
    at = lambda time: State(time, 0, 0, 2, 0, 0, 0, 0, 0)
    first = c.update(at(10), target)
    c.update(at(10.05), target)
    assert c.update(at(11), target) == first            # the link centred them meanwhile
    c.reset()
    assert c.update(at(11.05), target) == first


def test_bad_settings_are_refused():
    with pytest.raises(ValueError):
        Axis(gain=0, delay=0, tau=0.4, limit=45)
    with pytest.raises(ValueError):
        Axis(gain=1, delay=-1, tau=0.4, limit=45)


def test_waypoints_over_the_real_link():
    script = Path(__file__).parent.parent / "scripts/fly_waypoints.py"
    done = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=90)
    assert done.returncode == 0, done.stdout + done.stderr
    assert "landed" in done.stdout


def test_slew_limits_how_fast_the_sticks_move():
    c, last = Controller(slew=6), 0
    for i in range(20):
        out = c.update(State(i / 20, 0, 0, 2, 0, 0, 0, 0, 0.1), Target(3, 0, 2))
        assert 0 <= out.roll - 128 - last <= 6
        last = out.roll - 128
    assert last > 15
