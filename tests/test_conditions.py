"""Harder simulator conditions: each works alone, and a seed repeats them exactly."""
import math
import time

import numpy as np
import pytest

from m20_fly.link import Link
from m20_fly.video import Video
from m20_sim import protocol as P
from m20_sim.conditions import LIGHT_WIND, Conditions, Weather
from m20_sim.score import score
from m20_sim.sim import REAL, FlightModel

DT = 0.01


def fly(conditions, seed=1, seconds=30, controls=P.Controls(), policy=None):
    w = Weather(conditions, seed)
    m = FlightModel(policy, measured=True, weather=w)
    m.mode, m.z, log = "flying", 3.0, []
    for i in range(round(seconds / DT)):
        if i % 5 == 0 and not w.loses_command():
            m.command(P.GL, controls, i * DT)
        m.step(DT, i * DT)
        log.append((m.x, m.y, m.vx, m.vy, w.avoiding, w.loses_frame(i * DT) if i % 8 == 0 else None))
    return m, log


def test_nothing_on_means_calm():
    m, log = fly(None)
    assert m.x == m.y == 0 and not any(row[4] or row[5] for row in log)


@pytest.mark.parametrize("conditions", [
    Conditions(wind=0.3), Conditions(gusts=0.2), Conditions(video_gaps=True),
    Conditions(frame_loss=0.1), Conditions(command_loss=0.1), Conditions(avoidance=True)])
def test_a_seed_repeats_and_another_differs(conditions):
    controls = P.Controls(roll=150)
    run = lambda seed: [fly(conditions, seed, 60, controls)[1]] + [
        [Weather(conditions, seed)._from], [w.loses_command() for w in [Weather(conditions, seed)] for _ in range(99)]]
    assert run(3) == run(3)
    assert run(3) != run(4)


def test_wind_carries_the_drone_along():
    m, log = fly(Conditions(wind=0.3))
    assert math.hypot(*log[-1][2:4]) == pytest.approx(0.3, abs=0.01)


def test_avoidance_stops_the_drone_whatever_the_sticks_say():
    _, log = fly(Conditions(avoidance=True), seconds=60, controls=P.Controls(pitch=168))
    speeds = [math.hypot(vx, vy) for *_, vx, vy, stopping, _ in log if stopping]
    assert 0.5 / DT < len(speeds) and min(speeds) < 0.4 < max(math.hypot(r[2], r[3]) for r in log)


def test_gaps_are_those_of_the_real_flight():
    w = Weather(Conditions(video_gaps=True), 1)
    w._from = 0.0
    w.step(DT, 0.0)
    lost = [w.loses_frame(i * 0.05) for i in range(round(w._length / 0.05))]
    runs, n = [], 0
    for x in [*lost, False]:
        n = n + 1 if x else (runs.append(n * 0.05) if n else None, 0)[1]
    assert max(runs) == pytest.approx(10.8, abs=0.1)     # 1.02 and 9.78 s, one picture apart
    assert sum(r > 5 for r in runs) == 3


def test_loss_rates():
    w = Weather(Conditions(frame_loss=0.1, command_loss=0.2), 1)
    w.step(DT, 0.0)
    assert sum(w.loses_frame(0.0) for _ in range(5000)) / 5000 == pytest.approx(0.1, abs=0.02)
    assert sum(w.loses_command() for _ in range(5000)) / 5000 == pytest.approx(0.2, abs=0.02)


def test_video_delay_over_the_network(drone):
    d = drone(variant=P.GL, conditions=Conditions(video_delay=0.5))
    with Video("127.0.0.1", d.cfg.rtsp_port) as v:
        while not d.frames:
            time.sleep(0.005)
        first = time.monotonic()
        assert v.latest() is None and v.wait(3)
        assert 0.4 < time.monotonic() - first < 0.8


def test_replies_go_on_when_we_are_silent(drone):
    d = drone(variant=P.GL, model_id=101)
    with Link("127.0.0.1", d.cfg.control_port) as link:
        time.sleep(0.3)
        link.cut()
        time.sleep(6)
        assert link.alive(0.3)          # the real drone went on for at least 17 s


def test_score():
    truth = [dict(time=t / 10, x=t / 10, y=0, z=3, heading=0, mode="flying" if t < 50 else "ground")
             for t in range(100)]
    guess = [dict(time=t / 10, x=t / 10 + 0.1, y=0, z=3, heading=math.tau + 0.1) for t in range(1, 99)]
    s = score(truth, guess)
    assert s["count"] == 49 and s["median"] == pytest.approx(0.1) and s["worst"] == pytest.approx(0.1)
    assert s["heading_p95"] == pytest.approx(math.degrees(0.1))
    assert score(truth, []) is None


def test_light_wind_wanders_as_far_as_the_real_drone():
    """Metres per axis after 1, 2 and 4 s with the sticks centred, measured on 2026-12-28."""
    log = np.array([row[:2] for seed in (1, 2) for row in fly(LIGHT_WIND, seed, 300, policy=REAL)[1]]).reshape(2, -1, 2)
    for seconds, real in ((1, 0.27), (2, 0.38), (4, 0.52)):
        n = round(seconds / DT)
        assert np.sqrt(np.mean((log[:, n:] - log[:, :-n]) ** 2)) == pytest.approx(real, rel=0.3)


def test_turning_by_itself():
    turned = {round(math.remainder(fly(Conditions(turning=0.3), seed)[0].yaw, 360), 2) for seed in range(8)}
    assert turned == {-9.0, 9.0}
