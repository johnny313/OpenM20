"""The simulator's classic GL mode against values measured from the real M20."""
import json
import math
import socket
import statistics
import time

import numpy as np
import pytest

from m20_fly.tags import Grid, TagLocator
from m20_fly.types import Frame
from m20_sim import protocol as P
from m20_sim.sim import FlightModel

DT = 0.01


def fly(model, controls, start, seconds):
    """Send `controls` at 20 Hz and step the model. Return [(time, z, yaw, motors, mode)]."""
    out = []
    for i in range(round(seconds / DT)):
        now = start + i * DT
        if i % 5 == 0:
            model.command(P.GL, controls, now)
        model.step(DT, now)
        out.append((now - start, model.z, model.yaw, model.motors, model.mode))
    return out


def hovering():
    m = FlightModel(measured=True)
    fly(m, P.Controls(takeoff=True), 0, 1)
    fly(m, P.Controls(), 1, 5)
    assert m.mode == "flying"
    return m


def test_takeoff_timing():
    m = FlightModel(measured=True)
    log = fly(m, P.Controls(takeoff=True), 0, 1) + [
        (t + 1, *rest) for t, *rest in fly(m, P.Controls(), 1, 4)]
    assert 0.3 <= next(t for t, _, _, motors, _ in log if motors) <= 0.5
    assert 1.2 <= next(t for t, z, *_ in log if z > 0) <= 1.4


def test_landing_timing():
    m = hovering()
    log = fly(m, P.Controls(land=True), 10, 6)
    assert 3.5 <= next(t for t, *_, mode in log if mode == "ground") <= 4.0


@pytest.mark.parametrize("stick", [-60, 40, 100])
def test_yaw_response(stick):
    m = hovering()
    log = fly(m, P.Controls(yaw=128 + stick), 10, 3)
    yaw = [(y + 180) % 360 - 180 for _, _, y, *_ in log]
    rate = lambda t: (((yaw[round(t / DT) + 1] - yaw[round(t / DT)]) + 180) % 360 - 180) / DT / stick
    assert abs(rate(0.05)) < 0.01                   # nothing during the delay
    assert rate(2.5) == pytest.approx(1.05, rel=0.02)
    assert 0.5 < rate(0.1 + 0.25) / 1.05 < 0.75     # one time constant: 63%


def test_replies_match_the_capture(drone):
    d = drone(transport="classic", variant=P.GL, model_id=101)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1)
    s.sendto(P.HEARTBEAT, ("127.0.0.1", d.cfg.control_port))
    times = []
    for _ in range(12):     # one heartbeat, many replies
        assert s.recv(100) == bytes.fromhex("6502314631460000000000")
        times.append(time.monotonic())
    s.close()
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert 0.07 < statistics.median(gaps) < 0.12


def test_other_modes_keep_their_reply(drone):
    d = drone(transport="classic", variant=P.TC)
    assert d.cfg.size == (640, 360) and d.cfg.fps == 20
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(1)
        s.sendto(P.HEARTBEAT, ("127.0.0.1", d.cfg.control_port))
        assert s.recv(100) == bytes([20, 0, 1])


def test_truth_file_and_grid_shape(drone, tmp_path):
    path = tmp_path / "truth.jsonl"
    d = drone(variant=P.GL, model_id=101, camera="down", columns=2, rows=12, spacing=0.6,
              truth=str(path))
    d.model.x, d.model.z, d.model.yaw, d.model.mode = 0.1, 3.0, 5.0, "flying"
    time.sleep(0.5)
    image = np.array(d._picture())[..., ::-1]
    fix = TagLocator(Grid(2, 12, spacing=0.6)).locate(Frame(image, 0, 0))
    truth = json.loads(path.read_text().splitlines()[-2])
    assert truth["time"] == pytest.approx(time.time(), abs=0.3) and truth["mode"] == "flying"
    assert (fix.x, fix.y, fix.z) == pytest.approx((truth["x"], truth["y"], truth["z"]), abs=0.05)
    assert fix.heading == pytest.approx(truth["heading"], abs=0.02)


def test_the_real_drone_leans_as_it_accelerates():
    from m20_sim.sim import REAL
    m = FlightModel(REAL)
    m.mode, m.z = "flying", 3.0
    for i in range(100):
        m.command(P.GL, P.Controls(pitch=158), i / 100)
        m.step(0.01, i / 100)
    assert m.lean_forward == pytest.approx(math.radians(REAL.tilt), rel=0.01) and m.lean_right == 0
    assert 0.3 < m.vy < 0.68
