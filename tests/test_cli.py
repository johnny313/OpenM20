"""The M1 gate, without a screen: fly the simulator by key presses and compare tag positions."""
import json
import math
import threading
import time
from pathlib import Path

import pytest

from m20_fly import cli
from m20_sim import protocol as P

CLIP = Path(__file__).parent / "fixtures/takeoff.pcap"


@pytest.fixture(autouse=True)
def no_screen(monkeypatch, tmp_path):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    monkeypatch.chdir(tmp_path)


def ports(d):
    return ["--control-port", str(d.cfg.control_port), "--rtsp-port", str(d.cfg.rtsp_port)]


def test_sticks():
    assert cli.sticks(set()) == P.Controls()
    assert cli.sticks({"up", "a"}) == P.Controls(pitch=173, yaw=68)
    assert cli.sticks({"left", "right"}) == P.Controls()


def test_probe(drone, capsys):
    d = drone(transport="classic", variant=P.GL, model_id=101)
    assert cli.main(["probe", "--seconds", "1.5", *ports(d)]) == 0
    out = capsys.readouterr().out
    assert "model 101" in out and "640x352" in out
    assert not d.log        # it sent no flight frames


def test_replay(capsys):
    assert cli.main(["replay", str(CLIP), "--speed", "5"]) == 0
    assert "Played 5.0 s" in capsys.readouterr().out


@pytest.mark.parametrize("host", ["192.168.1.1", "10.0.0.5", "drone.local"])
def test_fly_refuses_a_real_drone(host, capsys, monkeypatch):
    monkeypatch.setattr(cli, "Link", None)          # it would fail if it got that far
    assert cli.main(["fly", "--host", host]) == 1
    assert "only works in the simulator" in capsys.readouterr().err


def test_fly_a_short_mission(drone, capsys, tmp_path):
    from m20_sim.conditions import Conditions
    d = drone(variant=P.GL, model_id=101, camera="down", seed=1, conditions=Conditions(video_delay=0.3))
    text = cli.Path(cli.MISSION).read_text()
    parts = text.split("[[waypoints]]")
    (tmp_path / "short.toml").write_text(parts[0] + "[[waypoints]]" + parts[2])
    code = cli.main(["fly", "short.toml", "--unattended", "--video-delay", "0.3", *ports(d)])
    assert code == 0 and d.model.mode == "ground", capsys.readouterr().out
    assert math.dist((d.model.x, d.model.y), (1, 0.5)) < 0.3
    assert sum("take off (" in e for e in d.model.events) == 1


def test_manual_flight_with_tag_positions(drone, capsys):
    d = drone(transport="classic", variant=P.GL, model_id=101, camera="down", spacing=0.5)
    m, truth, problems = d.model, [], []

    def until(condition, seconds=8):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if condition():
                return
            time.sleep(0.01)
        problems.append(f"timed out in mode {m.mode} at z={m.z:.2f}")

    def pilot():
        import pygame
        code = pygame.key.key_code
        post = lambda kind, key: pygame.event.post(pygame.event.Event(kind, key=code(key)))
        hold = lambda key: post(pygame.KEYDOWN, key)
        free = lambda key: post(pygame.KEYUP, key)
        tap = lambda key: (hold(key), free(key))
        tap("space")
        until(lambda: m.mode == "flying")
        hold("w")
        until(lambda: m.z > 2.5)
        free("w")
        hold("up"); hold("d")
        until(lambda: math.hypot(m.x, m.y) > 0.3)
        free("up")
        until(lambda: 40 < m.yaw < 180)
        free("d")
        time.sleep(2)               # settle
        truth.extend([time.time(), m.x, m.y, m.z, m.yaw])
        time.sleep(0.5)
        tap("space")
        until(lambda: m.mode == "ground")
        tap("escape")
        time.sleep(1)
        if t.is_alive() and problems:
            tap("escape"); tap("escape")

    real = cli.Window

    class Flown(real):
        def __init__(self, title):
            super().__init__(title)
            threading.Thread(target=pilot, daemon=True).start()
    t = threading.current_thread()
    cli.Window, code = Flown, None
    try:
        code = cli.main(["manual", "--spacing", "0.5", *ports(d)])
    finally:
        cli.Window = real
    assert not problems and code == 0
    assert m.mode == "ground"
    assert "tags" in capsys.readouterr().out

    run = next(Path("runs").iterdir())
    assert (run / "packets.pcap").stat().st_size > 100_000
    events = [json.loads(x) for x in (run / "events.jsonl").read_text().splitlines()]
    when, x, y, z, yaw = truth
    fixes = [e for e in events if e["event"] == "fix" and 0 < e["time"] - when < 0.5]
    assert len(fixes) >= 3
    for f in fixes:
        assert math.dist((f["x"], f["y"], f["z"]), (x, y, z)) < 0.06
        assert (math.degrees(f["heading"]) - yaw + 180) % 360 - 180 == pytest.approx(0, abs=2)


def test_manual_warns_before_quitting_after_a_stop_and_a_new_take_off(drone, monkeypatch):
    d, seen = drone(variant=P.GL, model_id=101), []

    class Scripted(cli.Window):
        """Presses each key once its condition holds."""
        steps = [("space", lambda: d.model.last_command), ("x", lambda: d.model.mode == "flying"),
                 ("space", lambda: d.model.mode == "ground" and time.monotonic() - seen[-1][1] > 2.2),
                 ("escape", lambda: d.model.mode == "flying"),
                 ("space", lambda: time.monotonic() - seen[-1][1] > 0.5),
                 ("escape", lambda: d.model.mode == "ground")]

        def pressed(self):
            super().pressed()
            assert time.monotonic() - began < 40, f"stuck after {seen}, drone {d.model.mode}"
            if len(seen) < len(self.steps) and self.steps[len(seen)][1]():
                seen.append((self.steps[len(seen)][0], time.monotonic()))
                return [seen[-1][0]]
            return []
    began = time.monotonic()
    monkeypatch.setattr(cli, "Window", Scripted)
    assert cli.main(["manual", "--no-record", *ports(d)]) == 0
    assert len(seen) == 6           # the first ESC, in the air, didn't quit
