"""scripts/position_error.py: the standard measure of navigation."""
import csv
import importlib.util
import json
import sys
from pathlib import Path

import cv2
import pytest

from m20_fly.record import pcap_header, pcap_packet
from m20_fly.types import Controls
from m20_sim.ground import view

SCRIPT = Path(__file__).parent.parent / "scripts/position_error.py"
spec = importlib.util.spec_from_file_location("position_error", SCRIPT)
S = importlib.util.module_from_spec(spec)
sys.modules["position_error"] = S
spec.loader.exec_module(S)


@pytest.fixture(scope="module")
def drifting():
    """A drone that slides along the strip at 0.1 m/s with its sticks centred: (sticks, pictures)."""
    times = [i / 12 for i in range(12 * 9)]
    pictures = [(t, cv2.imencode(".jpg", view(0.1, -1.0 + 0.1 * t, 3.0, 0.0, 0.01, grid=S.course.STRIP))[1].tobytes(), t)
                for t in times]
    return [(i / 20, Controls()) for i in range(20 * 9)], pictures


def test_follows_a_drone_past_hidden_tags(drifting):
    errors, total, read = S.replay(drifting)
    assert total == read == 108
    assert 40 <= len(errors) <= 44          # 3.5 s of the 9
    assert max(errors) < 0.12


def test_the_hidden_tags_do_not_help(drifting, monkeypatch):
    """Without ground tracking it can't know about the slide, so the error must grow."""
    monkeypatch.setattr(S.course.Course, "_track", lambda *_: None)
    monkeypatch.setattr(S.course.Course, "see", lambda self, seen, *a, see=S.course.Course.see: (
        see(self, seen, *a), self.stage and self._rows == [] and used.append(self.steering.state(a[0]).fix_age)))
    used = []
    S.replay(drifting)
    assert max(used) > 3.8


def test_leaning_follows_the_sticks():
    lean = S.leaning([(i / 20, Controls(pitch=158 if i > 5 else 128)) for i in range(40)])
    assert lean[5][1] == 0 and lean[-1][1] == pytest.approx(30 * S.REF_LEAN, rel=0.01) and not lean[:, 2].any()


def test_finds_the_longer_stages(tmp_path):
    (tmp_path / "packets.pcap").write_bytes(pcap_header() + pcap_packet(1000.5, bytes(4), 1, bytes(4), 2, b"x"))
    events = [(1010, "stage", 0), (1012, "stage end", 2), (1020, "stage", 0), (1030, "stage end", 10)]
    (tmp_path / "events.jsonl").write_text("".join(
        json.dumps({"time": t, "event": e, "seconds": s}) + "\n" for t, e, s in events) + '{"time": 10')
    assert S.stages(tmp_path) == [(19.5, 29.5)]


def test_saving_again_replaces_only_the_same_code_and_flight(tmp_path):
    path = tmp_path / "results/table.csv"
    make = lambda code, flight, m: dict(S.row(flight, [([m], 1, 1)]), code=code, code_date="2026-12-29")
    S.save(path, [make("a", "one", 0.1), make("a", "two", 0.2)])
    S.save(path, [make("a", "one", 0.3), make("b", "one", 0.4)])
    with open(path, newline="") as f:
        got = [(r["code"], r["flight"], r["replayed_m"]) for r in csv.DictReader(f)]
    assert got == [("a", "one", "0.300"), ("a", "two", "0.200"), ("b", "one", "0.400")]
