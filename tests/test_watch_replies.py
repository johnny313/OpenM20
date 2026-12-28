"""scripts/watch_replies.py: shows what the drone says while its own remote is used."""
import importlib.util
import json
import subprocess
import sys
import time
from pathlib import Path

from m20_sim import protocol as P

SCRIPT = Path(__file__).parent.parent / "scripts/watch_replies.py"
spec = importlib.util.spec_from_file_location("watch_replies", SCRIPT)
W = importlib.util.module_from_spec(spec)
spec.loader.exec_module(W)

USUAL = bytes.fromhex("6502314631460000000000")
# A sender report as the camera chip's public code builds it, with its usual name and for a photo.
HEAD = bytes.fromhex("80c80006") + bytes(24)
REPORT = HEAD + bytes.fromhex("81ca0003") + bytes(4) + b"\x01\x06taixin"
PHOTO = HEAD + bytes.fromhex("81ca0003") + bytes(4) + bytes.fromhex("01070f5a1e69000701")


def test_shows_new_replies_once_and_logs_every_change():
    shown, logged = [], []
    w = W.Watch(lambda name, **kw: logged.append((name, kw["data"])), shown.append)
    other = USUAL[:7] + b"\x05" + USUAL[8:]
    for data in (USUAL, USUAL, other, USUAL, other):
        w.control(False, data, w.start)
    w.control(True, P.HEARTBEAT, w.start)
    assert len(shown) == 2 and "NEW reply" in shown[1] and shown[1].endswith("changed: byte 7")
    assert len(logged) == 4 and w.seen["reply"] == {USUAL: 2 + 1, other: 2}


def test_a_photo_request_beside_the_video_stands_out():
    shown = []
    w = W.Watch(lambda name, **kw: None, shown.append)
    later = REPORT[:8] + b"\x12\x34" + REPORT[10:]          # only its time differs
    for data in (REPORT, later, PHOTO):
        w.report(data, w.start)
    assert len(shown) == 2 and "0f 5a 1e 69" in shown[1]


def test_only_heartbeats_reach_the_drone(drone, tmp_path):
    d = drone(variant=P.GL, model_id=101)
    script = subprocess.Popen(
        [sys.executable, str(SCRIPT), "--control-port", str(d.cfg.control_port),
         "--rtsp-port", str(d.cfg.rtsp_port)], cwd=tmp_path, text=True,
        env={"PYTHONPATH": str(SCRIPT.parent.parent)},
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    time.sleep(5)
    out, _ = script.communicate("photo\nq\n", timeout=20)
    assert script.returncode == 0 and "first reply: 65" in out and "-- photo" in out, out
    run, = (tmp_path / "runs").iterdir()
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()]
    assert {"event": "note", "text": "photo"}.items() <= next(
        e for e in events if e["event"] == "note").items()
    from m20_fly.replay import read_udp
    sent = {data for _, _, port, data in read_udp(run / "packets.pcap") if port == P.CONTROL_PORT}
    assert sent == {P.HEARTBEAT}
    assert d.model.mode == "ground" and d.model.last_command is None
