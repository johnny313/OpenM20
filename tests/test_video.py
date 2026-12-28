import os
import subprocess
import struct
import time
from pathlib import Path

import numpy as np
import pytest

from m20_fly.link import Link
from m20_fly.record import Recorder
from m20_fly.replay import Replay, read_udp
from m20_fly.video import Assembler, StampClock, Video
from m20_sim import protocol as P

ROOT = Path(__file__).parent.parent
CLIP = ROOT / "tests/fixtures/takeoff.pcap"


def rtp_packets():
    return [(t, d) for t, s, p, d in read_udp(CLIP) if len(d) > 100]


def test_clip_replays_video_commands_and_replies():
    kinds, r = {}, Replay(CLIP)
    for _, kind, value in r.events():
        kinds.setdefault(kind, []).append(value)
    assert len(kinds["jpeg"]) >= 40 and r.assembler.rejected == 0
    assert len(kinds["controls"]) == pytest.approx(100, abs=1)
    assert any(c.takeoff for c in kinds["controls"])
    assert set(kinds["reply"]) == {bytes.fromhex("6502314631460000000000")}


def test_a_lost_packet_loses_only_its_frame():
    packets = rtp_packets()
    count = lambda ps: sum(a.add(d, t) is not None for a in [Assembler()] for t, d in ps)
    # Drop a packet from the middle of a frame that is otherwise complete.
    whole = Assembler()
    done = [i for i, (t, d) in enumerate(packets) if whole.add(d, t)]
    i = done[10] - 1
    assert count(packets[:i] + packets[i + 1:]) == count(packets) - 1


def test_a_late_frame_is_recovered_but_not_shown():
    packets = rtp_packets()
    a = Assembler()
    done = [i for i, (t, d) in enumerate(packets) if a.add(d, t)]
    late, end = done[5], done[6]        # finish frame 5 after frame 6
    order = packets[:late] + packets[late + 1:end + 1] + [packets[late]]
    r, a = Replay(CLIP), Assembler()
    frames = [f for t, d in order if (f := a.add(d, t))]
    assert len(frames) == 7
    shown = [r._publish(jpeg, first, first) for jpeg, first in frames]
    assert shown[5] is not None and shown[6] is None


def test_capture_times_are_even_though_arrivals_are_not():
    late = [0.0, 0.3, 0.25, 0.02, 0.6, 0.55, 0.5, 0.0, 0.1, 0.0] * 10
    clock, first = StampClock(), 2 ** 32 - 3000             # the stamps wrap around on the way
    times = [clock.time((first + i * 6930) % 2 ** 32, 50 + i * 0.077 + d) for i, d in enumerate(late)]
    assert times == pytest.approx([50 + i * 0.077 for i in range(len(late))], abs=1e-3)
    # The camera restarts, and its stamps with it.
    assert clock.time(5, 70.0) == pytest.approx(70.0)
    assert clock.time(6935, 70.4) == pytest.approx(70.077, abs=1e-3)


def test_junk_packets_are_ignored():
    a = Assembler()
    good = rtp_packets()[0][1]
    for data in (b"", b"\x80" * 5, good[:14], good[:21], good[:26], os.urandom(500), good[:30]):
        assert a.add(data, 0) is None


def test_live_video_from_the_simulator(drone):
    d = drone(transport="classic", variant=P.GL, model_id=101)
    with Video("127.0.0.1", d.cfg.rtsp_port) as v:
        first = v.wait(5)
        assert first is not None, v.error
        assert first.image.shape == (352, 640, 3)
        sky = first.image[5, 600]       # colours are right, so the tables are right
        assert np.abs(sky.astype(int) - (220, 170, 120)).max() < 12
        time.sleep(2)
        assert v.assembler.complete == pytest.approx(13 * 2, abs=5)
        assert v.latest() is not first
        assert v.assembler.rejected == 0 and v.connections == 1


def test_video_reconnects(drone):
    d = drone(transport="classic", variant=P.GL)
    with Video("127.0.0.1", d.cfg.rtsp_port) as v:
        assert v.wait(5)
        for viewer in list(d.viewers):
            d.loop.call_soon_threadsafe(viewer.writer.close)
        before, end = v.latest(), time.monotonic() + 8
        while v.connections < 2 and time.monotonic() < end:
            time.sleep(0.05)
        assert v.connections == 2
        assert v.wait(3, newer_than=v.latest()) is not before


def test_video_is_back_within_a_second_and_says_why(drone):
    d, heard = drone(transport="classic", variant=P.GL, model_id=101), []
    with Video("127.0.0.1", d.cfg.rtsp_port, on_change=lambda what, **kw: heard.append((what, kw))) as v:
        assert v.wait(5) and v.picture_kb > 1
        for _ in range(3):
            for viewer in list(d.viewers):
                d.loop.call_soon_threadsafe(viewer.writer.close)
            began, count = time.monotonic(), v.connections
            while v.connections == count and time.monotonic() < began + 5:
                time.sleep(0.01)
            assert v.wait(2, newer_than=v.latest())
            print(f"back after {time.monotonic() - began:.2f} s")
            assert time.monotonic() - began < 0.9
    assert [w for w, _ in heard] == ["video on"] + ["video lost", "video on"] * 3
    assert "closed" in heard[1][1]["why"] or "reset" in heard[1][1]["why"]


def test_reports_match_what_ffmpeg_sent():
    """Against the report ffmpeg sent the real drone on 2026-12-24."""
    from m20_fly.video import _Reports
    r, source = _Reports(), 0x94939291
    r.rtp(struct.pack(">BBHII", 0x80, 26, 0x9A99, 5, source) + b"x", 0.0)
    for number in range(0x9A9A, 0x9B6B):
        r.rtp(struct.pack(">BBHII", 0x80, 26, number, 5, source) + b"x", 0.0)
    r.rtcp(bytes.fromhex("80c800069493929183aa7f846147ae140166765d00000011000057fd"), 1.0)
    sent, wanted = r.build(1.9), bytes.fromhex(
        "81c9000794939292949392910000000000009b6a000002067f8461470000e6f0"
        "81ca0004949392920109617263686c696e757800")
    assert len(sent) == len(wanted) == 52
    same = [i for i in range(38) if i not in (*range(20, 24), *range(28, 32))]     # not jitter or delay
    assert bytes(sent[i] for i in same) == bytes(wanted[i] for i in same)
    assert abs(int.from_bytes(sent[28:32], "big") - int.from_bytes(wanted[28:32], "big")) < 200


def test_reports_count_losses_and_wrap():
    from m20_fly.video import _Reports
    r = _Reports()
    assert r.build(0) is None
    for number in [*range(65530, 65536), *range(0, 10)]:
        if number not in (65533, 3, 4, 5):
            r.rtp(struct.pack(">BBHII", 0x80, 26, number, 0, 7), 0.0)
    report = r.build(1)
    assert report[12] == 4 * 256 // 16 and int.from_bytes(report[13:16], "big") == 4
    assert int.from_bytes(report[16:20], "big") == 65536 + 9
    assert r.build(2)[12] == 0


def test_the_drone_hears_reports_every_second(drone):
    """A server that answers as the real M20 does, with its own ports."""
    import socket
    import threading
    server, rtp, rtcp = socket.create_server(("127.0.0.1", 0)), *(
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    for s in (rtp, rtcp):
        s.bind(("127.0.0.1", 0))
        s.settimeout(3)
    ports = f"{rtp.getsockname()[1]}-{rtcp.getsockname()[1]}"

    def serve():
        tcp, _ = server.accept()
        for i in range(1, 5):
            ask = b""
            while not ask.endswith(b"\r\n\r\n"):
                ask += tcp.recv(4096)
            body = "m=video 0 RTP/AVP 26\r\na=control:track0\r\n" if ask.startswith(b"DESC") else ""
            more = f"Content-Length: {len(body)}\r\n" if body else ""
            if ask.startswith(b"SETUP"):
                where.append(int(ask.split(b"client_port=")[1].split(b"-")[0]))
                more = f"Transport: RTP/AVP;unicast;server_port={ports}\r\nSession: 1\r\n"
            tcp.sendall(f"RTSP/1.0 200 OK\r\nCSeq: {i}\r\n{more}\r\n{body}".encode())
        for i in range(30):
            rtp.sendto(struct.pack(">BBHII", 0x80, 26, i, 0, 7) + bytes(20), ("127.0.0.1", where[0]))
            time.sleep(0.1)
    where = []
    threading.Thread(target=serve, daemon=True).start()
    with Video("127.0.0.1", server.getsockname()[1]):
        assert rtp.recv(100) == b"\x80" + bytes(11)
        assert rtcp.recv(100) == bytes.fromhex("80c9000100000000")
        first = rtcp.recv(100)
        began = time.monotonic()
        second = rtcp.recv(100)
        assert first[:2] == second[:2] == b"\x81\xc9" and 0.8 < time.monotonic() - began < 1.3
    server.close()


def test_a_recording_replays(drone, tmp_path):
    d = drone(transport="classic", variant=P.GL, model_id=101)
    rec = Recorder(tmp_path)
    with (Link("127.0.0.1", d.cfg.control_port, on_packet=rec.control) as link,
          Video("127.0.0.1", d.cfg.rtsp_port, on_packet=rec.video) as v):
        assert v.wait(5)
        for _ in range(20):
            link.set(P.Controls(yaw=150))
            time.sleep(0.05)
        live = v.assembler.complete
    rec.close()
    r = Replay(rec.path / "packets.pcap")
    kinds = [(k, x) for _, k, x in r.events()]
    assert sum(k == "jpeg" for k, _ in kinds) >= live
    assert ("controls", P.Controls(yaw=150)) in kinds
    assert any(k == "reply" for k, _ in kinds)


def test_timed_replay():
    with Replay(CLIP, speed=5) as r:
        assert r.wait(2).image.shape == (352, 640, 3)
        assert r.finished.wait(3) and r.error is None
        assert r.controls is not None and r.position == pytest.approx(5, abs=0.2)


@pytest.mark.slow
def test_full_capture(tmp_path):
    folder = ROOT / "captures/2026-12-24-flysky"
    parts = b"".join((folder / f"flight-video.pcap.tar.xz.part{i}").read_bytes() for i in (0, 1))
    subprocess.run(["tar", "xJ", "-C", tmp_path], input=parts, check=True)
    r = Replay(next(tmp_path.glob("*.pcap")))
    counts = {}
    for _, kind, _ in r.events():
        counts[kind] = counts.get(kind, 0) + 1
    assert counts == {"jpeg": 8822, "controls": 16554, "reply": 7573}
