import io
import json
import subprocess
import time

import pytest
from PIL import Image, ImageChops, ImageStat

from m20_sim import protocol as P
from m20_sim.client import DroneClient
from m20_sim.sim import Policy, render


def client(d, **kw):
    c = d.cfg
    return DroneClient(c.transport, c.host, control_port=c.control_port, rtsp_port=c.rtsp_port,
                       native_port=c.native_port, **kw)


def until(check, timeout=6):
    end = time.monotonic() + timeout
    while not check():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.02)


def looks_like_scene(jpeg, model):
    img = Image.open(io.BytesIO(jpeg)).convert("RGB")
    diff = ImageStat.Stat(ImageChops.difference(img, render(model, 1, hud=False))).mean
    return max(diff) < 4


BOTH = [(t, v) for t in ("classic", "native") for v in (P.TC, P.GL)]


@pytest.mark.parametrize("transport,variant", BOTH)
def test_full_flight(drone, transport, variant):
    d = drone(transport=transport, variant=variant, hud=False)
    with client(d) as c:
        assert looks_like_scene(c.wait_frame().jpeg, d.model)
        until(lambda: c.model_id == d.cfg.model_id)
        assert c.variant == variant
        c.start_flight(alt_hold=True)
        with pytest.raises(RuntimeError):
            c.land()
        c.takeoff()
        until(lambda: d.model.mode == "flying")
        for _ in range(10):
            c.sticks(pitch=1.0)
            time.sleep(0.1)
        assert d.model.y > 0.8 and abs(d.model.x) < 0.1
        until(lambda: d.model.controls.pitch == P.CENTER)    # sticks expire
        c.land()
        until(lambda: d.model.mode == "ground")
        assert d.rejected == 0
        assert not any("CRASH" in e for e in d.model.events)


def test_agent_death_triggers_link_loss_policy(drone):
    d = drone(policy=Policy(link_loss="land"))
    c = client(d).connect()
    until(lambda: c.variant)
    c.start_flight(alt_hold=True)
    c.takeoff()
    until(lambda: d.model.mode == "flying")
    c._stop.set()       # as if the process died: no goodbye packet
    until(lambda: d.model.mode == "ground")
    c._flying = False
    c.close()


def test_manual_throttle_idles_at_zero(drone):
    d = drone(policy=Policy(alt_hold=False))
    with client(d) as c:
        until(lambda: c.variant)
        c.start_flight(alt_hold=False)
        until(lambda: d.log)
        assert d.model.controls.throttle == 0
        time.sleep(0.3)
        assert d.model.mode == "ground"


@pytest.mark.parametrize("variant", [P.TC, P.GL])
def test_native_survives_loss_and_reordering(drone, variant):
    d = drone(transport="native", variant=variant, loss=0.1, reorder=0.2, seed=1, fps=60)
    with client(d) as c:
        c.wait_frame()
        c.start_flight(alt_hold=True)
        until(lambda: c.frame.number >= 300, 20)
        assert d.rejected == 0


def test_native_client_restart(drone):
    d = drone(transport="native", variant=P.GL)
    for _ in range(2):
        with client(d) as c:
            c.wait_frame(after=5)


@pytest.mark.parametrize("via", ["udp", "tcp"])
def test_ffmpeg_reads_the_stream(drone, via):
    d = drone(hud=False)
    url = f"rtsp://127.0.0.1:{d.cfg.rtsp_port}/webcam"
    probe = json.loads(subprocess.run(
        ["ffprobe", "-v", "error", "-rtsp_transport", via, "-show_streams", "-of", "json", url],
        capture_output=True, timeout=20, check=True).stdout)["streams"][0]
    assert (probe["codec_name"], probe["width"], probe["height"]) == ("mjpeg", 640, 360)
    run = subprocess.run(["ffmpeg", "-v", "warning", "-rtsp_transport", via, "-i", url, "-frames:v", "5",
                          "-f", "image2pipe", "-c:v", "png", "-"], capture_output=True, timeout=20)
    img = Image.open(io.BytesIO(run.stdout)).convert("RGB")
    assert max(ImageStat.Stat(ImageChops.difference(img, render(d.model, 1, hud=False))).mean) < 4
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

import pytest

from m20_fly import link as L
from m20_sim import protocol as P

ROOT = Path(__file__).parent.parent
CAPTURE = ROOT / "captures/2026-12-24-flysky/flight-control.pcap"


@pytest.fixture
def connect(drone):
    """connect() gives (link, fake drone, [(time, Controls)] sent)."""
    links = []

    def start(**kw):
        d, sent = drone(transport="classic", variant=P.GL, model_id=101), []

        def seen(outgoing, data, now):
            if outgoing and data[0] == 3:
                sent.append((now, P.decode_flight(data[1:])[1]))
        link = L.Link("127.0.0.1", d.cfg.control_port, on_packet=seen, **kw)
        link.start()
        links.append(link)
        return link, d, sent
    yield start
    for link in links:
        link.close()


def wait_for(condition, seconds=5):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


def test_heartbeat_gets_replies(connect):
    link, _, _ = connect()
    assert wait_for(lambda: link.replies >= 5)
    assert link.alive() and link.last_reply[0] == 101


def test_without_flight_nothing_can_move_the_drone(connect):
    link, d, sent = connect(flight=False)
    assert not link.press_toggle()
    assert wait_for(lambda: link.replies >= 3)
    assert not sent and not d.log


def test_stalled_caller_gives_centred_sticks(connect):
    link, _, sent = connect()
    link.set(P.Controls(pitch=170))
    stalled = time.monotonic()
    time.sleep(0.6)
    held = [t - stalled for t, c in sent if c.pitch == 170]
    assert held and max(held) <= 0.3 + 0.01
    assert sent[-1][1] == P.Controls()


def test_toggle_is_one_press_even_if_the_caller_stalls(connect):
    link, d, sent = connect()
    assert link.press_toggle()
    assert not link.press_toggle()      # too soon: ignored, not saved for later
    time.sleep(2.2)
    pressed = [t for t, c in sent if c.takeoff]
    assert 0.88 < pressed[-1] - pressed[0] < 1.01
    assert not sent[-1][1].takeoff
    assert d.model.mode in ("takeoff", "flying")
    assert link.press_toggle()          # now it is a separate press: land
    assert wait_for(lambda: d.model.mode == "landing", 1)


def test_emergency_stop_overrides_a_press(connect):
    link, _, sent = connect()
    link.press_toggle()
    link.emergency_stop()
    n = len(sent)
    time.sleep(1.3)
    after = [c for _, c in sent[n + 1:]]
    assert after[0] == P.Controls(stop=True)
    assert not any(c.takeoff for c in after)
    assert after[-1] == P.Controls()


def test_buttons_are_refused_as_sticks():
    with pytest.raises(ValueError):
        L.Link().set(P.Controls(takeoff=True))


def test_frame_rate(connect):
    link, _, sent = connect()
    time.sleep(2)
    gaps = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
    assert len(sent) == pytest.approx(40, abs=3)
    assert sorted(gaps)[len(gaps) // 2] == pytest.approx(0.05, abs=0.005)


def test_stalls_are_counted(connect, monkeypatch):
    link, _, _ = connect()
    time.sleep(0.2)
    current, before = link.current, link.late_frames

    def slow(now):
        monkeypatch.setattr(link, "current", current)
        time.sleep(0.15)
        return current(now)
    monkeypatch.setattr(link, "current", slow)
    assert wait_for(lambda: link.stalls, 2)
    assert link.late_frames > before and link.stalls[0][1] > 0.15


@pytest.mark.slow
def test_frame_timing_for_5_minutes():
    """At least 99.9% of gaps within 50 +- 10 ms and none over 100 ms.

    The simulator runs as its own process, so it doesn't compete with the sender.
    """
    ports = []
    for kind in (socket.SOCK_DGRAM, socket.SOCK_STREAM):
        with socket.socket(socket.AF_INET, kind) as s:
            s.bind(("127.0.0.1", 0))
            ports.append(str(s.getsockname()[1]))
    sim = subprocess.Popen([sys.executable, "-m", "m20_sim.sim", "--variant", "gl", "--model-id",
                            "101", "--control-port", ports[0], "--rtsp-port", ports[1]],
                           cwd=ROOT, stdout=subprocess.DEVNULL)
    times = []
    try:
        with L.Link("127.0.0.1", int(ports[0]), on_packet=lambda out, data, now:
                    out and data[0] == 3 and times.append(now)) as link:
            assert wait_for(lambda: link.replies, 10)
            end = time.monotonic() + 300
            while time.monotonic() < end:
                link.set(P.Controls(yaw=140))
                time.sleep(0.02)
            assert link.alive()
    finally:
        sim.terminate()
        sim.wait(5)
    gaps = [b - a for a, b in zip(times, times[1:])]
    bad = [round(g * 1000, 1) for g in gaps if not 0.04 <= g <= 0.06]
    print(f"{len(gaps)} gaps, {min(gaps) * 1000:.1f} to {max(gaps) * 1000:.1f} ms; "
          f"{len(bad)} outside 40-60: {bad[:20]}")
    assert len(gaps) >= 5950
    assert len(bad) <= len(gaps) / 1000
    assert max(gaps) <= 0.1


def test_encoding_reproduces_the_captured_packets():
    data, at, n = CAPTURE.read_bytes(), 24, 0
    while at < len(data):
        size = struct.unpack_from("<IIII", data, at)[2]
        packet = data[at + 16:at + 16 + size]
        at += 16 + size
        if packet[23] == 17 and packet[36:38] == struct.pack(">H", 7099) and packet[42] == 3:
            frame = packet[43:63]
            assert P.encode_flight(*P.decode_flight(frame)) == frame
            n += 1
    assert n == 16554
