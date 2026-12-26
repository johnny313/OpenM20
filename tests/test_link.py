import struct
import time
from pathlib import Path

import pytest

from m20_fly import link as L
from m20_sim import protocol as P

CAPTURE = Path(__file__).parent.parent / "captures/2026-12-24-flysky/flight-control.pcap"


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


def check_timing(connect, seconds):
    link, _, sent = connect()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.set(P.Controls(yaw=140))
        time.sleep(0.02)
    gaps = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
    bad = [round(g * 1000, 1) for g in gaps if not 0.04 <= g <= 0.06]
    print(f"{len(gaps)} gaps, {min(gaps) * 1000:.1f} to {max(gaps) * 1000:.1f} ms; "
          f"{len(bad)} outside 40-60: {bad[:20]}")
    assert len(sent) == pytest.approx(seconds / 0.05, rel=0.01, abs=2)
    return gaps


def test_frame_rate(connect):
    gaps = check_timing(connect, 2)
    assert sorted(gaps)[len(gaps) // 2] == pytest.approx(0.05, abs=0.005)


@pytest.mark.slow
def test_frame_timing_for_5_minutes(connect):
    gaps = check_timing(connect, 300)
    assert 0.04 <= min(gaps) and max(gaps) <= 0.06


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
