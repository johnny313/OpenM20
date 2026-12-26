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


def looks_like_scene(jpeg, d):
    img = Image.open(io.BytesIO(jpeg)).convert("RGB")
    diff = ImageStat.Stat(ImageChops.difference(img, render(d.model, 1, hud=False, size=d.cfg.size))).mean
    return max(diff) < 4


BOTH = [(t, v) for t in ("classic", "native") for v in (P.TC, P.GL)]


@pytest.mark.parametrize("transport,variant", BOTH)
def test_full_flight(drone, transport, variant):
    d = drone(transport=transport, variant=variant, hud=False)
    with client(d) as c:
        assert looks_like_scene(c.wait_frame().jpeg, d)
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
