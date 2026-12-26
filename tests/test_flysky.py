import threading
import time

import pytest

from m20_sim import flysky as F
from m20_sim import protocol as P
from m20_sim.client import DroneClient
from m20_sim.sim import Policy

# Like the real remote: each switch position is its own button.
LAND, FLY, SAFE, CUT = 288, 289, 290, 291
MAP = {"axes": {"roll": dict(axis=0, center=0, span=127), "pitch": dict(axis=1, center=0, span=127),
                "throttle": dict(axis=2, center=0, span=127), "yaw": dict(axis=3, center=0, span=-127)},
       "switches": {"takeoff": dict(key=FLY, on=True), "cut": dict(key=CUT, on=True)}}


class Remote:
    def __init__(self):
        self.axes, self.fly, self.cut, self.present = [0] * 6, False, False, True

    def state(self):
        return F.State(tuple(self.axes), frozenset({FLY if self.fly else LAND, CUT if self.cut else SAFE}))

    def read(self):
        return self.state() if self.present else None


def until(check, timeout=8):
    end = time.monotonic() + timeout
    while not check():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.02)


@pytest.fixture
def rig(drone):
    """Fake M20 + fake remote + running bridge."""
    d = drone(variant=P.GL, model_id=101, hud=False, policy=Policy(link_loss="hover"))
    c = DroneClient("classic", d.cfg.host, control_port=d.cfg.control_port, rtsp_port=d.cfg.rtsp_port).connect()
    until(lambda: c.variant and c.frame)
    c.start_flight(alt_hold=True)
    r, said = Remote(), []
    b = F.Bridge(c, r, F.Mapping(MAP), say=said.append)
    t = threading.Thread(target=b.run, daemon=True)
    t.start()
    b.d, b.r, b.said, b.thread = d, r, said, t
    b.heard = lambda text: any(text in s for s in said)
    until(lambda: b.heard("remote connected"))
    yield b
    b.done = True
    t.join(2)
    c.close()


def fly(b):
    b.r.fly = True
    until(lambda: b.d.model.mode == "flying")


def presses(b):
    """Separate presses of the shared takeoff/land bit that reached the drone."""
    bits = [P.decode_flight(f)[1].takeoff for f in b.d.log]
    return sum(now and not before for before, now in zip([False] + bits, bits))


def test_no_press_from_the_first_report(monkeypatch):
    class Fake(F.FlySky):
        raw = F.State((0,) * 6, frozenset())

        def _raw(self):
            return self.raw
    f = Fake()
    end = time.monotonic() + 2 * F.SETTLE
    while time.monotonic() < end:
        assert f.read() is None
        time.sleep(0.02)
    f.raw = F.State((0, 0, -62, 0, 0, 0), frozenset({FLY, CUT}))
    assert f.read() is None
    until(lambda: f.read() == f.raw)


def test_switches_already_on_do_nothing(rig):
    rig.r.present = False
    until(lambda: rig._lost)
    rig.r.fly = rig.r.cut = rig.r.present = True
    until(lambda: rig.heard("cut switch is already on"))
    time.sleep(0.3)
    assert presses(rig) == 0 and not rig.client.assumed_airborne


def test_flight_land_and_quit(rig):
    fly(rig)
    rig.r.fly = False
    until(lambda: rig.d.model.mode == "ground")
    assert presses(rig) == 2 and rig.d.rejected == 0
    rig.quit()
    until(lambda: rig.done, F.LANDING + 3)


def test_every_stick_direction(rig):
    m = rig.d.model
    rig.r.axes[1] = 127
    time.sleep(0.3)
    assert m.controls.pitch == P.CENTER         # neutral before takeoff
    rig.r.axes[1] = 0
    fly(rig)
    wire = lambda: (m.controls.roll, m.controls.pitch, m.controls.throttle, m.controls.yaw)
    C = P.CENTER
    for axis, value, want in ((0, 127, (173, C, C, C)), (0, -127, (83, C, C, C)),
                              (1, 127, (C, 173, C, C)), (2, 127, (C, C, 255, C)),
                              (2, -127, (C, C, 0, C)), (3, -127, (C, C, C, 255)), (3, 10, (C,) * 4)):
        rig.r.axes[axis] = value
        until(lambda: wire() == want)
        rig.r.axes[axis] = 0
        until(lambda: wire() == (C,) * 4)


def test_takeoff_refused_with_throttle_up(rig):
    rig.r.axes[2] = 62
    rig.r.fly = True
    until(lambda: rig.heard("throttle is up"))
    time.sleep(0.3)
    assert presses(rig) == 0


def test_takeoff_with_throttle_down(rig):
    m = rig.d.model
    rig.r.axes[2] = -127
    time.sleep(0.1)
    fly(rig)
    time.sleep(0.3)
    assert m.controls.throttle == P.CENTER      # hovers, whatever the stick says
    rig.r.fly = False                           # never descended, so landing is safe
    until(lambda: m.mode == "ground")
    assert presses(rig) == 2
    fly(rig)
    rig.r.axes[2] = 127                         # straight past the middle
    until(lambda: m.controls.throttle == 255)
    rig.r.axes[2] = -127
    until(lambda: m.controls.throttle == 0)
    rig.r.fly = False                           # now it may have been flown down
    until(lambda: rig.heard("may be on the ground"))
    assert presses(rig) == 3


def test_land_with_low_throttle_is_refused(rig):
    fly(rig)
    rig.r.axes[2] = -127
    time.sleep(0.2)
    rig.r.fly = False
    until(lambda: rig.heard("may be on the ground"))
    rig.quit()
    time.sleep(0.5)
    assert presses(rig) == 1 and not rig.done
    rig.key("g\n")
    until(lambda: not rig.client.assumed_airborne)
    rig.quit()
    until(lambda: rig.done, 2)
    assert presses(rig) == 1


def test_cut(rig):
    fly(rig)
    rig.r.cut = True
    until(lambda: rig.d.model.mode in ("falling", "ground"))
    rig.r.fly = False
    time.sleep(0.2)
    rig.r.fly = True
    until(lambda: rig.heard("motor cut switch is on"))
    assert presses(rig) == 1


def test_unplugged_remote_hovers_then_lands(rig):
    fly(rig)
    rig.r.axes[1] = 127
    until(lambda: rig.d.model.controls.pitch > P.CENTER)
    rig.r.present = False
    until(lambda: rig.d.model.controls.pitch == P.CENTER, 1)
    until(lambda: rig.d.model.mode == "landing")
    until(lambda: rig.d.model.mode == "ground")
    assert presses(rig) == 2


def test_quick_replug_keeps_flying(rig):
    fly(rig)
    rig.r.present = False
    time.sleep(0.5)
    rig.r.axes[2] = 127
    rig.r.present = True
    until(lambda: rig._lost is None)
    time.sleep(0.3)
    assert rig.d.model.controls.throttle == P.CENTER    # held until centred
    assert rig.d.model.mode == "flying" and presses(rig) == 1


def test_link_loss_never_sends_a_late_land(rig, monkeypatch):
    fly(rig)
    real = F.Bridge._check_link
    c = rig.client

    def cut_off(self, now):     # as if nothing had arrived for a while
        frame, reply = c._frame, c.last_reply
        c._frame, c.last_reply = None, None
        real(self, now)
        c._frame, c.last_reply = c._frame or frame, c.last_reply or reply
    monkeypatch.setattr(F.Bridge, "_check_link", cut_off)
    until(lambda: rig.uncertain)
    rig.r.fly = False
    until(lambda: rig.heard("land refused: link is down"))
    rig.r.axes[0] = 127         # a false alarm must not take the sticks away
    until(lambda: rig.d.model.controls.roll == 173)
    rig.r.axes[0] = 0
    monkeypatch.setattr(F.Bridge, "_check_link", real)
    until(lambda: rig.heard("link to the drone is back"))
    rig.r.fly = True
    until(lambda: rig.heard("take off refused: not sure"))
    time.sleep(1.2)
    assert presses(rig) == 1
    rig.key("\n")               # the operator looked: it is flying
    until(lambda: rig.d.model.mode == "ground")
    assert presses(rig) == 2 and not rig.uncertain


def test_quit_in_flight_lands_first(rig):
    fly(rig)
    rig.quit()
    until(lambda: rig.d.model.mode == "ground")
    assert not rig.done
    until(lambda: rig.done, F.LANDING)
    assert presses(rig) == 2


def test_second_ctrl_c_always_quits(rig):
    fly(rig)
    rig.r.axes[2] = -127
    time.sleep(0.2)
    rig.quit()
    until(lambda: rig.heard("may be on the ground"))
    assert not rig.done
    rig.quit()
    until(lambda: rig.done, 1)
    assert presses(rig) == 1


def test_mapping_wizard():
    r = Remote()
    r.axes = [0, 0, -62, 0, -22, -82]

    def do(**kw):
        def step():
            r.axes[0] = r.axes[1] = r.axes[3] = 0
            for k, v in kw.items():
                if k.startswith("a"):
                    r.axes[int(k[1:])] = v
                else:
                    setattr(r, k, v)
        return step
    steps = iter([do(), do(a1=-127), do(a0=127, a1=127), do(a0=127), do(a3=120), do(a2=-127), do(a2=127),
                  do(fly=True), do(cut=True), do(fly=False, cut=True)])
    said = []
    data = F.make_mapping(r.read, ask=lambda _: next(steps)(), say=said.append)
    assert len(said) == 2       # the diagonal, and both switches on at once
    m = F.Mapping(data)
    assert m.axes == {"pitch": (1, 0, -127), "roll": (0, 0, 127), "yaw": (3, 0, 120), "throttle": (2, 0, 127)}
    assert m.keys == {"takeoff": (FLY, True), "cut": (CUT, True)}


def test_refuses_to_send_through_a_router(monkeypatch):
    class Done:
        returncode, stdout = 0, '[{"dst":"192.168.1.1","gateway":"192.168.0.1","dev":"wlan0"}]'
    monkeypatch.setattr(F.subprocess, "run", lambda *a, **k: Done)
    with pytest.raises(RuntimeError, match="not on the drone's Wi-Fi"):
        F.check_route("192.168.1.1")
