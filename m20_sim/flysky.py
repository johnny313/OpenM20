"""Fly the drone with a FlySky remote plugged in over USB.

    python -m m20_sim.flysky --map      teach it your sticks and switches (once)
    python -m m20_sim.flysky            show the mapped sticks; sends nothing
    python -m m20_sim.flysky --fly      control the drone

Takeoff switch: on = take off, off = land. Motor cut switch: THE DRONE FALLS.
Take off with the throttle down or in the middle. Down: it hovers and ignores the
throttle until you move it to the middle. The middle holds height.

Keys while flying, each followed by Enter:
    (nothing)  land        x  CUT THE MOTORS
    g  "it is on the ground"    f  "it is flying"     (g and f send nothing)
Ctrl-C lands and quits. Ctrl-C twice quits at once, without landing.

Take off and land are the same bytes on this drone, and it never says whether it
is flying. If you brought it down with the throttle, do NOT use the land switch:
it would take off again. Use the motor cut switch, or type g. The same goes for a
takeoff that did not happen: type g before touching the switch.
"""
import argparse
import array
import fcntl
import glob
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from . import protocol as P
from .client import DroneClient

DEVICE = "/dev/input/by-id/*[Ff]ly[Ss]ky*-event-joystick"
MAP_FILE = Path(__file__).resolve().parent.parent / "flysky.json"
AXES, SWITCHES = ("pitch", "roll", "yaw", "throttle"), ("takeoff", "cut")
SPEEDS = {30: 45, 60: 60, 100: 127}     # the app's speed settings, in wire units

DEAD = 0.12             # centre dead band, share of full stick
SETTLE = 0.25           # s from the first report until the switches are trusted
VIDEO_STALE = 1.0       # s; with REPLY_STALE this means the link is down
REPLY_STALE = 2.5       # s; replies come every 0.1 s, but gaps of 2 s are normal
REMOTE_LOST = 3.0       # s without the remote before landing
QUIT_TWICE = 3.0        # s; a second Ctrl-C within this quits at once
LANDING = 9.0           # s from the land press until we may disconnect (a guess)


# --- the remote ------------------------------------------------------------

@dataclass(frozen=True)
class State:
    axes: tuple
    keys: frozenset


class FlySky:
    """Reads the current state directly. Input events only report changes, so
    their absence cannot tell a still remote from a missing one."""

    def __init__(self, pattern=DEVICE):
        self.pattern, self._fd, self._first = pattern, None, None

    def _raw(self):
        """Current State. Raises OSError if the remote is not there."""
        if self._fd is None:
            found = glob.glob(self.pattern)
            if not found:
                raise FileNotFoundError("no FlySky remote")
            self._fd = os.open(found[0], os.O_RDONLY | os.O_NONBLOCK)
        axes = []
        for a in range(6):
            info = array.array("i", [0] * 6)
            fcntl.ioctl(self._fd, 0x80184540 + a, info)     # EVIOCGABS(a)
            axes.append(info[0])
        bits = bytearray(96)
        fcntl.ioctl(self._fd, 0x80604518, bits)             # EVIOCGKEY(96)
        return State(tuple(axes), frozenset(i for i in range(768) if bits[i // 8] >> i % 8 & 1))

    def read(self):
        """State, or None while the remote is missing or has not reported yet."""
        try:
            s = self._raw()
        except OSError:
            self.close()
            return None
        # Until its first report everything reads 0. Taking that as real would
        # make the switches seem to flip by themselves a moment later.
        now = time.monotonic()
        if self._first is None and (any(s.axes) or s.keys):
            self._first = now
        return s if self._first is not None and now - self._first >= SETTLE else None

    def close(self):
        if self._fd is not None:
            os.close(self._fd)
        self._fd = self._first = None


class Mapping:
    """axes:     name -> {axis, center, span}; a negative span reverses it
    switches: name -> {key, on}; on = whether the key is down when switched on"""

    def __init__(self, data):
        try:
            self.axes = {n: (int(d["axis"]), float(d["center"]), float(d["span"]))
                         for n in AXES for d in [data["axes"][n]]}
            self.keys = {n: (int(d["key"]), bool(d["on"]))
                         for n in SWITCHES for d in [data["switches"][n]]}
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f"bad mapping: {e!r}") from e
        if any(not 0 <= a < 6 or abs(span) < 20 for a, _, span in self.axes.values()):
            raise ValueError("bad mapping: impossible axis")

    def sticks(self, state):
        """name -> -1..1, exactly 0 inside the dead band."""
        out = {}
        for name, (axis, center, span) in self.axes.items():
            v = max(-1.0, min(1.0, (state.axes[axis] - center) / span))
            out[name] = math.copysign((abs(v) - DEAD) / (1 - DEAD), v) if abs(v) > DEAD else 0.0
        return out

    def switches(self, state):
        return {n: (key in state.keys) == on for n, (key, on) in self.keys.items()}


def make_mapping(read, ask=input, say=print):
    """Ask the user to move each control. Returns the data for Mapping."""
    axes, switches = {}, {}

    def sample(text):
        while True:
            ask(f"{text}, then press Enter: ")
            if s := read():
                return s
            say("  the remote is not reporting; is it on and plugged in?")

    def moved(a, b, least):
        """The one unused axis that clearly moved, or None."""
        used = {d["axis"] for d in axes.values()}
        size = sorted(((abs(b.axes[i] - a.axes[i]), i) for i in range(6) if i not in used), reverse=True)
        return size[0][1] if size[0][0] >= least and size[1][0] < size[0][0] / 2 else None

    rest = sample("Centre all sticks, put the switch for TAKEOFF in its LAND position and the "
                  "switch for MOTOR CUT in its SAFE position")
    for name, text in (("pitch", "Hold the stick fully FORWARD (fly forward)"),
                       ("roll", "Hold the stick fully RIGHT (slide right)"),
                       ("yaw", "Hold the stick fully RIGHT (turn right)")):
        while (i := moved(rest, s := sample(text), 60)) is None:
            say("  could not tell which stick that was; move only that one, all the way")
        axes[name] = dict(axis=i, center=rest.axes[i], span=s.axes[i] - rest.axes[i])
    while True:
        low = sample("Throttle fully DOWN")
        high = sample("Throttle fully UP")
        if (i := moved(low, high, 120)) is not None:
            break
        say("  could not tell which stick that was; move only the throttle, all the way")
    axes["throttle"] = dict(axis=i, center=(low.axes[i] + high.axes[i]) / 2,
                            span=(high.axes[i] - low.axes[i]) / 2)
    for name, text in (("takeoff", "Flip only the TAKEOFF switch to FLY"),
                       ("cut", "Put the TAKEOFF switch back, then flip only the MOTOR CUT switch to CUT")):
        while True:
            now = sample(text).keys
            pressed, released = now - rest.keys, rest.keys - now
            used = {d["key"] for d in switches.values()}
            if len(pressed) == 1 and len(released) <= 1 and not (pressed | released) & used:
                switches[name] = dict(key=min(pressed), on=True)
                break
            if not pressed and len(released) == 1 and not released & used:
                switches[name] = dict(key=min(released), on=False)
                break
            say("  expected exactly one switch to change; put the others back and try again")
    return dict(axes=axes, switches=switches)


# --- the bridge ------------------------------------------------------------

class Bridge:
    """Sole owner of the client. Call tick() about 50 times a second.

    Presses are sent at once or refused, never saved for later: a late "land"
    could reach a drone that has landed itself, and make it take off.
    """

    def __init__(self, client, remote, mapping, *, speed=30, say=print):
        self.client, self.remote, self.mapping, self._say = client, remote, mapping, say
        self.scale = SPEEDS[speed] / 127
        self.values = dict.fromkeys(AXES, 0.0)      # last known stick positions
        self.uncertain = False      # the link dropped: only a human can see if it is flying
        self.done = False
        self._flown = False         # sticks stay neutral until the first takeoff
        self._hold = True           # ignore the throttle until it has been centred
        self._throttled = False     # the throttle has moved the drone since takeoff
        self._switches = None       # None: take the next reading as the starting position
        self._lost = None           # since when the remote is missing
        self._lost_handled = self._leaving = self._down = self._told_error = False
        self._land_at = -math.inf
        self._keys, self._quits, self._quits_seen = queue.SimpleQueue(), 0, 0
        self._quit_at = -math.inf

    # -- called from other threads and signal handlers --
    def key(self, line):
        self._keys.put(line.strip().lower())

    def quit(self):
        self._quits += 1

    # -- loop --
    def run(self):
        while not self.done:
            try:
                self.tick(time.monotonic())
            except Exception as e:      # keep the remote working whatever happens
                self.say(f"!!! bridge error: {e!r}")
            time.sleep(0.02)

    def say(self, text):
        try:
            self._say(text)
        except (OSError, ValueError):   # terminal closed; keep flying
            pass

    def tick(self, now):
        self._check_link(now)
        state = self.remote.read()
        if state is None:
            self._no_remote(now)
        else:
            self._fly(now, state)
        while not self._keys.empty():
            self._command(now, self._keys.get())
        self._check_quit(now)

    def _check_link(self, now):
        c, frame = self.client, self.client.frame
        down = ((frame is None or now - frame.time > VIDEO_STALE)
                and (c.last_reply is None or now - c.last_reply > REPLY_STALE))
        if down != self._down:
            self.say("link to the drone is DOWN" if down else "link to the drone is back")
        self._down = down
        # A press sent just before the link was noticed missing may not have arrived.
        if down and not self.uncertain and (c.assumed_airborne or now - self._land_at < 3.0):
            self.uncertain = self._hold = True
            self._leaving = False
            self.say("!!! LINK LOST: the drone may be flying, or may have landed itself. LOOK AT IT.\n"
                     "!!! When the link is back:  flying -> f + Enter to carry on, or just Enter to land\n"
                     "!!!                         down   -> g + Enter")
        if c.error and not self._told_error:
            self._told_error = True
            self.say(f"!!! client error: {c.error!r}")

    def _no_remote(self, now):
        self.client.sticks()
        if self._lost is None:
            self._lost, self._lost_handled = now, False
            self._switches, self._hold = None, True
            self.say("waiting for the remote" if not self._flown else "!!! REMOTE LOST: hovering")
        elif now - self._lost > REMOTE_LOST and not self._lost_handled:
            self._lost_handled = True
            if self.client.assumed_airborne:
                self._land(now, "remote lost")

    def _fly(self, now, state):
        self._lost = None
        before, self.values = self.values["throttle"], self.mapping.sticks(state)
        old, new = self._switches, self.mapping.switches(state)
        self._switches = new
        if old is None:
            self.say("remote connected")
            for name, on in new.items():
                if on and not self.client.assumed_airborne:
                    self.say(f"the {name} switch is already on; switch it off before using it")
        elif new["cut"] and not old["cut"]:
            self._cut()
        elif new["takeoff"] and not old["takeoff"]:
            self._takeoff()
        elif old["takeoff"] and not new["takeoff"] and (self.client.assumed_airborne or self.uncertain):
            self._land(now, "switch")

        v = self.values
        # A quick move can pass the middle between two readings.
        if v["throttle"] == 0 or old is not None and before * v["throttle"] < 0:
            self._hold = False
        if v["throttle"] and not self._hold:
            self._throttled = True
        # Not neutral when the link seems down: that may be a false alarm.
        if not self._flown:
            self.client.sticks()
        else:
            self.client.sticks(roll=v["roll"] * self.scale, pitch=v["pitch"] * self.scale, yaw=v["yaw"],
                               throttle=0.0 if self._hold else v["throttle"])

    # -- buttons --
    def _takeoff(self):
        why = ("motor cut switch is on" if self._switches["cut"] else
               "link is down" if self._down else
               "not sure if it is flying; type f or g first" if self.uncertain else
               "throttle is up; put it down or in the middle" if self.values["throttle"] > 0 else None)
        if not why:
            try:
                self.client.takeoff()
            except RuntimeError as e:
                why = e
        if why:
            return self.say(f"take off refused: {why}")
        self._flown, self._land_at = True, -math.inf
        self._hold, self._throttled = self.values["throttle"] != 0, False
        self.say("TAKE OFF")

    def _land(self, now, why, *, force=False):
        """force: the operator says it is flying. Returns True if sent."""
        no = None
        if self._down:
            no = "link is down"
        elif self.uncertain and not force:
            no = "not sure if it is flying; type f or g first"
        elif self.values["throttle"] < 0 and self._throttled and (self._lost is None or why == "remote lost"):
            no = ("throttle is down, so it may be on the ground, where this would make it TAKE OFF.\n"
                  "    flying: centre the throttle and try again.   down: motor cut switch, or type g")
        else:
            try:
                self.client.land(force=force)
            except RuntimeError as e:
                no = f"{e}. If it is flying, type f first"
        if no:
            self.say(f"land refused: {no}")
            return False
        self.uncertain, self._hold, self._land_at = False, True, now
        self.say(f"LAND ({why})")
        return True

    def _cut(self):
        self.client.emergency_stop()
        self._hold = True
        if self._down:
            return self.say("!!! MOTOR CUT sent, but the link is down: it may not have arrived")
        self.uncertain, self._land_at = False, -math.inf
        self.say("!!! MOTORS CUT")

    def _command(self, now, line):
        if line == "":
            self._land(now, "keyboard", force=self.uncertain)
        elif line == "x":
            self._cut()
        elif line in ("f", "g"):
            self.client.assumed_airborne = line == "f"
            self.uncertain, self._land_at = False, -math.inf
            self._flown = self._flown or line == "f"
            self._throttled = True      # we cannot know, so be careful
            self.say("noted: it is " + ("flying" if line == "f" else "on the ground"))
        else:
            self.say("keys: Enter = land, x = cut motors, g = it is on the ground, f = it is flying")

    def _check_quit(self, now):
        if self._quits > self._quits_seen:
            self._quits_seen = self._quits
            again, self._quit_at = now - self._quit_at < QUIT_TWICE, now
            if again or self._leaving or self.uncertain:
                self.done = True
            elif self.client.assumed_airborne:
                self._leaving = self._land(now, "quitting")
            else:
                self._leaving = True
        # Disconnecting may itself make the drone react, so let it get down first.
        if (self._leaving and not self.client.assumed_airborne and now - self._land_at > LANDING
                and not self.client.pending("stop")):
            self.done = True

    def status(self):
        fly = "UNSURE" if self.uncertain else "flying" if self.client.assumed_airborne else "ground"
        frame = self.client.frame
        video = frame and time.monotonic() - frame.time < VIDEO_STALE
        return f"{fly:6} link {'DOWN' if self._down else 'ok  '} video {'ok' if video else 'NO'} {show(self.values)}" + (
            "  centre the throttle" if self._hold else "")


# --- command line ----------------------------------------------------------

def show(values):
    return " ".join(f"{n} {values[n]:+.2f}" for n in AXES)


def check_route(host):
    """Refuse to send flight commands anywhere but a directly connected network."""
    r = subprocess.run(["ip", "-j", "route", "get", host], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"no route to {host}: {r.stderr.strip()}")
    route = json.loads(r.stdout)[0]
    if "gateway" in route:
        raise RuntimeError(f"not on the drone's Wi-Fi: {host} would go through {route['gateway']} on "
                           f"{route['dev']}. Join its Wi-Fi first")
    return route["dev"]


def main(argv=None):
    a = argparse.ArgumentParser(prog="m20_sim.flysky", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--map", action="store_true", help="learn the sticks and switches")
    a.add_argument("--fly", action="store_true", help="really control the drone")
    a.add_argument("--speed", type=int, choices=SPEEDS, default=30, help="percent, as in the app")
    a.add_argument("--map-file", type=Path, default=MAP_FILE)
    a.add_argument("--host", default="192.168.1.1")
    a.add_argument("--control-port", type=int, default=P.CONTROL_PORT)
    a.add_argument("--rtsp-port", type=int, default=P.RTSP_PORT)
    o = a.parse_args(argv)
    remote, tty = FlySky(), sys.stdout.isatty()
    line = (lambda text: print(f"\r\x1b[K{text}", end="", flush=True)) if tty else lambda text: None
    say = lambda text: print(f"\r\x1b[K{text}" if tty else text, flush=True)

    try:
        if o.map:
            remote.read()       # so that it has settled by the first question
            data = make_mapping(remote.read)
            Mapping(data)
            o.map_file.write_text(json.dumps(data, indent=2) + "\n")
            print(f"saved {o.map_file}. Now check it: python -m m20_sim.flysky")
            return 0
        if not o.map_file.exists():
            print("error: run this with --map first", file=sys.stderr)
            return 1
        mapping = Mapping(json.loads(o.map_file.read_text()))
        if not o.fly:
            print("Not sending anything. + is forward, right, turn right, up. Ctrl-C to stop.")
            while True:
                s = remote.read()
                on = [n.upper() for n, v in mapping.switches(s).items() if v] if s else []
                line(f"{show(mapping.sticks(s))} {' '.join(on)}" if s else "waiting for the remote")
                time.sleep(0.05)

        print(f"sending to {o.host} on {check_route(o.host)}")
        with DroneClient("classic", o.host, control_port=o.control_port, rtsp_port=o.rtsp_port) as client:
            end = time.monotonic() + 10
            while client.variant is None and time.monotonic() < end:
                time.sleep(0.05)
            if client.variant != P.GL:
                raise RuntimeError("no reply from the drone; is it on, and is KY UFO closed?"
                                   if client.variant is None else
                                   "this drone uses TC frames; the bridge is only made for GL")
            print(f"drone found, model {client.model_id}. Enter: land.  x + Enter: CUT MOTORS.  "
                  "Ctrl-C: land and quit.")
            bridge = Bridge(client, remote, mapping, speed=o.speed, say=say)
            for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(s, lambda *_: bridge.quit())
            client.start_flight(alt_hold=True)

            def keyboard():
                for text in sys.stdin:
                    bridge.key(text)

            def status():
                while not bridge.done:
                    try:
                        line(bridge.status())
                    except OSError:
                        return
                    time.sleep(0.2)
            for job in (keyboard, status):
                threading.Thread(target=job, daemon=True).start()
            bridge.run()
            say("stopped" + (": the drone may still be FLYING"
                             if bridge.uncertain or client.assumed_airborne else ""))
            return 2 if bridge.uncertain or client.assumed_airborne else 0
    except KeyboardInterrupt:
        print()
        return 130
    except (RuntimeError, OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
