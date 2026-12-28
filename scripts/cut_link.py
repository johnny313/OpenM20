"""Bench test: take off, wait 3 seconds, cut the link, and time what the drone does.

    python -m m20_sim.sim --transport classic --variant gl      # in another terminal
    python scripts/cut_link.py                                  # the simulator
    python scripts/cut_link.py --host 192.168.1.1               # the real drone, PROPELLERS OFF
    python scripts/cut_link.py --gap 0.3 --host 192.168.1.1     # commands come back after 0.3 s

After the cut nothing is sent, not even "leaving flight". Press ENTER each time the motors
change; type x and ENTER for the emergency stop, which turns the link back on for a second.
Ctrl-C also sends the emergency stop. With --gap the run always ends with one, and the take
off button is never pressed again.

Use a full battery. On 2026-12-27 a nearly empty one started the motors once, then ignored
take off while still replying normally, and then its Wi-Fi went away.
"""
import argparse
import select
import sys
import time

from m20_fly.link import PRESS, Link
from m20_fly.record import Recorder
from m20_sim.protocol import CONTROL_PORT

LOCAL = "127.0.0.1", "localhost"


def emergency_stop(link):
    link.cut(False)
    link.emergency_stop()
    time.sleep(PRESS + 0.1)
    link.cut()


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--host", default="127.0.0.1", help="default: the simulator")
    a.add_argument("--control-port", type=int, default=CONTROL_PORT)
    a.add_argument("--wait", type=float, default=3, help="seconds from take off to the cut")
    a.add_argument("--idle", type=float, default=5, help="seconds of centred sticks before take off")
    a.add_argument("--gap", type=float, help="send centred sticks again after this many seconds")
    a.add_argument("--watch", type=float, default=30, help="seconds to watch after the cut")
    o = a.parse_args()
    recorder = None
    if o.host not in LOCAL:
        print("This starts the motors, then leaves the drone without any control.")
        if input('Take the propellers off, then type "propellers off": ').strip().lower() != "propellers off":
            print("Nothing sent.")
            return 1
        recorder = Recorder()
    log = lambda name, **kw: recorder and recorder.event(name, **kw)
    link = Link(o.host, o.control_port, on_packet=recorder and recorder.control)
    pressed = False
    try:
        with link:
            try:
                end = time.monotonic() + 3
                while not link.replies:
                    if time.monotonic() > end:
                        print("NO REPLY from the drone, so take off was NOT sent. Is it on, and is the Wi-Fi joined?")
                        return 1
                    time.sleep(0.01)
                print(f"The drone replies. Take off in {o.idle:g} s", flush=True)
                time.sleep(o.idle)
                pressed = link.press_toggle()
                log("take off")
                print("Take off pressed", flush=True)
                time.sleep(o.wait)
                link.cut()
                cut, keys, back = time.monotonic(), True, o.gap is None
                log("cut")
                print(f"Link cut after {o.wait:g} s. ENTER: the motors changed.  x ENTER: emergency stop", flush=True)
                while (left := cut + o.watch - time.monotonic()) > 0:
                    if not back:
                        left = min(left, cut + o.gap - time.monotonic())
                        if left <= 0:
                            link.cut(False)
                            back = True
                            log("commands back", after=o.gap)
                            print(f"Commands back after {o.gap:g} s", flush=True)
                            continue
                    if not keys:
                        time.sleep(left)
                    elif select.select([sys.stdin], [], [], left)[0]:
                        line, since = sys.stdin.readline(), time.monotonic() - cut
                        if not line:
                            keys = False            # no keyboard
                        elif line.strip().lower() == "x":
                            log("emergency stop")
                            emergency_stop(link)
                            back = True             # and stay silent
                            print("EMERGENCY STOP sent", flush=True)
                        else:
                            log("motors changed", after=round(since, 2))
                            print(f"Motors changed {since:.1f} s after the cut", flush=True)
                if o.gap is not None:
                    log("emergency stop")
                    emergency_stop(link)
                    print("EMERGENCY STOP sent, to end the test")
                print(f"Last reply {link.last_reply_time - cut:+.1f} s from the cut")
            except KeyboardInterrupt:
                if pressed:
                    log("emergency stop")
                    emergency_stop(link)
                    print("\nEMERGENCY STOP sent")
                return 1
    finally:
        if recorder:
            recorder.close()
            print(f"Recorded to {recorder.path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
