"""Bench test: does the drone tell the laptop anything when its own remote is used?

    python -m m20_sim.sim --transport classic --variant gl      # in another terminal
    python scripts/watch_replies.py                             # the simulator
    python scripts/watch_replies.py --host 192.168.1.1          # the real drone, PROPELLERS OFF

This only sends heartbeats and asks for the video, which can't move the drone. The remote can,
so take the propellers off. Type what you are about to do ("photo", "hand in front") and press
ENTER, then do it. Each reply not seen before is shown. Type q and ENTER, or Ctrl-C, to finish.

It watches two places: the control replies, and the reports the drone sends beside its video.
The camera chip's public code puts a photo request in the second one. Everything is saved to runs/.
"""
import argparse
import sys
import threading
import time
from collections import Counter

from m20_fly.link import Link
from m20_fly.record import Recorder
from m20_fly.video import Video
from m20_sim.protocol import CONTROL_PORT, RTSP_PORT


def report_name(data):
    """The part of an RTCP report that stays the same: all but its times, counts and source."""
    if len(data) >= 36 and data[1] == 200:
        return data[28:32] + data[36:]
    return data


class Watch:
    """Shows each new message, and logs each change, including back to an earlier one."""

    def __init__(self, log, show=print):
        self.log, self.show, self.start = log, show, time.monotonic()
        self.seen = {"reply": Counter(), "video report": Counter()}
        self._last, self._lock = {}, threading.Lock()

    def add(self, kind, data, now, whole=None):
        with self._lock:
            before, self._last[kind] = self._last.get(kind), data
            new = data not in self.seen[kind]
            self.seen[kind][data] += 1
            if data == before:
                return
            self.log(kind, data=(whole or data).hex(" "))
            if new:
                changed = ""
                if before is not None and len(before) == len(data):
                    at = [str(i) for i, (a, b) in enumerate(zip(before, data)) if a != b]
                    changed = f"   changed: byte {', '.join(at)}"
                word = "first" if before is None else "NEW"
                self.show(f"{now - self.start:6.1f} s  {word} {kind}: {data.hex(' ')}{changed}")

    def control(self, outgoing, data, now):
        if not outgoing:
            self.add("reply", data, now)

    def report(self, data, now):
        self.add("video report", report_name(data), now, whole=data)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--host", default="127.0.0.1", help="default: the simulator")
    a.add_argument("--control-port", type=int, default=CONTROL_PORT)
    a.add_argument("--rtsp-port", type=int, default=RTSP_PORT)
    o = a.parse_args()
    recorder = Recorder()
    watch = Watch(recorder.event, lambda text: print(text, flush=True))

    def control(outgoing, data, now):
        recorder.control(outgoing, data, now)
        watch.control(outgoing, data, now)

    link = Link(o.host, o.control_port, flight=False, on_packet=control)
    video = Video(o.host, o.rtsp_port, on_packet=recorder.video, on_report=watch.report,
                  on_change=lambda what, **details: recorder.event(what, **details))
    print("PROPELLERS OFF. Type what you are about to do, press ENTER, then do it. q ENTER: finish", flush=True)
    try:
        with link, video:
            time.sleep(3)
            if not link.replies:
                print("No reply from the drone yet. Is it on, and is the Wi-Fi joined?", flush=True)
            for line in sys.stdin:
                if line.strip().lower() == "q":
                    break
                recorder.event("note", text=line.strip())
                print(f"{time.monotonic() - watch.start:6.1f} s  -- {line.strip()}", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        recorder.close()
        for kind, seen in watch.seen.items():
            print(f"{sum(seen.values())} {kind}s, {len(seen)} different")
        print(f"{video.assembler.complete} pictures. Recorded to {recorder.path}")
    return 0 if link.replies else 1


if __name__ == "__main__":
    sys.exit(main())
