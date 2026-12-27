"""Play a recorded flight back through the same interface as the live drone.

Reads captures/ (unpacked) and the packets.pcap files that record.py writes.
"""
import struct
import threading
import time

from m20_sim import protocol as P

from .video import Assembler, NewestFrame


def read_udp(path):
    """Yield (seconds since the first packet, source port, destination port, data)."""
    with open(path, "rb") as f:
        head = f.read(24)
        if len(head) < 24 or head[:4] != b"\xd4\xc3\xb2\xa1" or head[20:24] != b"\1\0\0\0":
            raise ValueError(f"{path} is not a little-endian Ethernet pcap file")
        start = None
        while len(record := f.read(16)) == 16:
            seconds, micros, size, _ = struct.unpack("<IIII", record)
            packet = f.read(size)
            if len(packet) < size:
                return              # cut short, for example by a crash
            when = seconds + micros / 1e6
            start = when if start is None else start
            if packet[12:14] != b"\x08\0" or packet[23] != 17:
                continue            # not IPv4 UDP
            udp = 14 + (packet[14] & 15) * 4
            source, dest, length = struct.unpack_from(">HHH", packet, udp)
            yield when - start, source, dest, packet[udp + 8:udp + length]


class Replay(NewestFrame):
    """Replays a pcap. `events()` runs at full speed; `start()` plays in the background.

    While playing, use latest() and wait() as with Video, and `controls`, `last_reply`,
    `last_reply_time` and alive() as with Link.
    """

    def __init__(self, path, speed=1.0, delay=0.0):
        super().__init__()
        self.path, self.speed, self.delay = path, speed, delay
        self.assembler = Assembler()
        self.controls = self.last_reply = self.last_reply_time = None
        self.position, self.finished, self.error = 0.0, threading.Event(), None
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._play, name="replay", daemon=True)

    def events(self):
        """Yield (seconds, kind, value).

        "controls": a Controls we sent. "reply": bytes from the drone.
        "jpeg": (JPEG bytes, when it was taken, apart from the video delay).
        """
        self.assembler = Assembler()
        for when, source, dest, data in read_udp(self.path):
            if dest == 7099:
                if data[:1] == b"\x03":
                    yield when, "controls", P.decode_flight(data[1:])[1]
            elif source == 7099:
                yield when, "reply", data
            elif done := self.assembler.add(data, when):
                yield when, "jpeg", done

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *_):
        self.close()

    def start(self):
        self._thread.start()

    def close(self):
        self._done.set()
        if self._thread.is_alive():
            self._thread.join(5)

    def alive(self, within=2.5):
        return (self.last_reply_time is not None
                and time.monotonic() - self.last_reply_time < within)

    def _play(self):
        start = time.monotonic()
        clock = lambda when: start + when / self.speed
        try:
            for when, kind, value in self.events():
                if self._done.wait(max(0, clock(when) - time.monotonic())):
                    return
                self.position = when
                if kind == "controls":
                    self.controls = value
                elif kind == "reply":
                    self.last_reply, self.last_reply_time = value, clock(when)
                else:
                    self._publish(value[0], clock(value[1]) - self.delay, clock(when))
        except (OSError, ValueError) as e:
            self.error = str(e)
        finally:
            self.finished.set()
