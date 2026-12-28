"""Record a session to runs/<time>/: packets.pcap and events.jsonl.

The pcap has the same form as captures/, so replay.py plays recordings and real
captures alike. Its Ethernet, IP and UDP headers are made up; contents and times are real.
"""
import json
import queue
import struct
import threading
import time
from pathlib import Path

from m20_sim.protocol import CONTROL_PORT

LAPTOP, DRONE = bytes([192, 168, 1, 100]), bytes([192, 168, 1, 1])
LAPTOP_PORT = 50000


def pcap_header():
    return struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 262144, 1)


def pcap_packet(when, src, sport, dst, dport, data):
    """One pcap record holding a UDP packet. `when` is in epoch seconds."""
    ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 28 + len(data), 0, 0, 64, 17, 0, src, dst)
    total = sum(struct.unpack(">10H", ip))
    total = (total & 0xFFFF) + (total >> 16)
    ip = ip[:10] + struct.pack(">H", ~((total & 0xFFFF) + (total >> 16)) & 0xFFFF) + ip[12:]
    packet = (b"\x02\0\0\0\0\1\x02\0\0\0\0\2\x08\0" + ip
              + struct.pack(">HHHH", sport, dport, 8 + len(data), 0) + data)
    micros = round(when * 1e6)
    return struct.pack("<IIII", micros // 1_000_000, micros % 1_000_000,
                       len(packet), len(packet)) + packet


class Recorder:
    """Writes from its own thread, so a slow disk can't delay the sender."""

    def __init__(self, root="runs"):
        base = Path(root) / time.strftime("%Y-%m-%d-%H%M%S")
        self.path, n = base, 1
        while True:
            try:
                self.path.mkdir(parents=True)
                break
            except FileExistsError:
                n += 1
                self.path = base.with_name(f"{base.name}-{n}")
        self._offset = time.time() - time.monotonic()
        self._queue = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._write, name="recorder", daemon=True)
        self._thread.start()

    def control(self, outgoing, data, now):
        """Pass as Link's on_packet."""
        here, there = (LAPTOP, LAPTOP_PORT), (DRONE, CONTROL_PORT)
        ends = here + there if outgoing else there + here
        self._queue.put((now, ends, data))

    def video(self, data, now):
        """Pass as Video's on_packet."""
        self._queue.put((now, (DRONE, 52612, LAPTOP, 15350), data))

    def event(self, name, **fields):
        self._queue.put((time.monotonic(), None, {"event": name, **fields}))

    def close(self):
        self._queue.put(None)
        self._thread.join(10)

    def _write(self):
        with (open(self.path / "packets.pcap", "wb") as pcap,
              open(self.path / "events.jsonl", "w") as events):
            pcap.write(pcap_header())
            while (item := self._queue.get()) is not None:
                now, ends, data = item
                when = now + self._offset
                if ends is None:
                    events.write(json.dumps({"time": round(when, 4), **data}) + "\n")
                    events.flush()
                else:
                    pcap.write(pcap_packet(when, *ends, data))
