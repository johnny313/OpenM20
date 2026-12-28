"""Live video: RTP/JPEG type 65 over UDP, newest frame only.

`Assembler` turns RTP packets into JPEGs and has no network code, so replay.py uses it too.
"""
import io
import re
import select
import socket
import struct
import threading
import time
from collections import deque
from functools import lru_cache

import cv2
import numpy as np
from PIL import Image

from m20_sim.protocol import RTSP_PORT

from .types import Frame

SILENCE = 3.0           # reconnect after this long without video
CONNECT, ANSWER, AGAIN = 0.7, 1.5, 0.2     # seconds: a stage survives only 1 s without video
KEEPALIVE = 30.0
REPORT = 1.0            # seconds between receiver reports


@lru_cache
def _huffman_tables():
    """The standard Huffman segments; RTP/JPEG never sends them (RFC 2435, appendix B)."""
    buf = io.BytesIO()
    Image.new("RGB", (16, 16)).save(buf, "JPEG")
    jpeg, out, at = buf.getvalue(), b"", 2
    while jpeg[at + 1] != 0xDA:
        size = 2 + int.from_bytes(jpeg[at + 2:at + 4], "big")
        if jpeg[at + 1] == 0xC4:
            out += jpeg[at:at + size]
        at += size
    return out


@lru_cache
def jpeg_header(width, height, restart, tables):
    """The JPEG header for a 4:2:0 frame, which the drone leaves out."""
    return (b"\xff\xd8"
            + b"\xff\xdb\x00\x43\x00" + tables[:64] + b"\xff\xdb\x00\x43\x01" + tables[64:]
            + (struct.pack(">HHH", 0xFFDD, 4, restart) if restart else b"")
            + struct.pack(">HHBHHB", 0xFFC0, 17, 8, height, width, 3)
            + bytes([1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1])
            + _huffman_tables()
            + bytes.fromhex("ffda000c03010002110311003f00"))


class _Partial:
    def __init__(self, now):
        self.first, self.parts, self.end = now, {}, None
        self.header = None


class StampClock:
    """Turns the camera's own time stamps into our time.

    On the real M20 stamps are a steady 77 ms apart, while pictures arrive up to 0.9 s late and
    in bunches. The least delayed picture of the last seconds shows how the two clocks relate.
    """
    WINDOW = 20.0           # seconds; after some video gaps the stamps are up to 0.2 s off
    JUMP = 2.0              # a bigger change means that the camera's clock restarted

    def __init__(self):
        self._last, self._offsets = None, deque()       # (arrival, offset), offsets rising

    def time(self, stamp, arrived):
        """When the picture was taken, on our clock, apart from the smallest delay."""
        if self._last is not None:                      # stamps wrap around at 32 bits
            stamp = self._last + (stamp - self._last + 2 ** 31) % 2 ** 32 - 2 ** 31
        offset = arrived - stamp / 90000
        if self._offsets and abs(offset - self._offsets[0][1]) > self.JUMP:
            self._offsets.clear()
        if self._last is None or stamp > self._last or not self._offsets:
            self._last = stamp
        while self._offsets and self._offsets[-1][1] >= offset:
            self._offsets.pop()
        self._offsets.append((arrived, offset))
        while self._offsets[0][0] < arrived - self.WINDOW:
            self._offsets.popleft()
        return stamp / 90000 + self._offsets[0][1]


class Assembler:
    """Feed RTP packets in; get a complete JPEG back when its last piece arrives.

    A late packet can complete a frame after the next one. `NewestFrame` skips those.
    """

    def __init__(self):
        self.complete = self.incomplete = self.rejected = 0
        self._open = {}         # (source, timestamp) -> _Partial, oldest first
        self._clock, self._source = StampClock(), None

    def add(self, packet, now):
        """Return (jpeg, when it was taken), or None. The time leaves out the video delay."""
        if len(packet) < 20 or packet[0] >> 6 != 2 or packet[1] & 0x7F != 26:
            return None
        last, stamp, source = packet[1] >> 7, *struct.unpack_from(">II", packet, 4)
        at = 12 + 4 * (packet[0] & 15)
        try:
            offset = int.from_bytes(packet[at + 1:at + 4], "big")
            kind, quality, width, height = packet[at + 4:at + 8]
            at, restart = at + 8, 0
            if kind not in (1, 65) or quality < 128:
                raise ValueError("not the format the M20 sends")
            if kind >= 64:
                restart, at = struct.unpack_from(">H", packet, at)[0], at + 4
            tables = None
            if offset == 0:
                size, = struct.unpack_from(">H", packet, at + 2)
                tables, at = packet[at + 4:at + 4 + size], at + 4 + size
                if len(tables) != 128:
                    raise ValueError("expected two 64-byte tables")
        except (ValueError, struct.error):
            self.rejected += 1
            return None

        key = source, stamp
        frame = self._open.get(key)
        if frame is None:
            frame = self._open[key] = _Partial(now)
            while len(self._open) > 2:      # two, so slightly late packets still count
                del self._open[next(iter(self._open))]
                self.incomplete += 1
        frame.parts[offset] = packet[at:]
        if tables:
            frame.header = width * 8, height * 8, restart, bytes(tables)
        if last:
            frame.end = offset + len(packet) - at
        if frame.end is None or frame.header is None:
            return None
        if sum(map(len, frame.parts.values())) < frame.end:
            return None
        body = b""
        while part := frame.parts.get(len(body)):
            body += part
        if len(body) != frame.end:
            return None
        del self._open[key]
        self.complete += 1
        if source != self._source:
            self._clock, self._source = StampClock(), source
        return jpeg_header(*frame.header) + body, self._clock.time(stamp, frame.first)


class NewestFrame:
    """Holds only the newest frame. Live video and replay both offer this."""

    def __init__(self):
        self._frame, self._fresh = None, threading.Condition()

    def latest(self):
        return self._frame

    def wait(self, timeout, newer_than=None):
        """Wait for a frame other than `newer_than`. None if there isn't one in time."""
        with self._fresh:
            ok = self._fresh.wait_for(
                lambda: self._frame is not None and self._frame is not newer_than, timeout)
            return self._frame if ok else None

    def _publish(self, jpeg, captured, arrived):
        if self._frame is not None and captured <= self._frame.captured:
            return None             # completed late; we already have a newer one
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return None
        frame = Frame(image, captured, arrived)
        with self._fresh:
            self._frame = frame
            self._fresh.notify_all()
        return frame


class Video(NewestFrame):
    """Live video from the drone or simulator. Reconnects by itself.

    `delay` is the camera-to-arrival time when nothing holds a picture up. It is unknown until M3 measures it.
    `on_packet(data, time)` sees every RTP packet. `on_change(what, **details)` hears of every
    connection made, lost or failed, and why. `on_report(data, time)` sees the drone's RTCP reports.
    """

    def __init__(self, host="127.0.0.1", port=RTSP_PORT, delay=0.0, on_packet=None,
                 on_change=None, on_report=None):
        super().__init__()
        self.host, self.port, self.delay = host, port, delay
        self.on_change = on_change or (lambda what, **details: None)
        self.picture_kb = 0.0       # size of the newest picture
        self.on_packet = on_packet or (lambda data, now: None)
        self.on_report = on_report or (lambda data, now: None)
        self.assembler, self.connections, self.error = Assembler(), 0, None
        self._done, self._again = threading.Event(), threading.Event()
        self._playing, self._began, self._reports = False, 0.0, _Reports()
        self._thread = threading.Thread(target=self._run, name="video", daemon=True)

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

    def restart(self):
        """Reconnect, as the app does after switching cameras."""
        self._again.set()

    def _run(self):
        while not self._done.is_set():
            try:
                self._session()
            except (OSError, ValueError) as e:
                self.error = str(e) or type(e).__name__
                about = dict(why=self.error, kind=type(e).__name__)
                if self._playing:
                    about.update(lasted=round(time.monotonic() - self._began, 2),
                                 reports=self._reports.sent, picture_kb=round(self.picture_kb, 1))
                self.on_change("video lost" if self._playing else "video failed", **about)
            self._playing = False
            self._done.wait(AGAIN)

    def _session(self):
        url = f"rtsp://{self.host}:{self.port}/webcam"
        rtp, rtcp = _port_pair()
        with rtp, rtcp, socket.create_connection((self.host, self.port),
                                                 timeout=CONNECT) as tcp:
            tcp.settimeout(ANSWER)
            rtsp = _Rtsp(tcp)
            rtsp.ask("OPTIONS", url)
            _, sdp = rtsp.ask("DESCRIBE", url, "Accept: application/sdp")
            track = re.search(r"m=video.*?a=control:(\S+)", sdp, re.S)
            if not track:
                raise ValueError("the drone offered no video track")
            track = track[1] if "://" in track[1] else f"{url}/{track[1]}"
            port = rtp.getsockname()[1]
            headers, _ = rtsp.ask("SETUP", track,
                                  f"Transport: RTP/AVP/UDP;unicast;client_port={port}-{port + 1}")
            rtsp.session = headers.get("session", "").split(";")[0]
            theirs = re.search(r"server_port=(\d+)-(\d+)", headers.get("transport", ""))
            theirs = [(self.host, int(p)) for p in theirs.groups()] if theirs else None
            if theirs:
                for sock, packet, to in zip((rtp, rtcp), _Reports.OPENING, theirs):
                    sock.sendto(packet, to)
            rtsp.ask("PLAY", url + "/", "Range: npt=0.000-")
            self.connections += 1
            self._playing = True
            self.on_change("video on")
            self.error = None
            try:
                self._receive(rtp, rtcp, tcp, rtsp, url, theirs and theirs[1])
            finally:
                if self._done.is_set() or self._again.is_set():
                    self._again.clear()
                    try:
                        rtsp.send("TEARDOWN", url + "/")
                    except OSError:
                        pass

    def _receive(self, rtp, rtcp, tcp, rtsp, url, report_to):
        heard = asked = reported = self._began = time.monotonic()
        self._reports = reports = _Reports()
        while not self._done.is_set():
            if self._again.is_set():
                raise ConnectionError("switching cameras")
            ready, _, _ = select.select([rtp, rtcp, tcp], [], [], 0.2)
            now = time.monotonic()
            if tcp in ready and not tcp.recv(4096):     # answers to OPTIONS are ignored
                raise ConnectionError("the drone closed the video connection")
            if rtcp in ready:
                data, addr = rtcp.recvfrom(2048)
                if addr[0] == self.host:
                    reports.rtcp(data, now)
                    self.on_report(data, now)
            if rtp in ready:
                data, addr = rtp.recvfrom(65535)
                if addr[0] == self.host:
                    heard = now
                    self.on_packet(data, now)
                    reports.rtp(data, now)
                    if done := self.assembler.add(data, now):
                        self.picture_kb = len(done[0]) / 1000
                        self._publish(done[0], done[1] - self.delay, now)
            if report_to and now - reported >= REPORT and (report := reports.build(now)):
                reported = now
                try:
                    rtcp.sendto(report, report_to)
                except OSError:             # Wi-Fi is down; the checks below decide what to do
                    pass
            if now - heard > SILENCE:
                raise ConnectionError(f"no video for {SILENCE:.0f} s")
            if now - asked > KEEPALIVE:
                rtsp.send("OPTIONS", url + "/")
                asked = now


def _port_pair():
    """Two UDP sockets on an even port and the next one, as RTP expects."""
    for _ in range(50):
        rtp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rtcp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            rtp.bind(("", 0))
            port = rtp.getsockname()[1]
            if port % 2 == 0:
                rtcp.bind(("", port + 1))
                rtp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
                return rtp, rtcp
        except OSError:
            pass
        rtp.close()
        rtcp.close()
    raise OSError("no free pair of UDP ports")


class _Reports:
    """RTCP receiver reports (RFC 3550), sent as ffmpeg does.

    They don't prevent the drone's hang-ups, which come from pictures over 32 kB (REFERENCE.md,
    section 6), but ffmpeg sent them on the one flight without any.
    """
    OPENING = bytes.fromhex("80" + "00" * 11), bytes.fromhex("80c9000100000000")    # RTP, RTCP

    def __init__(self):
        self.source, self.sent = None, 0
        self._first = self._top = self._got = self._transit = self._before = self._had = 0
        self._jitter, self._sender = 0.0, None      # _sender: (middle of its time stamp, arrival)

    def rtp(self, packet, now):
        if len(packet) < 12:
            return
        number, stamp, source = struct.unpack_from(">HII", packet, 2)
        transit = now * 90000 - stamp
        if source != self.source:
            self.__init__()
            self.source, self._first, self._top, self._transit = source, number, number, transit
        ahead = (number - self._top) & 0xFFFF
        if ahead < 0x8000:
            self._top += ahead                      # counts on past 65535
        self._got += 1
        self._jitter += (abs(transit - self._transit) - self._jitter) / 16
        self._transit = transit

    def rtcp(self, packet, now):
        if len(packet) >= 16 and packet[1] == 200:
            self._sender = int.from_bytes(packet[10:14], "big"), now

    def build(self, now):
        """The next report, or None before the first video packet."""
        if self.source is None:
            return None
        due = self._top - self._first + 1
        lost, new, newly = max(0, due - self._got), due - self._before, self._got - self._had
        share = min(255, max(0, new - newly) * 256 // new) if new > 0 else 0
        self._before, self._had = due, self._got
        middle, since = self._sender or (0, now)
        me = (self.source + 1) & 0xFFFFFFFF
        name = b"openm20"
        self.sent += 1
        return (struct.pack(">BBHII", 0x81, 201, 7, me, self.source)
                + struct.pack(">IIIII", share << 24 | min(lost, 0x7FFFFF), self._top & 0xFFFFFFFF,
                              min(int(self._jitter), 0xFFFFFFFF), middle, int((now - since) * 65536))
                + struct.pack(">BBHIBB", 0x81, 202, 4, me, 1, len(name)) + name + bytes(3))


class _Rtsp:
    def __init__(self, tcp):
        self.tcp, self.cseq, self.session, self.buffer = tcp, 0, "", b""

    def send(self, method, url, *headers):
        self.cseq += 1
        lines = [f"{method} {url} RTSP/1.0", f"CSeq: {self.cseq}", *headers]
        if self.session:
            lines.append(f"Session: {self.session}")
        self.tcp.sendall(("\r\n".join(lines) + "\r\n\r\n").encode())

    def ask(self, method, url, *headers):
        """Send a request and return (headers, body)."""
        self.send(method, url, *headers)
        while b"\r\n\r\n" not in self.buffer:
            self._more()
        head, self.buffer = self.buffer.split(b"\r\n\r\n", 1)
        status, *lines = head.decode("latin1").split("\r\n")
        if status.split(" ")[1:2] != ["200"]:
            raise ValueError(f"{method} failed: {status}")
        found = {k.strip().lower(): v.strip() for k, _, v in (x.partition(":") for x in lines)}
        size = int(found.get("content-length", 0))
        while len(self.buffer) < size:
            self._more()
        body, self.buffer = self.buffer[:size], self.buffer[size:]
        return found, body.decode("latin1")

    def _more(self):
        data = self.tcp.recv(4096)
        if not data:
            raise ConnectionError("the drone closed the video connection")
        self.buffer += data
