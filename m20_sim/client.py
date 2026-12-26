"""Drone client for the agent: latest video frame in, stick commands out.

    with DroneClient("classic", "192.168.1.1") as d:
        frame = d.wait_frame()
        d.start_flight(alt_hold=True)
        d.takeoff()
        d.sticks(pitch=0.3)     # -1..1; must be refreshed within stick_timeout
"""
import os
import select
import socket
import subprocess
import threading
import time
from dataclasses import dataclass, replace

from . import protocol as P

PRESS_GAP = 0.3         # s between a takeoff press and a land press
VIDEO_RESTART = 5.0     # s without video data before reconnecting


@dataclass(frozen=True)
class Frame:
    number: int
    time: float     # time.monotonic() on arrival
    jpeg: bytes


class NativeReceiver:
    """Frame assembly and ACK logic, ported from handle_mcu_msg_frag and
    build_send_ack in libuav_{tc,gl}.so, including their quirks."""

    def __init__(self, variant):
        self.variant = variant
        self.slots = [dict(state=0, seq=0) for _ in range(4)]
        self.max_seq = self.ref = 0
        self.next_seq, self.first_slot = 1, 0
        self.current = 0

    def on_fragment(self, f):
        """Feed one Fragment; returns [(seq, jpeg), ...] now deliverable."""
        if f.count < f.index + 1:
            return []
        self.ref, self.max_seq = f.ref, max(self.max_seq, f.seq)
        self.current = (f.seq - 1) & 3
        s = self.slots[self.current]
        if s["state"] != 1:
            fresh = s["seq"] == 0 and f.seq < 5
            if s["state"] == 2 or not (s["seq"] == f.seq - 4 or fresh):
                return []
            words = (f.count + 31) // 32
            s.update(state=1, seq=f.seq, f=f, bits=(1 << 32 * words) - (1 << f.count),
                     words=words, body=bytearray(f.count * P.FRAG))
            self._store(s, f)
            return []       # the library does not check completion here
        if s["seq"] != f.seq:
            return []
        self._store(s, f)
        if s["bits"] != (1 << 32 * s["words"]) - 1:
            return []
        s["state"], out, first = 2, [], self.first_slot
        for i in range(4):
            t = self.slots[(first + i) % 4]
            if t["state"] == 2 and t["seq"] == self.next_seq:
                g = t["f"]
                out.append((t["seq"], P.jpeg_header(g.quality, g.width, g.height)
                            + bytes(t["body"][:g.body_len]) + b"\xff\xd9"))
                t["state"] = 3
                self.next_seq += 1
                self.first_slot = (self.first_slot + 1) % 4
        return out

    def _store(self, s, f):
        s["bits"] |= 1 << f.index
        n = P.FRAG
        if f.index == f.count - 1:
            n = s["f"].body_len % P.FRAG
            if n == 0 and self.variant == P.GL:
                n = P.FRAG
        s["body"][f.index * P.FRAG:f.index * P.FRAG + n] = f.data[:n].ljust(n, b"\0")

    def ack_entries(self, idle):
        """idle: no fragment for 20 ms, so report on the current slot too."""
        out = []
        for i, s in enumerate(self.slots):
            if not idle and i == self.current:
                continue
            seq, state = s["seq"], s["state"]
            if seq <= self.max_seq <= seq + 4 and (state or self.max_seq <= i + 1):
                if seq > self.ref and state:
                    code = P.PARTIAL if state == 1 else P.COMPLETE
                    out.append(P.AckEntry(seq, code, s["bits"].to_bytes(4 * s["words"], "little")))
            else:
                out.append(P.AckEntry(seq + 4 if seq else i + 1, P.REQUEST))
        if idle and all(e.state in (P.COMPLETE, P.SKIPPED) for e in out):
            out.append(P.AckEntry(self.next_seq, P.REQUEST))
        return tuple(out)


class DroneClient:
    def __init__(self, transport, host=None, *, variant=None, control_port=7099,
                 rtsp_port=7070, native_port=8800, stick_timeout=0.5, rtsp_transport="udp"):
        if transport not in ("classic", "native"):
            raise ValueError("transport must be 'classic' or 'native'")
        self.transport, self.variant = transport, variant
        self.host = host or {"classic": "192.168.1.1", "native": "192.168.169.1"}[transport]
        self.control_port, self.rtsp_port = control_port, rtsp_port
        self.native_port, self.rtsp_transport = native_port, rtsp_transport
        self.stick_timeout = stick_timeout
        self.model_id = None
        self.assumed_airborne = False   # our guess: the drone does not report it
        self.last_reply = None          # monotonic time of the last control reply/fragment
        self.replies = 0                # classic: control replies received
        self.error = None               # first exception from a worker thread
        self._controls, self._flying, self._stick_time = P.Controls(), False, 0.0
        self._pulses = {}               # name -> (start, end)
        self._pair_free = 0.0           # when takeoff/land may be pressed again
        self._frame, self._cond = None, threading.Condition()
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._threads, self._ffmpeg, self._sock, self._local = [], None, None, None
        self._cmd_seq, self._cmd = 0, b""

    # -- lifecycle --
    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()

    def connect(self):
        self._open_socket()
        jobs = ([self._classic_send, self._classic_recv, self._classic_video]
                if self.transport == "classic" else [self._native_loop])
        for job in jobs:
            t = threading.Thread(target=self._guard, args=(job,), name=job.__name__, daemon=True)
            self._threads.append(t)
            t.start()
        return self

    def close(self):
        """Leaves flight mode and disconnects. Does NOT land the drone."""
        if self._flying:
            self.end_flight()
            time.sleep(0.08)    # let the native ACK loop carry it
        self._stop.set()
        if self._ffmpeg:
            self._ffmpeg.terminate()
        for t in self._threads:
            t.join(2)
        self._sock.close()

    def _guard(self, job):
        try:
            job()
        except Exception as e:
            if not self._stop.is_set():
                self.error = self.error or e
                with self._cond:
                    self._cond.notify_all()

    def _open_socket(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        port = self.control_port if self.transport == "classic" else self.native_port
        try:
            # Before anyone else can see it: a thread that starts a recv on a blocking
            # socket stays stuck there, even after the socket is closed.
            sock.settimeout(0.005 if self.transport == "native" else 0.2)
            if self._local:     # after a drop, wait for the drone's network instead of using another
                sock.bind((self._local, 0))
            sock.connect((self.host, port))
        except OSError:
            sock.close()
            raise
        self._local = sock.getsockname()[0]
        old, self._sock = self._sock, sock
        if old:
            old.close()

    def _send(self, data):
        """Returns False if the packet did not leave this machine. Never raises,
        so losing the Wi-Fi does not end the thread that has to land the drone."""
        try:
            self._sock.send(data)
            return True
        except ConnectionRefusedError:      # nothing listening (yet)
            return False
        except OSError:
            try:
                self._open_socket()
            except OSError:
                pass
            return False

    # -- video --
    @property
    def frame(self):
        return self._frame

    def wait_frame(self, after=0, timeout=5.0):
        """Newest frame numbered above `after`. Skips any the caller was too slow for."""
        with self._cond:
            ok = self._cond.wait_for(
                lambda: self.error or (self._frame and self._frame.number > after), timeout)
        if self.error:
            raise RuntimeError("drone link failed") from self.error
        if not ok:
            raise TimeoutError("no new video frame")
        return self._frame

    def _publish(self, jpeg):
        with self._cond:
            n = self._frame.number + 1 if self._frame else 1
            self._frame = Frame(n, time.monotonic(), jpeg)
            self._cond.notify_all()

    # -- control --
    def start_flight(self, *, alt_hold):
        """Start sending sticks at 20 Hz.

        alt_hold must match the drone. Without it the idle throttle is 0, not
        the centre; getting this wrong on TC means half throttle at idle.
        """
        with self._lock:
            self._controls = P.Controls(alt_hold=alt_hold, light=self.variant == P.TC,
                                        throttle=P.CENTER if alt_hold else 0)
            self._flying = True

    def end_flight(self):
        with self._lock:
            self._flying = False
            leave = P.LEAVE_FLIGHT if self.transport == "classic" else P.NATIVE_LEAVE_FLIGHT
            if self.transport == "native":
                self._set_native_cmd(leave)
        if self.transport == "classic":
            self._send(leave)

    def sticks(self, roll=0.0, pitch=0.0, throttle=0.0, yaw=0.0):
        """Positive: right, forward, up, right. Range -1..1.

        Without altitude hold, throttle is 0..1. Sticks return to idle if not
        refreshed within stick_timeout, so a hung agent stops steering.
        """
        axis = lambda v: P.CENTER + round(max(-1.0, min(1.0, v)) * 127)
        with self._lock:
            thr = (axis(throttle) if self._controls.alt_hold
                   else round(max(0.0, min(1.0, throttle)) * 255))
            self._controls = replace(self._controls, roll=axis(roll), pitch=axis(pitch),
                                     throttle=thr, yaw=axis(yaw))
            self._stick_time = time.monotonic()

    def _pulse(self, name, seconds):
        if not self._flying:
            raise RuntimeError("call start_flight() first")
        with self._lock:
            now = start = time.monotonic()
            if name in ("takeoff", "land"):
                # GL has one bit for both. Two presses must not merge into one.
                start = max(now, self._pair_free)
                self._pair_free = start + seconds + PRESS_GAP
            # Never held back for a dead link: a late land press could reach a
            # drone that has already landed itself, and make it take off.
            self._pulses[name] = start, start + seconds

    def pending(self, name):
        """True until that button press is over."""
        with self._lock:
            pulse = self._pulses.get(name)
            return bool(pulse) and pulse[1] > time.monotonic()

    def takeoff(self):
        if self.assumed_airborne:
            raise RuntimeError("already airborne as far as we know; on GL this would land")
        if self.pending("land"):
            raise RuntimeError("still sending land")
        self._pulse("takeoff", 1.0)
        self.assumed_airborne = True

    def land(self, *, force=False):
        """force: send it even if we believe the drone is down. For a human who
        can see it; on GL this takes off if the drone really is on the ground."""
        if not (self.assumed_airborne or force):
            raise RuntimeError("not airborne as far as we know; on GL this would take off")
        self._pulse("land", 1.0)
        self.assumed_airborne = False

    def emergency_stop(self):
        """Cut the motors. The drone falls."""
        with self._lock:
            self._pulses.clear()
        self._pulse("stop", 1.0)
        self.assumed_airborne = False

    def calibrate_gyro(self):
        self._pulse("calibrate", 2.0)

    def _current(self):
        """Controls to send now. Caller holds the lock."""
        now, c = time.monotonic(), self._controls
        if now - self._stick_time > self.stick_timeout:
            c = replace(c, roll=P.CENTER, pitch=P.CENTER, yaw=P.CENTER,
                        throttle=P.CENTER if c.alt_hold else 0)
        self._pulses = {k: p for k, p in self._pulses.items() if p[1] > now}
        return replace(c, **{k: True for k, p in self._pulses.items() if p[0] <= now})

    # -- classic transport --
    def _classic_send(self):
        beat, tick = 0.0, time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= beat:
                self._send(P.HEARTBEAT)
                beat = now + 1.0
            with self._lock:
                c = self._current() if self._flying else None
            # The app sends GL when the type is unknown.
            if c:
                self._send(b"\x03" + P.encode_flight(self.variant or P.GL, c))
            tick = max(tick + 0.05, now)
            self._stop.wait(tick - time.monotonic())

    def _classic_recv(self):
        while not self._stop.is_set():
            try:
                data = self._sock.recv(20)
            except (TimeoutError, ConnectionRefusedError):
                continue
            except OSError:             # Wi-Fi gone, or the sender is reopening the socket
                self._stop.wait(0.1)
                continue
            if data:
                self.last_reply = time.monotonic()
                self.replies += 1
                found = P.variant_for_id(data[0])
                if found:
                    self.model_id = data[0]
                    self.variant = self.variant or found

    def _classic_video(self):
        url = f"rtsp://{self.host}:{self.rtsp_port}/webcam"
        while not self._stop.is_set():
            self._ffmpeg = subprocess.Popen(
                ["ffmpeg", "-v", "error", "-nostdin", "-fflags", "nobuffer", "-flags", "low_delay",
                 "-analyzeduration", "0", "-rtsp_transport", self.rtsp_transport, "-i", url,
                 "-an", "-c:v", "copy", "-f", "mjpeg", "-flush_packets", "1", "pipe:1"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
            buf, pipe = bytearray(), self._ffmpeg.stdout.fileno()
            # ffmpeg can wait forever on a dead link, so restart it when it goes quiet.
            while select.select([pipe], [], [], VIDEO_RESTART)[0] and (chunk := os.read(pipe, 65536)):
                buf += chunk
                while (end := buf.find(b"\xff\xd9")) >= 0:
                    start = buf.find(b"\xff\xd8")
                    if 0 <= start < end:
                        self._publish(bytes(buf[start:end + 2]))
                    del buf[:end + 2]
            self._ffmpeg.kill()
            self._ffmpeg.wait()
            self._ffmpeg.stdout.close()
            self._stop.wait(0.5)

    # -- native transport --
    def _set_native_cmd(self, cmd):
        self._cmd_seq, self._cmd = self._cmd_seq + 1, cmd

    def _native_loop(self):
        rx, active, seen_frame, seen_id = None, False, False, False
        last_start = last_ack = last_cmd = last_frag = 0.0
        while not self._stop.is_set():
            try:
                p = self._sock.recv(2048)
            except (TimeoutError, ConnectionRefusedError):
                p = b""
            except OSError:
                p = b""
                self._stop.wait(0.02)
            now, kind = time.monotonic(), P.packet_type(p)
            if kind == 1:
                f = P.parse_fragment(p)
                if not active:
                    found = P.GL if f.status == b"\1\1" else P.TC
                    switch = found == P.TC and self.variant is None
                    self.variant = self.variant or found
                    if switch:      # the app starts as GL and reconnects for TC
                        self._open_socket()
                        last_start = 0.0
                        continue
                    rx, active = NativeReceiver(self.variant), True
                last_frag = self.last_reply = now
                for _, jpeg in rx.on_fragment(f):
                    self._publish(jpeg)
                    if not seen_frame:
                        seen_frame = True
                        with self._lock:
                            self._set_native_cmd(P.NATIVE_FIRST_FRAME)
            elif kind == 4:
                seq, payload = P.parse_status(p)
                at = 0 if self.variant == P.TC else 1
                if self.variant == P.TC:
                    self._send(b"\xef\x08\x08\x00" + seq.to_bytes(4, "little"))
                if active and len(payload) > at and P.variant_for_id(payload[at]) and not seen_id:
                    seen_id, self.model_id = True, payload[at]
                    with self._lock:
                        self._set_native_cmd(P.NATIVE_GOT_ID)
            if not active:
                if now - last_start > 0.1:
                    self._send(P.NATIVE_START)
                    last_start = now
                continue
            if now - last_frag > 3.0:
                active = seen_frame = seen_id = False
                self._cmd_seq, self._cmd = 0, b""
                continue
            with self._lock:
                if self._flying and now - last_cmd >= 0.05:
                    self._set_native_cmd(P.encode_flight(self.variant, self._current()))
                    last_cmd = now
                ack = P.Ack(self._cmd_seq, self._cmd, P.SETTINGS[self.variant], ())
            if now - last_ack >= 0.025:
                ack = replace(ack, entries=rx.ack_entries(now - last_frag >= 0.020))
                self._send(P.build_ack(self.variant, ack))
                last_ack = now
