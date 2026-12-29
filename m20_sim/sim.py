"""Fake KY UFO drone: both transports, simulated flight, rendered video.

    python -m m20_sim.sim --transport classic --variant tc

PROTOCOL behaviour follows REFERENCE.md. On the classic link with GL frames, the
type of the tested M20, these also follow a real flight (`Measured`): replies, video
format, take off, landing and yaw. `REAL` (--real) leans and picks up speed as the real
drone did on 2026-12-28 and 29. The defaults in `Policy`, and all other movement, are INVENTED.
"""
import argparse
import asyncio
import io
import json
import math
import random
import struct
import time
from collections import deque
from dataclasses import dataclass, field, replace

from PIL import Image, ImageDraw

from . import protocol as P
from .conditions import Conditions, Weather

W, H = 640, 360             # native link and TC
M20_SIZE = 640, 352         # the tested M20
M20_REPLY = bytes.fromhex("314631460000000000")    # after the model ID and 02


class Measured:
    """From the 2026-12-24 flight. See REFERENCE.md, sections 5, 6 and 13."""
    reply_every = 0.080, 0.100      # seconds, at random between these
    fps = 13
    motors = 0.4            # seconds after the button press (0.3 to 0.5)
    liftoff = 1.3           # (1.2 to 1.4)
    landing = 3.75          # (3.5 to 4)
    yaw_rate = 1.05         # deg/s per stick unit
    yaw_delay = 0.1
    yaw_build = 0.25        # time constant; the flight showed 0.2 to 0.3 s


@dataclass
class Policy:
    """Simulated assumptions, not facts about the M20."""
    link_loss: str = "land"         # hover | land | cut
    link_timeout: float = 1.0
    alt_hold: bool = True           # TC only; GL sends its own bit
    max_speed: float = 3.0          # m/s at full stick
    climb_speed: float = 1.0
    yaw_rate: float = 90.0          # deg/s
    build_up: float = 0.4           # seconds for the speed over the ground to build up
    tilt: float = 0.0               # degrees it leans at 30 stick units, camera and all. See REAL


TILT_TIME = 0.1                     # seconds to lean over, as measured on 2026-12-29

# How the real drone moved in three flights on 2026-12-28 and 29. Its acceleration is well known, 0.75 m/s2
# at 30 stick units; its top speed and build-up are not, 0.5 to 1.2 m/s and 0.6 to 1.6 s.
REAL = Policy(max_speed=0.68 / 30 * 127, build_up=0.9, tilt=4.8)


class FlightModel:
    """Very simple quadcopter. x is east, y is north, z is up, in metres."""

    def __init__(self, policy=None, measured=False, weather=None):
        self.policy, self.measured = policy or Policy(), measured
        self.weather = weather or Weather()
        self.pressed = 0.0          # time of the last accepted take off or land
        self.motors = False
        self.yaw_speed = 0.0        # deg/s
        self.yaw_sent = deque()     # (time, stick), waiting for the yaw delay
        self.yaw_stick = P.CENTER   # what the drone acts on now
        self.descent = 0.5
        self.lean_forward = self.lean_right = 0.0      # radians
        self.x = self.y = self.z = self.vx = self.vy = self.vz = self.yaw = 0.0
        self.mode = "ground"        # ground | takeoff | flying | landing | falling
        self.controls, self.variant = P.Controls(), None
        self.last_command = None    # time of the last flight frame
        self.events = []

    def event(self, text):
        self.events.append(text)
        print(f"[drone] {text}", flush=True)

    def command(self, variant, c, now):
        old, self.controls, self.variant, self.last_command = self.controls, c, variant, now
        rose = lambda n: getattr(c, n) and not getattr(old, n)
        if rose("stop"):
            self._set("falling" if self.z > 0 else "ground", "emergency stop")
        elif rose("takeoff") or rose("land"):
            up, down = c.takeoff, c.land
            if up and down:         # GL: one shared bit
                up = self.mode in ("ground", "landing")
                down = not up
            if up and self.mode in ("ground", "landing"):
                self.pressed = now
                self._set("takeoff", "take off")
            elif down and self.mode in ("takeoff", "flying"):
                self._land("land", now)
        if rose("flip") and self.mode == "flying":
            self.event("flip")
        if rose("calibrate"):
            self.event("gyro calibration")

    def link_lost(self, why, now):
        if self.last_command is None:
            return
        self.last_command, self.controls = None, P.Controls(alt_hold=self.controls.alt_hold)
        self.event(f"{why}: policy '{self.policy.link_loss}'")
        if self.mode in ("takeoff", "flying"):
            if self.policy.link_loss == "land":
                self._land("auto land", now)
            elif self.policy.link_loss == "cut":
                self._set("falling", "motors cut")

    def _land(self, why, now):
        # Assumption: landing takes the measured time from any normal height.
        self.pressed = now
        self.descent = min(1.0, max(0.1, self.z / Measured.landing)) if self.measured else 0.5
        self._set("landing", why)

    def _set(self, mode, why):
        if mode != self.mode:
            self.event(f"{why} ({self.mode} -> {mode})")
            self.mode = mode

    def step(self, dt, now):
        p, c = self.policy, self.controls
        self.weather.step(dt, now)
        if self.last_command is not None and now - self.last_command > p.link_timeout:
            self.link_lost("control link lost", now)
            c = self.controls
        hold = c.alt_hold if self.variant == P.GL else p.alt_hold
        ax = lambda v: max(-1.0, (v - P.CENTER) / 127)
        if self.measured:
            self._measured_yaw(dt, now)
        self.motors = self.mode not in ("ground", "falling")
        if self.mode == "takeoff" and self.measured and self.z == 0:
            since = now - self.pressed
            self.motors = since >= Measured.motors
            if since < Measured.liftoff:
                self.vx = self.vy = self.vz = self.yaw_speed = 0.0
                return
        if self.mode == "ground":
            self.vx = self.vy = self.vz = self.yaw_speed = 0.0
            if self.last_command and not hold and c.throttle > 140:
                self._set("flying", "manual throttle")
            return
        if self.mode in ("flying", "takeoff"):
            speed = self.yaw_speed if self.measured else ax(c.yaw) * p.yaw_rate
            self.yaw = (self.yaw + (speed + self.weather.turning) * dt) % 360
            r = math.radians(self.yaw)
            fwd, right = ax(c.pitch) * p.max_speed, ax(c.roll) * p.max_speed
            tx, ty = fwd * math.sin(r) + right * math.cos(r), fwd * math.cos(r) - right * math.sin(r)
        else:
            tx = ty = 0.0
        if self.weather.avoiding:
            tx = ty = 0.0
        tx, ty = tx + self.weather.wind[0], ty + self.weather.wind[1]
        k = min(1.0, dt * 2.5)
        slow = min(1.0, dt / p.build_up)
        self.vx += (tx - self.vx) * slow
        self.vy += (ty - self.vy) * slow
        most = math.radians(p.tilt) * 127 / 30 if self.mode == "flying" else 0.0
        lean = min(1.0, dt / TILT_TIME)
        self.lean_forward += (ax(c.pitch) * most - self.lean_forward) * lean
        self.lean_right += (ax(c.roll) * most - self.lean_right) * lean
        if self.mode == "falling":
            self.vz -= 9.81 * dt
        elif self.mode == "takeoff":
            self.vz = 0.8
            if self.z >= 1.2:
                self._set("flying", "hovering")
        elif self.mode == "landing":
            self.vz = -self.descent
        elif hold:
            self.vz += (ax(c.throttle) * p.climb_speed - self.vz) * k
        else:                       # manual: 128 is roughly hover thrust
            self.vz += ((c.throttle / 128 - 1) * 9.81 - self.vz) * dt
        self.x, self.y, self.z = self.x + self.vx * dt, self.y + self.vy * dt, self.z + self.vz * dt
        if self.z <= 0:
            hard = self.vz < -2.5
            self.z = 0.0
            if self.mode in ("landing", "falling") or hard or not hold:
                self._set("ground", "CRASHED" if hard else "landed")
                self.motors = False

    def _measured_yaw(self, dt, now):
        self.yaw_sent.append((now, self.controls.yaw))
        while self.yaw_sent and self.yaw_sent[0][0] <= now - Measured.yaw_delay:
            self.yaw_stick = self.yaw_sent.popleft()[1]
        target = (self.yaw_stick - P.CENTER) * Measured.yaw_rate
        self.yaw_speed += (target - self.yaw_speed) * min(1.0, dt / Measured.yaw_build)


POSTS = [(0, 8, "red"), (6, 12, "blue"), (-6, 12, "yellow"), (10, 0, "magenta"),
         (-10, 0, "cyan"), (0, -10, "orange")]


def render(m, number, hud=True, size=(W, H)):
    """Forward camera tilted 10 degrees down, above a 1 m grid with coloured posts."""
    W, H = size
    img = Image.new("RGB", size, (120, 170, 220))
    d = ImageDraw.Draw(img)
    yaw, tilt, foc, eye = math.radians(m.yaw), math.radians(10), 400.0, m.z + 0.1
    sy, cy, st, ct = math.sin(yaw), math.cos(yaw), math.sin(tilt), math.cos(tilt)

    def cam(x, y, z):
        dx, dy, dz = x - m.x, y - m.y, z - eye
        right, fwd = dx * cy - dy * sy, dx * sy + dy * cy
        return right, fwd * st + dz * ct, fwd * ct - dz * st     # right, up, depth

    def line(a, b, colour, width=1):
        a, b, near = cam(*a), cam(*b), 0.1
        if a[2] < near and b[2] < near:
            return
        if a[2] < near or b[2] < near:
            t = (near - a[2]) / (b[2] - a[2])
            mid = tuple(p + (q - p) * t for p, q in zip(a, b))
            a, b = (mid, b) if a[2] < near else (a, mid)
        depth = max(near, (a[2] + b[2]) / 2)
        d.line([(W / 2 + foc * p[0] / p[2], H / 2 - foc * p[1] / p[2]) for p in (a, b)],
               fill=colour, width=max(1, round(width * foc / depth)) if width != 1 else 1)

    d.rectangle([0, H / 2 - foc * math.tan(tilt), W, H], fill=(70, 120, 70))
    gx, gy = round(m.x), round(m.y)
    for i in range(-15, 16):
        line((gx + i, gy - 15, 0), (gx + i, gy + 15, 0), (100, 150, 100))
        line((gx - 15, gy + i, 0), (gx + 15, gy + i, 0), (100, 150, 100))
    far_first = sorted(POSTS, key=lambda q: -math.hypot(q[0] - m.x, q[1] - m.y))
    for px, py, colour in far_first:
        line((px, py, 0), (px, py, 2), colour, 0.3)
    if hud:
        c = m.controls
        on = [n for n in ("takeoff", "land", "stop", "flip", "headless", "light", "calibrate")
              if getattr(c, n)]
        d.text((8, 6), f"SIM #{number} {m.mode}  z={m.z:.1f} x={m.x:.1f} y={m.y:.1f} yaw={m.yaw:.0f}"
               f"\nR{c.roll} P{c.pitch} T{c.throttle} Y{c.yaw} {' '.join(on)}", fill="white")
    return img


@dataclass
class Config:
    transport: str = "classic"
    variant: str = P.TC
    host: str = "127.0.0.1"
    control_port: int = P.CONTROL_PORT
    rtsp_port: int = P.RTSP_PORT
    native_port: int = P.NATIVE_PORT
    model_id: int = None
    fps: float = None       # 13 when imitating the tested M20, else 20
    quality: int = 50
    loss: float = 0.0       # chance of dropping each outgoing video packet
    reorder: float = 0.0    # chance of delaying each outgoing video packet
    seed: int = None
    hud: bool = True
    camera: str = "forward"     # forward | down (over a tag grid; classic GL only)
    spacing: float = 0.75       # metres between tags
    columns: int = 5
    rows: int = 5
    first: int = 0              # number of the far left tag
    policy: Policy = field(default_factory=Policy)
    conditions: Conditions = field(default_factory=Conditions)
    truth: str = None           # file for the true position, for m20_sim/score.py

    def __post_init__(self):
        if self.camera == "down" and not self.measured:
            raise ValueError("the downward camera needs the classic link and GL frames")
        if self.model_id is None:
            self.model_id = 20 if self.variant == P.TC else 93
        if self.fps is None:
            self.fps = Measured.fps if self.measured else 20

    @property
    def measured(self):
        """Imitate the tested M20: classic link, GL frames."""
        return self.transport == "classic" and self.variant == P.GL

    @property
    def size(self):
        return M20_SIZE if self.measured else (W, H)


class _Udp(asyncio.DatagramProtocol):
    def __init__(self, handler):
        self.handler = handler

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        self.handler(data, addr)

    def error_received(self, exc):
        pass


class FakeDrone:
    def __init__(self, config=None):
        self.cfg = config or Config()
        self.weather = Weather(self.cfg.conditions, self.cfg.seed)
        self.model = FlightModel(self.cfg.policy, self.cfg.measured, self.weather)
        self.late_steps = 0     # over 50 ms, so the computer is too busy
        self.rng = random.Random(self.cfg.seed)
        self.frames, self.rejected, self.log = 0, 0, []
        self.ready = asyncio.Event()
        self.viewers, self.session = set(), None
        self.peer, self.heard, self.next_reply = None, 0.0, 0.0

    async def run(self):
        loop, c = asyncio.get_running_loop(), self.cfg
        truth = open(c.truth, "w", buffering=1) if c.truth else None
        self.loop, server, udp = loop, None, None
        try:
            if c.transport == "classic":
                udp, _ = await loop.create_datagram_endpoint(
                    lambda: _Udp(self._control), local_addr=(c.host, c.control_port))
                c.control_port = udp.get_extra_info("sockname")[1]
                server = await asyncio.start_server(self._rtsp, c.host, c.rtsp_port)
                c.rtsp_port = server.sockets[0].getsockname()[1]
            else:
                udp, _ = await loop.create_datagram_endpoint(
                    lambda: _Udp(self._native), local_addr=(c.host, c.native_port))
                c.native_port = udp.get_extra_info("sockname")[1]
            self.udp = udp
            self.ready.set()
            tick = last = frame_due = time.monotonic()
            while True:
                now = time.monotonic()
                self.late_steps += now - last > 0.05
                self.model.step(min(0.1, now - last), now)
                if truth:
                    m = self.model
                    truth.write(json.dumps({
                        "time": round(time.time(), 4), "x": round(m.x, 4), "y": round(m.y, 4),
                        "z": round(m.z, 4), "heading": round(math.radians(m.yaw), 4), "mode": m.mode,
                        "late_steps": self.late_steps}) + "\n")
                last = now
                self._replies(now)
                if now >= frame_due:
                    self._video(now)
                    frame_due = max(frame_due + 1 / c.fps, now)
                tick = max(tick + 0.01, now)
                await asyncio.sleep(max(0, tick - time.monotonic()))
        finally:
            if truth:
                truth.close()
            if udp:
                udp.close()
            if server:
                server.close()
            for v in list(self.viewers):
                v.close()

    def _flight(self, frame):
        try:
            variant, controls = P.decode_flight(frame)
            if variant != self.cfg.variant:
                raise ValueError(f"{variant} frame sent to a {self.cfg.variant} drone")
        except ValueError as e:
            self.rejected += 1
            if self.rejected == 1:
                self.model.event(f"ignored: {e}")
            return
        self.log.append(frame)
        del self.log[:-2000]
        self.model.command(variant, controls, time.monotonic())

    def _lossy(self, send):
        if self.rng.random() < self.cfg.loss:
            return
        if self.rng.random() < self.cfg.reorder:
            self.loop.call_later(self.rng.uniform(0.002, 0.015), send)
        else:
            send()

    def _video(self, now):
        if self.cfg.transport == "native":
            if self.session:
                self.session.tick(now)
        elif self.viewers:
            self.frames += 1
            buf = io.BytesIO()
            extra = {"restart_marker_rows": 1} if self.cfg.measured else {}
            if self.weather.loses_frame(now):
                return
            self._picture().save(
                buf, "JPEG", quality=self.cfg.quality, subsampling=2, **extra)

            def send(jpeg=buf.getvalue()):
                for v in list(self.viewers):
                    v.send(jpeg, now)
            if self.cfg.conditions.video_delay:
                self.loop.call_later(self.cfg.conditions.video_delay, send)
            else:
                send()

    def _picture(self):
        m = self.model
        if self.cfg.camera == "forward":
            return render(m, self.frames, self.cfg.hud, self.cfg.size)
        from m20_fly.tags import Grid
        from .ground import view
        grid = Grid(self.cfg.columns, self.cfg.rows, spacing=self.cfg.spacing, first=self.cfg.first)
        image = view(m.x, m.y, m.z, math.radians(m.yaw), -m.lean_forward, -m.lean_right, grid=grid)
        if self.cfg.hud and m.mode != "ground" and self.frames % self.cfg.fps == 0:
            print(f"[drone] true position x={m.x:+.2f} y={m.y:+.2f} z={m.z:.2f} "
                  f"heading={m.yaw:.0f}", flush=True)
        return Image.fromarray(image[..., ::-1])

    # -- classic --
    def _control(self, data, addr):
        if self.weather.loses_command():
            return
        if data == P.HEARTBEAT:
            if self.cfg.measured:       # the real M20 replies on its own clock
                self.peer, self.heard = addr, time.monotonic()
            else:                       # assumption
                self.udp.sendto(bytes([self.cfg.model_id, 0, 1]), addr)
        elif data == P.LEAVE_FLIGHT:
            self.model.link_lost("left flight mode", time.monotonic())
        elif data[:1] == b"\x03":
            self._flight(data[1:])
        elif data[:1] in (b"\x06", b"\x09") and len(data) == 2:
            self.model.event(f"camera/screen command {data.hex(' ')}")
        else:
            self.rejected += 1

    def _replies(self, now):
        # The real one went on for at least 17 s after our last packet; 30 is an assumption.
        if self.peer and now - self.heard < 30 and now >= self.next_reply:
            self.udp.sendto(bytes([self.cfg.model_id, 2]) + M20_REPLY, self.peer)
            self.next_reply = now + self.rng.uniform(*Measured.reply_every)

    async def _rtsp(self, reader, writer):
        viewer = None
        reply = lambda cseq, extra="", body="", code="200 OK": writer.write(
            f"RTSP/1.0 {code}\r\nCSeq: {cseq}\r\n{extra}"
            f"{f'Content-Length: {len(body)}{chr(13)}{chr(10)}' if body else ''}\r\n{body}".encode())
        try:
            while first := await reader.read(1):
                if first == b"$":       # interleaved RTCP from the client
                    _, n = struct.unpack(">BH", await reader.readexactly(3))
                    await reader.readexactly(n)
                    continue
                head = (first + await reader.readuntil(b"\r\n\r\n")).decode("latin1")
                request, *rest = head.split("\r\n")
                method, url, _ = request.split(" ", 2)
                hdr = {k.strip().lower(): v.strip()
                       for k, _, v in (line.partition(":") for line in rest) if v}
                if n := int(hdr.get("content-length", 0)):
                    await reader.readexactly(n)
                cseq = hdr.get("cseq", "0")
                if method == "OPTIONS":
                    reply(cseq, "Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN\r\n")
                elif "/webcam" not in url and method != "TEARDOWN":
                    reply(cseq, code="404 Not Found")
                elif method == "DESCRIBE":
                    reply(cseq, f"Content-Base: {url}/\r\nContent-Type: application/sdp\r\n",
                          f"v=0\r\no=- 1 1 IN IP4 {self.cfg.host}\r\ns=webcam\r\nt=0 0\r\n"
                          "c=IN IP4 0.0.0.0\r\nm=video 0 RTP/AVP 26\r\n"
                          "a=rtpmap:26 JPEG/90000\r\na=control:track0\r\n")
                elif method == "SETUP":
                    want = hdr.get("transport", "").split(",")[0]
                    if viewer:
                        viewer.close()
                    viewer = _Viewer(self, writer, want)
                    reply(cseq, f"Transport: {viewer.transport}\r\nSession: 1;timeout=60\r\n")
                elif method == "PLAY" and viewer:
                    reply(cseq, "Session: 1\r\nRange: npt=0.000-\r\n")
                    self.viewers.add(viewer)
                    self.model.event("video viewer connected")
                elif method == "TEARDOWN":
                    reply(cseq, "Session: 1\r\n")
                    break
                elif method == "GET_PARAMETER":
                    reply(cseq, "Session: 1\r\n")
                else:
                    reply(cseq, code="455 Method Not Valid in This State")
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError, ValueError):
            pass
        finally:
            if viewer:
                viewer.close()
            writer.close()

    # -- native --
    def _native(self, data, addr):
        s = self.session
        if data == P.NATIVE_START:
            if s and s.addr == addr and not s.acked:
                s.resend_all()      # duplicate start: our first fragments were lost
            else:
                self.session = _NativeSession(self, addr)
                self.model.event(f"native session from port {addr[1]}")
        elif s and s.addr == addr and data[:2] == b"\xef\x02":
            try:
                s.on_ack(P.parse_ack(self.cfg.variant, data), time.monotonic())
            except (ValueError, struct.error) as e:
                self.rejected += 1
                if self.rejected == 1:
                    self.model.event(f"ignored: {e}")


class _Viewer:
    """One RTSP client. Sends RTP/JPEG (RFC 2435, 4:2:0).

    Type 1 normally; type 65 with tables and restart markers like the tested M20.
    """

    def __init__(self, drone, writer, transport):
        self.drone, self.writer, self.seq, self.udp, self.transport = drone, writer, 0, None, transport
        self.channel = None
        fields = dict(f.split("=", 1) for f in transport.split(";") if "=" in f)
        if "TCP" in transport:
            self.channel = int(fields.get("interleaved", "0-1").split("-")[0])
        else:
            import socket
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp.setblocking(False)
            self.udp.bind((drone.cfg.host, 0))
            self.dest = (writer.get_extra_info("peername")[0],
                         int(fields["client_port"].split("-")[0]))
            port = self.udp.getsockname()[1]
            self.transport += f";server_port={port}-{port + 1}"

    def send(self, jpeg, now):
        header, scan = P._split_jpeg(jpeg)
        body = scan + b"\xff\xd9"
        ts = int(now * 90000) & 0xFFFFFFFF
        width, height = self.drone.cfg.size
        kind, quality, restart, tables, first = 1, self.drone.cfg.quality, b"", b"", 1400
        if self.drone.cfg.measured:
            kind, quality, first = 65, 255, 805
            restart = struct.pack(">HH", width // 16, 0xFFFF)
            tables = struct.pack(">BBH", 0, 0, 128) + P.quant_tables(header)
        at = 0
        while at < len(body):
            part = body[at:at + (1400 if at else first)]
            last = at + len(part) >= len(body)
            pkt = struct.pack(">BBHII", 0x80, 26 | last << 7, self.seq, ts, 0x4D3230)
            pkt += struct.pack(">IBBBB", at, kind, quality, width // 8, height // 8) + restart
            self.seq = self.seq + 1 & 0xFFFF
            self._out(pkt + (b"" if at else tables) + part)
            at += len(part)

    def _out(self, pkt):
        if self.udp:
            def send():
                try:
                    self.udp.sendto(pkt, self.dest)
                except OSError:
                    pass        # viewer went away, or the buffer is full
            self.drone._lossy(send)
        elif self.writer.transport.get_write_buffer_size() < 1 << 20:
            self.writer.write(struct.pack(">BBH", 0x24, self.channel, len(pkt)) + pkt)

    def close(self):
        self.drone.viewers.discard(self)
        if self.udp:
            self.udp.close()


class _NativeSession:
    def __init__(self, drone, addr):
        self.drone, self.addr = drone, addr
        self.window = {}        # seq -> [fragments, last send time]
        self.next_seq, self.acked, self.cmd_seq = 1, False, 0
        self.id_known, self.id_time, self.status_seq = False, 0.0, 0

    @property
    def ref(self):
        return min(self.window, default=self.next_seq) - 1

    def tick(self, now):
        # Never have more than 4 frames open, and never skip a sequence number.
        if self.next_seq <= self.ref + 4:
            d, q = self.drone, self.drone.cfg.quality
            d.frames += 1
            body = P.native_body(render(d.model, d.frames, d.cfg.hud), q)
            count = -(-len(body) // P.FRAG)
            status = b"\1\1" if d.cfg.variant == P.GL else b"\0\0"
            make = lambda i: P.Fragment(self.next_seq, 0, i, count, len(body), W, H, q, status,
                                        body[i * P.FRAG:(i + 1) * P.FRAG])
            self.window[self.next_seq] = [[make(i) for i in range(count)], now]
            self._send(self.next_seq, range(count))
            self.next_seq += 1
        for seq, (frags, sent) in list(self.window.items()):
            if self.acked and now - sent > 0.25:
                self._resend(seq, range(len(frags)), now, 0.25)
        if self.acked and not self.id_known and now - self.id_time > 1:
            self.id_time, self.status_seq = now, self.status_seq + 1
            mid = self.drone.cfg.model_id
            self._out(P.build_status(self.status_seq,
                                     bytes([mid] if self.drone.cfg.variant == P.TC else [0, mid])))

    def _out(self, data):
        self.drone._lossy(lambda: self.drone.udp.sendto(data, self.addr))

    def _send(self, seq, indexes):
        from dataclasses import replace
        for i in indexes:
            self._out(P.build_fragment(replace(self.window[seq][0][i], ref=self.ref)))

    def _resend(self, seq, indexes, now, gap):
        if seq in self.window and now - self.window[seq][1] >= gap:
            self.window[seq][1] = now
            self._send(seq, indexes)

    def resend_all(self):
        for seq in list(self.window):
            self._resend(seq, range(len(self.window[seq][0])), time.monotonic(), 0.05)

    def on_ack(self, ack, now):
        self.acked = True
        for e in ack.entries:
            if e.seq not in self.window:
                continue
            n = len(self.window[e.seq][0])
            if e.state in (P.COMPLETE, P.SKIPPED):
                del self.window[e.seq]
            elif e.state == P.PARTIAL:
                bits = int.from_bytes(e.bitmap, "little")
                self._resend(e.seq, [i for i in range(n) if not bits >> i & 1], now, 0.03)
            else:
                self._resend(e.seq, range(n), now, 0.03)
        m = self.drone.model
        if ack.cmd_seq and ack.cmd_seq != self.cmd_seq:     # each command repeats in every ACK
            self.cmd_seq = ack.cmd_seq
            if ack.cmd == P.NATIVE_GOT_ID:
                self.id_known = True
            elif ack.cmd == P.NATIVE_LEAVE_FLIGHT:
                m.link_lost("left flight mode", time.monotonic())
            elif ack.cmd != P.NATIVE_FIRST_FRAME:
                self.drone._flight(ack.cmd)


def main():
    a = argparse.ArgumentParser(description="Fake KY UFO drone")
    a.add_argument("--transport", choices=["classic", "native"], default="classic")
    a.add_argument("--variant", choices=[P.TC, P.GL], default=P.TC)
    a.add_argument("--host", default="127.0.0.1", help="address to listen on")
    a.add_argument("--control-port", type=int, default=P.CONTROL_PORT, help="classic link")
    a.add_argument("--rtsp-port", type=int, default=P.RTSP_PORT, help="classic link")
    a.add_argument("--model-id", type=int)
    a.add_argument("--fps", type=float, help="default 13 for classic GL, else 20")
    a.add_argument("--quality", type=int, choices=P.QUALITIES[:-1], default=50)
    a.add_argument("--loss", type=float, default=0, help="0..1, outgoing video packets")
    a.add_argument("--reorder", type=float, default=0, help="0..1, outgoing video packets")
    a.add_argument("--seed", type=int)
    a.add_argument("--no-hud", action="store_true", help="no text in or about the video")
    a.add_argument("--camera", choices=["forward", "down"], default="forward",
                   help="down: over a grid of AprilTags, and print the true position")
    a.add_argument("--spacing", type=float, default=Config.spacing, help="metres between tags")
    a.add_argument("--columns", type=int, default=Config.columns, help="tags across")
    a.add_argument("--rows", type=int, default=Config.rows, help="tags along")
    a.add_argument("--first", type=int, default=0, help="number of the far left tag")
    g = a.add_argument_group("simulated assumptions (not measured on a real M20)")
    g.add_argument("--link-loss", choices=["hover", "land", "cut"], default="land")
    g.add_argument("--no-alt-hold", action="store_true", help="TC: manual throttle")
    g.add_argument("--speed-scale", type=float, default=1, help="times the usual roll and pitch speed")
    g.add_argument("--real", action="store_true", help="lean and pick up speed as the real M20 did")
    g = a.add_argument_group("harder conditions (repeatable with --seed; classic link)")
    g.add_argument("--wind", type=float, default=0, help="m/s, from a random direction")
    g.add_argument("--gusts", type=float, default=0, help="m/s, 1 sigma")
    g.add_argument("--gust-time", type=float, default=Conditions.gust_time, help="seconds a gust lasts")
    g.add_argument("--turning", type=float, default=0, help="deg/s that it turns by itself")
    g.add_argument("--video-delay", type=float, default=0, help="seconds")
    g.add_argument("--video-gaps", action="store_true", help="the real flight's video gaps")
    g.add_argument("--frame-loss", type=float, default=0, help="0..1, whole pictures")
    g.add_argument("--command-loss", type=float, default=0, help="0..1, packets to the drone")
    g.add_argument("--avoidance", action="store_true", help="sometimes ignores roll and pitch")
    g.add_argument("--truth", help="write the true position to this file")
    o = a.parse_args()
    if o.camera == "down" and (o.transport, o.variant) != ("classic", P.GL):
        a.error("--camera down needs --transport classic --variant gl")
    moves = REAL if o.real else Policy()
    cfg = Config(o.transport, o.variant, o.host, o.control_port, o.rtsp_port, model_id=o.model_id, fps=o.fps, quality=o.quality,
                 loss=o.loss, reorder=o.reorder, seed=o.seed, hud=not o.no_hud,
                 camera=o.camera, spacing=o.spacing, columns=o.columns, rows=o.rows, first=o.first, truth=o.truth,
                 conditions=Conditions(o.wind, o.gusts, o.video_delay, o.video_gaps,
                                       o.frame_loss, o.command_loss, o.avoidance,
                                       o.gust_time, o.turning),
                 policy=replace(moves, link_loss=o.link_loss, alt_hold=not o.no_alt_hold,
                                max_speed=moves.max_speed * o.speed_scale))
    where = (f"rtsp://{o.host}:{o.rtsp_port}/webcam, control UDP {o.control_port}" if o.transport == "classic"
             else f"UDP {P.NATIVE_PORT}")
    print(f"[drone] {o.transport}/{o.variant} on {o.host}: {where}", flush=True)
    try:
        asyncio.run(FakeDrone(cfg).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
