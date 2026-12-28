"""Control link to the drone: heartbeat, 20 Hz flight frames and replies (classic, GL).

The link owns the take off/land button, because the drone uses one bit for both: a
second press by mistake reverses the first, and "land" sent to a landed drone makes
it take off. A press lasts a fixed time and is sent now or not at all.
"""
import socket
import threading
import time
from dataclasses import replace

from m20_sim import protocol as P

CONTROL_PORT = 7099
FRAME_EVERY = 0.05
HEARTBEAT_EVERY = 1.0
STALE_AFTER = 0.3       # centre the sticks when the caller has been silent this long
LATE = 0.06             # a gap between frames longer than this is counted
STALL = 0.1             # and one longer than this is kept in `stalls`
NO_REPLY = 2.5          # no reply this long: the link is lost. Gaps of 2 s are normal
PRESS = 1.0             # how long a button is held, as in the app
PRESS_GAP = 1.0         # minimum release before the next press


class Link:
    """Send commands to the drone from a background thread.

    With flight=False it only sends heartbeats, which can't move the drone.
    `on_packet(outgoing, data, time)` sees every packet, from the link's threads.
    """

    def __init__(self, host="127.0.0.1", port=CONTROL_PORT, flight=True, on_packet=None):
        self.address, self.flight = (host, port), flight
        self.on_packet = on_packet or (lambda outgoing, data, now: None)
        self.last_reply, self.last_reply_time = None, None
        self.replies = self.frames_sent = self.send_errors = self.late_frames = 0
        self.stalls = []        # (time it ended, seconds without a frame)
        self._lock = threading.Lock()
        self._sticks, self._set_time = P.Controls(), float("-inf")
        self._toggle_time = self._stop_time = float("-inf")
        self._done, self._threads = threading.Event(), []
        self._silent = False

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *_):
        self.close()

    def start(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("", 0))
        self._sock.settimeout(0.2)
        self._threads = [threading.Thread(target=f, name=f"link-{f.__name__}", daemon=True)
                         for f in (self._send_loop, self._receive_loop)]
        for t in self._threads:
            t.start()

    def close(self):
        """Stop sending. This does not land the drone."""
        if self._done.is_set():
            return
        self._done.set()
        for t in self._threads:
            t.join(2)
        if self.flight:
            self._send(P.LEAVE_FLIGHT)
        self._sock.close()

    # -- commands --
    def set(self, controls):
        """Set the sticks. Repeat at least every 300 ms, or they are centred."""
        if controls.takeoff or controls.land or controls.stop:
            raise ValueError("use press_toggle() or emergency_stop() for the buttons")
        with self._lock:
            self._sticks, self._set_time = controls, time.monotonic()

    def press_toggle(self):
        """Press take off/land once. Return False, doing nothing, if it is too soon."""
        with self._lock:
            now = time.monotonic()
            if (not self.flight or now - self._toggle_time < PRESS + PRESS_GAP
                    or now - self._stop_time < PRESS + PRESS_GAP):
                return False
            self._toggle_time = now
            return True

    def emergency_stop(self):
        """Hold the emergency stop. It probably drops the drone. Cancels a toggle press."""
        with self._lock:
            self._stop_time = time.monotonic()

    def switch(self, command, number):
        """Send the app's camera (6) or screen (9) command, with 1 or 2. Untried on a real M20."""
        if command not in (6, 9) or number not in (1, 2):
            raise ValueError("the app only sends 06 or 09 with 1 or 2")
        self._send(bytes([command, number]))

    def current(self, now):
        """What a flight frame sent at `now` contains."""
        with self._lock:
            sticks = self._sticks if now - self._set_time <= STALE_AFTER else P.Controls()
            if now - self._stop_time < PRESS:
                return P.Controls(stop=True)
            if self._stop_time < self._toggle_time and now - self._toggle_time < PRESS:
                return replace(sticks, takeoff=True)
            return sticks

    def cut(self, silent=True):
        """Send nothing at all, as if the link broke, but keep listening. For bench tests."""
        self._silent = silent

    def alive(self, within=NO_REPLY):
        """True if a reply came recently."""
        return (self.last_reply_time is not None
                and time.monotonic() - self.last_reply_time < within)

    # -- threads --
    def _send(self, data):
        if self._silent:
            return
        now = time.monotonic()
        try:
            self._sock.sendto(data, self.address)
        except OSError:             # Wi-Fi is down; the next packet replaces this one
            self.send_errors += 1
            return
        self.on_packet(True, data, now)

    def _send_loop(self):
        due = beat_due = time.monotonic()
        previous = None
        while not self._done.is_set():
            now = time.monotonic()
            if now >= beat_due:
                self._send(P.HEARTBEAT)
                beat_due = max(beat_due + HEARTBEAT_EVERY, now)
            if self.flight:
                self._send(b"\x03" + P.encode_flight(P.GL, self.current(now)))
                self.frames_sent += 1
                gap = now - previous if previous is not None else 0
                previous = now
                self.late_frames += gap > LATE
                if gap > STALL:
                    self.stalls.append((now, gap))
            # After a late frame, space the next ones from it instead of catching up.
            due = (due if now - due < 0.005 else now) + FRAME_EVERY
            # The system wakes long sleeps up to 10% late, so finish with short ones.
            self._done.wait(max(0, due - time.monotonic() - 0.008))
            while (left := due - time.monotonic()) > 0:
                time.sleep(min(left, 0.001))

    def _receive_loop(self):
        while not self._done.is_set():
            try:
                data, addr = self._sock.recvfrom(2048)
            except TimeoutError:
                continue
            except OSError:
                self._done.wait(0.1)
                continue
            if addr != self.address:
                continue
            now = time.monotonic()
            self.last_reply, self.last_reply_time = data, now
            self.replies += 1
            self.on_packet(False, data, now)
