"""Command line tools.

    python -m m20_fly.cli probe               is the drone there?
    python -m m20_fly.cli manual              fly with the keyboard
    python -m m20_fly.cli fly mission.toml    fly a mission by itself (simulator only)
    python -m m20_fly.cli course              fly the sparse-tag test (COURSE.md)
    python -m m20_fly.cli replay FILE.pcap    play a recorded flight
    python -m m20_fly.cli sheets tags.pdf     tags to print
    python -m m20_fly.cli tagtest ...         measure the camera with printed tags (TAGTEST.md)

Commands use the simulator unless you give --host 192.168.1.1, the real drone.
"""
import argparse
import ipaddress
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import tagtest
from .course import LOOK, STAGES, STRIP, Course
from .estimator import Estimator
from .flow import Flow
from .link import CONTROL_PORT, Link
from .mission import CONFIG as MISSION
from .mission import Mission, Phase, Plan
from .record import Recorder
from .replay import Replay
from .tags import Grid, TagLocator, save_sheets
from .types import Controls
from .video import RTSP_PORT, Video

HELP = ("W/S up/down   A/D turn   arrows move   SPACE take off or land   "
        "X EMERGENCY STOP   ESC quit")


def describe(fix):
    if fix is None:
        return "no tags in view"
    return (f"x={fix.x:+.2f} y={fix.y:+.2f} z={fix.z:.2f} m  "
            f"heading={round(math.degrees(fix.heading)) % 360}  ±{fix.error * 100:.0f} cm  "
            f"tags {' '.join(map(str, fix.tag_ids))}")


class Window:
    """Shows video and tracks held keys. Must be used from the main thread."""

    def __init__(self, title):
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((960, 588))
        pygame.display.set_caption(title)
        self.font, self.big = pygame.font.Font(None, 22), pygame.font.Font(None, 44)
        self.held = set()

    def pressed(self):
        """Return the names of keys pressed since the last call; "quit" if closed."""
        pg, new = self.pg, []
        for e in pg.event.get():
            if e.type == pg.QUIT:
                new.append("quit")
            elif e.type == pg.KEYDOWN:
                name = pg.key.name(e.key)
                self.held.add(name)
                new.append(name)
            elif e.type == pg.KEYUP:
                self.held.discard(pg.key.name(e.key))
            elif e.type == pg.WINDOWFOCUSLOST:
                self.held.clear()       # we won't hear these keys being released
        return new

    def draw(self, image, *lines, alert=""):
        pg = self.pg
        self.screen.fill((25, 25, 25))
        if image is not None:
            h, w = image.shape[:2]
            picture = pg.image.frombuffer(image[..., ::-1].tobytes(), (w, h), "RGB")
            self.screen.blit(pg.transform.smoothscale(picture, (960, 528)), (0, 0))
        for i, line in enumerate(lines):
            self.screen.blit(self.font.render(line, True, (235, 235, 235)), (10, 534 + 26 * i))
        if alert:
            pg.draw.rect(self.screen, (190, 0, 0), (0, 0, 960, 40 + 40 * alert.count("\n") + 20))
            for i, line in enumerate(alert.split("\n")):
                self.screen.blit(self.big.render(line, True, (255, 255, 255)), (16, 14 + 40 * i))
        pg.display.flip()

    def close(self):
        self.pg.quit()


def sticks(held, tilt=45, turn=60, climb=60):
    """Controls for the keys held down. Letting go centres the stick."""
    axis = lambda more, less, size: 128 + size * ((more in held) - (less in held))
    return Controls(roll=axis("right", "left", tilt), pitch=axis("up", "down", tilt),
                    throttle=axis("w", "s", climb), yaw=axis("d", "a", turn))


def grid_of(o):
    return Grid(o.columns, o.rows, spacing=o.spacing, first=o.first)


class TagPrinter:
    """Locates each new frame and prints the result twice a second."""

    def __init__(self, grid, on_fix=None):
        self.locator, self.on_fix = TagLocator(grid), on_fix or (lambda fix: None)
        self.fix, self._frame, self._printed = None, None, 0.0

    def update(self, frame):
        if frame is None or frame is self._frame:
            return
        self._frame, self.fix = frame, self.locator.locate(frame)
        if self.fix:
            self.on_fix(self.fix)
            if time.monotonic() - self._printed > 0.5:
                self._printed = time.monotonic()
                print(describe(self.fix), flush=True)


def probe(o):
    """Send heartbeats only, which can't move the drone, and report what answers."""
    print(f"Looking for a drone at {o.host} (heartbeats only) ...", flush=True)
    with (Link(o.host, o.control_port, flight=False) as link,
          Video(o.host, o.rtsp_port) as video):
        time.sleep(o.seconds)
        frame, done = video.latest(), video.assembler
        replies = link.replies
    if replies:
        print(f"Control: {replies / o.seconds:.1f} replies/s, model {link.last_reply[0]}, "
              f"last {link.last_reply.hex(' ')}")
    else:
        print("Control: no replies")
    if frame is not None:
        h, w = frame.image.shape[:2]
        print(f"Video:   {w}x{h}, {done.complete / o.seconds:.1f} complete frames/s, "
              f"{done.incomplete} incomplete")
    else:
        print(f"Video:   none ({video.error or 'no complete frame'})")
    return 0 if replies and frame is not None else 1


def manual(o):
    recorder = None if o.no_record else Recorder()
    link = Link(o.host, o.control_port, on_packet=recorder and recorder.control)
    video = Video(o.host, o.rtsp_port, on_packet=recorder and recorder.video)
    log = lambda name, **kw: recorder and recorder.event(name, **kw)
    tags = TagPrinter(grid_of(o), lambda f: log("fix", x=f.x, y=f.y, z=f.z,
                                                           heading=f.heading, error=f.error))
    window = Window(f"OpenM20 manual: {o.host}")
    print(HELP, flush=True)
    note, quit_asked, presses, stalls = "", -9.0, 0, 0
    try:
        with link, video:
            while True:
                now = time.monotonic()
                for key in window.pressed():
                    if key == "x":
                        link.emergency_stop()
                        log("emergency stop")
                        note = "EMERGENCY STOP sent"
                    elif key == "space":
                        ok = link.press_toggle()
                        presses += ok
                        log("toggle", accepted=ok)
                        note = "take off / land pressed" if ok else "too soon: press ignored"
                    elif key in ("escape", "quit"):
                        if presses % 2 == 0 or now - quit_asked < 3:
                            return 0
                        quit_asked = now
                        note = "The drone may still be FLYING. Land first, or press ESC again."
                link.set(sticks(window.held))
                for _, gap in link.stalls[stalls:]:
                    stalls += 1
                    log("stall", seconds=round(gap, 3))
                    note = f"STALL: nothing sent for {gap * 1000:.0f} ms"
                frame = video.latest()
                fresh = frame is not None and now - frame.arrived < 1
                tags.update(frame)
                status = (f"link {'OK' if link.alive() else 'NO REPLY'}, {link.late_frames} late   "
                          f"video {'OK' if fresh else 'NONE'}   "
                          f"{describe(tags.fix) if fresh else ''}   {note}")
                window.draw(frame.image if frame else None, status, HELP)
                time.sleep(0.015)
    finally:
        window.close()
        if recorder:
            recorder.close()
            print(f"Recorded to {recorder.path}")
        worst = max((gap for _, gap in link.stalls), default=0)
        print(f"{link.frames_sent} commands sent, {link.late_frames} late, "
              f"{len(link.stalls)} stalls{f' (worst {worst * 1000:.0f} ms)' if worst else ''}")


class Vision:
    """Feeds every new picture to the estimator from its own thread, so it can't delay the sticks."""

    def __init__(self, video, grid, estimator):
        self.video, self.estimator, self.fix, self.error = video, estimator, None, None
        self.locator, self.flow = TagLocator(grid), Flow()
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._run, name="vision", daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._done.set()
        self._thread.join(5)

    def _run(self):
        frame = None
        try:
            while not self._done.is_set():
                new = self.video.wait(0.2, newer_than=frame)
                if new is None:
                    continue
                frame = new
                motion, self.fix = self.flow.update(frame), self.locator.locate(frame)
                if motion:
                    self.estimator.add_motion(motion)
                if self.fix:
                    self.estimator.add_fix(self.fix, time.monotonic())
        except Exception as e:          # without positions the mission lands
            self.error = repr(e)
            print(f"Vision stopped: {self.error}", file=sys.stderr, flush=True)


def fly(o):
    """Fly a mission. Return 0 if it finished, 2 if a failsafe or the pilot ended it."""
    try:
        local = o.host == "localhost" or ipaddress.ip_address(o.host).is_loopback
    except ValueError:
        local = False
    if not local:
        print("fly only works in the simulator until the bench tests and calibration (3A to 3C in "
              "PLAN.md) are done: the stick gains are the simulator's.", file=sys.stderr)
        return 1
    plan, estimator, recorder = Plan.load(o.file), Estimator(), Recorder()
    link = Link(o.host, o.control_port, on_packet=recorder.control)
    video = Video(o.host, o.rtsp_port, delay=o.video_delay, on_packet=recorder.video)

    def press():
        ok = link.press_toggle()
        if ok:
            recorder.event("toggle")
        return ok
    mission = Mission(plan, press, link.emergency_stop)
    window = Window(f"OpenM20 mission: {o.host}")
    print(f"{HELP}\nAny flying key takes over for good.", flush=True)
    logged, ended, quit_asked, finished = 0, None, -9.0, False
    try:
        with link, video, Vision(video, plan.grid, estimator) as vision:
            due = time.monotonic()
            while True:
                now, pilot, stop = time.monotonic(), None, False
                for key in window.pressed():
                    if key == "x":
                        stop = True
                    elif key == "space":
                        if mission.phase == Phase.MANUAL:
                            press()
                        pilot = sticks(window.held)
                    elif key in ("escape", "quit"):
                        if mission.phase in (Phase.READY, Phase.LANDED) or now - quit_asked < 3:
                            return 0 if finished else 2
                        quit_asked = now
                        print("The drone may still be FLYING. Press ESC again to quit anyway.", flush=True)
                if window.held & {"w", "a", "s", "d", "up", "down", "left", "right"}:
                    pilot = sticks(window.held)
                state = estimator.state(now)
                heard = link.last_reply_time
                controls = mission.step(now, state, now - heard if heard else math.inf, pilot, stop,
                                        estimator.drift)
                link.set(controls)
                estimator.sent(now, controls)
                if state:
                    recorder.event("state", **{k: round(float(v), 4) for k, v in vars(state).items()
                                               if k != "time"})
                for when, phase, why in mission.log[logged:]:
                    logged += 1
                    recorder.event("phase", phase=phase, why=why)
                    print(f"{phase}{': ' + why if why else ''}", flush=True)
                    finished |= why == "mission complete"
                if mission.done:
                    ended = ended or now
                    if mission.phase == Phase.LANDED or (o.unattended and now - ended > 3):
                        return 0 if finished and mission.phase == Phase.LANDED else 2
                frame = video.latest()
                where = (f"x={state.x:+.2f} y={state.y:+.2f} z={state.z:.2f}" if state else "no position")
                window.draw(frame.image if frame else None, f"{mission.phase}  {mission.reason}  {where}", HELP)
                due = max(due + 0.05, time.monotonic())
                time.sleep(max(0, due - time.monotonic()))
    finally:
        recorder.event("sender", late=link.late_frames, stalls=len(link.stalls), sent=link.frames_sent)
        window.close()
        recorder.close()
        print(f"Recorded to {recorder.path}")


COURSE_HELP = ("1-7 start a stage   any flight key takes over   SPACE take off or land   "
               "X EMERGENCY STOP   C camera   V screen (both on the ground)   ESC quit")
SWITCHES = {"c": (6, "camera"), "v": (9, "screen")}
BIG = 28                    # kB; pictures this large came before nearly every video break
FLIGHT_KEYS = {"w", "s", "a", "d", "up", "down", "left", "right"}


def write_notes(folder, o):
    """Start notes.md; the rest is filled in by hand."""
    try:
        version = subprocess.run(["git", "describe", "--always", "--dirty"], capture_output=True,
                                 text=True, cwd=Path(__file__).parent, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        version = ""
    (folder / "notes.md").write_text(
        f"# Sparse-tag test\n\n- Code: {version or 'unknown'}\n- Drone: {o.host}\n"
        f"- Tags: {STRIP.columns} x {STRIP.rows}, {STRIP.spacing} m apart, "
        f"numbers {STRIP.ids[0]} to {STRIP.ids[-1]}\n"
        "- Wind:\n- Light:\n- Surface:\n- Printed square measured, mm:\n- Anything odd:\n")


def course(o):
    """The sparse-tag test. A person takes off and lands; number keys let the code fly."""
    recorder = Recorder()
    write_notes(recorder.path, o)
    link = Link(o.host, o.control_port, on_packet=recorder.control)
    video = Video(o.host, o.rtsp_port, on_packet=recorder.video, on_change=recorder.event)
    flight = Course(recorder.event, STRIP)
    window = Window(f"OpenM20 course: {o.host}")
    print(COURSE_HELP, *(f"  {n}  {s.name}" for n, s in STAGES.items()), sep="\n", flush=True)
    said, note, frame, quit_asked, presses, stalls = "", "", None, -9.0, 0, 0
    shown = {"c": 1, "v": 1}        # which camera and screen we think is on
    began = time.monotonic()
    try:
        with link, video:
            while True:
                now = time.monotonic()
                keys = window.pressed()
                if (FLIGHT_KEYS | {"x"}) & (window.held | set(keys)):
                    flight.cancel("pilot", now)
                for key in keys:
                    if key == "x":
                        link.emergency_stop()
                        recorder.event("emergency stop")
                        note = "EMERGENCY STOP sent"
                    elif key == "space":
                        if flight.may_press(now):
                            ok = link.press_toggle()
                            presses += ok
                            recorder.event("toggle", accepted=ok)
                            note = "take off / land pressed" if ok else "too soon: press ignored"
                        else:
                            note = "SPACE not sent"
                    elif key in SWITCHES:
                        if presses % 2:
                            note = "camera keys work only on the ground"
                            continue
                        command, name = SWITCHES[key]
                        shown[key] = 3 - shown[key]
                        link.switch(command, shown[key])
                        video.restart()
                        recorder.event("switch", what=name, number=shown[key])
                        note = f"{name} {shown[key]} asked for (0{command} 0{shown[key]})"
                    elif key in ("escape", "quit"):
                        flight.cancel("pilot", now)
                        if presses % 2 == 0 or now - quit_asked < 3:
                            return 0
                        quit_asked = now
                        note = "The drone may still be FLYING. Land first, or press ESC again."
                    elif key.isdigit() and int(key) in STAGES and not FLIGHT_KEYS & window.held:
                        flight.start(int(key), now)
                        note = ""

                new = video.latest()
                if new is not None and new is not frame:
                    frame = new
                    flight.see(flight.locator.detect(frame.image), frame.captured, time.monotonic(),
                               frame.image)
                    if flight.fix and flight.fix.time == frame.captured:
                        f = flight.fix
                        recorder.event("fix", x=f.x, y=f.y, z=f.z, heading=f.heading, error=f.error,
                                       tags=f.tag_ids, age=time.monotonic() - f.time)
                now = time.monotonic()
                video_age = now - (frame.arrived if frame else began)
                if presses:                 # before take off a drop doesn't matter
                    replied = link.last_reply_time or began
                    gaps = [gap for _, gap in link.stalls[stalls:]]
                    flight.watch(now - replied, max(gaps, default=0), now)
                stalls = len(link.stalls)
                link.set(flight.step(now, video_age) or sticks(window.held))

                if flight.note != said:
                    said = flight.note
                    print(said, flush=True)
                fix = flight.fix if video_age < 1 and frame and flight.fix and \
                    flight.fix.time == frame.captured else None
                status = (f"{'link OK' if link.alive() else 'NO REPLY'}   "
                          f"{'video OK' if video_age < 1 else 'NO VIDEO'}   "
                          f"{video.picture_kb:.0f} kB{' TOO BIG' if video.picture_kb >= BIG else ''}   "
                          f"{describe(fix)}")
                alert = (f"{LOOK}\nFlying? Press SPACE {'again' if flight.confirming(now) else 'twice'}"
                         " to land." if flight.may_have_landed else
                         "NO VIDEO. Watch the drone. SPACE still lands." if presses % 2 and video_age > 1
                         else f"CHECK THE TAGS: {flight.misplaced}" if flight.misplaced else "")
                window.draw(frame.image if frame else None, status, f"{said}   {note}", alert=alert)
                time.sleep(0.01)
    finally:
        window.close()
        recorder.close()
        print(f"Recorded to {recorder.path}. Fill in notes.md there, and back the folder up.")


def replay(o):
    window = Window(f"OpenM20 replay: {o.file}")
    tags = TagPrinter(grid_of(o))
    try:
        with Replay(o.file, speed=o.speed) as r:
            while not r.finished.is_set():
                if {"escape", "quit"} & set(window.pressed()):
                    break
                frame, c = r.latest(), r.controls
                tags.update(frame)
                moves = (f"roll {c.roll} pitch {c.pitch} throttle {c.throttle} yaw {c.yaw}"
                         f"{'   TAKE OFF/LAND' if c.takeoff else ''}{'   STOP' if c.stop else ''}"
                         if c else "no commands yet")
                window.draw(frame.image if frame else None,
                            f"{r.position:6.1f} s   {r.assembler.complete} frames   {moves}", "ESC quit")
                time.sleep(0.015)
    finally:
        window.close()
    if r.error:
        print(f"Replay failed: {r.error}", file=sys.stderr)
        return 1
    print(f"Played {r.position:.1f} s, {r.assembler.complete} complete frames")
    return 0


def sheets(o):
    grid = grid_of(o)
    save_sheets(o.file, grid, o.paper)
    print(f"Wrote {len(grid.ids)} tags to {o.file}, for a grid {o.spacing} m apart")
    return 0


def tagtest_sheet(o):
    tagtest.sheet(o.paper).save(o.file, "PDF", resolution=300)
    print(f"Wrote {o.file}. Print at 100% and check that the big black square is 170 mm wide.")
    return 0


def tagtest_record(o):
    """Record video of the test page. Sends heartbeats only, which can't move the drone."""
    recorder = started = None

    def keep(kind):
        return lambda *packet: started and getattr(recorder, kind)(*packet)
    window, locator, frame, status = Window("OpenM20 tag test"), TagLocator(), None, ""
    try:
        with (Link(o.host, o.control_port, flight=False, on_packet=keep("control")),
              Video(o.host, o.rtsp_port, on_packet=keep("video")) as video):
            while True:
                keys, now = window.pressed(), time.monotonic()
                if {"escape", "quit"} & set(keys):
                    print("Stopped. This recording won't be used." if started else "Nothing recorded.")
                    return 1
                if "space" in keys and not started and frame is not None:
                    recorder = Recorder(Path(o.folder))
                    recorder.event("tagtest", distance=o.distance, moving=o.moving)
                    started = now
                if started and now - started > o.seconds:
                    recorder.event("finished")
                    print(f"Recorded {o.seconds:.0f} s at {o.distance} m to {recorder.path}")
                    return 0
                if video.latest() is not frame:
                    frame = video.latest()
                    found = [i for i in locator.detect_all(frame.image) if i in tagtest.MM]
                    status = "tags found: " + (", ".join(
                        f"{tagtest.MM[i]} mm" for i in sorted(found)) or "none")
                left = f"RECORDING, {o.seconds - now + started:.0f} s left" if started else (
                    "SPACE to record" if frame else f"waiting for video {video.error or ''}")
                window.draw(frame.image if frame else None, f"{o.distance} m   {left}   {status}",
                            "Keep the whole page in the picture.   ESC quit")
                time.sleep(0.015)
    finally:
        started = None
        window.close()
        if recorder:
            recorder.close()


def tagtest_report(o):
    return 0 if tagtest.report(o.folder) else 1


def main(argv=None):
    a = argparse.ArgumentParser(prog="python -m m20_fly.cli", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = a.add_subparsers(dest="command", required=True)
    drone, grid = (argparse.ArgumentParser(add_help=False) for _ in range(2))
    drone.add_argument("--host", default="127.0.0.1", help="default: the simulator")
    drone.add_argument("--control-port", type=int, default=CONTROL_PORT)
    drone.add_argument("--rtsp-port", type=int, default=RTSP_PORT)
    grid.add_argument("--spacing", type=float, default=Grid().spacing, help="metres between tags")
    grid.add_argument("--columns", type=int, default=Grid().columns, help="tags across")
    grid.add_argument("--rows", type=int, default=Grid().rows, help="tags along")
    grid.add_argument("--first", type=int, default=0, help="number of the far left tag")
    p = commands.add_parser("probe", parents=[drone], help="is the drone there?")
    p.add_argument("--seconds", type=float, default=4)
    p.set_defaults(run=probe)
    p = commands.add_parser("manual", parents=[drone, grid], help="fly with the keyboard")
    p.add_argument("--no-record", action="store_true", help="don't write to runs/")
    p.set_defaults(run=manual)
    p = commands.add_parser("fly", parents=[drone], help="fly a mission by itself (simulator only)")
    p.add_argument("file", nargs="?", default=str(MISSION), help="default: the example mission")
    p.add_argument("--video-delay", type=float, default=0.0, help="seconds from camera to arrival")
    p.add_argument("--unattended", action="store_true", help="quit instead of waiting for the pilot")
    p.set_defaults(run=fly)
    p = commands.add_parser("course", parents=[drone], help="fly the sparse-tag test (COURSE.md)")
    p.set_defaults(run=course)
    p = commands.add_parser("replay", parents=[grid], help="play a recorded flight")
    p.add_argument("file")
    p.add_argument("--speed", type=float, default=1)
    p.set_defaults(run=replay)
    p = commands.add_parser("sheets", parents=[grid], help="write tags to print as a PDF")
    p.add_argument("file")
    p.add_argument("--paper", choices=["letter", "a4"], default="letter")
    p.set_defaults(run=sheets)
    p = commands.add_parser("tagtest", help="measure the camera with printed tags")
    steps = p.add_subparsers(dest="step", required=True)
    p = steps.add_parser("sheet", help="write the test page as a PDF")
    p.add_argument("file")
    p.add_argument("--paper", choices=["letter", "a4"], default="letter")
    p.set_defaults(run=tagtest_sheet)
    folder = argparse.ArgumentParser(add_help=False)
    folder.add_argument("--folder", default="runs/tagtest")
    p = steps.add_parser("record", parents=[drone, folder], help="record the page at one distance")
    p.add_argument("--distance", type=float, required=True, help="metres from camera to page")
    p.add_argument("--moving", action="store_true", help="you will move the camera while recording")
    p.add_argument("--seconds", type=float, default=10)
    p.set_defaults(run=tagtest_record)
    p = steps.add_parser("report", parents=[folder], help="work out the numbers")
    p.set_defaults(run=tagtest_report)
    o = a.parse_args(argv)
    return o.run(o)


if __name__ == "__main__":
    sys.exit(main())
