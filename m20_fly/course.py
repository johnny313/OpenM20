"""The sparse-tag test: one flight over a strip of tags, using fewer of them each time.

    python -m m20_fly.cli course

A person takes off, lines up and lands. A number key starts a stage, in which the code
flies. The strip never changes; hiding tags from the steering imitates wider gaps. All
tags still count for the safety limits. When anything is wrong the stage ends with the
sticks centred and the pilot takes over: this code never presses take off/land.

`Course` has no network or screen code. See cli.course for the loop around it.
"""
import math
from dataclasses import dataclass

from .steer import CENTRE, SPEED, Position, Steer, measure, wrap
from .tags import Grid, TagLocator
from .types import Controls

STRIP = Grid(columns=2, rows=12, spacing=0.6)

HEIGHTS = 2.0, 4.0      # metres
ASIDE = 1.0             # metres off the line
NO_VIDEO = 0.5          # seconds
NO_TAG = 1.0            # seconds without any tag, hidden or not
OVERDUE = 1.0           # metres past the place where a tag should have shown up
OVERDUE_AT_END = 3.0    # seconds without a tag after reaching the end of a leg
IN_VIEW = 0.4           # metres before a row at which it comes into view, 3 m up
NEAR = 0.4              # metres from the target that count as there
LEG_LIMIT = 60.0        # seconds
SPEED_RANGE = 0.38 * SPEED, 2.55 * SPEED    # tests/test_course.py covers 0.45 to 2.2; +-15% to measure
GOOD_FIT = 3.0          # see steer.measure

LOST_VIDEO, LOST_REPLIES, LOST_SENDING = 1.0, 2.5, 0.5     # seconds
CONFIRM = 3.0           # seconds in which a second press counts as "I looked"
LOOK = "LINK LOST: may have landed. LOOK before pressing."

# (pitch, seconds). The first two pushes are quick, before wind can carry the drone off the strip.
PUSHES = ((0, 0.3), (20, 1.5), (0, 0.5), (-20, 1.5), (0, 1), (30, 1.5), (0, 1), (-30, 1.5), (0, 1))
ENOUGH_PUSHES = 4.0     # seconds: both directions done once


@dataclass(frozen=True)
class Stage:
    name: str
    kind: str               # still | push | hold | fly
    gap: float = 0          # metres between the rows that may be used; 0 for every row


STAGES = {
    1: Stage("hover, sticks centred", "still"),
    2: Stage("measure speed", "push"),
    3: Stage("hold position", "hold"),
    4: Stage("strip, all tags", "fly"),
    5: Stage("strip, 1.2 m gaps", "fly", 1.2),
    6: Stage("strip, 3.0 m gaps", "fly", 3.0),
    7: Stage("strip, ends only", "fly", 6.6),
}
HOVER, HOLD, SETTLE = 20.0, 20.0, 3.0       # seconds


class Course:
    def __init__(self, log=lambda name, **fields: None, grid=STRIP, locator=None,
                 position=Position, steer=Steer):
        self.log, self.grid = log, grid
        self.locator = locator or TagLocator(grid)
        self._new_position, self._new_steer = position, steer
        self.stage, self.note = None, "press 1 to 7 to start a stage"
        self.speed = self.lag = self.delay = None
        self.fix, self._fix_seen = None, float("-inf")
        self._seen = {}
        self.may_have_landed, self._warned = False, float("-inf")

    # -- stages --
    def rows(self, gap):
        """Rows the steering may use, from the start of the strip to the far end."""
        return list(range(self.grid.rows - 1, -1, -(round(gap / self.grid.spacing) or 1)))

    def row_y(self, row):
        return self.grid.centre(row * self.grid.columns)[1]

    def _allowed(self, seen):
        return {i: c for i, c in seen.items() if i // self.grid.columns in self._rows}

    def start(self, number, now):
        """Start a stage. Returns False, with the reason in `note`, if it can't start."""
        stage, self._rows = STAGES[number], self.rows(STAGES[number].gap)
        self._ys = [self.row_y(r) for r in self._rows]
        why = self._not_ready(stage, now)
        if why:
            self.note = f"stage {number} not started: {why}"
            self.log("refused", stage=number, why=why)
            return False
        self.stage, self.number, self._began = stage, number, now
        self.note = f"stage {number}: {stage.name}"
        self.log("stage", stage=number, title=stage.name, rows=self._rows)
        self._sent, self._fixes = [], []
        if stage.kind in ("hold", "fly"):
            self.position = self._new_position(self.speed, self.lag, self.delay)
            self.steer = self._new_steer(self.speed)
            near, far = self._ys[0], self._ys[-1]
            self._legs = [0.0] if stage.kind == "hold" else [near, far, near]
            self._start_leg(now)
            self._nav_seen, self._nav_y = now, self.fix.y
        return True

    def _not_ready(self, stage, now):
        f = self.fix
        if self.stage:
            return "another stage is running"
        if f is None or now - self._fix_seen > NO_VIDEO:
            return "no tag in view"
        if not HEIGHTS[0] < f.z < HEIGHTS[1]:
            return f"height {f.z:.1f} m, needs {HEIGHTS[0]:.0f} to {HEIGHTS[1]:.0f}"
        if stage.kind == "still":
            return None
        if abs(f.heading) > math.radians(20):
            return "turn to face along the strip"
        if abs(f.x) > 0.8 * ASIDE:
            return "too far to the side"
        if stage.kind == "push":
            return None
        if self.speed is None:
            return "stage 2 has not given a usable speed"
        if stage.gap and not (abs(f.y - self._ys[0]) < 0.6 and self._allowed(self._seen)):
            return "line up over the start of the strip"
        return None

    def cancel(self, why, now):
        """End the stage early. The sticks are the pilot's again."""
        if self.stage:
            self._end(why, now)

    def _end(self, why, now, done=False):
        stage, self.stage = self.stage, None
        self.log("stage end", stage=self.number, done=done, why=why, seconds=round(now - self._began, 2))
        self.note = f"stage {self.number} {'done' if done else 'STOPPED: ' + why}. You have control"
        if stage.kind == "push" and now - self._began > ENOUGH_PUSHES:
            self._measure()

    def _measure(self):
        got, self.speed = measure(self._sent, self._fixes), None
        if got is None:
            self.note += ". Speed not measured"
            return
        speed, lag, delay, drift, misfit = got
        good = misfit < GOOD_FIT and SPEED_RANGE[0] < speed < SPEED_RANGE[1]
        self.log("measured", speed=speed, lag=lag, delay=delay, drift=drift, misfit=misfit, usable=good)
        self.note += (f". {speed * 30:.2f} m/s at 30, drift {math.hypot(*drift):.2f} m/s"
                      f"{'' if good else ': OUTSIDE WHAT WAS TESTED, land now'}")
        if good:
            self.speed, self.lag, self.delay = speed, lag, delay

    # -- what the camera sees --
    def see(self, seen, captured, now):
        """Take the tags found in a new frame, {ID: corners}."""
        self._seen = seen
        fix = self.locator.solve(seen, captured)
        if fix:
            self.fix, self._fix_seen = fix, now
        if not self.stage:
            return
        if fix:
            self._fixes.append(fix)
        if self.stage.kind not in ("hold", "fly"):
            return
        allowed = self._allowed(seen)       # hidden tags must not help from here on
        nav = fix if len(allowed) == len(seen) else self.locator.solve(allowed, captured)
        if nav:
            before = self.position.state(now)
            if before and before.fix_age > NO_TAG:
                self.log("found", after=before.fix_age, dx=nav.x - before.x, dy=nav.y - before.y,
                         turned=wrap(nav.heading - before.heading))
            self.position.fix(nav)
            self._nav_seen, self._nav_y = now, nav.y

    # -- flying --
    def step(self, now, video_age):
        """Controls to send, or None when the pilot is flying. Call at least 20 times a second."""
        if not self.stage:
            return None
        why = self._unsafe(now, video_age)
        if why:
            self._end(why, now)
            return None
        controls = getattr(self, "_" + self.stage.kind)(now)
        if self.stage is None:
            return None
        self._sent.append((now, controls))
        return controls

    def _unsafe(self, now, video_age):
        if video_age > NO_VIDEO:
            return "no video"
        if now - max(self._fix_seen, self._began) > NO_TAG:
            return "no tag in view"
        if not HEIGHTS[0] < self.fix.z < HEIGHTS[1]:
            return f"height {self.fix.z:.1f} m"
        if abs(self.fix.x) > ASIDE:
            return "too far off the line"
        return None

    def _still(self, now):
        if now - self._began > HOVER:
            self._end("", now, done=True)
        return Controls()

    def _push(self, now):
        left = now - self._began
        for stick, seconds in PUSHES:
            if left < seconds:
                return Controls(pitch=CENTRE + stick)
            left -= seconds
        self._end("", now, done=True)
        return Controls()

    def _hold(self, now):
        return self._go(now, HOLD)

    def _fly(self, now):
        return self._go(now, SETTLE)

    def _start_leg(self, now):
        self._leg_began, self._there = now, None
        self._way = 1 if self._legs[0] > self.fix.y else -1

    def _go(self, now, stay):
        state = self.position.state(now)
        if state is None:
            controls = Controls()
        else:
            goal = self._legs[0]
            if self._there is None and state.fix_age < NO_VIDEO and math.hypot(state.x, state.y - goal) < NEAR:
                self._there = now
            if why := self._overdue(state, goal, now):
                self._end(why, now)
                return Controls()
            if self._there is not None and now - self._there > stay:
                self._legs.pop(0)
                if not self._legs:
                    self._end("", now, done=True)
                    return Controls()
                self._start_leg(now)
                goal = self._legs[0]
            aim = goal
            if self.stage.kind == "fly" and self._there is None and state.fix_age > NO_VIDEO:
                aim += self._way * (OVERDUE + NEAR)     # fly on until the tag shows up
            controls = self.steer.controls(state, (0.0, aim, 0.0), now)
            self.log("nav", x=state.x, y=state.y, vx=state.vx, vy=state.vy, heading=state.heading,
                     age=state.fix_age, goal=goal, roll=controls.roll, pitch=controls.pitch,
                     yaw=controls.yaw)
        self.position.sent(controls, now)
        return controls

    def _overdue(self, state, goal, now):
        if now - self._leg_began > LEG_LIMIT:
            return "took too long"
        unseen = now - self._nav_seen
        if unseen < NO_TAG:
            return None
        if self._there is not None and unseen > OVERDUE_AT_END:
            return "expected tag not found"
        way = self._way
        ahead = [y for y in self._ys if way * (y - self._nav_y) > IN_VIEW]
        if ahead and way * (state.y - min(ahead, key=lambda y: way * y)) > OVERDUE:
            return "expected tag not found"
        return None

    # -- the take off/land button --
    def watch(self, video_age, reply_age, send_gap, now):
        """Notice a link drop in flight. The drone lands itself when it stops hearing us."""
        lost = ("video" if video_age > LOST_VIDEO else "replies" if reply_age > LOST_REPLIES
                else "sending" if send_gap > LOST_SENDING else None)
        if lost:
            self.cancel(f"link lost ({lost})", now)
            if not self.may_have_landed:
                self.log("link lost", what=lost)
            self.may_have_landed = True

    def may_press(self, now):
        """Ask before every take off/land press. After a link drop, only a second press counts."""
        self.cancel("pilot", now)
        if self.may_have_landed and now - self._warned > CONFIRM:
            self._warned = now
            self.log("press held back")
            return False
        self.may_have_landed, self._warned = False, float("-inf")
        return True
