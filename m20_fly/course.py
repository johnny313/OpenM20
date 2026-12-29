"""The sparse-tag test: one flight over a strip of tags, using fewer of them each time.

    python -m m20_fly.cli course

A person takes off, lines up and lands. A number key starts a stage, in which the code
flies. The strip never changes; hiding tags from the steering imitates wider gaps. All
tags still count for the safety limits. When anything is wrong the stage ends with the
sticks centred and the pilot takes over: this code never presses take off/land.

`Course` has no network or screen code. See cli.course for the loop around it.
"""
import math
from collections import deque
from dataclasses import dataclass, replace

import cv2
import numpy as np

from m20_sim.protocol import CENTER

from .control import wrap
from .flow import Flow
from .steer import Steering, measure
from .tags import Grid, TagLocator
from .types import Controls, Frame

STRIP = Grid(columns=1, rows=8, spacing=0.75, first=16)     # 5.25 m; tag 16 at the far end

HEIGHTS = 2.0, 4.0      # metres
START_ABOVE = 2.5       # metres. On 2026-12-29 four stages started below 2.4 m and soon sank to 2.0
ASIDE = 0.8             # metres off the line; 3 m up, the tags leave the picture at 0.9
NO_VIDEO = 1.0          # seconds
NO_TAG = 1.5            # seconds without any tag, hidden or not
NO_TAG_TRACKED = 4.0    # the same while the ground is being tracked. On 2026-12-28 tracking alone was
                        # then typically 0.15 to 0.2 m out in daylight, and at times 0.4 to 0.8 m
SHARP = 100             # least sharpness to start a stage. Daylight flights of 2026-12-28 had 200 to
SHARP_OVER = 13         # 1000 (median of this many pictures), the one at dusk 5 to 50
LEVEL = math.radians(1) # how far to believe a tilt seen in a tag. The drone leans more than this, but
                        # small tags show mostly noise: at 3 degrees, positions of the 2026-12-29 flights
                        # jumped 4 to 7 times as far. steer.LEAN takes care of the real leaning
OUT_OF_PLACE = 3        # pictures in which two tags don't match the layout, before we say so
FRESH = 0.5             # seconds for which a tag counts as in view
PAGE = 0.14, 0.15, 0.19     # metres a printed page reaches beside, above and below its tag's
                            # centre, with a margin
OVERDUE = 1.0           # metres past the place where a tag should have shown up
OVERDUE_AT_END = 3.0    # seconds without a tag after reaching the end of a leg
IN_VIEW = 0.4           # metres before a row at which it comes into view, 3 m up
NEAR = 0.4              # metres from the target that count as there
LEG_LIMIT = 60.0        # seconds

# Stages 4 to 7 first line up by themselves, with every tag, before any is hidden.
START_ASIDE = 0.9       # metres off the line from which it may start; the tags leave the picture there
ASIDE_LINING_UP = 1.1   # the limit in place of ASIDE meanwhile
START_TURN = math.radians(45)
STEADY = 0.35, 0.3, math.radians(10)    # metres, m/s and heading. In the two holds of the 2026-12-29 14:19
STEADY_FOR = 1.0        # flight the drone kept within the first two for this long after about 3 seconds,
                        # but never within 0.25 m and 0.15 m/s for 2 seconds
LINE_UP_LIMIT = 30.0    # seconds
INWARDS = 0.2           # metres past the first tag to wait at. Drifting back from there keeps it in view, and
                        # drifting on brings up the next. Halfway, below 3 m, neither may fit in the picture
GOOD_FIT = 3.0          # see steer.measure

# (pitch, seconds). The first two pushes are quick, before wind can carry the drone off the strip.
PUSHES = ((0, 0.2), (20, 1.2), (0, 0.3), (-20, 1.2), (0, 1), (30, 1.5), (0, 1), (-30, 1.5), (0, 1))
ENOUGH_PUSHES = 3.2     # seconds: both directions done once
# How the real drone answers the sticks. Its speed and lag vary between flights, but their ratio, the
# acceleration, hardly does. In simulation these values held drones of 0.3 to 1.4 m/s at 30 best.
RESPONSE = dict(speed=0.6 / 30, lag=0.75, delay=0.15)
LIMIT = 45              # stick units, as the arrow keys use, to have some left against wind
AHEAD = 0.8             # metres along the line to aim for. The controller shares one top speed between
                        # all directions, so a far goal would leave little for getting back to the line
GENTLE = 15             # the same in stage 2, beside its pushes
TOO_LIVELY = 2.0 / 30   # m/s2 per stick unit; the real drone has 0.02 to 0.03. If stage 2 finds more
                        # than this, it isn't the drone we know. Stage 2 can be wrong, so repeat it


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
    5: Stage("strip, 1.5 m gaps", "fly", 1.5),
    6: Stage("strip, 3.0 m gaps", "fly", 3.0),
    7: Stage("strip, ends only", "fly", 5.25),
}
HOVER, HOLD, SETTLE = 20.0, 20.0, 3.0       # seconds


def sharpness(image):
    """How much detail a picture holds. Blur from moving in poor light lowers it."""
    return cv2.Laplacian(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), cv2.CV_32F).var()


class Course:
    def __init__(self, log=lambda name, **fields: None, grid=STRIP, locator=None,
                 steering=Steering, flow=Flow, sharpness=sharpness):
        self.log, self.grid = log, grid
        self.locator = locator or TagLocator(grid, level=LEVEL)
        self._new_steering, self._new_flow = steering, flow
        self._sharpness, self._sharp = sharpness, deque(maxlen=SHARP_OVER)
        self.stage, self.note = None, "press 1 to 7 to start a stage"
        self._lining_up = False
        self._too_lively = False      # stage 2 found a drone much livelier than the one we know
        self.fix, self._fix_seen = None, float("-inf")
        self._seen, self._aside, self._wrong = {}, 0, {}

    # -- stages --
    def rows(self, gap):
        """Rows the steering may use, from the start of the strip to the far end."""
        return list(range(self.grid.rows - 1, -1, -(round(gap / self.grid.spacing) or 1)))

    def row_y(self, row):
        return self.grid.centre(self.grid.first + row * self.grid.columns)[1]

    def _allowed(self, seen):
        return {i: c for i, c in seen.items() if self.grid.row(i) in self._rows}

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
        self._lining_up = stage.kind == "fly"
        if self._lining_up:
            self._rows, self._steady, self._on_line = self.rows(0), None, False
        self.note = f"stage {number}: {'lining up' if self._lining_up else stage.name}"
        self.log("stage", stage=number, title=stage.name, rows=self.rows(stage.gap))
        self._sent, self._fixes, self._motions = [], [], []
        self._aside = 0
        self.flow, self._moved = self._new_flow(), float("-inf")
        if stage.kind != "still":
            # `blind` does without ground tracking and steers nothing: it shows what tracking adds.
            limit = GENTLE if stage.kind == "push" else LIMIT
            self.steering, self.blind = (self._new_steering(**RESPONSE, limit=limit) for _ in range(2))
        if stage.kind in ("hold", "fly"):
            near, far = self._ys[0], self._ys[-1]
            self._legs = [0.0] if stage.kind == "hold" else [far, near]
            self._from_y = min(max(self.fix.y, self._home), far)
            self._start_leg(now)
            self._nav_seen, self._nav_y = now, self.fix.y
        return True

    @property
    def _home(self):
        """Where the test begins: just inside the first tag."""
        return self._ys[0] + INWARDS

    @property
    def _aside_limit(self):
        return ASIDE_LINING_UP if self._lining_up else ASIDE

    def _not_ready(self, stage, now):
        f = self.fix
        if self.stage:
            return "another stage is running"
        if self.misplaced:
            return self.misplaced
        if f is None or now - self._fix_seen > FRESH:
            return "no tag in view"
        if np.median(self._sharp) < SHARP:
            return "pictures too blurred, it needs more light"
        if not HEIGHTS[0] < f.z < HEIGHTS[1]:
            return f"height {f.z:.1f} m, needs {HEIGHTS[0]:.0f} to {HEIGHTS[1]:.0f}"
        if f.z < START_ABOVE:
            return f"height {f.z:.1f} m, climb to about 3"
        if stage.kind == "still":
            return None
        flies = stage.kind == "fly"         # these line up by themselves
        if abs(f.heading) > (START_TURN if flies else math.radians(20)):
            return "turn to face along the strip"
        if abs(f.x) > (START_ASIDE if flies else 0.8 * ASIDE):
            return "too far to the side"
        if stage.kind == "push":
            return None
        if self._too_lively:
            return "stage 2 found the drone much livelier than expected. Repeat stage 2, or land"
        return None

    def cancel(self, why, now):
        """End the stage early. The sticks are the pilot's again."""
        if self.stage:
            self._end(why, now)

    def _end(self, why, now, done=False):
        stage, self.stage, self._lining_up = self.stage, None, False
        self.log("stage end", stage=self.number, done=done, why=why, seconds=round(now - self._began, 2))
        self.note = f"stage {self.number} {'done' if done else 'STOPPED: ' + why}. You have control"
        if stage.kind == "push" and now - self._began > ENOUGH_PUSHES:
            self._measure()

    def _measure(self):
        got = measure(self._sent, self._fixes, self._motions, RESPONSE["lag"])
        if got is None:
            self.note += ". Speed not measured"
            return
        speed, lag, delay, drift, misfit = got
        good = misfit < GOOD_FIT
        self._too_lively = good and speed / lag > TOO_LIVELY
        self.log("measured", speed=speed, lag=lag, delay=delay, drift=drift, misfit=misfit, usable=good)
        self.note += (f". {speed * 30:.2f} m/s at 30, drift {math.hypot(*drift):.2f} m/s"
                      f"{': MUCH LIVELIER THAN EXPECTED, repeat stage 2 or land' if self._too_lively else ''}"
                      f"{'' if good else ' (unsure)'}")

    # -- what the camera sees --
    @property
    def misplaced(self):
        """What is wrong with the way the tags lie, or "". Clears once the pair is seen in place."""
        for (a, b), times in self._wrong.items():
            if times >= OUT_OF_PLACE:
                return f"tags {a} and {b} are out of order or not flat"
        return ""

    def _check_layout(self, seen):
        before = self.misplaced
        for pair, wrong in self.locator.misplaced(seen).items():
            self._wrong[pair] = self._wrong.get(pair, 0) + 1 if wrong else 0
        if self.misplaced and self.misplaced != before:
            self.log("tags misplaced", why=self.misplaced)

    def see(self, seen, captured, now, image):
        """Take a new picture and the tags found in it, {ID: corners}."""
        self._seen = seen
        self._sharp.append(self._sharpness(image))
        self._check_layout(seen)
        fix = self.locator.solve(seen, captured)
        if fix and self.stage and self.stage.kind != "still":
            fix = self.steering.level_fix(fix)
        if fix:
            self.fix, self._fix_seen = fix, now
            self._aside = self._aside + 1 if abs(fix.x) > self._aside_limit else 0
        if not self.stage:
            return
        if fix:
            self._fixes.append(fix)
        if self.stage.kind == "still":
            return
        allowed = self._allowed(seen)       # hidden tags must not help from here on
        self._track(Frame(image, captured, now), seen)
        nav = fix if len(allowed) == len(seen) else self.locator.solve(allowed, captured)
        if nav:
            nav = nav if nav is fix else self.steering.level_fix(nav)
            before = self.steering.state(now)
            if before and before.fix_age > FRESH and not self._lining_up:
                blind = self.blind.state(now)
                self.log("found", after=before.fix_age, dx=nav.x - before.x, dy=nav.y - before.y,
                         turned=wrap(nav.heading - before.heading),
                         blind_dx=nav.x - blind.x, blind_dy=nav.y - blind.y)
            self.steering.fix(nav, now)
            self.blind.fix(nav, now)
            self._nav_seen, self._nav_y = now, nav.y

    def _track(self, frame, seen):
        """Follow the ground, but never the pages of hidden tags."""
        hidden = [i for i in self.grid.ids if self.grid.row(i) not in self._rows]
        outlines = []
        if hidden:
            # Hidden tags may be cut off or blurred, so work out where they are from the rest.
            ground = [self.grid.corners(i)[:, :2] for i in seen]
            place = cv2.findHomography(np.concatenate(ground), np.concatenate(
                list(seen.values())).astype(float))[0] if seen else None
            if place is None:
                self.flow = self._new_flow()        # can't hide them, so don't look
                return
            side, above, below = PAGE
            for i in hidden:
                x, y = self.grid.centre(i)
                page = np.array([[(x - side, y + above), (x + side, y + above),
                                  (x + side, y - below), (x - side, y - below)]])
                outlines.append(cv2.perspectiveTransform(page, place)[0])
        motion = self.flow.update(frame, outlines)
        if motion:
            motion = self.steering.level_motion(motion)
            self._motions.append(motion)
            self._moved = frame.arrived
            self.steering.motion(motion)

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
        if self.misplaced:
            return self.misplaced
        unseen = now - max(self._fix_seen, self._began)
        if unseen > (NO_TAG_TRACKED if now - self._moved < FRESH else NO_TAG):
            return "no tag in view"
        if unseen > FRESH and self.stage.kind != "still":
            state = self.steering.state(now)
            if state and abs(state.x) > self._aside_limit:
                return "too far off the line"
        if not HEIGHTS[0] < self.fix.z < HEIGHTS[1]:
            return f"height {self.fix.z:.1f} m"
        if self._aside >= 3:        # pictures in a row: one position alone can be 0.3 m out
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
                break
            left -= seconds
        else:
            self._end("", now, done=True)
            return Controls()
        # Push along the strip, and meanwhile keep to its line and heading.
        state, controls = self.steering.state(now), Controls(pitch=CENTER + stick)
        if state:
            keep = self.steering.controls(state, (0.0, state.y, 0.0))
            controls = replace(controls, roll=keep.roll, yaw=keep.yaw)
            self._log_nav(state, state.y, controls)
        self.steering.sent(controls, now)
        self.blind.sent(controls, now)
        return controls

    def _log_nav(self, state, goal, controls):
        self.log("nav", x=state.x, y=state.y, vx=state.vx, vy=state.vy, heading=state.heading,
                 age=state.fix_age, goal=goal, roll=controls.roll, pitch=controls.pitch,
                 yaw=controls.yaw)

    def _hold(self, now):
        return self._go(now, HOLD)

    def _fly(self, now):
        return self._line_up(now) if self._lining_up else self._go(now, SETTLE)

    def _line_up(self, now):
        """Get onto the line, then to the start of the strip, and hide tags only once it is steady."""
        state, controls = self.steering.state(now), Controls()
        if now - self._began > LINE_UP_LIMIT:
            self._end("could not line up", now)
            return controls
        if state:
            near, slow, straight = STEADY
            self._on_line |= abs(state.x) < near and abs(state.heading) < 2 * straight
            goal = self._home if self._on_line else self._from_y
            steady = (self._on_line and state.fix_age < FRESH and abs(state.heading) < straight
                      and math.hypot(state.x, state.y - goal) < near
                      and math.hypot(state.vx, state.vy) < slow)
            if not steady:
                self._steady = None
            elif self._steady is None:
                self._steady = now
            elif (now - self._steady > STEADY_FOR
                  and any(self.grid.row(i) == self.rows(0)[0] for i in self._seen)):
                self._lined_up(state, now)
                return self._go(now, SETTLE)
            aim = state.y + max(-AHEAD, min(AHEAD, goal - state.y))
            controls = self.steering.controls(state, (0.0, aim, 0.0))
            self._log_nav(state, goal, controls)
        self.steering.sent(controls, now)
        self.blind.sent(controls, now)
        return controls

    def _lined_up(self, state, now):
        """Hide the tags and begin the test."""
        self._lining_up, self._rows = False, self.rows(self.stage.gap)
        self.flow = self._new_flow()        # it may have been following pages that are now hidden
        self._aside, self._nav_seen, self._nav_y = 0, now, state.y
        self._start_leg(now)
        self.note = f"stage {self.number}: go, {self.stage.name}"
        self.log("lined up", seconds=round(now - self._began, 2), x=state.x, y=state.y, rows=self._rows)

    def _start_leg(self, now):
        self._leg_began, self._there = now, None
        self._way = 1 if self._legs[0] > self.fix.y else -1

    def _go(self, now, stay):
        state = self.steering.state(now)
        if state is None:
            controls = Controls()
        else:
            goal = self._legs[0]
            if self._there is None and (state.fix_age < FRESH
                                          and math.hypot(state.x, state.y - goal) < NEAR):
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
            if self.stage.kind == "fly" and self._there is None and state.fix_age > FRESH:
                aim += self._way * (OVERDUE + NEAR)     # fly on until the tag shows up
            aim = state.y + max(-AHEAD, min(AHEAD, aim - state.y))
            controls = self.steering.controls(state, (0.0, aim, 0.0))
            self._log_nav(state, goal, controls)
        self.steering.sent(controls, now)
        self.blind.sent(controls, now)
        return controls

    def _overdue(self, state, goal, now):
        if now - self._leg_began > LEG_LIMIT:
            return "took too long"
        if self.stage.kind == "hold":
            return None                 # it may use every tag, so _unsafe judges that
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
