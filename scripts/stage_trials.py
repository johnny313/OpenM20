"""Fly the sparse-tag stages many times in the simulator's wind, to see how often they finish.

    python scripts/stage_trials.py                  # every stage, 50 flights each, at two wind levels
    python scripts/stage_trials.py --check runs/2026-12-29-141900

--check starts each stage where each real attempt started and compares how it went. It flies today's
code, not the code that made the real flight. If the simulator does much better than the real drone
did, its other results are too hopeful. For stage 1 it compares how long an attempt lasted; only use
runs of code since 69e69f0 for that: before it, wrong positions ended many stages early.

The core measure is "hidden error": how far the steering's position is out when it has had no tag for
0.5 s. The simulator knows the true position. In a real flight, the tags hidden from the steering
give it, so there it comes only from stages 5 to 7 and includes the error of those tags.

Each flight draws its own gusts, stick response, leaning, delay, starting place and speed, and turning.
No pilot takes over. Even so, expect the real drone to do worse.
"""
import argparse
import json
import math
import statistics
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field, replace
from functools import partial
from pathlib import Path

import numpy as np

from m20_fly.course import FRESH, STAGES
from m20_sim.conditions import LIGHT_WIND, Weather
from m20_sim.sim import REAL
from m20_sim.trial import Flight

UNREAD = 0.15           # of whole tags in view were not read in run 2026-12-28-140412
DELAY = 0.1, 0.2        # seconds from the sticks to what the video shows
ACCELERATION = 0.65, 0.9    # m/s2 at 30 stick units
BUILD_UP = 0.6, 1.4     # seconds
TILT = 3.5, 6.0         # degrees at 30
GUSTS = 0.45, 0.6       # m/s, 1 sigma. On 2026-12-29 14:19 the drone strayed and sped as at 0.45, but finished as
                        # seldom as at 0.6, so neither is right by itself. See results/2026-12-29-review.md
OWN_LIMITS = "no tag in view", "too far off the line"
# Real attempts that ended like this say nothing about the steering: the simulator has no such trouble.
OTHER_ENDS = "pilot", "height", "link lost", "no video", "tags "
SAME_TIME = 0.1         # seconds between a position from all tags and the steering's own


@dataclass
class Attempt:
    """One stage, simulated or real."""
    stage: int
    start: tuple            # x, y, z, heading
    seconds: float = 0.0
    why: str = ""           # why it ended early, or ""
    aside: float = None     # metres off the line, root mean square, as the steering believed
    peak: float = None      # m/s, the most, as the steering believed
    hidden: list = field(default_factory=list)      # metres, see above
    ratio: float = None     # speed that stage 2 measured / true speed

    def flown(self, navs):
        """Fill in what the steering's `nav` events show."""
        if navs:
            self.aside = math.sqrt(statistics.fmean(n["x"] ** 2 for n in navs))
            self.peak = max(math.hypot(n["vx"], n["vy"]) for n in navs)


def fly(seed, number, conditions, start=None, wind=0.0):
    """Fly one stage in the simulator. Return its Attempt."""
    rng = np.random.default_rng([seed, number])
    build_up, tilt = rng.uniform(*BUILD_UP), rng.uniform(*TILT)
    speed = rng.uniform(*ACCELERATION) * build_up / 30      # m/s per stick unit
    f = Flight(delay=rng.uniform(*DELAY), seed=seed, weather=Weather(conditions, seed),
               moves=replace(REAL, max_speed=speed * 127, build_up=build_up, tilt=tilt))
    f.m.weather._mean = 0.0, wind   # along the strip
    f.run(3)                    # let the gusts build up
    first = f.c.row_y(f.c.rows(0)[0])
    if start is None:
        start = (rng.normal(0, 0.25), (first if number >= 5 else 0.0) + rng.normal(0, 0.2), 3.0,
                 math.radians(rng.normal(0, 3)))
    f.m.x, f.m.y, f.m.z = start[:3]
    f.m.yaw = math.degrees(start[3])
    f.m.vx, f.m.vy = rng.normal(0, 0.15, 2)     # the pilot has only just let go
    f.pictures.clear()
    out, navs, log = Attempt(number, start), [], f.c.log

    def watch(name, **e):
        log(name, **e)
        if name == "nav":
            navs.append(e)
            if e["age"] > FRESH and not f.c._lining_up:
                x, y, _ = f.track[-max(1, round(f.delay / 0.01))]   # steering works in the video's time
                out.hidden.append(math.hypot(e["x"] - x, e["y"] - y))
    f.c.log = watch
    for _ in range(100):        # the pilot presses the key until it is accepted
        f.run(0.1)
        if f.c.start(number, f.now):
            break
    else:
        out.why = "not started: " + f.c.note.split(": ", 1)[-1]
        return out
    began = f.now
    f.run(300)
    end = next(kw for name, kw in reversed(f.events) if name == "stage end")
    out.seconds, out.why = f.now - began, "" if end["done"] else end["why"]
    out.ratio = next((kw["speed"] / speed for name, kw in f.events if name == "measured"), None)
    out.flown(navs)
    return out


def attempts(folder):
    """Yield an Attempt for each stage of a real flight that finished or met the software's own limits."""
    fix = now = None
    navs = []
    for line in (Path(folder) / "events.jsonl").read_text().splitlines():
        if not line.endswith("}"):
            continue                # cut short, for example by a crash
        e = json.loads(line)
        if e["event"] == "fix":
            fix = tuple(e[k] for k in ("x", "y", "z", "heading"))
            if now and navs and navs[-1]["age"] > FRESH and e["time"] - navs[-1]["time"] < SAME_TIME:
                now.hidden.append(math.hypot(e["x"] - navs[-1]["x"], e["y"] - navs[-1]["y"]))
        elif e["event"] == "stage":
            now, navs = Attempt(e["stage"], fix) if fix else None, []
        elif e["event"] == "lined up":
            navs = [dict(n, age=0.0) for n in navs]         # nothing before this counts as hidden
            if now:
                now.hidden.clear()
        elif e["event"] == "nav":
            navs.append(e)
        elif e["event"] == "stage end" and now:
            if e["done"] or not e["why"].startswith(OTHER_ENDS):
                now.seconds, now.why = e["seconds"], e["why"]
                now.flown(navs)
                yield now
            now = None


def summary(tries):
    """Text with the measures that don't depend on how many attempts there were."""
    middle = lambda values: statistics.median(values) if values else math.nan
    hidden = [h for t in tries for h in t.hidden]
    return (f"off the line {middle([t.aside for t in tries if t.aside is not None]):.2f} m, "
            f"peak {middle([t.peak for t in tries if t.peak is not None]):.2f} m/s, hidden error "
            + (f"{middle(hidden):.2f} m, 90% within {np.quantile(hidden, 0.9):.2f}" if hidden else "not seen"))


def check(pool, folders, flights, conditions, wind):
    """Compare real attempts with simulated ones from the same starting places."""
    real = [(Path(folder).name, a) for folder in folders for a in attempts(folder)]
    below, seconds, sims, expected, compared = [], [], [], 0.0, []
    for name, a in real:
        if a.stage == 2 or a.stage == 1 and a.why not in OWN_LIMITS:
            continue                # stage 2 is over in 9 s whatever happens
        got = list(pool.map(partial(fly, number=a.stage, conditions=conditions, start=a.start, wind=wind),
                            range(flights)))
        got = [s for s in got if not s.why.startswith("not started")]
        head = f"  {name}  stage {a.stage}  x {a.start[0]:+.2f} y {a.start[1]:+.2f}  real {a.seconds:5.1f} s ({a.why or 'done'})"
        if not got:
            print(f"{head}   never started in the simulator", flush=True)
            continue
        low, mid, high = np.quantile([s.seconds for s in got], (0.1, 0.5, 0.9))
        times = f"{mid:4.1f} s, mostly {low:.1f} to {high:.1f}"
        if a.stage == 1:
            below.append(sum(s.seconds < a.seconds for s in got) / len(got))
            seconds.append(a.seconds)
            print(f"{head}   simulated {times}", flush=True)
        else:
            share = sum(not s.why for s in got) / len(got)
            expected += share
            compared.append(a)
            sims += got
            print(f"{head}   simulated {share:4.0%} done, {times}", flush=True)
    if seconds:
        print(f"Stage 1: {len(seconds)} attempts, median {statistics.median(seconds):.1f} s real. On average the real one "
              f"outlasted {statistics.mean(below):.0%} of the simulated ones; about 50% means they agree.")
    if compared:
        print(f"Stages 3 to 7: {sum(not a.why for a in compared)} of {len(compared)} done for real, "
              f"{expected:.1f} expected from the simulator.")
        print(f"  real:      {summary(compared)}")
        print(f"  simulated: {summary(sims)}")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--stages", type=int, nargs="+", choices=list(STAGES), default=list(STAGES))
    a.add_argument("--flights", type=int, default=50, help="for each wind level, and each stage or real attempt")
    a.add_argument("--jobs", type=int, default=4)
    a.add_argument("--gusts", type=float, nargs="+", default=GUSTS, help="m/s, 1 sigma; one or more")
    a.add_argument("--wind", type=float, default=0.2,
                   help="m/s towards the far end, as on 2026-12-29; negative for the other way")
    a.add_argument("--check", nargs="+", metavar="RUN", help="compare with these real runs")
    o = a.parse_args()
    with ProcessPoolExecutor(o.jobs) as pool:
        for gusts in o.gusts:
            print(f"Gusts of {gusts} m/s:")
            conditions = replace(LIGHT_WIND, gusts=gusts, frame_loss=UNREAD)
            if o.check:
                check(pool, o.check, o.flights, conditions, o.wind)
                continue
            for number in o.stages:
                got = list(pool.map(partial(fly, number=number, conditions=conditions, wind=o.wind), range(o.flights)))
                why = Counter(t.why for t in got if t.why)
                print(f"stage {number} {STAGES[number].name:22} finished {o.flights - sum(why.values()):3} of {o.flights}"
                      f"   median {statistics.median(t.seconds for t in got):5.1f} s   "
                      + ", ".join(f"{w} {n}" for w, n in why.most_common()), flush=True)
                if number > 2:
                    print(f"        {summary(got)}")
                if ratios := [t.ratio for t in got if t.ratio is not None]:
                    print("        measured / true speed: 10% below {:.2f}, half below {:.2f}, 90% below {:.2f}".format(
                        *np.quantile(ratios, (0.1, 0.5, 0.9))))


if __name__ == "__main__":
    main()
