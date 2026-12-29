"""Fly the sparse-tag stages many times in the simulator's light wind, to see how often they finish.

    python scripts/stage_trials.py                  # every stage, 100 flights each
    python scripts/stage_trials.py --check runs/2026-12-28-140412

--check starts stage 1 where each real attempt started and compares how long it lasted. If the
simulator lasts much longer than the real drone did, its other results are too hopeful. Only use
runs of code since 69e69f0: before it, wrong positions ended many stages early.

Each flight draws its own gusts, stick response, leaning, delay, starting place and speed, and turning.
No pilot takes over. Even so, expect the real drone to do worse.
"""
import argparse
import json
import math
import statistics
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
from pathlib import Path

import numpy as np

from m20_fly.course import STAGES
from m20_sim.conditions import LIGHT_WIND, Weather
from m20_sim.sim import REAL
from m20_sim.trial import Flight

UNREAD = 0.15           # of whole tags in view were not read in run 2026-12-28-140412
DELAY = 0.1, 0.2        # seconds from the sticks to what the video shows
ACCELERATION = 0.65, 0.9    # m/s2 at 30 stick units
BUILD_UP = 0.6, 1.4     # seconds
TILT = 3.5, 6.0         # degrees at 30
OWN_LIMITS = "no tag in view", "too far off the line"


def fly(seed, number, conditions, start=None, wind=0.0):
    """Fly one stage. Return (seconds, why it ended or "",
    metres from the start, speed that stage 2 measured / true speed or None)."""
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
    for _ in range(100):        # the pilot presses the key until it is accepted
        f.run(0.1)
        if f.c.start(number, f.now):
            break
    else:
        return 0.0, "not started: " + f.c.note.split(": ", 1)[-1], 0.0, None
    began, x, y = f.now, f.m.x, f.m.y
    f.run(300)
    end = next(kw for name, kw in reversed(f.events) if name == "stage end")
    got = next((kw["speed"] / speed for name, kw in f.events if name == "measured"), None)
    return f.now - began, "" if end["done"] else end["why"], math.hypot(f.m.x - x, f.m.y - y), got


def attempts(folder):
    """Yield (start, seconds, why) for the real stage 1 attempts that the software's limits ended."""
    fix = start = None
    for line in (Path(folder) / "events.jsonl").read_text().splitlines():
        e = json.loads(line)
        if e["event"] == "fix":
            fix = tuple(e[k] for k in ("x", "y", "z", "heading"))
        elif e["event"] == "stage":
            start = fix if e["stage"] == 1 else None
        elif e["event"] == "stage end" and start and e["why"] in OWN_LIMITS:
            yield start, e["seconds"], e["why"]


def check(pool, folders, flights, conditions):
    below, real_all, sim_all = [], [], []
    print("Stage 1 from the real starting places. Seconds until it ended:")
    for folder in folders:
        for start, real, why in attempts(folder):
            got = list(pool.map(partial(fly, number=1, conditions=conditions, start=start, wind=o.wind), range(flights)))
            sim = [s for s, w, *_ in got if not w.startswith("not started")]
            if not sim:
                print(f"  {Path(folder).name}  real {real:5.1f}  never started in the simulator")
                continue
            below.append(sum(s < real for s in sim) / len(sim))
            real_all.append(real)
            sim_all += sim
            low, mid, high = np.quantile(sim, (0.1, 0.5, 0.9))
            print(f"  {Path(folder).name}  x {start[0]:+.2f} y {start[1]:+.2f}  real {real:5.1f} ({why})"
                  f"   simulated {mid:4.1f}, mostly {low:.1f} to {high:.1f}")
    if real_all:
        print(f"{len(real_all)} attempts: median {statistics.median(real_all):.1f} s real, "
              f"{statistics.median(sim_all):.1f} s simulated. On average the real one outlasted "
              f"{statistics.mean(below):.0%} of the simulated ones; about 50% means they agree.")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--stages", type=int, nargs="+", choices=list(STAGES), default=list(STAGES))
    a.add_argument("--flights", type=int, default=100, help="for each stage or real attempt")
    a.add_argument("--jobs", type=int, default=4)
    a.add_argument("--gusts", type=float, default=LIGHT_WIND.gusts, help="m/s, 1 sigma")
    a.add_argument("--wind", type=float, default=0.2,
                   help="m/s towards the far end, as on 2026-12-29; negative for the other way")
    a.add_argument("--check", nargs="+", metavar="RUN", help="compare stage 1 with these real runs")
    o = a.parse_args()
    conditions = replace(LIGHT_WIND, gusts=o.gusts, frame_loss=UNREAD)
    with ProcessPoolExecutor(o.jobs) as pool:
        if o.check:
            check(pool, o.check, o.flights, conditions)
            return
        for number in o.stages:
            got = list(pool.map(partial(fly, number=number, conditions=conditions, wind=o.wind), range(o.flights)))
            why = Counter(w for _, w, *_ in got if w)
            print(f"stage {number} {STAGES[number].name:22} finished {o.flights - sum(why.values()):3} of {o.flights}"
                  f"   median {statistics.median(s for s, *_ in got):5.1f} s   "
                  + ", ".join(f"{w} {n}" for w, n in why.most_common()), flush=True)
            if ratios := [r for *_, r in got if r is not None]:
                print("        measured / true speed: 10% below {:.2f}, half below {:.2f}, 90% below {:.2f}".format(
                    *np.quantile(ratios, (0.1, 0.5, 0.9))))


if __name__ == "__main__":
    main()
