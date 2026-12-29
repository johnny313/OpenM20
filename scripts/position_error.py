"""The standard measure of navigation: how far out the position is while the tags are hidden.

    python scripts/position_error.py                    # every recorded flight listed in the table
    python scripts/position_error.py runs/<time>        # a new flight
    python scripts/position_error.py --save             # and write the results to results/position-error.csv

Replays real flights through today's code. During each stage the steering may use the tags for 3 s,
then none for 4 s, over and over. From 0.5 s after they are hidden, its position is compared with the one
that the hidden tags give. The same recordings give the same test, whatever the code, so:

    replayed    compares versions of the code. Lower is better; it can't show how the drone would have flown
    as flown    compares flights: the same error in the flight itself, by the code that flew it, from stages 5 to 7

Stages done and tried leave out stages 1 and 2 and attempts ended by the pilot, the height, the video or the link.

The position it compares with is worked out by fixed settings (REF_...), so that tuning the code doesn't move
the goal. It has errors of its own, and changes to finding tags do affect it. Don't change those settings, the
timing or the choice of pictures without starting a new table.
"""
import argparse
import csv
import json
import math
import struct
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import stage_trials

from m20_fly import course
from m20_fly.replay import Replay
from m20_fly.tags import TagLocator
from m20_sim.protocol import CENTER

ROOT = Path(__file__).resolve().parent.parent
TABLE = ROOT / "results/position-error.csv"
SHOWN, HIDDEN, SETTLE = 3.0, 4.0, 0.5       # seconds
SHORTEST = 4.0          # seconds; shorter stages hide too little
REF_LEVEL = math.radians(1)
REF_LEAN, REF_LEAN_TIME, REF_DELAY = 0.0024, 0.1, 0.15      # radians per stick unit, s, s: 2026-12-29
FIELDS = ("code", "code_date", "flight", "flown_with", "stages_done", "stages_tried", "as_flown_m",
          "checks", "replayed_m", "replayed_90_m", "tags_read")


def stages(folder):
    """[(start, end)] of the flight's longer stages, in seconds since the first packet."""
    with open(folder / "packets.pcap", "rb") as f:
        seconds, micros = struct.unpack("<II", f.read(32)[24:])
    first, out, began = seconds + micros / 1e6, [], None
    for line in (folder / "events.jsonl").read_text().splitlines():
        if not line.endswith("}"):
            continue                # cut short, for example by a crash
        e = json.loads(line)
        if e["event"] == "stage":
            began = e["time"] - first
        elif e["event"] == "stage end" and began is not None:
            if e["seconds"] > SHORTEST:
                out.append((began, e["time"] - first))
            began = None
    return out


def load(folder):
    """[(sticks, pictures)] of each stage: [(time, Controls)] and [(time, JPEG, time taken)]."""
    spans = [(*span, [], []) for span in stages(folder)]
    for when, kind, value in Replay(folder / "packets.pcap").events():
        for start, end, sticks, pictures in spans:
            if start - 1 <= when <= end + 0.5:
                if kind == "controls":
                    sticks.append((when, value))
                elif kind == "jpeg":
                    pictures.append((when, *value))
    return [(sticks, pictures) for *_, sticks, pictures in spans]


def leaning(sticks):
    """[(time, lean forward, lean right)] in radians, that the sticks had caused by then."""
    out, lean, last = [], np.zeros(2), None
    for when, c in sticks:
        if last:
            lean = last[1] + (lean - last[1]) * math.exp((last[0] - when) / REF_LEAN_TIME)
        last = when, np.array([c.pitch - CENTER, c.roll - CENTER], float)
        out.append((when, *(lean * REF_LEAN)))
    return np.array(out).reshape(-1, 3)


def replay(stage):
    """Return (errors in metres, pictures, pictures with a tag) for one stage."""
    cv2.setNumThreads(1)
    sticks, pictures = stage
    c, reference = course.Course(), TagLocator(course.STRIP, level=REF_LEVEL)
    c._not_ready = lambda *_: None      # the recorded flight decides what happens, not the course
    lean, errors, read, total, next_, began, hiding, last = leaning(sticks), [], 0, 0, 0, None, False, -math.inf
    for arrived, jpeg, taken in pictures:
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None or taken <= last:
            continue
        last, total, seen = taken, total + 1, c.locator.detect(image)
        read += bool(seen)
        if began is None:
            c.see(seen, taken, arrived, image)
            if not c.fix:
                continue
            c.start(7, arrived)
            c._lining_up, c._rows, began = False, c.rows(0), taken
        while next_ < len(sticks) and sticks[next_][0] <= arrived:
            for steering in c.steering, c.blind:
                steering.sent(sticks[next_][1], sticks[next_][0])
            next_ += 1
        phase = (taken - began) % (SHOWN + HIDDEN)
        if hiding != (phase >= SHOWN):
            hiding = not hiding
            c._rows, c.flow = [] if hiding else c.rows(0), c._new_flow()
        c.see(seen, taken, arrived, image)
        fix = reference.solve(seen, taken) if phase > SHOWN + SETTLE else None
        state = c.steering.state(taken) if fix else None
        if state:
            forward, right = (fix.z * np.interp(taken - REF_DELAY, lean[:, 0], lean[:, i]) for i in (1, 2))
            s, k = math.sin(fix.heading), math.cos(fix.heading)
            errors.append(math.hypot(state.x - fix.x - forward * s - right * k,
                                     state.y - fix.y - forward * k + right * s))
    return errors, total, read


def git(*command):
    return subprocess.run(["git", "-C", str(Path(course.__file__).parent), *command],
                          capture_output=True, text=True, check=True).stdout.strip()


def row(flight, results, tries=(), flown_with=""):
    errors = [e for r in results for e in r[0]]
    flown = [h for t in tries for h in t.hidden]
    number = lambda values, part: f"{np.quantile(values, part):.3f}" if len(values) else ""
    return dict(flight=flight, flown_with=flown_with, stages_done=sum(not t.why for t in tries), stages_tried=len(tries),
                as_flown_m=number(flown, 0.5), checks=len(errors), replayed_m=number(errors, 0.5),
                replayed_90_m=number(errors, 0.9),
                tags_read=f"{sum(r[2] for r in results) / max(1, sum(r[1] for r in results)):.2f}")


def flown_with(folder):
    notes = folder / "notes.md"
    return next((line.split(":", 1)[1].strip() for line in notes.read_text().splitlines()
                 if line.startswith("- Code:")), "") if notes.exists() else ""


def save(path, rows):
    """Add the rows. Results of the same code for the same flight are replaced."""
    old = []
    if path.exists():
        with open(path, newline="") as f:
            old = list(csv.DictReader(f))
    new = {(r["code"], r["flight"]) for r in rows}
    rows = [r for r in old if (r["code"], r["flight"]) not in new] + rows
    path.parent.mkdir(exist_ok=True)
    with open(path, "w", newline="") as f:
        out = csv.DictWriter(f, FIELDS, lineterminator="\n")
        out.writeheader()
        out.writerows(sorted(rows, key=lambda r: (r["code_date"], r["code"], r["flight"])))


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("runs", nargs="*", type=Path, help="folders in runs/; default: the flights already in the table")
    a.add_argument("--save", action="store_true", help="write to the table")
    a.add_argument("--table", type=Path, default=TABLE)
    a.add_argument("--jobs", type=int, default=4)
    o = a.parse_args()
    if not o.runs and o.table.exists():
        with open(o.table, newline="") as f:
            o.runs = [ROOT / "runs" / name for name in sorted({r["flight"] for r in csv.DictReader(f)})]
    if not o.runs:
        a.error("name the flights to replay, such as runs/2026-12-29-141900")
    if missing := [str(r) for r in o.runs if not (r / "packets.pcap").exists()]:
        a.error(f"no recording in {', '.join(missing)}")
    code = git("rev-parse", "--short=7", "HEAD") + ("-dirty" if git("status", "--porcelain", ".") else "")
    date, rows = git("log", "-1", "--format=%cI"), []
    print(f"Code {code}. Position error while the tags are hidden:")
    print(f"{'flight':20} {'replayed':>9} {'90% within':>11} {'checks':>7} {'as flown':>9} {'stages done':>12} {'tags read':>10}")
    with ProcessPoolExecutor(o.jobs) as pool:
        for folder in o.runs:
            r = row(folder.resolve().name, list(pool.map(replay, load(folder))),
                    [t for t in stage_trials.attempts(folder) if t.stage > 2], flown_with(folder))
            rows.append(dict(r, code=code, code_date=date))
            print(f"{r['flight']:20} {r['replayed_m'] or '-':>7} m {r['replayed_90_m'] or '-':>9} m {r['checks']:7} "
                  f"{r['as_flown_m'] or '-':>7} m {r['stages_done']:5} of {r['stages_tried']:3} {float(r['tags_read']):10.0%}", flush=True)
    if o.save:
        if code.endswith("-dirty"):
            a.error("not saved: commit the changes in m20_fly first, so that the table names code that exists")
        save(o.table, rows)
        print(f"Saved to {o.table}")


if __name__ == "__main__":
    main()
