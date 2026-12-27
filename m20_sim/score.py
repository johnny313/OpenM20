"""Compare a flight's estimated position with the simulator's true one.

    python -m m20_sim.score TRUTH.jsonl runs/<time>/events.jsonl

TRUTH.jsonl comes from the simulator's --truth, events.jsonl from `cli.py fly`.
"""
import bisect
import json
import math
import sys
from pathlib import Path


def read(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.endswith("}")]


def errors(truth, estimates):
    """Return [(time, metres off, radians off)] for the estimates made in the air."""
    times, out = [t["time"] for t in truth], []
    for e in estimates:
        i = bisect.bisect_left(times, e["time"])
        if not 0 < i < len(truth) or truth[i]["mode"] not in ("takeoff", "flying"):
            continue
        t = truth[i] if times[i] - e["time"] < e["time"] - times[i - 1] else truth[i - 1]
        out.append((e["time"], math.dist((e["x"], e["y"], e["z"]), (t["x"], t["y"], t["z"])),
                    abs(math.remainder(e["heading"] - t["heading"], math.tau))))
    return out


def score(truth, estimates):
    """Return a dict of the errors in metres and degrees, or None without estimates."""
    found = errors(truth, estimates)
    if not found:
        return None
    off, turned = sorted(e for _, e, _ in found), sorted(h for *_, h in found)
    at = lambda values, part: values[min(len(values) - 1, int(part * len(values)))]
    return {"count": len(found), "median": at(off, 0.5), "p95": at(off, 0.95), "worst": off[-1],
            "heading_p95": math.degrees(at(turned, 0.95))}


def main():
    truth, events = map(read, sys.argv[1:3])
    # Judge what the controller used: positions with a recent fix.
    s = score(truth, [e for e in events if e["event"] == "state" and e["fix_age"] < 0.5])
    if s is None:
        print("No estimates to compare.")
        return 1
    print(f"{s['count']} estimates: median {s['median'] * 100:.0f} cm, 95% within {s['p95'] * 100:.0f} cm, "
          f"worst {s['worst'] * 100:.0f} cm; heading 95% within {s['heading_p95']:.1f} deg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
