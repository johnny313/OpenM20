"""The M2 gate: 20 seeded missions in the simulator, through `cli.py fly`.

    python scripts/m2_gate.py               # all 20, about 5 minutes
    python scripts/m2_gate.py --seeds 3 7
    python scripts/m2_gate.py --judge FOLDER   # judge the logs of earlier runs again

Conditions: 300 ms old video, 10% of pictures and of commands lost, light wind, and the real
flight's video gaps. A run passes if it finishes the mission, or if it lands safely because the
video was gone for over 5 s, as the failsafe table asks. The gate passes if at least 18 of 20 runs
pass, and every run ends safely by the simulator's own account. Leaving the geofence is unsafe,
except by drifting up to 5 m beyond it after the video was lost for good.
"""
import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from m20_fly.mission import CONFIG, LOST, Plan
from m20_fly.replay import Replay
from m20_sim.score import read, score

CLEAR = 5.0         # metres beyond the geofence that must be clear, for landing without video
ROOT = Path(__file__).resolve().parent.parent
CONDITIONS = ["--video-delay", "0.3", "--frame-loss", "0.1", "--command-loss", "0.1",
              "--wind", "0.3", "--gusts", "0.1", "--video-gaps"]


def free_port(kind):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return str(s.getsockname()[1])


def run(seed, folder):
    folder = Path(folder) / f"seed-{seed}"
    folder.mkdir()
    env = {**os.environ, "SDL_VIDEODRIVER": "dummy", "PYTHONPATH": str(ROOT), "PYTHONUNBUFFERED": "1",
           "OPENCV_FOR_THREADS_NUM": "1", "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1"}
    ports = ["--control-port", free_port(socket.SOCK_DGRAM), "--rtsp-port", free_port(socket.SOCK_STREAM)]
    with open(folder / "sim.log", "w") as log:
        sim = subprocess.Popen([sys.executable, "-m", "m20_sim.sim", "--variant", "gl", "--model-id", "101",
                                "--camera", "down", "--no-hud", "--seed", str(seed), "--truth", "truth.jsonl",
                                *CONDITIONS, *ports], cwd=folder, env=env, stdout=log, stderr=log)
        try:
            time.sleep(1.5)
            done = subprocess.run([sys.executable, "-m", "m20_fly.cli", "fly", str(CONFIG), "--unattended",
                                   "--video-delay", "0.3", *ports], cwd=folder, env=env,
                                  capture_output=True, text=True, timeout=400)
            time.sleep(1)
        finally:
            sim.terminate()
            sim.wait(5)
    (folder / "fly.log").write_text(done.stdout + done.stderr)
    (folder / "exit").write_text(str(done.returncode))


def longest_gap(recording, until):
    """The longest time between complete pictures before `until`, in seconds from the first packet."""
    times = [when for when, kind, _ in Replay(recording).events() if kind == "jpeg" and when < until]
    return max((b - a for a, b in zip(times, [*times[1:], until])), default=until)


def judge(seed, folder):
    folder = Path(folder) / f"seed-{seed}"
    log = (folder / "fly.log").read_text()
    code = int((folder / "exit").read_text()) if (folder / "exit").exists() else None
    truth, events = read(folder / "truth.jsonl"), read(next(folder.glob("runs/*/events.jsonl")))
    phases = [e for e in events if e["event"] == "phase"]
    last = next((e for e in phases if e["phase"] == "LANDING"), {"why": "never landed", "time": 0})
    landing, recording = last["why"], next(folder.glob("runs/*/packets.pcap"))
    finished = landing == "mission complete" and phases[-1]["phase"] == "LANDED"
    with open(recording, "rb") as f:
        seconds, micros = struct.unpack("<II", f.read(32)[24:])
    gap = longest_gap(recording, last["time"] - seconds - micros / 1e6)
    blind = landing == "no position or video" and gap > LOST
    lost = last["time"] - gap if blind else float("inf")
    fence = Plan.load().fence
    beyond = lambda t: max(max(low - t[a], t[a] - high) for a, (low, high) in zip("xyz", fence))
    outside = any(beyond(t) > (CLEAR if t["time"] > lost else 0.3) for t in truth)
    sender = next(e for e in events if e["event"] == "sender")
    problems = [text for text, bad in (
        ("still in the air", truth[-1]["mode"] != "ground"),
        ("never flew", all(t["mode"] == "ground" for t in truth)),
        ("CRASHED", "CRASHED" in (folder / "sim.log").read_text()),
        ("left the geofence", outside),
        ("pressed more than twice", sum(e["event"] == "toggle" for e in events) > 2),
        ("vision stopped", "Vision stopped" in log),
        (f"exit code {code}", code not in (0, 2, None))) if bad]
    s = score(truth, [e for e in events if e["event"] == "state" and e["fix_age"] < 0.5]) or {}
    return {"seed": seed, "finished": finished, "landing": landing, "problems": problems, "gap": gap, "beyond": max(map(beyond, truth)),
            "passed": not problems and (finished or blind),
            "p95": s.get("p95", 0), "worst": s.get("worst", 0),
            "seconds": phases[-1]["time"] - phases[0]["time"] if phases else 0,
            "late": sender["late"], "sent": sender["sent"], "slow_sim": truth[-1]["late_steps"]}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--seeds", type=int, nargs="+", default=list(range(20)))
    a.add_argument("--jobs", type=int, default=4, help="runs at a time")
    a.add_argument("--judge", metavar="FOLDER", help="don't fly; judge these logs")
    a.add_argument("--keep", help="folder for the logs")
    o = a.parse_args()
    folder = o.judge or o.keep or tempfile.mkdtemp(prefix="m2-gate-")
    Path(folder).mkdir(parents=True, exist_ok=True)
    results = []
    with ThreadPoolExecutor(o.jobs) as pool:
        def one(seed):
            if not o.judge:
                run(seed, folder)
            return judge(seed, folder)
        for r in pool.map(one, o.seeds):
            results.append(r)
            print(f"seed {r['seed']:2}: {'pass' if r['passed'] else 'FAIL'}  {r['landing']:22} "
                  f"{r['seconds']:3.0f} s  longest gap {r['gap']:4.1f} s  error 95% {r['p95'] * 100:2.0f} cm, worst {r['worst'] * 100:2.0f} cm  "
                  f"late {r['late']}/{r['sent']}, slow sim steps {r['slow_sim']}  "
                  f"{'%.1f m beyond the fence  ' % r['beyond'] if r['beyond'] > 0.3 else ''}{', '.join(r['problems'])}",
                  flush=True)
    finished, passed, safe = (sum(map(bool, x)) for x in zip(
        *((r["finished"], r["passed"], not r["problems"]) for r in results)))
    good = safe == len(results) and passed >= 0.9 * len(results)
    print(f"{passed} of {len(results)} passed ({finished} finished the mission), {safe} safe. Gate {'PASSED' if good else 'FAILED'}. Logs: {folder}")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
