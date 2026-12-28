"""The M2 gate: 20 seeded missions in the simulator, through `cli.py fly`.

    python scripts/m2_gate.py               # all 20, about 5 minutes
    python scripts/m2_gate.py --seeds 3 7

Conditions: 300 ms old video, 10% of pictures and of commands lost, light wind, and the real
flight's video gaps. Passes if every run ends safely on the ground by the simulator's own
account, and at least 18 of 20 finish the mission or rightly give up: they land because
the video really was gone for longer than the mission may fly without a position.
"""
import argparse
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from m20_fly.mission import CONFIG, LOST, Plan
from m20_fly.replay import Replay
from m20_sim.score import read, score

ROOT = Path(__file__).resolve().parent.parent
CONDITIONS = ["--video-delay", "0.3", "--frame-loss", "0.1", "--command-loss", "0.1",
              "--wind", "0.3", "--gusts", "0.1", "--video-gaps"]


def free_port(kind):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return str(s.getsockname()[1])


def video_gap(pcap):
    """Seconds without a picture around the landing press, from the recorded packets."""
    pictures, presses, held, end = [], [], False, 0.0
    for end, kind, value in Replay(pcap).events():
        if kind == "jpeg":
            pictures.append(end)
        elif kind == "controls":
            if value.takeoff and not held:
                presses.append(end)
            held = value.takeoff
    if len(presses) < 2:
        return 0.0
    return (min((t for t in pictures if t > presses[1]), default=end)
            - max((t for t in pictures if t <= presses[1]), default=0.0))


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
    truth, events = read(folder / "truth.jsonl"), read(next(folder.glob("runs/*/events.jsonl")))
    fence = Plan.load().fence
    outside = any(not low - 0.3 <= t[a] <= high + 0.3 for t in truth for a, (low, high) in zip("xyz", fence))
    phases = [e for e in events if e["event"] == "phase"]
    landing = next((e["why"] for e in phases if e["phase"] == "LANDING"), "never landed")
    gave_up = (landing == "no position or video"
               and video_gap(next(folder.glob("runs/*/packets.pcap"))) > LOST)
    sender = next(e for e in events if e["event"] == "sender")
    problems = [text for text, bad in (
        ("still in the air", truth[-1]["mode"] != "ground"),
        ("never flew", all(t["mode"] == "ground" for t in truth)),
        ("CRASHED", "CRASHED" in (folder / "sim.log").read_text()),
        ("left the geofence", outside),
        ("pressed more than twice", sum(e["event"] == "toggle" and e["accepted"] for e in events) > 2),
        ("vision stopped", "Vision stopped" in done.stderr),
        (f"exit code {done.returncode}", done.returncode not in (0, 2))) if bad]
    s = score(truth, [e for e in events if e["event"] == "state" and e["fix_age"] < 0.5]) or {}
    return {"seed": seed, "finished": done.returncode == 0, "gave_up": gave_up, "landing": landing, "problems": problems,
            "p95": s.get("p95", 0), "worst": s.get("worst", 0),
            "seconds": phases[-1]["time"] - phases[0]["time"] if phases else 0,
            "late": sender["late"], "sent": sender["sent"], "slow_sim": truth[-1]["late_steps"]}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--seeds", type=int, nargs="+", default=list(range(20)))
    a.add_argument("--jobs", type=int, default=4, help="runs at a time")
    a.add_argument("--keep", help="folder for the logs")
    o = a.parse_args()
    folder = o.keep or tempfile.mkdtemp(prefix="m2-gate-")
    Path(folder).mkdir(parents=True, exist_ok=True)
    results = []
    with ThreadPoolExecutor(o.jobs) as pool:
        for r in pool.map(lambda seed: run(seed, folder), o.seeds):
            results.append(r)
            print(f"seed {r['seed']:2}: {'finished' if r['finished'] else 'gave up ' if r['gave_up'] else 'FAILSAFE'}  {r['landing']:22} "
                  f"{r['seconds']:3.0f} s  error 95% {r['p95'] * 100:2.0f} cm, worst {r['worst'] * 100:2.0f} cm  "
                  f"late {r['late']}/{r['sent']}, slow sim steps {r['slow_sim']}  {', '.join(r['problems'])}",
                  flush=True)
    finished, safe = sum(r["finished"] for r in results), sum(not r["problems"] for r in results)
    gave_up = sum(r["gave_up"] and not r["finished"] for r in results)
    good = safe == len(results) and finished + gave_up >= 0.9 * len(results)
    print(f"{finished} of {len(results)} finished, {gave_up} rightly gave up, {safe} safe. Gate {'PASSED' if good else 'FAILED'}. Logs: {folder}")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
