"""scripts/stage_trials.py: simulated stages, and comparing them with real flights."""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

from m20_sim.conditions import LIGHT_WIND

SCRIPT = Path(__file__).parent.parent / "scripts/stage_trials.py"
spec = importlib.util.spec_from_file_location("stage_trials", SCRIPT)
S = importlib.util.module_from_spec(spec)
sys.modules["stage_trials"] = S         # its dataclass looks itself up there
spec.loader.exec_module(S)


def write(folder, *events):
    """Write (time, event, fields) as a flight's log, with a last line cut short as by a crash."""
    lines = [json.dumps({"time": t, "event": name, **kw}) for t, name, kw in events]
    (folder / "events.jsonl").write_text("\n".join(lines) + '\n{"time": 99, "ev')
    return folder


def fix(t, x=0.0, y=0.0):
    return t, "fix", dict(x=x, y=y, z=3.0, heading=0.0)


def nav(t, x=0.0, y=0.0, age=0.0, vx=0.0):
    return t, "nav", dict(x=x, y=y, vx=vx, vy=0.0, age=age)


def end(t, stage, why="", seconds=5.0):
    return t, "stage end", dict(stage=stage, done=not why, why=why, seconds=seconds)


def test_reads_real_attempts(tmp_path):
    got = list(S.attempts(write(
        tmp_path, fix(0, 0.1, -2.6), (1, "stage", dict(stage=7)),
        nav(1.1, 0.5, age=2.0), fix(1.15, 0.9), (1.2, "lined up", {}), fix(1.21, 0.9),     # lining up doesn't count
        nav(2.0, 0.3, age=0.1), fix(2.05, 0.6),         # a tag that the steering had, too
        nav(3.0, 0.3, age=1.5, vx=0.7), fix(3.05, 0.3, 0.2), fix(4.0, 5.0),     # the last is too late to compare
        end(5, 7),
        (6, "stage", dict(stage=3)), end(7, 3, "pilot"),
        (8, "stage", dict(stage=4)), end(9, 4, "height 2.0 m"),
        (10, "stage", dict(stage=1)), end(11, 1, "no tag in view", 1.5))))
    assert [(a.stage, a.why, a.seconds) for a in got] == [(7, "", 5.0), (1, "no tag in view", 1.5)]
    assert got[0].start == (0.1, -2.6, 3.0, 0.0)
    assert got[0].hidden == [pytest.approx(0.2)]
    assert got[0].peak == 0.7
    assert got[1].aside is None and got[1].hidden == []


def test_a_simulated_stage_measures_the_hidden_error():
    calm = S.replace(LIGHT_WIND, gusts=0.1, turning=0)
    a = S.fly(1, 7, calm)
    assert a.why == "" and a.seconds > 10
    assert len(a.hidden) > 50 and 0 < S.statistics.median(a.hidden) < 0.3
    assert a.aside < 0.4 and 0.2 < a.peak < 1.5


def test_check_runs_from_the_command_line(tmp_path):
    write(tmp_path, fix(0, 0.1, -2.6), (1, "stage", dict(stage=1)), end(4, 1, "no tag in view", 3.0),
          fix(5, 0.0, 0.0), (6, "stage", dict(stage=3)), nav(7, 0.2, vx=0.4), end(26, 3, seconds=20.0))
    done = subprocess.run([sys.executable, str(SCRIPT), "--check", str(tmp_path), "--flights", "2", "--jobs", "2",
                           "--gusts", "0.1", "0.2"], capture_output=True, text=True, timeout=120)
    assert done.returncode == 0, done.stderr
    assert done.stdout.count("Stage 1: 1 attempts") == 2        # once for each wind level
    assert done.stdout.count("Stages 3 to 7: 1 of 1 done for real") == 2
