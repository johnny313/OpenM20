# Working on OpenM20

## Setup

Needs Python 3.13, and `ffmpeg` for the `m20_sim/client.py` and `flysky.py` tests
(`brew install ffmpeg` or `sudo apt install ffmpeg`).

```bash
git clone https://github.com/johnny313/OpenM20.git
cd OpenM20
python3.13 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
python -m pytest -q tests
```

The slow tests check the sender's timing for 5 minutes and replay the whole flight capture:

```bash
python -m pytest -q tests -m slow
```

## Who owns what

| Developer A: drone and control | Developer B: vision and position | Shared |
|---|---|---|
| `m20_fly/link.py`, `record.py`, `control.py`, `mission.py` | `m20_fly/video.py`, `replay.py`, `tags.py`, `flow.py`, `estimator.py` | `m20_fly/types.py`, `cli.py`, `pilot.py`, `course.py`, `steer.py` |
| `m20_sim/sim.py`, `protocol.py` | `m20_sim/ground.py`, `conditions.py`, `score.py` | `PLAN.md`, `REFERENCE.md` |

Change `m20_fly/types.py` only by agreement. Everything else is private to its owner.

## Rules

- Every phase ends with a passing test and a one-line demo command in its pull request.
- Commands default to the simulator at `127.0.0.1`. Reaching the real drone always takes
  an explicit `--host 192.168.1.1`.
- `course` may fly the real drone after the bench checks in `COURSE.md`. No other real flight with
  this software, including `manual`, until the bench tests in phase 3A of
  `PLAN.md` are done.
- Never send "land" when the drone may already be down: it is the same packet as take off.
