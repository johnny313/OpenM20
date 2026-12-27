"""Take off, wait 3 seconds, cut the link: scripts/cut_link.py against the simulator."""
import subprocess
import sys
import time
from pathlib import Path

import pytest

from m20_sim import protocol as P
from m20_sim.sim import Policy

SCRIPT = Path(__file__).parent.parent / "scripts/cut_link.py"


@pytest.mark.parametrize("policy, ends", [("land", "ground"), ("hover", "flying")])
def test_take_off_wait_3_s_and_cut(drone, policy, ends):
    d = drone(variant=P.GL, model_id=101, policy=Policy(link_loss=policy))
    script = subprocess.Popen([sys.executable, str(SCRIPT), "--control-port", str(d.cfg.control_port),
                               "--idle", "1", "--watch", "7"], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True)
    first = last = None
    while script.poll() is None:
        m = d.model
        if first is None and m.pressed:
            first = m.pressed
        last = m.last_command or last
        time.sleep(0.005)
    out = script.stdout.read()
    assert script.returncode == 0 and "Link cut after 3 s" in out, out
    assert last - first == pytest.approx(3, abs=0.15)
    assert d.model.mode == ends
    events = " ".join(d.model.events)
    assert f"control link lost: policy '{policy}'" in events
    assert "left flight mode" not in events             # it really was silent
    assert events.count("take off (") == 1


@pytest.mark.parametrize("gap, survives", [(0.3, True), (2.0, False)])
def test_short_gap(drone, gap, survives):
    d = drone(variant=P.GL, model_id=101)       # the simulator gives up after 1 s
    done = subprocess.run([sys.executable, str(SCRIPT), "--control-port", str(d.cfg.control_port),
                           "--idle", "0.5", "--gap", str(gap), "--watch", "4"],
                          stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
    assert done.returncode == 0 and f"Commands back after {gap:g} s" in done.stdout, done.stderr
    events = " ".join(d.model.events)
    assert ("control link lost" not in events) == survives
    assert "emergency stop" in events and events.count("take off (") == 1


def test_real_drone_needs_the_propellers_off():
    # 192.0.2.1 is reserved for documentation, so nothing can be there.
    done = subprocess.run([sys.executable, str(SCRIPT), "--host", "192.0.2.1"],
                          input="yes\n", capture_output=True, text=True, timeout=20)
    assert done.returncode == 1 and "Nothing sent" in done.stdout
