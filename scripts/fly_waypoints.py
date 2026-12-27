"""Fly two waypoints in the simulator, steering by its true position.

    python scripts/fly_waypoints.py

Starts its own simulator and can't reach a real drone. Exits with 1 if it misses.
"""
import asyncio
import math
import sys
import threading
import time

from m20_fly.control import Controller, Target, wrap
from m20_fly.link import Link
from m20_fly.types import State
from m20_sim import protocol as P
from m20_sim.sim import Config, FakeDrone

STOPS = [Target(0, 0, 2), Target(1, 1, 2, math.radians(90)), Target(-0.5, 1, 2.5, math.radians(200))]
SETTLE, HOLD = 8, 3         # seconds to get there, and then to stay
CLOSE = 0.3                 # metres


def true_state(m):
    return State(time.monotonic(), m.x, m.y, m.z, m.vx, m.vy, m.vz, wrap(math.radians(m.yaw)), 0.0)


def wait_for(m, mode, seconds):
    end = time.monotonic() + seconds
    while m.mode != mode:
        if time.monotonic() > end:
            raise TimeoutError(f"still {m.mode}, not {mode}")
        time.sleep(0.01)


def main():
    drone, ready = FakeDrone(Config(variant=P.GL, model_id=101, control_port=0, rtsp_port=0)), threading.Event()

    async def simulate():
        task = asyncio.create_task(drone.run())
        await drone.ready.wait()
        ready.set()
        await task
    threading.Thread(target=lambda: asyncio.run(simulate()), daemon=True).start()
    if not ready.wait(5):
        raise RuntimeError("the simulator didn't start")

    m, control, good = drone.model, Controller(), True
    with Link("127.0.0.1", drone.cfg.control_port) as link:
        time.sleep(0.2)
        link.press_toggle()
        wait_for(m, "flying", 6)
        for stop in STOPS:
            start, worst = time.monotonic(), 0.0
            while (since := time.monotonic() - start) < SETTLE + HOLD:
                state = true_state(m)
                link.set(control.update(state, stop))
                if since > SETTLE:
                    worst = max(worst, math.dist((state.x, state.y, state.z), (stop.x, stop.y, stop.z)))
                time.sleep(0.05)
            good &= worst < CLOSE
            print(f"x={stop.x:+.1f} y={stop.y:+.1f} z={stop.z:.1f}: held within {worst * 100:.0f} cm", flush=True)
        link.press_toggle()
        wait_for(m, "ground", 6)
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
