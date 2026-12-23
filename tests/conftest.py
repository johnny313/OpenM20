import asyncio
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from m20_sim.sim import Config, FakeDrone  # noqa: E402


@pytest.fixture
def drone():
    """drone(**config) starts a fake drone on free loopback ports."""
    running = []

    def start(**kw):
        ports = dict(control_port=0, rtsp_port=0, native_port=0)
        d, up = FakeDrone(Config(**{**ports, **kw})), threading.Event()

        async def main():
            task = asyncio.create_task(d.run())
            d.stop = lambda: loop.call_soon_threadsafe(task.cancel)
            await d.ready.wait()
            up.set()
            try:
                await task
            except asyncio.CancelledError:
                pass
        loop = asyncio.new_event_loop()
        t = threading.Thread(target=lambda: loop.run_until_complete(main()), daemon=True)
        t.start()
        assert up.wait(5)
        running.append((d, t))
        return d
    yield start
    for d, t in running:
        d.stop()
        t.join(3)
