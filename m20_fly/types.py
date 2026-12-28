"""Types shared by both tracks. Change them only by agreement (see PLAN.md).

Units: metres, radians, and seconds on `time.monotonic()`.

Ground axes: the origin is the middle of the grid (the centre tag, if it has one), x
points right and y points up on the printed grid, z points up from the ground. Heading is
the direction the top of the picture (the drone's front) points: 0 along +y, growing
clockwise seen from above, so a yaw stick above centre increases it.
"""
from dataclasses import dataclass

import numpy as np

from m20_sim.protocol import Controls

__all__ = ["Controls", "Frame", "PoseFix", "State"]


@dataclass(frozen=True, eq=False)
class Frame:
    image: np.ndarray       # height x width x 3, BGR, uint8
    captured: float         # when the camera took it; an estimate until M3 measures the delay
    arrived: float          # when its last packet reached us


@dataclass(frozen=True)
class PoseFix:
    time: float             # capture time of the frame it came from
    x: float
    y: float
    z: float
    heading: float
    tag_ids: tuple[int, ...]
    error: float            # estimated position error, 1 sigma


@dataclass(frozen=True)
class State:
    time: float
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    heading: float
    fix_age: float          # seconds since the last PoseFix used
