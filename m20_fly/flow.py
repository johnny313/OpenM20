"""Ground motion between two pictures from a camera pointing straight down.

Fills in between tags. It can't tell tilting from moving, so it is a rough speed.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

from .tags import Camera

POINTS = 150
ENOUGH = 20             # points that must agree
LONGEST = 0.5           # seconds between pictures; beyond this they rarely overlap


@dataclass(frozen=True)
class Motion:
    start: float        # capture times of the two pictures
    end: float
    right: float        # metres moved per metre of height, along the drone's own axes
    forward: float
    climb: float
    turned: float       # radians, clockwise from above


class Flow:
    def __init__(self, camera=Camera()):
        self.camera = camera
        self._grey = self._time = self._hidden = None

    def update(self, frame, hide=()):
        """Return the Motion since the previous frame, or None if it can't tell.

        `hide` lists outlines in the picture, n x 2 pixels each, that must not be tracked."""
        grey, time = cv2.cvtColor(frame.image, cv2.COLOR_BGR2GRAY), frame.captured
        old, since, self._grey, self._time = self._grey, self._time, grey, time
        hidden, self._hidden = self._hidden, None
        if len(hide):
            self._hidden = np.full(grey.shape, 255, np.uint8)
            for outline in hide:
                cv2.fillPoly(self._hidden, [np.int32(np.clip(outline, -5000, 5000))], 0)
        if old is None or not 0 < time - since <= LONGEST:
            return None
        before = cv2.goodFeaturesToTrack(old, POINTS, 0.01, 12, mask=hidden)
        if before is None or len(before) < ENOUGH:
            return None
        after, found, _ = cv2.calcOpticalFlowPyrLK(old, grey, before, None, winSize=(21, 21), maxLevel=4)
        good = found.ravel() == 1
        if good.sum() < ENOUGH:
            return None
        middle = np.array([(self.camera.width - 1) / 2, (self.camera.height - 1) / 2])
        a, b = before[good].reshape(-1, 2) - middle, after[good].reshape(-1, 2) - middle
        move, agree = cv2.estimateAffinePartial2D(a, b, ransacReprojThreshold=1.5)
        if move is None or agree.sum() < max(ENOUGH, 0.5 * len(a)):
            return None
        scale = math.hypot(move[0, 0], move[1, 0])
        if not 0.7 < scale < 1.4:
            return None
        # The ground moves opposite to the camera; picture rows count downwards.
        return Motion(since, time, -move[0, 2] / self.camera.focal, move[1, 2] / self.camera.focal,
                      1 / scale - 1, -math.atan2(move[1, 0], move[0, 0]))
