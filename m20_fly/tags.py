"""Find the drone's position from AprilTags lying flat on the ground.

Tags are 36h11, laid in a grid with the top of every tag towards +y. IDs run left to
right, then down, starting at the top left. Axes are described in types.py. The
position is that of the camera.
"""
import math
from dataclasses import dataclass
from functools import cached_property

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .types import PoseFix

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
CELLS = 8               # black square, in cells; the white margin adds one on each side
MAX_TILT = math.radians(25)
EDGE = 2                # pixels
CORNER_NOISE = 0.2      # pixels, the least we assume when estimating the error
BLUR_SHRINK = 1.13      # pixels by which the blur-tolerant search makes a tag too small
# In bright sun the white paper spreads over the black. Darkening a picture undoes part of that;
# this many pixels are still missing, measured from the page's width in the 2026-12-28 flights.
GLARE_SHRINK = 1.5
DARKEN = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


@dataclass(frozen=True)
class Grid:
    columns: int = 5
    rows: int = 5
    size: float = 0.17          # black square
    spacing: float = 0.75       # centre to centre
    first: int = 0              # ID of the far left tag

    @property
    def ids(self):
        return range(self.first, self.first + self.columns * self.rows)

    def row(self, tag):
        return (tag - self.first) // self.columns

    def centre(self, tag):
        row, column = divmod(tag - self.first, self.columns)
        return ((column - (self.columns - 1) / 2) * self.spacing,
                ((self.rows - 1) / 2 - row) * self.spacing)

    def corners(self, tag):
        """Ground position of the corners, in the detector's order: from top left, clockwise."""
        (x, y), h = self.centre(tag), self.size / 2
        return np.array([(x - h, y + h, 0), (x + h, y + h, 0), (x + h, y - h, 0), (x - h, y - h, 0)])


@dataclass(frozen=True)
class Camera:
    """Lens model. The focal length was measured with TAGTEST.md; lens distortion wasn't."""
    focal: float = 973.0
    width: int = 640
    height: int = 352
    distortion: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)

    @cached_property
    def matrix(self):
        return np.array([[self.focal, 0, (self.width - 1) / 2],
                         [0, self.focal, (self.height - 1) / 2], [0, 0, 1.0]])


class TagLocator:
    def __init__(self, grid=Grid(), camera=Camera()):
        self.grid, self.camera = grid, camera
        settings = cv2.aruco.DetectorParameters()
        settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        self._detector = cv2.aruco.ArucoDetector(DICTIONARY, settings)
        # Finds many tags blurred by motion that the first one misses, but its corners are
        # half as precise. Tuned on real footage: tests/fixtures/tagtest/README.md.
        settings = cv2.aruco.DetectorParameters()
        settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
        settings.adaptiveThreshWinSizeMin = 5
        settings.adaptiveThreshWinSizeMax = 93
        settings.adaptiveThreshWinSizeStep = 22
        settings.perspectiveRemovePixelPerCell = 8
        self._blur_detector = cv2.aruco.ArucoDetector(DICTIONARY, settings)

    def detect(self, image):
        """Return {tag ID: 4 x 2 corners in pixels} for tags that are on the grid."""
        return {i: c for i, c in self.detect_all(image).items() if i in self.grid.ids}

    def detect_all(self, image):
        """Like detect(), for any 36h11 tag. If there is none, look again with glare reduced."""
        grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        return self._look(grey) or {i: _grow(c, GLARE_SHRINK / 2)
                                    for i, c in self._look(cv2.erode(grey, DARKEN)).items()}

    def _look(self, grey):
        # This refinement puts the middle of the first pixel at 0.5; the rest of OpenCV, at 0.
        precise = {i: c - 0.5 for i, c in _search(self._detector, grey).items()}
        blurred = {i: _grow(c, BLUR_SHRINK / 2)
                   for i, c in _search(self._blur_detector, grey).items()}
        return self._usable(blurred, grey) | self._usable(precise, grey)

    def _usable(self, found, grey):
        # Corners of a tag cut off by the edge of the picture are guesses.
        far = np.array([grey.shape[1] - 1 - EDGE, grey.shape[0] - 1 - EDGE])
        return {i: c for i, c in found.items()
                if (c >= EDGE).all() and (c <= far).all() and self._square(c)}

    def _square(self, corners):
        """False if one corner is misplaced. A square seen from afar is nearly a parallelogram."""
        side = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).max()
        skew = np.linalg.norm(corners[0] - corners[1] + corners[2] - corners[3])
        return skew < 1.5 + side ** 2 / self.camera.focal * math.sin(MAX_TILT)

    def locate(self, frame):
        """Return a PoseFix from all visible tags, or None."""
        return self.solve(self.detect(frame.image), frame.captured)

    def solve(self, seen, time):
        if not seen:
            return None
        ground = np.concatenate([self.grid.corners(i) for i in seen])
        pixels = np.concatenate(list(seen.values())).astype(np.float64)
        lens = self.camera.matrix, np.array(self.camera.distortion)
        # A flat target often fits two poses about equally well, tilted opposite ways.
        found, turns, shifts, _ = cv2.solvePnPGeneric(ground, pixels, *lens,
                                                      flags=cv2.SOLVEPNP_IPPE)
        best = None
        for turn, shift in zip(turns, shifts) if found else ():
            turn, shift = cv2.solvePnPRefineLM(ground, pixels, *lens, turn, shift)
            drawn, slopes = cv2.projectPoints(ground, turn, shift, *lens)
            rms = math.sqrt(np.mean(np.sum((drawn.reshape(-1, 2) - pixels) ** 2, axis=1)))
            rotation = cv2.Rodrigues(turn)[0]
            tilt = math.acos(max(-1.0, min(1.0, -rotation[2, 2])))
            position = -rotation.T @ shift.ravel()
            if position[2] <= 0 or not np.isfinite(position).all():
                continue
            # Near-equal fits go to the flatter pose; 10 degrees costs 0.17 px.
            cost = rms + tilt
            if best is None or cost < best[0]:
                best = cost, rms, turn, shift, rotation, position, slopes[:, :6]
        if best is None or best[1] > 3:
            return None
        _, rms, turn, shift, rotation, position, slopes = best
        front = rotation.T @ (0, -1, 0)
        return PoseFix(time, *map(float, position), math.atan2(front[0], front[1]),
                       tuple(sorted(seen)), _error(turn, shift, slopes, max(rms, CORNER_NOISE)))


def _search(detector, grey):
    """Return {tag ID: 4 x 2 corners}, without IDs that were found twice."""
    corners, ids, _ = detector.detectMarkers(grey)
    ids = [] if ids is None else [int(i) for i in np.ravel(ids)]
    return {i: c.reshape(4, 2) for i, c in zip(ids, corners) if ids.count(i) == 1}


def _grow(corners, pixels):
    """Move every side of the tag outwards by `pixels`."""
    along = np.roll(corners, -1, axis=0) - corners
    along /= np.linalg.norm(along, axis=1, keepdims=True)
    return corners + pixels * (np.roll(along, 1, axis=0) - along)


def _error(turn, shift, slopes, noise):
    """Position error (1 sigma) that corner errors of `noise` pixels would cause."""
    pose = np.concatenate([turn.ravel(), shift.ravel()])
    place = lambda p: -cv2.Rodrigues(p[:3])[0].T @ p[3:]
    change = np.stack([(place(pose + d) - place(pose - d)) / 2e-5 for d in np.eye(6) * 1e-5], axis=1)
    spread = change @ np.linalg.pinv(slopes.T @ slopes) @ change.T
    return float(noise * math.sqrt(np.trace(spread)))


def tag_image(tag, cell=16):
    """A tag with its white margin, 10 x 10 cells, as a greyscale array."""
    black = cv2.aruco.generateImageMarker(DICTIONARY, tag, CELLS * cell)
    return cv2.copyMakeBorder(black, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


def save_sheets(path, grid=Grid(), paper="letter", dpi=300):
    """Write a PDF with one tag per page, at true size."""
    width, height = {"letter": (215.9, 279.4), "a4": (210.0, 297.0)}[paper]
    px = lambda mm: round(mm / 25.4 * dpi)
    size = grid.size * 1000
    if size + 20 > width:
        raise ValueError(f"a {size:.0f} mm tag doesn't fit on {paper} paper")
    font, pages = ImageFont.load_default(px(5)), []
    for tag in grid.ids:
        page = Image.new("L", (px(width), px(height)), 255)
        black = cv2.aruco.generateImageMarker(DICTIONARY, tag, CELLS * 8)
        square = Image.fromarray(black).resize((px(size), px(size)), Image.Resampling.NEAREST)
        page.paste(square, (px((width - size) / 2), px(35)))
        draw, middle = ImageDraw.Draw(page), px(width / 2)
        x, y = grid.centre(tag)
        draw.polygon([(middle, px(10)), (middle - px(5), px(18)), (middle + px(5), px(18))], fill=0)
        text = (f"Tag {tag}: centre at x = {x:+.2f} m, y = {y:+.2f} m. Arrow points to +y.\n"
                f"Print at 100%. The black square must measure {size:.0f} mm. Use matte paper.")
        draw.multiline_text((middle, px(35 + size + 15)), text, fill=0, font=font,
                            anchor="ma", align="center", spacing=px(2))
        pages.append(page)
    pages[0].save(path, "PDF", resolution=dpi, save_all=True, append_images=pages[1:])
