"""What a camera pointing straight down sees over the tag grid."""
import math
from functools import lru_cache

import cv2
import numpy as np

from m20_fly.tags import CELLS, Camera, Grid, tag_image

SMOOTH = 3              # draw this many times larger, then shrink
CELL = 16               # texture pixels per tag cell
LOWEST = 0.05           # the camera is never lower than this


@lru_cache(maxsize=2)
def _textures(grid):
    """Return (grass, tags, tag mask, metres per tag pixel)."""
    rng, grass = np.random.default_rng(1), np.zeros((1024, 1024), np.float32)
    for cells, strength in ((16, 10), (64, 12), (256, 14), (1024, 10)):
        noise = rng.normal(0, strength, (cells, cells)).astype(np.float32)
        grass += cv2.resize(noise, (1024, 1024), interpolation=cv2.INTER_CUBIC)
    grass = np.clip(grass[..., None] + np.float32([70, 115, 95]), 0, 255).astype(np.uint8)

    scale = grid.size / (CELLS * CELL)
    wide = round(((grid.columns - 1) * grid.spacing + 2 * grid.size) / scale)
    high = round(((grid.rows - 1) * grid.spacing + 2 * grid.size) / scale)
    tags, mask = np.zeros((high, wide), np.uint8), np.zeros((high, wide), np.uint8)
    for tag in grid.ids:
        (x, y), image = grid.centre(tag), tag_image(tag, CELL)
        half = len(image) // 2
        column, row = round(wide / 2 + x / scale) - half, round(high / 2 - y / scale) - half
        part = np.s_[row:row + 2 * half, column:column + 2 * half]
        tags[part], mask[part] = image, 255
    return grass, tags, mask, scale


def view(x, y, z, heading, pitch=0.0, roll=0.0, grid=Grid(), camera=Camera()):
    """BGR image from a camera at x, y, z (metres; angles in radians).

    Positive pitch tips the camera's view forwards, positive roll tips it to the right.
    """
    grass, tags, mask, scale = _textures(grid)
    sh, ch = math.sin(heading), math.cos(heading)
    flat = np.array([[ch, -sh, 0], [-sh, -ch, 0], [0, 0, -1.0]])    # ground to camera axes
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    tip = np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
    lean = np.array([[cr, 0, -sr], [0, 1, 0], [sr, 0, cr]])
    turn = lean @ tip @ flat
    shift = -turn @ (x, y, max(z, LOWEST))
    to_pixels = camera.matrix @ np.column_stack([turn[:, 0], turn[:, 1], shift])
    s = SMOOTH
    larger = np.array([[s, 0, (s - 1) / 2], [0, s, (s - 1) / 2], [0, 0, 1.0]])

    def draw(texture, metres, border):
        high, wide = texture.shape[:2]
        place = np.array([[metres, 0, (0.5 - wide / 2) * metres],
                          [0, -metres, (high / 2 - 0.5) * metres], [0, 0, 1.0]])
        big = cv2.warpPerspective(texture, larger @ to_pixels @ place,
                                  (camera.width * s, camera.height * s),
                                  flags=cv2.INTER_LINEAR, borderMode=border)
        return cv2.resize(big, (camera.width, camera.height), interpolation=cv2.INTER_AREA)

    ground = draw(grass, 0.005, cv2.BORDER_WRAP).astype(np.float32)
    cover = draw(mask, scale, cv2.BORDER_CONSTANT)[..., None] / np.float32(255)
    paper = draw(tags, scale, cv2.BORDER_CONSTANT)[..., None]   # already 0 outside the tags
    return np.clip(ground * (1 - cover) + paper * 0.9 + 0.5, 0, 255).astype(np.uint8)
