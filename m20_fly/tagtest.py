"""Measure with the real camera what tag positioning depends on.

One printed page holds tags of five sizes, so each distance tests five sizes in pixels.
Recordings with the page at measured distances give the focal length, the smallest tag
that is reliably found, and how accurate its corners are. From those, `plan` works out
how well different grid spacings would do.
"""
import json
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .replay import Replay
from .tags import CELLS, DICTIONARY, EDGE, Camera, Grid, TagLocator

MM = {100: 170, 101: 55, 102: 42, 103: 32, 104: 24}     # tag ID -> black square, mm
CENTRES = {100: (0, 0), 101: (-61, 133.5), 102: (0, 133.5), 103: (46, 133.5), 104: (81, 133.5)}
MAIN = 100
TOP = 110               # mm from the top of the paper to the middle of the main tag
SIZE_BINS = (0, 15, 20, 25, 30, 35, 40, 50, 60, 80, 120, 1000)
SPEED_BINS = {"still": (0, 30), "slow": (30, 200), "fast": (200, 1e9)}      # pixels/s
RELIABLE = 0.95
ENOUGH = 30             # sightings needed before a bin counts
ACROSS = 0.5            # seconds a missed main tag may be filled in from its neighbours


def corners_mm(tag):
    (x, y), h = CENTRES[tag], MM[tag] / 2
    return np.array([(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)], np.float64)


def sheet(paper="letter", dpi=300):
    width, height = {"letter": (215.9, 279.4), "a4": (210.0, 297.0)}[paper]
    px = lambda mm: round(mm / 25.4 * dpi)
    page = Image.new("L", (px(width), px(height)), 255)
    for tag, mm in MM.items():
        x, y = CENTRES[tag]
        black = Image.fromarray(cv2.aruco.generateImageMarker(DICTIONARY, tag, CELLS * 8))
        page.paste(black.resize((px(mm), px(mm)), Image.Resampling.NEAREST),
                   (px(width / 2 + x - mm / 2), px(TOP + y - mm / 2)))
    ImageDraw.Draw(page).text((px(width / 2), px(6)), "Tag test. Print at 100%: the big black "
                              "square must measure 170 mm.", fill=0, anchor="ma",
                              font=ImageFont.load_default(px(4)))
    return page


@dataclass
class Sighting:
    tag: int
    pixels: float       # side length, measured or predicted
    speed: float        # pixels/s across the picture
    found: bool


def _side(corners):
    sides = np.linalg.norm(corners - np.roll(corners, -1, axis=0), axis=1)
    return max(sides[0] + sides[2], sides[1] + sides[3]) / 2      # the less tilted direction


def _project(shape, points):
    return cv2.perspectiveTransform(points.reshape(1, -1, 2), shape)[0]


def study(frames):
    """From [(time, image)], return (sightings, main tag sizes, corner errors in pixels).

    The main tag shows where the small ones must be, so a miss is told apart from a tag
    outside the picture. If the main tag is missed, its place comes from the frames around it.
    """
    frames, locator = list(frames), TagLocator()
    seen = [locator.detect_all(image) for _, image in frames]
    times = [t for t, _ in frames]
    main = [i for i, s in enumerate(seen) if MAIN in s]
    sightings, sizes, errors = [], [], []
    for i, (t, image) in enumerate(frames):
        before = max((k for k in main if k <= i), default=None)
        after = min((k for k in main if k >= i), default=None)
        if before is None or after is None or max(t - times[before], times[after] - t) > ACROSS:
            continue
        a, b = seen[before][MAIN], seen[after][MAIN]
        part = (t - times[before]) / (times[after] - times[before]) if after != before else 0
        place = a + (b - a) * part
        k = max((j for j in main if j < i), default=None)
        j = k if k is not None else min((j for j in main if j > i), default=None)
        if j is None or abs(times[j] - t) > ACROSS or times[j] == t:
            continue
        speed = np.linalg.norm((place - seen[j][MAIN]).mean(axis=0)) / abs(t - times[j])
        shape = cv2.getPerspectiveTransform(np.float32(corners_mm(MAIN)), np.float32(place))
        far = np.array([image.shape[1], image.shape[0]]) - 1
        for tag in MM:
            margin = MM[tag] / CELLS / 2
            outline = corners_mm(tag) + margin * np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)])
            edge = _project(shape, outline)
            if (edge < EDGE).any() or (edge > far - EDGE).any():
                continue
            sightings.append(Sighting(tag, _side(_project(shape, corners_mm(tag))), speed,
                                      tag in seen[i]))
        found = {k: v for k, v in seen[i].items() if k in MM}
        if MAIN in found:
            sizes.append(_side(found[MAIN]))
        if len(found) >= 3 and speed < SPEED_BINS["still"][1]:
            flat = np.concatenate([corners_mm(k) for k in found])
            pixels = np.concatenate(list(found.values())).astype(np.float64)
            fit, _ = cv2.findHomography(flat, pixels)
            if fit is not None:
                left = _project(fit, flat) - pixels
                errors.append(math.sqrt((left ** 2).sum() / (left.size - 8)))
    return sightings, sizes, errors


def fit_focal(points):
    """From [(distance, main tag pixels)] return (focal, metres the lens sits behind the
    measuring point, worst misfit as a fraction). Needs two distances 0.5 m apart."""
    d, px = np.array(points, float).T
    if np.ptp(d) < 0.5:
        return None
    slope, start = np.polyfit(d, 1 / px, 1, w=px)       # 1/px = (distance + offset) / (f * size)
    focal = 1 / (slope * MM[MAIN] / 1000)
    return focal, start / slope, float(np.abs(px * (slope * d + start) - 1).max())


def rates(sightings, speed):
    """[(smallest pixels, largest, found, total)] for one speed."""
    low, high = SPEED_BINS[speed]
    chosen = [s for s in sightings if low <= s.speed < high]
    out = []
    for a, b in zip(SIZE_BINS, SIZE_BINS[1:]):
        group = [s.found for s in chosen if a <= s.pixels < b]
        if group:
            out.append((a, b, sum(group), len(group)))
    return out


def smallest_reliable(table):
    """Lower edge of the smallest bin that, like all larger ones, is reliably found."""
    best = None
    for a, _, found, total in reversed([r for r in table if r[3] >= ENOUGH]):
        if found / total < RELIABLE:
            break
        best = a
    return best


def plan(focal, noise, smallest, spacings=(0.4, 0.5, 0.6, 0.75), heights=(2.0, 3.0), n=400):
    """Yield (spacing, height, no tag, one tag, within 5 cm) as fractions of random views.

    Places are within 1 m of the centre, any heading, up to 10 degrees of tilt.
    """
    camera = Camera(focal=focal)
    for spacing in spacings:
        grid = Grid(spacing=spacing)
        locator, all_corners = TagLocator(grid, camera), {i: grid.corners(i) for i in grid.ids}
        for z in heights:
            rng, none, one, good = np.random.default_rng(1), 0, 0, 0
            for _ in range(n):
                x, y = rng.uniform(-1, 1, 2)
                heading, way = rng.uniform(-math.pi, math.pi, 2)
                lean = math.radians(rng.uniform(0, 10))
                sh, ch = math.sin(heading), math.cos(heading)
                flat = np.array([[ch, -sh, 0], [-sh, -ch, 0], [0, 0, -1.0]])
                tip = cv2.Rodrigues(np.array([math.cos(way), math.sin(way), 0]) * lean)[0]
                seen = {}
                for i, c in all_corners.items():
                    p = (camera.matrix @ tip @ flat @ (c - (x, y, z)).T).T
                    p = p[:, :2] / p[:, 2:]
                    if ((p >= EDGE).all() and (p <= (camera.width - 1 - EDGE,
                                                     camera.height - 1 - EDGE)).all()
                            and _side(p) >= smallest):
                        seen[i] = p + rng.normal(0, noise, p.shape)
                fix = locator.solve(seen, 0)
                none, one = none + (not seen), one + (len(seen) == 1)
                good += fix is not None and math.dist((fix.x, fix.y, fix.z), (x, y, z)) < 0.05
            yield spacing, z, none / n, one / n, good / n


def load(folder):
    """Yield (name, distance, moving, frames) for each recording made by `tagtest record`."""
    for path in sorted(Path(folder).glob("*/events.jsonl")):
        events = [json.loads(line) for line in path.read_text().splitlines()]
        info = next((e for e in events if e["event"] == "tagtest"), None)
        if info is None or not any(e["event"] == "finished" for e in events):
            continue
        replay = Replay(path.with_name("packets.pcap"))
        frames = ((t, cv2.imdecode(np.frombuffer(jpeg[0], np.uint8), 1))
                  for t, kind, jpeg in replay.events() if kind == "jpeg")
        yield (path.parent.name, info["distance"], info["moving"],
               [(t, image) for t, image in frames if image is not None])


def report(folder, say=print):
    """Analyse all recordings. Return the measured values, or None where data is missing."""
    sightings, points, errors = [], [], []
    say("Recordings")
    for name, distance, moving, frames in load(folder):
        found, sizes, wrong = study(frames)
        sightings += found
        errors += wrong
        if sizes and not moving:
            points.append((distance, float(np.median(sizes))))
        big = f"big tag {np.median(sizes):.0f} px in {len(sizes)}" if sizes else "big tag never found in"
        say(f"  {name}  {distance:.2f} m {'moving' if moving else 'still '}  {big} of {len(frames)} frames")
    if not sightings:
        say("Nothing to analyse.")
        return None

    lens = fit_focal(points) if len(points) > 1 else None
    say("\nLens")
    if lens:
        say(f"  focal length {lens[0]:.0f} px ({2 * math.degrees(math.atan(320 / lens[0])):.0f}° wide), "
            f"largest misfit {lens[2]:.1%}; lens {lens[1] * 100:+.0f} cm behind the measuring point")
    else:
        say("  needs still recordings at two distances at least 0.5 m apart")

    say("\nHow often a tag is found, by its size in the picture")
    smallest = {}
    for speed, (low, high) in SPEED_BINS.items():
        table = rates(sightings, speed)
        if not table:
            say(f"  {speed}: no data")
            continue
        smallest[speed] = smallest_reliable(table)
        say(f"  {speed} ({low}{f' to {high}' if high < 1e9 else '+'} px/s)")
        for a, b, hit, total in table:
            say(f"    {a:3} to {b:4} px  {hit / total:5.0%}  ({hit} of {total})"
                f"{'  too few to count' if total < ENOUGH else ''}")
        say(f"    reliable from: {smallest[speed]} px" if smallest[speed] is not None
            else "    no size is shown to be reliable")

    noise = float(np.median(errors)) if errors else None
    say(f"\nCorner error: {noise:.2f} px" if noise else "\nCorner error: needs still views of 3+ tags")
    known = [v for v in smallest.values() if v is not None]
    result = {"focal": lens and lens[0], "corner_error": noise, "smallest": smallest}
    if lens and noise and known:
        need = max(max(known), 1)
        say(f"\nWith these numbers (needing {need} px): a 17 cm tag works up to "
            f"{lens[0] * 0.17 / need:.1f} m up")
        say("  spacing  height  no tag  one tag  within 5 cm")
        for spacing, z, none, one, good in plan(lens[0], noise, need):
            say(f"  {spacing:.2f} m   {z:.0f} m     {none:4.0%}    {one:4.0%}     {good:4.0%}")
    return result
