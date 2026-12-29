import json
import math
import tarfile
from pathlib import Path

import cv2
import numpy as np
import pytest

from m20_fly import tags, tagtest
from m20_fly.tags import BLUR_SHRINK, GLARE_SHRINK, Grid, TagLocator, _grow, _search, save_sheets
from m20_sim.ground import view


def degrade(image, rng, blur):
    """Blur, noise and JPEG, roughly like the real camera."""
    image = cv2.GaussianBlur(image, (0, 0), blur)
    image = np.clip(image + rng.normal(0, 4, image.shape), 0, 255).astype(np.uint8)
    return cv2.imdecode(cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 60])[1], 1)


def errors(spacing, z, tilt, n=150):
    """Fixes at random places within 1 m of the centre: (tags seen, error, estimate)."""
    grid, rng, out = Grid(spacing=spacing), np.random.default_rng(5), []
    locator = TagLocator(grid)
    for _ in range(n):
        x, y = rng.uniform(-1, 1, 2)
        heading, way = rng.uniform(-math.pi, math.pi, 2)
        lean = math.radians(tilt)
        image = view(x, y, z, heading, lean * math.sin(way), lean * math.cos(way), grid)
        fix = locator.solve(locator.detect(degrade(image, rng, rng.uniform(0.3, 1.2))), 0)
        if fix:
            out.append((len(fix.tag_ids), math.dist((fix.x, fix.y, fix.z), (x, y, z)), fix.error))
    return np.array(out)


@pytest.mark.parametrize("spacing", [0.75, 0.5])
@pytest.mark.parametrize("tilt", [0, 10])
def test_position_within_5_cm_at_3_m(spacing, tilt):
    """Holds when two or more tags are in view. One tag can't fix the tilt well enough."""
    tags, error, estimate = errors(spacing, 3, tilt).T
    several = tags > 1
    assert len(tags) == 150 and several.mean() > 0.85
    assert np.median(error[several]) < 0.02
    assert (error[several] < 0.05).mean() > 0.95
    assert (error < 3 * estimate).mean() > 0.98     # it knows when it is unsure
    assert (error[estimate < 0.05] < 0.05).mean() > 0.98


@pytest.mark.parametrize("x, y, heading", [(0, 0, 0), (0.4, -0.3, 90), (-0.5, 0.2, -135)])
def test_axes_and_heading(x, y, heading):
    fix = TagLocator().solve(TagLocator().detect(view(x, y, 3, math.radians(heading))), 7.0)
    assert (fix.x, fix.y, fix.z) == pytest.approx((x, y, 3), abs=0.05)
    assert math.degrees(fix.heading) == pytest.approx(heading, abs=1)
    assert fix.time == 7.0


def test_grid_layout():
    g = Grid()
    assert g.centre(12) == (0, 0)
    assert g.centre(0) == (-1.5, 1.5) and g.centre(4) == (1.5, 1.5)
    assert g.corners(12)[0].tolist() == [-0.085, 0.085, 0]


def test_a_misplaced_corner_is_rejected():
    corners = np.array([[100, 100], [160, 100], [160, 160], [100, 160.0]])
    locator = TagLocator()
    assert locator._square(corners)
    corners[2] += (5, 3)
    assert not locator._square(corners)


def test_nothing_in_view():
    locator = TagLocator()
    assert locator.solve(locator.detect(view(20, 20, 3, 0)), 0) is None
    assert locator.solve(locator.detect(view(0, 0, 0, 0)), 0) is None      # on the ground


def test_grid_can_start_at_any_number():
    plain, later = Grid(2, 3), Grid(2, 3, first=16)
    assert list(later.ids) == [16, 17, 18, 19, 20, 21]
    assert all(later.centre(i + 16) == plain.centre(i) for i in plain.ids)
    assert [later.row(i) for i in later.ids] == [0, 0, 1, 1, 2, 2]


def test_sheets_are_true_size(tmp_path, monkeypatch):
    from PIL import Image
    pages = []
    monkeypatch.setattr(Image.Image, "save", lambda self, path, fmt, append_images, **kw:
                        pages.extend([self, *append_images]))
    save_sheets(tmp_path / "tags.pdf")
    assert len(pages) == 25
    image = np.array(pages[7])
    found = TagLocator()._detector.detectMarkers(image)
    assert found[1].ravel().tolist() == [7]
    side = np.linalg.norm(found[0][0][0][0] - found[0][0][0][1])
    assert side / 300 * 25.4 == pytest.approx(170, abs=0.5)


def filmed(name):
    """Real pictures of the tag test page, put back where they were in the frame."""
    with tarfile.open(Path(__file__).parent / "fixtures/tagtest/pictures.tar.xz") as tar:
        png, info = (tar.extractfile(f"{name}.{kind}").read() for kind in ("png", "json"))
    sheet = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE)
    for f in json.loads(info)["frames"]:
        (x, y), (sx, sy, w, h) = f["at"], f["sheet"]
        cut = sheet[sy:sy + h, sx:sx + w]
        frame = np.full((352, 640), int(np.median(cut)), np.uint8)
        frame[y:y + h, x:x + w] = cut
        yield frame


def size(corners):
    return np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).mean()


@pytest.mark.parametrize("name, least", [("moving-b-3ft", 0.8), ("moving-b-6ft", 0.6),
                                         ("moving-b-9ft", 0.55)])
def test_finds_tags_blurred_by_motion(name, least):
    locator, before, sizes, frames = TagLocator(), 0, [], list(filmed(name))
    for frame in frames:
        found = locator.detect_all(frame)
        assert set(found) <= set(tagtest.MM)        # no tag that isn't on the page
        before += tagtest.MAIN in _search(locator._detector, frame)
        if tagtest.MAIN in found:
            sizes.append(size(found[tagtest.MAIN]))
    assert len(sizes) / len(frames) > least
    assert len(sizes) > 1.15 * before
    assert np.percentile(np.abs(sizes / np.median(sizes) - 1), 90) < 0.05


@pytest.mark.parametrize("name", ["still-3ft", "still-6ft", "still-9ft"])
def test_blur_tolerant_search_is_not_biased(name):
    locator = TagLocator()
    for frame in filmed(name):
        precise = _search(locator._detector, frame)[tagtest.MAIN]
        blurred = _grow(_search(locator._blur_detector, frame)[tagtest.MAIN], BLUR_SHRINK / 2)
        assert size(blurred) == pytest.approx(size(precise), abs=0.4)
        assert np.abs(blurred - (precise - 0.5)).max() < 1.5


GLARE = sorted((Path(__file__).parent / "fixtures/glare").glob("*.png"))


@pytest.mark.parametrize("path", GLARE, ids=lambda p: p.stem)
def test_reads_real_tags_washed_out_by_the_sun(path):
    """From the 2026-12-28 flights. The page's width shows how big the tag really is."""
    cut = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    image = np.full((352, 640), 150, np.uint8)
    image[100:100 + cut.shape[0], 250:250 + cut.shape[1]] = cut
    locator = TagLocator(Grid(1, 8, first=16))
    assert not locator._look(image)                 # the normal search can't
    assert list(locator.detect(image)) == [int(path.stem.split("tag")[1])]


STONES = Path(__file__).parent / "fixtures/stones"


@pytest.mark.parametrize("path", sorted(STONES.glob("*-tag*.jpg")), ids=lambda p: p.stem)
def test_reads_real_tags_touched_by_stones(path):
    image, locator = cv2.imread(str(path)), TagLocator(Grid(1, 8, first=16), level=math.radians(3))
    grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    assert not locator._look(grey) and not locator._look(cv2.erode(grey, tags.DARKEN))
    seen = locator.detect_all(image)
    assert list(seen) == [int(path.stem.split("tag")[1])]
    assert 2.2 < locator.solve(seen, 0).z < 3.2         # as in the pictures around it


@pytest.mark.parametrize("path", sorted(STONES.glob("*-none.jpg")), ids=lambda p: p.stem)
def test_finds_no_tag_where_there_is_none(path):
    assert TagLocator().detect_all(cv2.imread(str(path))) == {}


def test_a_page_seen_alone_gives_the_same_corners():
    locator, off = TagLocator(), []
    for i in range(12):
        image = degrade(view(0.05 * i - 0.3, 0.02 * i, 3, 0.1 * i), np.random.default_rng(i), 0.6)
        grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        usual, alone = locator._look(grey), locator._look_at_pages(grey)
        off += [np.abs(alone[k] - usual[k]).max() for k in alone.keys() & usual.keys()]
    assert len(off) > 10 and np.median(off) < 0.5 and max(off) < 3


def test_glare_correction_keeps_the_height():
    """White spread by about a pixel on every side of the black, as in the sun."""
    locator, off = TagLocator(), []
    for i in range(12):
        clean = view(0.05 * i - 0.3, 0.02 * i, 3, 0.1 * i)
        sunny = cv2.dilate(clean, np.ones((3, 3), np.uint8))
        big = cv2.cvtColor(sunny, cv2.COLOR_BGR2GRAY)
        darkened = locator._look(cv2.erode(big, tags.DARKEN))
        for tag, corners in locator.detect(clean).items():
            if tag in darkened:
                off.append(size(_grow(darkened[tag], GLARE_SHRINK / 2)) / size(corners) - 1)
    assert len(off) > 10 and abs(np.median(off)) < 0.045


def seen_from(grid, x, y, z, lean, way, rng, noise):
    """{ID: corners} of the tags in view, from a camera at (x, y, z) facing +y and leaning."""
    camera, out = TagLocator().camera, {}
    tip = cv2.Rodrigues(np.array([math.cos(way), math.sin(way), 0]) * lean)[0]
    for i in grid.ids:
        p = (camera.matrix @ tip @ np.diag([1, -1, -1.0]) @ (grid.corners(i) - (x, y, z)).T).T
        p = p[:, :2] / p[:, 2:]
        if (p >= 2).all() and (p <= (637, 349)).all():
            out[i] = p + rng.normal(0, noise, p.shape)
    return out


def test_expecting_a_level_camera_steadies_the_position():
    grid, rng = Grid(1, 8, first=16), np.random.default_rng(2)
    plain, level = TagLocator(grid), TagLocator(grid, level=math.radians(3))
    off = {plain: [], level: []}
    claimed = []
    for _ in range(300):
        x, y, z = rng.uniform(-0.5, 0.5), rng.uniform(-2, 2), 3.3
        seen = seen_from(grid, x, y, z, math.radians(abs(rng.normal(0, 3))), rng.uniform(0, 6.28), rng, 0.7)
        for locator, out in off.items():
            fix = locator.solve(seen, 0)
            if fix:
                out.append(math.hypot(fix.x - x, fix.y - y))
                if locator is level:
                    claimed.append(out[-1] / fix.error)
    assert len(off[level]) > 200
    assert np.percentile(off[level], 90) < 0.6 * np.percentile(off[plain], 90)
    assert (np.array(claimed) < 3).mean() > 0.95


def test_a_row_of_tags_still_corrects_part_of_a_real_tilt():
    grid, rng = Grid(1, 8, first=16), np.random.default_rng(2)
    seen = seen_from(grid, 0, 0, 7, math.radians(8), 0, rng, 0)
    fix = TagLocator(grid, level=math.radians(3)).solve(seen, 0)
    assert len(seen) >= 3 and abs(fix.y) < 0.6      # 0.98 m if the tilt were ignored
    assert abs(fix.y) < 3 * fix.error


def test_tags_in_the_wrong_order_are_noticed():
    grid, rng = Grid(1, 8, first=16), np.random.default_rng(2)
    locator = TagLocator(grid)
    seen = seen_from(grid, 0.1, 0, 4, math.radians(5), 1, rng, 0.7)
    a, b = sorted(seen)[:2]
    assert not any(locator.misplaced(seen).values())
    assert locator.misplaced({a: seen[b], b: seen[a]}) == {(a, b): True}        # swapped
    assert locator.misplaced({16: seen[a], 20: seen[b]}) == {(16, 20): True}    # as on 2026-12-28
    assert locator.misplaced({a: seen[a]}) == {}


@pytest.mark.parametrize("level", [None, math.radians(1)])
def test_an_exactly_square_tag_does_not_crash(level):
    """OpenCV's solver gives NaN for these corners. The picture is skipped."""
    left, top, right, bottom = 316, 48, 571, 303
    square = np.float32([(left, top), (right, top), (right, bottom), (left, bottom)])
    strip = Grid(columns=1, rows=8, first=16)
    assert TagLocator(strip, level=level).solve({18: square}, 0.0) is None
    square[0] += 0.1                # hardly less square, and fine
    assert TagLocator(strip, level=level).solve({18: square}, 0.0).z == pytest.approx(0.65, abs=0.02)
