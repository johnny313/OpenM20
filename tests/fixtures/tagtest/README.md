# Tag test pictures from the real M20

The `TAGTEST.md` page filmed with the real drone on 2026-12-26, indoors, propellers off.
Only the page is kept, cut out of the decoded greyscale frames without further loss. The full
recordings show a home and people, so they are not published.

The pictures are in `pictures.tar.xz`. The tests read it directly; to look at them, run
`tar -xJf pictures.tar.xz -C some/folder`.

| Files | What |
|---|---|
| `still-*` | drone propped up, every tenth frame |
| `moving-a-*` | hand-held; the page often left the picture, and those frames are missing here |
| `moving-b-*` | hand-held, page kept in view. The detector was tuned on this set |

Each `.png` holds many cut-outs. Its `.json` gives the distance and, for each one, the time, the
frame number, `at` (x, y in the 640x352 picture) and `sheet` (x, y, width, height in the PNG).
Between sightings the page's place is a guess, so a few cut-outs miss part or all of it.
Distances were measured in feet. The 12 ft one is probably about 5 inches too long, and nobody
has checked with a ruler that the big square was printed 170 mm wide.

## Measured on the full frames

Focal length 989 px, or 973 px without the 12 ft recording. Corner error when still: 0.27 px.

The big tag in `moving-b`, before and after adding the blur-tolerant search to `tags.py`:

| Speed in the picture | Before | After |
|---|---|---|
| under 30 px/s | 24 of 24 | 25 of 28 |
| 30-100 | 45 of 48 | 49 of 49 |
| 100-200 | 56 of 76 | 79 of 94 |
| 200-400 | 30 of 135 | 83 of 141 |
| all frames | 173 of 358 | 259 of 358 |

Finding more tags lets more frames be given a speed, so the totals differ. The blur-tolerant search
gave no false tags in 882 tag-free frames from the 2026-12-24 flight. On its own its corners are
half as precise (0.4-0.6 px), so it only fills in tags the precise search misses.
