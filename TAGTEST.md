# Tag test

Measures three numbers we have only estimated: the lens's focal length, the smallest tag
the camera reliably finds, and how accurately it places tag corners. The report uses them
to compare grid spacings.

**Take the propellers off.** Nothing flies, and the software only sends heartbeats, which
can't start the motors.

## Prepare

1. `python -m m20_fly.cli tagtest sheet tagtest.pdf`
2. Print it at 100% on matte paper ("actual size", not "fit to page"). Check with a ruler
   that the big black square is **170 mm** wide.
3. Tape it flat to a board or wall, in daylight like you will fly in.
4. Turn the drone on and join its Wi-Fi.
5. Check the connection: `python -m m20_fly.cli probe --host 192.168.1.1`

## Record

Prop the drone up so the camera faces the page squarely, and measure from the camera lens
to the page with a tape measure, to the nearest centimetre. Press SPACE when the whole page
is in the picture.

```bash
python -m m20_fly.cli tagtest record --host 192.168.1.1 --distance 1
```

Repeat with `--distance` 1.5, 2, 3, 4 and 5, keeping the drone still. Then hold the drone in your hand
and move it at 1, 2 and 3 m, adding `--moving`. Start slowly and speed up, keeping the page in
the picture.

Each recording takes 10 s. To redo one, delete its folder in `runs/tagtest/`.

## Result

```bash
python -m m20_fly.cli tagtest report
```

- **Focal length:** a misfit over about 2% means a distance was measured wrongly.
- **Reliable from:** the smallest size found at least 95% of the time. "Fast" matters most,
  because the drone will be moving.
- **Spacing table:** how often no tag or only one is in view, and how often the position is
  within 5 cm. These rows are calculated from your measurements, not measured directly.

This doesn't measure lens distortion or video delay, and hand movement is not the same as
motor vibration. Phase 3B covers those.
