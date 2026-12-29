# Sparse-tag test

How far apart can the tags be if the drone flies known distances and bearings between them,
and uses each tag to correct its drift? One flight, one battery, simplest moves first.

A person takes off, lines up and lands. Number keys start stages, in which the code flies.
**Any flight key takes over at once.** The tags never move: the steering is told to ignore
most of them, while all of them count for the safety limits and for judging the result.

| Key | Stage | Tags the steering may use |
|---|---|---|
| 1 | Hover, sticks centred, 20 s | none: measures drift |
| 2 | Short pushes forward and back, 9 s, keeping gently to the line and heading | all: measures speed. Optional: the steering uses the response seen in the flights of 2026-12-28 and 29 |
| 3 | Hold position over the middle, 20 s | all |
| 4 | Line up, then fly the strip and back | all |
| 5 | Same | every 1.5 m |
| 6 | Same | every 3.0 m |
| 7 | Same | only the ends, 5.25 m apart |

**Stages 4 to 7 line up by themselves.** Press the key with any tag in view, up to 0.9 m off the line and
45 degrees turned; within 0.7 m is much safer, because further out the tags leave the picture. Height stays
yours: about 3 m. The code uses every tag to get onto the line and face along it, flies to 0.2 m past tag 23,
and waits until it is within 0.35 m, slower than 0.3 m/s and within 10 degrees for 1 s, with tag 23 in
view. Only then are tags hidden: the window changes from "lining up" to "go". After 30 s without
getting steady it says "could not line up" and you have control. In light simulated wind it took 5 s, at
times 11 s. Nothing seen while lining up counts towards the result.

Between tags the code follows the ground in the picture, so it notices gusts. The pages of
ignored tags are masked out, or tracking would get help that bare ground doesn't give. Fly over
asphalt, not gravel. The drone can't send pictures over 32 kB and closes the video instead. Gravel
gives 28 kB or more, asphalt about 17 kB; the window shows the size and says TOO BIG. Keep the strip
2 m or more from any gravel. A perfectly plain floor may be too smooth for tracking.

A stage ends with the sticks centred and "You have control" if video stops for 1 s, no tag
is read for 1.5 s (4 s while the code can follow the ground in the picture), height leaves 2 to 4 m (no stage starts below 2.5 m), the drone is over 0.8 m off the line (1.1 m while lining up), or an expected
tag hasn't shown up 1 m past where it should be. It also ends, and none will start, while the window
says CHECK THE TAGS: two tags in view don't lie as they should. Failing stages 6 and 7 is a result, not a fault.

## If it says LINK LOST

The drone lands itself when the link drops. Take off and land are the same button, so
pressing it after that would make it **take off again**. The first press is therefore held
back. **Look at the drone**, and press again within 10 s only if it is flying.

**NO VIDEO** is different: the drone usually flies on, any stage ends, and SPACE lands at once.
Watch the drone, not the window. If it has already landed, don't press SPACE.

**A Mac drops the link by itself.** The drone's Wi-Fi has no internet, and macOS may "repair" that by
reconnecting (`DNSFailureRecovery` in its log). It did so in three flights on 2026-12-28 and 29, 58 to 88 s
after joining the Wi-Fi, for about 1 s, and each time the drone landed itself. Every recorded case came
once per joining, so until this is fixed: join, then wait 2 minutes on the ground before take off, and
don't rejoin. That is a precaution, not a proven cure. After a flight, this shows whether it happened:

```bash
/usr/bin/log show --last 30m --predicate 'process == "kernel" AND eventMessage CONTAINS "DNSFailureRecovery"'
```

## Prepare

1. The test uses tags 16 to 23, the last eight pages of the earlier 24-page print. Ignore the
   position printed on them. To print them again:
   `python -m m20_fly.cli sheets strip.pdf --columns 1 --rows 8 --spacing 0.75 --first 16`.
   Print at 100% on matte paper and check that a black square is 170 mm wide.
2. Tape each one flat to something stiff. Prefer shade or cloud: in bright sun the white paper
   spreads over the black, and heights read about 4% too high.
3. Lay them in one straight line, flat and weighted down: tag 23 at the start, then 22, 21, 20,
   19, 18, 17, and 16 at the far end, 0.75 m between centres, every arrow pointing to the far
   end. Run a string or tape along the middle, and check that tags 23 and 16 are 5.25 m apart.
   Tape down all four edges: wind folded a page over on 2026-12-28.

## In the simulator

```bash
python -m m20_sim.sim --transport classic --variant gl --model-id 101 --camera down \
    --columns 1 --rows 8 --spacing 0.75 --first 16 --video-delay 0.1 \
    --real --gusts 0.35 --gust-time 0.5 --turning 0.3 --truth truth.jsonl
python -m m20_fly.cli course        # in a second terminal
```

`--real` makes it lean and pick up speed as the real drone did, and the options after it give light wind.
The camera leans with the drone, which at 3 m looks like jumping 0.2 m the wrong way; the steering corrects
for that. With steering that didn't, the simulator failed most stages, as the real flight of 2026-12-29 12:32 did. `python scripts/stage_trials.py` flies every stage many times, in gusts of 0.45 and 0.6 m/s, and says how often each finishes and how far out the position was while tags were hidden. Add `--check runs/<time>` to compare it with a real flight.

Afterwards move `truth.jsonl`, the simulator's true position, into the new folder in `runs/`.

## With the drone

First, **propellers off**:

- Press take off, then emergency stop (X). Do the motors stop?
- The camera starts facing forward. Press C, wait 2 s, and see whether it now looks down; if not,
  try V. Each key switches back on the next press. They are the app's own commands, but untried on
  this drone, and work only on the ground.
- Motors off, hold the drone level about 1.5 m above tag 19, camera down, front towards tag 16.
  In the window, does x rise when you move it to its right, y when you move it forward, and
  the height when you lift it?
- Still with the motors off, carry the drone along the whole strip, 2.5 to 3 m up if you can, so that
  two tags at a time are in the picture. Do all eight numbers appear, without CHECK THE TAGS? It can
  only judge tags that it sees together.
- Is the picture size in the window well under 28 kB when you hold the drone over the surface?
- `python -m pytest -q tests/test_link.py -m slow` passes on the laptop you will use.

Then fly: bright daylight (no stage starts when the pictures are too blurred), near-calm air, clear flat ground, people kept back, local rules checked, camera
straight down. One person flies and one watches.

1. Keep the laptop lid open: a sleeping laptop drops the link. On a Mac, prevent idle sleep with
   `caffeinate -di python -m m20_fly.cli course --host 192.168.1.1`; elsewhere leave out
   `caffeinate -di`.
2. Turn the camera down with the key that worked. SPACE to take off, W to climb to about 3 m,
   line up over the middle, facing tag 16.
   Tap the right and up arrows first: x must rise, then y. If either falls, land, because the
   code would steer the wrong way.
3. Stages 1 to 7 in order. Line up again after 1 and 2. Stages 4 to 7 fly to tag 23
   themselves; wait for "go" in the window. Go on only if the last stage looked controlled, and repeat stage 2
   or land if it says the drone is much livelier than expected.
4. **Land by 3 minutes**, whatever is left, until we know why the drone fell on 2026-12-28, 232 s after
   take off, with the sticks centred and the link working.

## Afterwards

Fill in `notes.md` in the run's folder and **back the folder up the same day**; git ignores
`runs/`. Findings go in `results/`.

**Record the standard measure**, how far out the position is while tags are hidden, after each flight and after each
committed change to finding tags, tracking or estimating position:

```bash
python scripts/position_error.py runs/<time> --save     # a new flight
python scripts/position_error.py --save                 # new code, on every flight in the table
```

It adds to `results/position-error.csv`; commit that file. Compare versions of the code by `replayed_m`, on the same flight, and
flights by `as_flown_m`. Neither shows how well the drone was steered: for that, see the stages finished.

In `events.jsonl`:

| Event | What |
|---|---|
| `fix` | position from all tags, one picture at a time, corrected for leaning while stages 2 to 7 run. The picture arrived `age` seconds before `time` |
| `nav` | what the steering believed, its target and its sticks |
| `found` | how far off it was when a tag reappeared, and after how long. `blind_dx`, `blind_dy`: the same without ground tracking |
| `lined up` | the tags are hidden from here on; how long lining up took and where it was |
| `measured` | speed, lag, delay and drift from stage 2 |
| `stage`, `stage end` | which rows it could use; whether it finished, or why not |

**Trust `nav` over `fix`.** In the simulator one tag alone puts the drone about 25 cm out, and
two in a line about 9 cm, because a small tilt looks like a small move. On the real drone one tag was
far worse, typically 40 cm, so the code now expects the drone to be within about 3 degrees of level.
A steady lean of 5 degrees at 3 m then reads as up to 25 cm. The steering's own position,
which blends tags with ground tracking, was typically 2 to 11 cm out. `found` includes the error of
the tag that reappeared. One flight gives a first estimate, not proof of reliability.
