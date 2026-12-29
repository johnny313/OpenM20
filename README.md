# OpenM20

Working out how the Monster M20 toy drone talks to its app, KY UFO, so it can be
flown by other software.

- [`REFERENCE.md`](REFERENCE.md): how the drone and app communicate, packet by packet
- `m20_sim/sim.py`: a fake drone for development, so you don't need the real one
- `m20_sim/protocol.py`: encodes and decodes the packets
- `m20_fly/`: software that flies the drone, following [`PLAN.md`](PLAN.md)
- `m20_sim/client.py`: `DroneClient`, latest video frame in, stick commands out
- `m20_sim/flysky.py`: flies the drone with a FlySky USB remote

To set up a development environment, see [`CONTRIBUTING.md`](CONTRIBUTING.md).

## Fake drone

It speaks the drone's protocol, simulates simple
flight and streams a drawn camera view.

```bash
pip install -e ".[dev]"
python -m m20_sim.sim --transport classic --variant gl --model-id 101    # same type as the tested M20
ffplay -fflags nobuffer rtsp://127.0.0.1:7070/webcam                 # in a second terminal
```

Use `--transport native` for the other connection type and `--variant tc` for the
shorter packets. `--loss 0.1` and `--reorder 0.2` imitate bad Wi-Fi. For
everything else, see `python -m m20_sim.sim --help`.

### What is real and what is made up

The real KY UFO app has flown the fake drone over the classic link (TC and GL) and
the native link (GL), so the packets match what the app expects.

With `--transport classic --variant gl`, these copy a [real flight](captures/2026-12-24-flysky/):
the drone's replies, the video format and frame rate, take off and landing times, and
how it turns.

With `--real`, it also leans and picks up speed as the real drone did on 2026-12-28 and 29. Its top speed
is still uncertain. Without `--real`, roll and pitch are invented, and much livelier than the real drone's.

Everything else is invented, including the climb speed and how long a link drop must last before the drone
lands (`--link-loss`). Don't tune anything to these. For how well the simulator matches the real flights, see
[`results/2026-12-29-review.md`](results/2026-12-29-review.md).

### Using it with the KY UFO app

The app only looks for a drone at fixed addresses. With the app running in
[Waydroid](https://waydro.id) on Linux, give your computer the drone's address:

```bash
sudo ip addr add 192.168.1.1/32 dev lo
python -m m20_sim.sim --transport classic --variant gl --model-id 101 --host 192.168.1.1
```

Start the fake drone before the app. Remove the address before joining a real
drone's Wi-Fi, or your computer will talk to itself:

```bash
sudo ip addr del 192.168.1.1/32 dev lo
```

The native link uses `192.168.169.1` instead, and needs a workaround described in
section 9 of the reference.

## Flying with a FlySky remote

Linux only. Needs `ffmpeg` for the video. Classic link and GL frames only.

```bash
python -m m20_sim.flysky --map      # teach it your sticks and switches (once)
python -m m20_sim.flysky            # show the sticks; sends nothing
python -m m20_sim.flysky --fly      # control the drone
scripts/fly_video.py --fly          # the same, with a video window
```

Read `python -m m20_sim.flysky --help` before flying. Take off and land are the same
bytes, and the drone never says whether it is flying, so "land" on a drone that is
already down makes it take off.

An earlier version of this code flew a real M20 on 2026-12-24. `client.py` has
changed since, and the current version has only been tested on the fake drone.
`scripts/fly_video.py` has no automated test.

## Flying the fake drone

Start it with a camera that looks down on a grid of AprilTags, then fly it from a
second terminal:

```bash
python -m m20_sim.sim --transport classic --variant gl --model-id 101 --camera down
python -m m20_fly.cli manual
```

It prints the position it works out from the tags; the fake drone prints the true one.
Each flight is recorded to `runs/`. Other commands:

```bash
python -m m20_fly.cli probe                              # is the drone there? can't move it
python -m m20_fly.cli replay tests/fixtures/takeoff.pcap # play a recorded flight
python -m m20_fly.cli sheets tags.pdf                    # tags to print
```

To test how far apart the tags can be, see [`COURSE.md`](COURSE.md).

These use the fake drone unless you add `--host 192.168.1.1`. Don't fly the
real drone with `manual` until the bench tests in phase 3A of [`PLAN.md`](PLAN.md) are done.

## Tests

The `client.py` and `flysky.py` tests also need `ffmpeg`.

```bash
python -m pytest -q tests
```
