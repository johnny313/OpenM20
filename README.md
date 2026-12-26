# OpenM20

Working out how the Monster M20 toy drone talks to its app, KY UFO, so it can be
flown by other software.

- [`REFERENCE.md`](REFERENCE.md): how the drone and app communicate, packet by packet
- `m20_sim/sim.py`: a fake drone for development, so you don't need the real one
- `m20_sim/protocol.py`: encodes and decodes the packets
- `m20_sim/client.py`: `DroneClient`, latest video frame in, stick commands out
- `m20_sim/flysky.py`: flies the drone with a FlySky USB remote
- [`PLAN.md`](PLAN.md): the plan for automated flight

## Fake drone

Needs Python 3.11+ and Pillow. It speaks the drone's protocol, simulates simple
flight and streams a drawn camera view.

```bash
pip install pillow
python -m m20_sim.sim --transport classic --variant gl --model-id 101    # same type as the tested M20
ffplay -fflags nobuffer rtsp://127.0.0.1:7070/webcam                 # in a second terminal
```

Use `--transport native` for the other connection type and `--variant tc` for the
shorter packets. `--loss 0.1` and `--reorder 0.2` imitate bad Wi-Fi. For
everything else, see `python -m m20_sim.sim --help`.

### What is real and what is made up

The real KY UFO app has flown the fake drone over the classic link (TC and GL) and
the native link (GL), so the packets match what the app expects.

The flying itself is invented: speeds, and what happens when the link drops
(`--link-loss`). Its replies also differ from the real drone's in content and rate.
Don't tune anything to these. The GL take off/land bit does toggle on the real M20,
as it does here by default.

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

## Tests

Needs `ffmpeg` too.

```bash
pip install pytest
python -m pytest -q tests
```
