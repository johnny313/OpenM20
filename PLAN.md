# OpenM20: automated flight, in three milestones for two developers

## Context

Build a simple Python framework that flies the Monster M20 by itself over the classic interface in `REFERENCE.md`. The drone reports no height, position, battery or flying state, so **video is our only feedback**. The camera points straight down at AprilTags lying flat on the ground.

| Milestone | Gate: done when |
|---|---|
| **M1 Initial setup** | Both developers can command the simulator, see its video, and replay the real flight capture |
| **M2 Simulated run** | A full mission flies itself in the simulator, with realistic lag, video gaps and every failsafe tested |
| **M3 First outside run** | The real drone takes off, hovers, visits two waypoints and lands without takeover |

**Two tracks.** Developer A owns *drone and control*: link, control, mission. Developer B owns *vision and position*: video, tags, estimator. Phases with the same number run in parallel.

```
        M1 Initial setup         M2 Simulated run          M3 First outside run
A       1A Link    1C Sim link   2A Control   2C Mission   3A Bench tests
   1.0                                                                     3C -> 3D -> 3E
B       1B Video   1D Tags       2B Position  2D Realism   3B Calibration
```

3A needs only 1A, and 3B needs only 1B and 1D, so drone work can start during M2.

## Known facts to build on

From `captures/2026-12-24-flysky/` unless noted. Unmarked values are solid; *(est.)* values need confirming.

- **Commands:** heartbeat `01 01` every 1 s; `03` + 20-byte GL frame every 50 ms, altitude hold on.
- **Replies:** always the same 11 bytes, about every 0.1 s, with gaps up to 2 s. They go on for at least 17 s after our last packet, so they don't prove that the drone hears us.
- **Take off / land:** the same bit toggles. Motors react in 0.3-0.5 s, lift-off at 1.2-1.4 s, landing takes about 3.5-4 s.
- **Yaw:** about 1.05 deg/s per stick unit, 0.1 s delay plus 0.2-0.3 s to build up.
- **Height:** responds after about 0.2 s plus 0.45 s to build up *(est.)*. **Roll/pitch:** accelerates at about 0.75 m/s² at 30 stick units, leaning 4-5°, which tilts the camera too. Top speed at 30 is 0.5-1.2 m/s, uncertain (flights of 2026-12-28 and 29).
- **Video:** RTP/JPEG type 65 over UDP, 640x352, 13 fps sent, about 11 fps received complete. Six gaps over 2 s in 14 min, the longest 9.8 s.
- **Lens:** 973 px focal length, 36° wide, from the 2026-12-26 tag test (the 12 ft recording left out). From 3 m up it sees about 2.0 x 1.1 m of ground.
- **Battery:** about 10 min in the air *(est.)*.
- **Link drop:** the drone lands itself. About 1 s without Wi-Fi was enough three times; the shortest gap that does it is unknown.
- **Unknown:** emergency stop in flight, obstacle avoidance, wind limits.

## Shared contracts (phase 1.0)

These go in `m20_fly/types.py`. Change them only by agreement; everything else is private to its owner.

| Type | Fields | From -> to |
|---|---|---|
| `Frame` | image, capture time, arrival time | video -> tags, flow |
| `PoseFix` | time, x, y, z, heading, tag IDs, error | tags -> estimator |
| `State` | time, position, velocity, heading, age of last fix | estimator -> control, mission |
| `Controls` | already in `m20_sim/protocol.py`; reuse it | control -> link |

Metres, seconds on one monotonic clock, radians. Origin at the centre tag, z up.

---

## M1: Initial setup

### 1.0 Project base (both, together)
- **Needs:** nothing.
- **Build:** `m20_fly/` package, `types.py`, dependencies (Python 3.13, OpenCV, NumPy, Pillow, pygame-ce, pytest), CI running the tests, `CONTRIBUTING.md` with setup steps and the ownership table. Update `REFERENCE.md` with the facts above.
- **Done when:** a fresh clone passes `python -m pytest -q tests` from the written steps alone.

### 1A Link (A)
- **Needs:** 1.0; existing `encode_flight`, `HEARTBEAT`, `LEAVE_FLIGHT`.
- **Build:** `link.py` (heartbeat, 20 Hz sender, replies; centres sticks if commands are over 300 ms old; counts late frames and records gaps over 100 ms), `record.py` (logs to `runs/`), `cli.py probe` and `cli.py manual`.
- **Done when:** keyboard flight works in the simulator, over 5 min at least 99.9% of gaps between frames are 50 ± 10 ms and none is over 100 ms, and a stalled caller triggers centred sticks.

### 1B Video and replay (B)
- **Needs:** 1.0; the capture files.
- **Build:** `video.py` (RTP/JPEG type 65, newest frame only, reconnects), `replay.py` (feeds a pcap through the same interface as live video and commands).
- **Done when:** replay recovers 8,822 complete frames from the capture. A short trimmed clip is saved as a test fixture.

### 1C Simulator matches the real link (A)
- **Needs:** 1.0. Can swap order with 1A.
- **Build:** in `m20_sim/sim.py`: the real 11-byte reply and timing, 640x352 type 65 video at 13 fps, measured take off, landing and yaw response.
- **Done when:** 1B's `video.py` reads simulator and capture with the same code, and tests compare the timing with the facts above.

### 1D Ground tags (B)
- **Needs:** 1.0 only; tests use rendered images.
- **Build:** `tags.py` (detection, grid map, drone pose from all visible tags, printable sheets), `m20_sim/ground.py` (downward camera view of the grid). Grid: 5 x 5 tags, 17 cm, 0.75 m apart.
- **Done when:** pose on rendered frames is within 5 cm at 3 m, including 10° of tilt.

**M1 gate:** `cli.py manual` flies the simulator while live tag positions print on screen, and `cli.py replay` plays the real flight.

---

## M2: Simulated run

### 2A Control (A)
- **Needs:** 1A. Uses the simulator's true position as a stand-in `State`, so it doesn't wait for 2B.
- **Build:** `control.py`: position error -> desired velocity (0.5 m/s limit) -> sticks, using a per-axis delay, gain and time constant from a config file. Roll and pitch limited to ±45.
- **Done when:** the simulated drone holds within 0.3 m and reaches waypoints using true position.

### 2B Position estimate (B)
- **Needs:** 1B, 1D. Uses the capture and rendered video, so it doesn't wait for 2A.
- **Build:** `flow.py` (ground motion between tags), `estimator.py` (Kalman filter that applies fixes at capture time, then replays later commands to estimate *now*).
- **Done when:** error is under 15 cm against simulator truth with 300 ms delay, and replaying the capture reproduces the measured yaw response.

### 2C Mission and failsafes (A)
- **Needs:** 1A and the `State` contract; 2A for full runs.
- **Build:** `mission.py`, with `mission.toml` for tags, waypoints and geofence. States: `READY -> TAKING_OFF -> ACQUIRE -> HOLD <-> GOTO -> LANDING -> LANDED`, plus `BLOCKED`, `LOST`, `STOPPED`. Implements the failsafe table below.
- **Done when:** every row of the table has a passing test.

### 2D Realistic simulator conditions (B)
- **Needs:** 1C, 1D.
- **Build:** options for wind, video delay, the capture's own video gaps, control loss and avoidance overrides; a scorer comparing our estimate with the true position.
- **Done when:** each condition can be switched on alone, and results repeat with a fixed seed.

**M2 gate:** joining 2A-2D, `cli.py fly mission.toml --host 127.0.0.1` completes 20 of 20 seeded runs with 300 ms delay, 10% loss, light wind and capture gaps. Each run either finishes the mission or lands safely by a failsafe; at least 18 finish, counting those that land because the video was really gone for over 5 s.

---

## M3: First outside run

### 3A Bench tests, propellers off (A)
- **Needs:** 1A, the drone. **Do this before any real flight controlled by this software, including `cli.py manual`:** if the laptop or Wi-Fi fails, only the drone's own behaviour protects it.
- **Do:** stop sending packets for 0.1, 0.3, 1 and 5 s and then for good, press emergency stop, and time the reactions.
- **Done when:** results are in `REFERENCE.md`, the simulator's defaults match them, and we have agreed whether losing the link in the air is safe enough to fly.

### 3B Calibration and carry test (B)
- **Needs:** 1B, 1D, the drone, a printed grid.
- **Do:** calibrate the lens with a checkerboard, measure video delay by filming a millisecond clock, and carry the drone by hand over the grid.
- **Done when:** position is within 10 cm at 2-3 m and the calibration is saved.

### 3C Manual flight over the grid (both)
- **Needs:** M2 gate, 3A, 3B.
- **Do:** fly by hand with the estimator running but not in control. Hover 20 s with centred sticks, then 1 s pulses of ±20, ±30, ±45 on each axis, then stop packets at low height. Fit real speeds with `cli.py identify`.
- **Done when:** the fitted model predicts a flight it wasn't fitted on, and the M2 gate still passes with that model in the simulator.

### 3D Automatic hover (both)
- **Needs:** 3C.
- **Done when:** the drone stays within 0.5 m for 30 s, three times in a row, in calm air.

### 3E First mission (both)
- **Needs:** 3D.
- **M3 gate:** take off, two waypoints, land, with no takeover, three times in a row. The logs are saved as new replay data.

**Flight-day setup:** near-calm air, clear area, camera set straight down, matte tags weighted against rotor wash, one person flying with takeover ready and one watching the software. Keep people clear and check local drone rules.

---

### Sparse-tag test (both)
[`COURSE.md`](COURSE.md) flies automatically before the M2 gate, to learn how far apart the tags can be. Its stages 1 and 2 stand in for 3C's manual flight; a person takes off, lands and can take over at any time. It uses `control.py`, `estimator.py` and `flow.py` through `steer.py`, with the speed measured in flight instead of the one in `control.toml`. In the simulator with gusts, ground tracking takes the typical error after a 6.6 m gap from about 1.2 m to 0.05 m.

---

## Failsafes (built in 2C, trusted by M3)

| Event | Action |
|---|---|
| Any pilot input | Manual control immediately |
| No position for 0.5 s | Stop, and hold against the learned wind by the estimate alone; land if it leaves the geofence |
| No position (or no video) for 5 s, or no tag 10 s after take off | Land |
| No reply for 2.5 s: link lost | Centre the sticks and hand over to the pilot; never press, because it may have landed itself |
| Commanded and observed motion disagree for 1 s | `BLOCKED`: centre sticks; land if not clear in 5 s |
| Outside geofence, sticks at limit 2 s (wind), or 5 min flown | Land |
| Still flying after a landing attempt | Hand over to the pilot |
| Link lost, in every command: no replies 2.5 s, or nothing sent 0.5 s | The pilot must look, and press twice, before the button works |
| Imminent danger | Emergency stop key; probably drops the drone |

Never send "land" when we believe the drone is down, because it would take off. Wait 5 s for visual evidence before pressing the toggle again.

## Limits to know

- Centring stale sticks only helps while our sender still runs. If the whole program, laptop or Wi-Fi stops, the drone lands itself.
- On the ground, the camera sees only blur, and below about 0.5 m a tag no longer fits. Take off and final landing rely on the drone.
- With the camera down, our software can't see obstacles. Onboard avoidance is only a backup.
- Tag sizing comes from synthetic tags pasted into real frames: 60 px wide (17 cm at 3 m) was always detected, even with heavy blur; 40 px was not. 3B confirms it with printed tags.

## Working together

- One branch and pull request per phase, reviewed by the other developer.
- Every phase ends with a passing test and a one-line demo command in its pull request, so the next person can start from there.
- Real flights: replay the log before changing any tuning.

## Open points

- `m20_sim/client.py` and `m20_sim/flysky.py`, from the client that made the capture, overlap with `m20_fly/link.py` and `video.py`. Agree which link to keep, and move the FlySky remote onto it, before M3 relies on it for takeover.
- **Settle before `mission.py` flies for real: what to do when only the video is lost.** The drone lands itself when it stops hearing us (REFERENCE.md, section 11). Since 2026-12-28 no command presses the button after a link drop, and the pilot's first press is held back. But replies go on for at least 17 s after our last packet, so they don't prove that the drone hears us. If it stops hearing us and we lose only the video, `mission.py` still presses "land" after 5 s, which can make it take off again: `test_known_risk_land_can_make_a_self_landed_drone_take_off`.
- `mission.py`'s "land after 5 s without a position" doesn't suit sparse tags; how unsure the position is would be a better test.
