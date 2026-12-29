# Monster M20 / KY UFO reference

Everything known about how the Monster M20 toy drone and its Android app,
**KY UFO** (`com.cooingdv.kyufo` 1.9.0), talk to each other.

**Contents:**
[1 Quick facts](#1-quick-facts) ·
[2 Connections](#2-connections) ·
[3 Packet index](#3-packet-index) ·
[4 Flight frames](#4-flight-frames) ·
[5 Classic link](#5-classic-link) ·
[6 Classic video](#6-classic-video) ·
[7 Native link](#7-native-link) ·
[8 Model IDs](#8-model-ids) ·
[9 App behaviour](#9-app-behaviour) ·
[10 Safety](#10-safety) ·
[11 Unknowns](#11-unknowns) ·
[12 Sources](#12-sources) ·
[13 Measured flight behaviour](#13-measured-flight-behaviour)

### How each fact is known

| Tag | Meaning |
|---|---|
| **[D]** | Seen with a real M20 |
| **[P]** | Measured in the packet capture of a real M20 flight, `captures/2026-12-24-flysky/` |
| **[R]** | Seen by running the real app against a simulated drone |
| **[C]** | Read in the app's decompiled code or disassembly |
| **[I]** | Inferred, not confirmed |

A tag on a heading or table covers everything under it unless marked otherwise.
**[C]** and **[R]** describe what the *app* does. They do not prove what the
drone does with it. For that, look for **[D]** and **[P]**. Values marked *(est.)*
still need confirming.

Bytes are hexadecimal. `u16`, `u32` and `u64` are unsigned integers.

---

## 1. Quick facts

The M20 that was tested:

| | | |
|---|---|---|
| Wi-Fi name | `FLOW-UFO-xxxxxx` | [D] |
| Wi-Fi security | none (open), 2.4 GHz, seen on channel 2 | [D] |
| Drone address | `192.168.1.1` | [D] |
| Address given to the phone/PC | `192.168.1.100/24` by DHCP | [D] |
| Link type | **classic** | [D] |
| Model ID | **101** (`65`), shown by the app as `Ver:1.9.0.101` | [D] |
| Flight frame format | **GL**, 20 bytes; follows from ID 101 | [D] + [C] |
| Video | `rtsp://192.168.1.1:7070/webcam`, 640 x 352 | [D] |
| Control | UDP port 7099 | [D] + [C] |
| Flies with KY UFO 1.9.0 | yes | [D] |

The shortest description of flying it:

1. Join the drone's Wi-Fi.
2. Send `01 01` to `192.168.1.1:7099` every second.
3. Open the RTSP URL for video.
4. Send `03` + a GL flight frame every 50 ms.
5. Send `08 01` when leaving flight mode.

---

## 2. Connections

The app supports two unrelated links and starts both at launch. Whichever gets
an answer is used. [C]

| | Classic (the tested M20) | Native |
|---|---|---|
| Drone address | `192.168.1.1` | `192.168.169.1` |
| Control | UDP 7099 | inside video acknowledgements, UDP 8800 |
| Video | RTSP, TCP port 7070 | JPEG pieces, UDP 8800 |
| App code | Java + IJKPlayer | `libuav_gl.so`, `libuav_tc.so` |

Each link can carry either of two flight frame formats:

| Format | App's type number | Size |
|---|---|---|
| **TC** | 10 | 8 bytes |
| **GL** (the tested M20) | 2 | 20 bytes |

The app always uses an ephemeral local port and receives replies on the same
socket. Nothing is encrypted, and no login was found on either link. [C]

---

## 3. Packet index

### Classic, app to drone (UDP 7099)

| Bytes | Purpose | When | |
|---|---|---|---|
| `01 01` | heartbeat | every 1000 ms from app start | [C][R] |
| `03` + flight frame | sticks and buttons | every 50 ms in flight mode | [C][R] |
| `08 01` | leave flight mode | once | [C][R] |
| `06 01` | select camera 1 | on camera switch | [C] |
| `06 02` | select camera 2 | on camera switch | [C] |
| `09 01` / `09 02` | switch screen | see section 5 | [C] |

### Classic, drone to app (UDP 7099)

| First byte | Purpose | |
|---|---|---|
| model ID | identifies the drone; more status in bytes 1 and 2 | [C], ID 101 [D] |
| `66` | photo/record button pressed on the physical remote | [C] |

### Native, app to drone (UDP 8800)

| Starts with | Purpose | |
|---|---|---|
| `ef 00 04 00` | start session | [C][R] |
| `ef 02` | video acknowledgement **and** flight control | [C], GL [R] |
| `ef 04` | settings: Wi-Fi name, channel, and so on | [C] |
| `ef 08 08 00` | acknowledge a control message (TC only) | [C] |
| `ef 10 08 00` | query information (TC); no caller found | [C] |
| `ef 20` | raw custom command (GL); no caller found | [C] |

Commands carried inside `ef 02`:

| Command | Purpose | |
|---|---|---|
| `66 ...` | flight frame, without the classic `03` prefix | [C][R] |
| `63` | model ID received | [C][R] |
| `64` | first video frame received | [C][R] |
| `65` | leave flight mode | [C][R] |

### Native, drone to app (UDP 8800)

| Starts with | Purpose | |
|---|---|---|
| `93 01` | video fragment | [C] |
| `93 02` | command acknowledgement (TC only) | [C] |
| `93 04` | control message: model ID, remote buttons | [C] |
| `93 08` | answer to `ef 10` (TC only) | [C] |

---

## 4. Flight frames

Sent 20 times a second in flight mode. They hold the full current state, not
changes, so a lost packet is corrected by the next one. [C]

### Axes

| Name here | App's name | Stick | Above `80` means |
|---|---|---|---|
| ROLL | B1 | right stick, left/right | right |
| PITCH | B2 | right stick, up/down | forward |
| THROTTLE | ACC | left stick, up/down | up |
| YAW | TURN | left stick, left/right | turn right |

- Centre is `80` (128). Range is 1 to 255. A throttle of 1 is sent as 0. [C]
- Each direction was checked by moving the app's sticks up and right. [R]
  The movement names follow the usual stick layout. [I]
- Roll and pitch are scaled by the app's speed setting: ±45 at 30% (default),
  ±60 at 60%, ±127 at 100%. Throttle and yaw always use ±127. [C]
- The app has a yaw dead zone: 104 to 152 is sent as 128. [C]
- The app's trim sliders shift the centre slightly, for example yaw `82`. [R]

### GL frame, 20 bytes

```
offset  0   1   2     3      4         5    6       7       8..17   18   19
        66  14  ROLL  PITCH  THROTTLE  YAW  FLAGS1  FLAGS2  00 x10  CHK  99

CHK = ROLL ^ PITCH ^ THROTTLE ^ YAW ^ FLAGS1 ^ FLAGS2
```

`14` is the length, 20.

| Byte | Bit | Meaning | Held for | |
|---|---|---|---|---|
| FLAGS1 | `01` | take off **or** land | 1000 ms | [C][R] |
| | `02` | emergency stop | 1000 ms | [C][R] |
| | `04` | gyro calibration | 2000 ms | [C] |
| | `08` | flip; nothing in the GL screen sets it | | [C] |
| | `10` | light; nothing in the GL screen sets it | | [C] |
| FLAGS2 | `01` | headless mode | while on | [C] |
| | `02` | altitude hold; the GL screen always sets it | constant | [C][R] |

#### Worked example

Hovering, sticks centred, altitude hold on:

```
66 14 80 80 80 80 00 02 00 00 00 00 00 00 00 00 00 00 02 99
```

| Byte | Value | Meaning |
|---|---|---|
| 0 | `66` | start marker |
| 1 | `14` | length, 20 |
| 2 | `80` | roll centred |
| 3 | `80` | pitch centred |
| 4 | `80` | throttle centred |
| 5 | `80` | yaw centred |
| 6 | `00` | no buttons pressed |
| 7 | `02` | altitude hold on |
| 8 to 17 | `00` | unused |
| 18 | `02` | checksum: `80 ^ 80 ^ 80 ^ 80 ^ 00 ^ 02` |
| 19 | `99` | end marker |

Pressing take off changes only byte 6 and the checksum:

```
66 14 80 80 80 80 01 02 00 00 00 00 00 00 00 00 00 00 03 99
                  ^^                                  ^^
```

The app sends this for about 1 second, then goes back to the first frame. Landing
sends exactly the same bytes. On the classic link each frame is sent with `03` in
front, 21 bytes in total.

### TC frame, 8 bytes

```
offset  0   1     2      3         4    5      6    7
        66  ROLL  PITCH  THROTTLE  YAW  FLAGS  CHK  99

CHK = ROLL ^ PITCH ^ THROTTLE ^ YAW ^ FLAGS
```

| Bit | Meaning | Held for | |
|---|---|---|---|
| `01` | take off | 1000 ms | [C][R] |
| `02` | land | 1000 ms | [C][R] |
| `04` | emergency stop | 1000 ms | [C][R] |
| `08` | flip | 600 ms | [C] |
| `10` | headless mode | while on | [C] |
| `20` | never set | | [C] |
| `40` | light; the TC screen always sets it | constant | [C][R] |
| `80` | gyro calibration | 2000 ms | [C] |

**TC idle throttle depends on altitude hold.** With it off (the app's default)
idle throttle is `00`; with it on, `80`. [C][R]

**TC flip:** the flip bit is set, roll or pitch is forced to `ff` or `01` for the
direction, and the sticks are ignored for 600 ms. [C]

### Examples, as sent on the classic link

| Action | GL | TC (altitude hold on) |
|---|---|---|
| idle | `03 66 14 80 80 80 80 00 02 00x10 02 99` | `03 66 80 80 80 80 40 40 99` |
| take off | `03 66 14 80 80 80 80 01 02 00x10 03 99` | `03 66 80 80 80 80 41 41 99` |
| land | `03 66 14 80 80 80 80 01 02 00x10 03 99` | `03 66 80 80 80 80 42 42 99` |
| emergency stop | `03 66 14 80 80 80 80 02 02 00x10 00 99` | `03 66 80 80 80 80 44 44 99` |
| calibrate gyro | `03 66 14 80 80 80 80 04 02 00x10 06 99` | `03 66 80 80 80 80 c0 c0 99` |
| headless | `03 66 14 80 80 80 80 00 03 00x10 03 99` | `03 66 80 80 80 80 50 50 99` |
| forward, 30% | `03 66 14 80 ad 80 80 00 02 00x10 2f 99` | `03 66 80 ad 80 80 40 6d 99` |
| right, 30% | `03 66 14 ad 80 80 80 00 02 00x10 2f 99` | `03 66 ad 80 80 80 40 6d 99` |
| turn right, full | `03 66 14 80 80 80 ff 00 02 00x10 7d 99` | `03 66 80 80 80 ff 40 3f 99` |
| up, full | `03 66 14 80 80 ff 80 00 02 00x10 7d 99` | `03 66 80 80 ff 80 40 3f 99` |

`00x10` stands for ten zero bytes. Idle, take off, land and stop match packets
sent by the app (the TC ones had yaw trim at `82`, which also changes CHK). The
others are computed from the layout.

---

## 5. Classic link

### Session [C]

1. Open a UDP socket to `192.168.1.1:7099`.
2. Send `01 01` at once, then every 1000 ms. This does not wait for video.
3. If nothing has arrived after 1500 ms, close the socket, and open a new one
   500 ms later.
4. Read the model ID from the replies and choose TC or GL (section 8).
5. In flight mode, send `03` + a flight frame every 50 ms.
6. On leaving flight mode, send `08 01` once. Heartbeats continue.

### `06`: camera select [C]

`06 01` or `06 02`. Reply byte 1 (below) decides how the app restarts video
afterwards: immediately, or after a delay of 600 ms.

### `09`: screen switch [C]

`09 01` when the app believes screen 2 is active, `09 02` when it believes
screen 1 is active. Sent by the screen button, and also after a photo or video
request from the drone. What the drone does with it is unknown.

### Replies [C]

The app reads at most 20 bytes.

**What the tested M20 sends [P].** Always the same 11 bytes, whether flying or not:

```
65 02 31 46 31 46 00 00 00 00 00
```

They start after the first heartbeat and go to the port that sent the latest one. They
are not answers to heartbeats: they arrive every 80 to 100 ms at any point between two
of them. Gaps reach 2 s. They show that we hear the drone,
not that it hears us (section 13).

**Status reply**, when byte 0 is not `66`:

| Byte | Meaning |
|---|---|
| 0 | model ID |
| 1 | camera switch mode, 1 or 2 |
| 2 | current camera/screen, 1 or 2 |
| 2, model 100 only | screen orientation: 1 or 3 landscape, 2 portrait |
| 2, TC only | `4d` photo button, `58` video button on the remote |

On the tested M20, byte 2 = `31` does not fit this table. The battery ran out at the end
of the captured session and the replies did not change, so they give no battery level or
early warning. The video carries no extra data either: no RTP extensions, and only 0 to
3 zero padding bytes after each JPEG. [P]

**Remote button reply**, when byte 0 is `66` (GL screen). Every form only
presses the app's own photo or record button:

| Form | Condition | Values |
|---|---|---|
| byte 1 = `00` | bytes 2 and 9 equal | 1 = first button, 2 = second button |
| byte 1 = `2a` | byte 2 | 1 = first button, 2 = second button |
| 10 or 15 bytes long | byte 4 | 2 = first button, 4 = second button |

**No battery, height, attitude, position or flight-state data was found** in any
reply handler that was read.

---

## 6. Classic video

- `rtsp://192.168.1.1:7070/webcam`, no username or password. [C][D]
- 640 x 352 on the tested M20. [D]
- The app plays it with a modified IJKPlayer and takes each received frame as a
  complete image, passing it straight to Android's image decoder. [C]
- The stream is RTP/JPEG (RFC 2435) over UDP. FFmpeg opens it directly. [P]
- A simulated RTP/JPEG stream plays correctly in the app. [R]
- **The drone can't send a picture over about 32 kB: it closes the RTSP connection instead,** and each
  new one closes after about 0.4 s until the view gets simpler. It compresses harder as detail grows,
  and this happens once that is at its limit (last value of the second table 241). None of 11,414
  pictures had more than 32,173 bytes of image data; 33 of 35 hang-ups came at that limit and 2 just
  after take off. Control replies go on as usual. Seen over gravel on 2026-12-28. [P for the sizes and
  hang-ups, I for the cause]

What the drone sends [P]:

| | |
|---|---|
| Payload type | 26 |
| JPEG type | 65: 4:2:0 with restart markers |
| Restart interval | 40 blocks, one row of the picture; count field `ff ff` |
| Quality | 255: the first packet of each frame carries both quantization tables, 128 bytes |
| JPEG data per packet | up to 1400 bytes |
| Frame rate | about 13 fps sent, about 11 fps received complete |
| Timestamps | 90 kHz clock, usually 6930 or 6840 apart |
| Gaps | six over 2 s in 14 min, the longest just under 10 s |

FFmpeg's client sent `OPTIONS` every 30 s to keep the session open.

---

## 7. Native link

Not used by the tested M20. Other drones that work with KY UFO may use it. All
integers are **little-endian** unless noted. The library contains the text
`Hello from Bouffalolab !`, so it probably derives from Bouffalo Lab BL60x sample
code. [I]

### Session [C]

1. Send `ef 00 04 00` about every 100 ms until the first video fragment.
2. While active, send an `ef 02` acknowledgement about every 25 ms.
3. After more than 3000 ms with no fragment, reset and return to step 1.

Commands are refused until the first fragment arrives.

### `93 01`: video fragment [C]

| Offset | Size | Field |
|---|---|---|
| `00` | 1 | `93` |
| `01` | 1 | `01` |
| `02` | 2 | total packet length |
| `08` | 8 | frame sequence, starting at 1 |
| `18` | 8 | reference sequence; the app reports only on frames above it |
| `20` | 4 | fragment index, from 0 |
| `24` | 4 | fragment count |
| `28` | 4 | JPEG body length of the whole frame |
| `2c` | 2 | width |
| `2e` | 2 | height |
| `30` | 1 | JPEG quality: 5, 10, 25, 50, 75 or 100 |
| `34` | 2 | camera status; `01 01` means GL, anything else TC |
| `38` | up to 1024 | JPEG body data |

Bytes not listed are not read by the parts of the app that were examined.

Example header (frame 1, fragment 0 of 12, 640 x 360, quality 50, GL):

```
93 01 38 04 00 00 00 00 01 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
00 00 00 00 0c 00 00 00 18 2e 00 00 80 02 68 01
32 00 00 00 01 01 00 00
```

**Rebuilding the JPEG.** The drone sends no JPEG header:

1. Take the app's built-in 605-byte header for the quality value. Standard JPEG
   tables with 4:4:4 sampling reproduce all six headers exactly.
2. Write height at header offset `91` and width at `93`, both **big-endian** u16.
3. Append each fragment at `index * 1024`. The last holds
   `body length % 1024` bytes. If that is 0, GL copies all 1024 bytes and TC
   copies none, which is an app bug.
4. Append `ff d9`.

**Rules for a sender**, or the app's video stalls:

- Sequences start at 1 and never skip. Frames are delivered strictly in order.
- At most 4 frames may be open at once. Frame `n` uses slot `(n - 1) & 3`.
- Every frame needs at least 2 fragments.

### `93 02`: command acknowledgement, TC only [C]

A u32 at offset `04` holds the command sequence being acknowledged.

### `93 04`: control message [C]

| Offset | Size | Field |
|---|---|---|
| `00` | 2 | `93 04` |
| `02` | 2 | total packet length |
| `04` | 4 | message sequence |
| `08` | 2 | payload length |
| `0c` | n | payload |

- TC: the model ID is payload byte 0. Values `4d` and `58` are not taken as IDs.
- GL: the model ID is payload byte 1.
- The TC library answers with `ef 08 08 00` + the sequence. GL does not answer.

Computed example announcing GL model 101:
`93 04 0e 00 01 00 00 00 02 00 00 00 00 65`

### `93 08`: query response, TC only [C]

Passed whole to a callback. No query is ever sent by the app, so its contents
are unknown.

### `ef 02`: acknowledgement and control [C], GL checked [R]

Flight data has no packet of its own. The latest command is copied into **every**
acknowledgement and repeats until replaced.

| Field | Size | TC offset | GL offset |
|---|---|---|---|
| `ef 02` | 2 | `00` | `00` |
| total packet length | 2 | `02` | `02` |
| `02 02 00 01` | 4 | `04` | `04` |
| number of entries | 1 | `08` | `08` |
| command sequence, +1 per new command | 4 | `0c` | `0c` |
| command length | 2 | none | `10` |
| command | | `10`, 8 max | `12`, 64 max |
| video settings | 5 | `18` | `52` |
| entries | | `20` | `58` |

With no entries the packet is 36 bytes on TC (it carries 4 extra zero bytes) and
88 on GL.

**Video settings** are four quality values, then the camera index (0 or 1):

| | Bytes |
|---|---|
| TC default | `00 00 00 00 00` |
| GL default | `19 32 23 4b 00` |
| GL, after 640-wide video is seen | `32 32 19 32 00` |

The first two values must each be 5, 10, 25, 50, 75 or 100, first not above
second. The third must be nonzero and below the fourth.

**Each entry** describes one video frame:

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | frame sequence |
| 8 | 4 | 0 partial, 1 complete, 2 skipped [I], 3 please send this frame |
| 12 | 4 | entry length, including the bitmap |
| 16 | 4 × n | bitmap of received fragments, for states 0 to 2; unused bits are 1 |

The frame currently arriving is left out unless no fragment has come for 20 ms.
The app then also requests the next frame, provided no entry is partial or
already a request.

GL idle flight packet with no entries, 88 bytes, as sent by the app [R]:

```
ef 02 58 00 02 02 00 01 00 00 00 00 03 00 00 00
14 00 66 14 80 80 80 80 00 02 00 00 00 00 00 00
00 00 00 00 02 99 00 00 00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
00 00 32 32 19 32 00 00
```

Two entries, "frame 1 complete, please send frame 2" [R]:

```
01 00 00 00 00 00 00 00  01 00 00 00  14 00 00 00  ff ff ff ff
02 00 00 00 00 00 00 00  03 00 00 00  10 00 00 00
```

### `ef 04`: settings [C]

> **Careful:** this appears to change the drone's Wi-Fi name and channel. It has
> never been sent to a drone, and there is no known way to undo a bad value.

Sent from a "firmware settings" screen, and only in GL mode on the native link.

| Offset | Size | Field |
|---|---|---|
| `00` | 2 | `ef 04` |
| `02` | 2 | total packet length, `82 00` |
| `04` | 4 | 0 |
| `08` | 2 | payload length, `76 00` |
| `0a` | 2 | 0 |
| `0c` | 16 | fixed text `oGMcOfyZdIurm2kS` |
| `1c` | 2 | Wi-Fi name length |
| `1e` | 32 | Wi-Fi name |
| `3e` | 2 | channel, 1 to 13 |
| `40` | 2 | `04 00` |
| `42` | 1 | "coding" number typed by the user; probably the model ID [I] |
| `43` | 1 | protocol: 0 youxiang, 1 ruixing, 2 huiyuan |
| `44` | 1 | flip image 180°: 0 no, 1 yes |
| `45` | 1 | optical flow direction: 0 positive, 1 opposite |
| `46` | 60 | not set by the app; contents undefined |

The app shows "Successful update!" without waiting for a reply. The TC library
has a similar function, but it refuses payloads over 8 bytes, so it can never
send this one.

### `ef 08`: control message acknowledgement, TC only [C]

`ef 08 08 00` + u32 sequence copied from the `93 04` packet.

### `ef 10`: query, TC only [C]

`ef 10 08 00` + u32 query number. Present in the library; no caller was found.

### `ef 20`: custom command, GL only [C]

`ef 20` + u16 total length + 1 to 64 bytes. Present in the library; no caller
was found.

---

## 8. Model IDs

On the classic link this is reply byte 0. [C]

| Format | IDs (decimal) |
|---|---|
| TC | 5, 9, 12, 19, 20, 21, 23, 24, 31, 45, 51, 63, 64, 65, 66, 67, 72 |
| GL | 85, 90 to **101**, 103 |

Any other ID leaves the format unchanged. If none has been detected, the app
sends **GL** frames. The number at the end of `Ver:1.9.0.N` on the app's start
screen is the model ID.

---

## 9. App behaviour

- **Take off/land on GL** is one button. The app tracks which it means only in
  its own memory. [C][R]
- **No drone found:** the app reopens its control socket every 2 s, and each time
  leaves behind a thread that uses CPU without pause, until the device crawls. [R]
- **Native TC never connects in the 32-bit app.** The library passes two 32-bit
  numbers where Java expects one 64-bit number, so the "this is TC" message is
  misread and the app stays in GL mode. [C][R] A 64-bit build is probably not
  affected. [I]

### Running KY UFO on a PC [R][D]

It runs in Waydroid on x86-64 with the libhoudini ARM translator, and has flown
the M20 this way.

- For the native link, first run `adb shell setprop log.tag.up_sdk S`, and again
  after each Waydroid start. Otherwise the translator crashes on a debug message.
- Make the window full size before Android starts; the screen size is fixed then.

---

## 10. Safety

1. **On GL, take off and land are identical packets.** Sending "land" to a drone
   that is already down may make it take off.
2. **Leave a gap between take off and land.** Both hold the same bit for 1 s, so
   without a gap they merge into one long press.
3. **Never deliver "land" late.** If the link drops, the drone may have landed by
   itself. In simulation a delayed "land" then made it take off again.
4. **Emergency stop** probably cuts the motors in mid-air. [I]
5. **Do not wait for telemetry.** Apart from video, nothing found tells you the
   drone's height, battery or whether it is flying.
6. **The tested drone's Wi-Fi is open and no login was found**, so anyone in range
   may be able to join and send commands. [I]

---

## 11. Unknowns

Not yet measured on a real M20:

- [x] What it does when packets stop: it lands itself, as confirmed by the project owner.
  A Wi-Fi drop of about 1 s was enough three times, and it went on landing although the link returned (section 13)
- [x] Whether the GL take off/land bit really toggles: it does (section 13)
- [x] Full contents and timing of its replies on UDP 7099 (section 5)
- [x] Exact video codec and frame rate (section 6)
- [ ] Video delay
- [ ] Meaning of reply bytes 2 to 5 (`31 46 31 46`)
- [x] Real turn rate, take off and landing times (section 13)
- [ ] Real top speed: only roughly known (section 13). Wind limits, obstacle avoidance
- [ ] Whether flip or light work when their GL bits are set
- [ ] Whether it has a second camera, and what `06` and `09` do
- [ ] Meaning of reply byte 0 = `66` beyond photo and record
- [ ] Whether all M20 units use model ID 101

---

## 12. Sources

- KY UFO 1.9.0 (version code 61), XAPK from APKPure, SHA-256
  `8e8e9178dd8a6d5749a7bed595370e9a9876122865f873981e088a7032904deb`. The
  publisher's signature was not verified. Only 32-bit ARM libraries were included.
- Read with jadx 1.5.6, Ghidra 12.2 and radare2.
- The app was run in Waydroid against a simulated drone: classic TC, classic GL
  and native GL all showed video and sent the packets described here. On native
  GL, 886 of 886 acknowledgements matched this layout byte for byte. Native TC
  could not be tested because of the app bug in section 9.
- A real M20 was then joined over Wi-Fi and flown with the app, on 2026-12-23.
- [turbodrone](https://github.com/marshallrichards/turbodrone) documents the
  classic link for KY UFO 1.5.8 independently and agrees on ports, RTSP address,
  heartbeat and frame layouts. It differs in two ways: it uses TC for unknown
  model IDs, and it never sets the GL altitude hold bit.

---

## 13. Measured flight behaviour

From the 2026-12-24 flight, altitude hold on. [P]

| | |
|---|---|
| Take off and land | the same bit toggles |
| Take off | motors react 0.3 to 0.5 s after the press, lift-off at 1.2 to 1.4 s |
| Landing | takes about 3.5 to 4 s |
| Yaw | about 1.05 deg/s per stick unit, after 0.1 s delay and 0.2 to 0.3 s build-up |
| Picture times | the RTP time stamps are a steady 77 ms apart; pictures arrive up to 0.9 s later, in bunches |
| Replies | go on every 0.1 s for at least 17 s after our last packet, so they don't show that it hears us (2026-12-27) |
| Height | responds after about 0.2 s, plus 0.45 s build-up *(est.)* |
| Roll and pitch | accelerates at about 0.75 m/s2 at 30 stick units, 0.15 s after the stick moves (including the video's delay); top speed at 30 about 0.5 to 1.2 m/s, building up in 0.6 to 1.6 s, uncertain (2026-12-28 and 29) |
| Leaning | about 4 to 5 degrees at 30 stick units, within 0.1 s, and the camera leans with it: from 3 m up, the ground seems to jump about 0.2 m the wrong way (2026-12-28 and 29) |
| Remote | its buttons and sticks never show on the Wi-Fi: 3 min of flight with camera tilt, a spin and a flip changed neither the replies nor anything else (2026-12-29) |
| Drift with centred sticks | wanders 0.27, 0.38 and 0.52 m per axis in 1, 2 and 4 s in light wind; may turn 0.3 deg/s by itself (2026-12-28) |
| Link loss | macOS dropped the Wi-Fi for about 1 s in three flights, because the network has no internet; the drone closed the video and landed each time (2026-12-28 and 29) |
| Lens | 973 px focal length, 36° wide (tag test, 2026-12-26; distortion not measured) |
| Battery | about 10 min in the air *(est.)* |
