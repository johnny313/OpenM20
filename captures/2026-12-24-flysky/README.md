# Real M20 flight, 2026-12-24

Drone traffic, including the camera video, from one session with a real Monster M20 (classic link, GL frames,
model ID 101), flown with a FlySky USB remote through our own client.

| File | What |
|---|---|
| `flight-control.pcap` | every packet to and from UDP 7099, plus the RTSP setup and RTCP reports |
| `flight-video.pcap.tar.xz.part0`, `.part1` | all traffic between the laptop and the drone, including the video. Split in two because GitHub limits files to 100 MB |

To join and unpack the full capture:

```bash
cat flight-video.pcap.tar.xz.part? | tar xJ
```

SHA-256 of the joined tarball:
`eac9fda9c378600fb954348339d3c5cbed14edd533c10ef21f77c38b96dd1ef9`

Changed from the original capture: home network traffic and the laptop's own
multicast and broadcast packets are removed. In `flight-video.pcap` the laptop's MAC
address is random and the drone's is real. `flight-control.pcap` has no video packets,
and both its MAC addresses are made up. IP packet contents and times are as recorded.
The laptop is 192.168.1.100, the drone 192.168.1.1.

## What it shows

- Flight frames go out at 20 Hz from 10.1 s to 837.8 s. All checksums are valid.
- The drone sent 7,573 replies, all `65 02 31 46 31 46 00 00 00 00 00`. The battery ran
  out at the end of the session, and no received reply changed.
- Take off and land are one toggle. The video showed the drone going up
  at 25.6 s, down at 132.6 s, up at 148.8 s and down at 150.1 s, all from the same bit.
- The camera faces forward until about 423 s, and straight down from about 444 s. It
  was tilted by hand in between, so only the later part suits downward-camera work.
- The last reply is at 834.9 s. The laptop lost the drone's Wi-Fi at about 838 s.
