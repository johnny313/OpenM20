# Real M20 flight, 2026-12-24

Control traffic from one session with a real Monster M20 (classic link, GL frames,
model ID 101), flown with a FlySky USB remote through our own client.

| File | What |
|---|---|
| `flight-control.pcap` | every packet to and from UDP 7099, plus the RTSP setup and RTCP reports |
| `controls.csv` | the 16,554 flight frames, decoded, with the raw bytes |

Changed from the original capture: the video packets are left out for privacy, other
traffic is removed, and the MAC addresses are replaced. Packet contents and times are
as recorded. The laptop is 192.168.1.100, the drone 192.168.1.1.

## What it shows

- Flight frames go out at 20 Hz from 10.1 s to 837.8 s. All checksums are valid.
- The drone sent 7,573 replies, all `65 02 31 46 31 46 00 00 00 00 00`. The battery ran
  out at the end of the session, and no received reply changed.
- Take off and land are one toggle. The video (not included) showed the drone going up
  at 25.6 s, down at 132.6 s, up at 148.8 s and down at 150.1 s, all from the same bit.
- The last reply is at 834.9 s. The laptop lost the drone's Wi-Fi at about 838 s.
